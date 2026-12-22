#include "gpu_pipeline.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>

using Microsoft::WRL::ComPtr;

namespace
{
    struct alignas(16) DepthCleanupCBData
    {
        uint32_t dims[2];
        float    emaStrength;
        float    jumpThresholdMm;

        float    dirtyHoldFrames;
        uint32_t holeCloseEnabled;
        uint32_t bilateralEnabled;
        float    bilateralSigmaRangeMm;

        float    bilateralStrength;
        uint32_t cleanupEnabled;
        float    pad[2];
    };

    struct alignas(16) GreenscreenCBData
    {
        float invOutputSize[2];
        float invDepthSize[2];

        float invColorSize[2];
        float minDepthMm;
        float maxDepthMm;

        float farFadeMm;
        float irThreshold;
        float irSoftness;
        int   mode;

        int   useDepthMapping;
        int   chokeRadius;
        float filterDir[2];

        float edgeSnapStrength;
        float edgeSnapColorSigma;
        int   premultiply;
        float exposureMul;

        float gain;
        float irPreviewGain;
        int   depthFeedStyle;
        int   sensorsPackMode;

        float hybridIrBlend;
        float hybridChromaBoost;
        int   hybridApplyMask;
        float pad2;

        float customUvScale[2];
        float customUvOffset[2];

        int   visMaskEnabled;
        int   bgEffect;
        float invBgSize[2];

        float bgSolidColor[3];
        float pad4;
    };

    static_assert(sizeof(DepthCleanupCBData) % 16 == 0, "DepthCleanupCBData must be 16-byte aligned");
    static_assert(sizeof(GreenscreenCBData) % 16 == 0, "GreenscreenCBData must be 16-byte aligned");

    bool CompileShaderFile(
        D3D11Context& d3d,
        const std::filesystem::path& filePath,
        const char* entryPoint,
        const char* target,
        ComPtr<ID3DBlob>& outBlob)
    {
        ComPtr<ID3DBlob> errBlob;
        UINT flags = D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_OPTIMIZATION_LEVEL3;
        HRESULT hr = D3DCompileFromFile(
            filePath.c_str(),
            nullptr,
            D3D_COMPILE_STANDARD_FILE_INCLUDE,
            entryPoint,
            target,
            flags,
            0,
            &outBlob,
            &errBlob);

        if (FAILED(hr))
        {
            std::string errMsg = "Shader compile failed: ";
            errMsg += filePath.filename().string();
            errMsg += " (";
            errMsg += entryPoint;
            errMsg += ")";
            if (errBlob)
            {
                errMsg += "\n";
                errMsg.append(
                    static_cast<const char*>(errBlob->GetBufferPointer()),
                    errBlob->GetBufferSize());
            }
            d3d.RecordError(errMsg);
            return false;
        }
        return true;
    }

    bool CreateTex2D(
        ID3D11Device* dev,
        uint32_t w,
        uint32_t h,
        DXGI_FORMAT fmt,
        UINT bindFlags,
        ComPtr<ID3D11Texture2D>& outTex,
        ComPtr<ID3D11ShaderResourceView>* outSRV = nullptr,
        ComPtr<ID3D11RenderTargetView>* outRTV = nullptr,
        ComPtr<ID3D11UnorderedAccessView>* outUAV = nullptr)
    {
        D3D11_TEXTURE2D_DESC desc{};
        desc.Width = w;
        desc.Height = h;
        desc.MipLevels = 1;
        desc.ArraySize = 1;
        desc.Format = fmt;
        desc.SampleDesc.Count = 1;
        desc.Usage = D3D11_USAGE_DEFAULT;
        desc.BindFlags = bindFlags;

        if (FAILED(dev->CreateTexture2D(&desc, nullptr, &outTex)))
            return false;
        if (outSRV && FAILED(dev->CreateShaderResourceView(outTex.Get(), nullptr, outSRV->ReleaseAndGetAddressOf())))
            return false;
        if (outRTV && FAILED(dev->CreateRenderTargetView(outTex.Get(), nullptr, outRTV->ReleaseAndGetAddressOf())))
            return false;
        if (outUAV && FAILED(dev->CreateUnorderedAccessView(outTex.Get(), nullptr, outUAV->ReleaseAndGetAddressOf())))
            return false;
        return true;
    }
}

bool GpuPipeline::Initialize(D3D11Context& d3d, const std::filesystem::path& shaderDir)
{
    if (!CompileShaders(d3d, shaderDir))
        return false;
    if (!CreateFixedResources(d3d))
        return false;
    if (!EnsureOutputResources(d3d, 1920, 1080))
        return false;
    return true;
}

void GpuPipeline::Shutdown()
{
    m_csTemporal.Reset();
    m_csHoleClose.Reset();
    m_csBilateral.Reset();

    m_vsFullscreen.Reset();
    m_psBuildMask.Reset();
    m_psMaskChoke.Reset();
    m_psGaussianBlur.Reset();
    m_psRgbEdgeSnap.Reset();
    m_psBgDownsample.Reset();
    m_psBgBlur.Reset();
    m_psComposite.Reset();
    m_psPreviewDepth.Reset();
    m_psIrRaw.Reset();
    m_psDepthRaw.Reset();
    m_psIrRgba.Reset();
    m_psDepthRgba.Reset();
    m_psMaskMatte.Reset();
    m_psPackedSensors.Reset();
    m_psHybridIrRgb.Reset();

    m_cbDepthCleanup.Reset();
    m_cbGreenscreen.Reset();
    m_linearClamp.Reset();
    m_pointClamp.Reset();
    m_rasterNoCull.Reset();
    m_blendOpaque.Reset();
    m_depthDisabled.Reset();

    m_colorSRV.Reset(); m_colorTex.Reset();
    m_rawDepthSRV.Reset(); m_rawDepthTex.Reset();
    m_irSRV.Reset(); m_irTex.Reset();
    m_bodyIndexSRV.Reset(); m_bodyIndexTex.Reset();
    m_depthMapSRV.Reset(); m_depthMapTex.Reset();
    m_colorMapSRV.Reset(); m_colorMapTex.Reset();
    m_visMaskSRV.Reset(); m_visMaskTex.Reset();

    for (int i = 0; i < 2; ++i)
    {
        m_temporalUAV[i].Reset();
        m_temporalSRV[i].Reset();
        m_temporalTex[i].Reset();
    }
    m_holeClosedUAV.Reset(); m_holeClosedSRV.Reset(); m_holeClosedTex.Reset();
    m_cleanDepthUAV.Reset(); m_cleanDepthSRV.Reset(); m_cleanDepthTex.Reset();

    m_depthVisRTV.Reset(); m_depthVisSRV.Reset(); m_depthVisTex.Reset();
    m_irRawRTV.Reset(); m_irRawSRV.Reset(); m_irRawTex.Reset();
    m_depthRaw8RTV.Reset(); m_depthRaw8SRV.Reset(); m_depthRaw8Tex.Reset();
    m_depthRaw16RTV.Reset(); m_depthRaw16SRV.Reset(); m_depthRaw16Tex.Reset();

    m_maskPingRTV.Reset(); m_maskPingSRV.Reset(); m_maskPingTex.Reset();
    m_maskPongRTV.Reset(); m_maskPongSRV.Reset(); m_maskPongTex.Reset();
    m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
    m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
    m_bgWidth = 0;
    m_bgHeight = 0;
    m_outputRgbaRTV.Reset(); m_outputRgbaSRV.Reset(); m_outputRgbaTex.Reset();
    m_irRgbaRTV.Reset(); m_irRgbaSRV.Reset(); m_irRgbaTex.Reset();
    m_depthRgbaRTV.Reset(); m_depthRgbaSRV.Reset(); m_depthRgbaTex.Reset();
    m_maskMatteRTV.Reset(); m_maskMatteSRV.Reset(); m_maskMatteTex.Reset();
    m_sensorsRTV.Reset(); m_sensorsSRV.Reset(); m_sensorsTex.Reset();
    m_hybridRTV.Reset(); m_hybridSRV.Reset(); m_hybridTex.Reset();

    m_outWidth = 0;
    m_outHeight = 0;
    m_depthInitialized = false;
}

bool GpuPipeline::CompileShaders(D3D11Context& d3d, const std::filesystem::path& shaderDir)
{
    ID3D11Device* dev = d3d.GetDevice();
    const auto depthPath = shaderDir / L"depth_cleanup.hlsl";
    const auto gsPath = shaderDir / L"greenscreen.hlsl";

    ComPtr<ID3DBlob> blob;

    if (!CompileShaderFile(d3d, depthPath, "CSDepthTemporal", "cs_5_0", blob) ||
        FAILED(dev->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_csTemporal)))
        return false;

    if (!CompileShaderFile(d3d, depthPath, "CSDepthHoleClose", "cs_5_0", blob) ||
        FAILED(dev->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_csHoleClose)))
        return false;

    if (!CompileShaderFile(d3d, depthPath, "CSDepthBilateral", "cs_5_0", blob) ||
        FAILED(dev->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_csBilateral)))
        return false;

    if (!CompileShaderFile(d3d, gsPath, "VSFullscreen", "vs_5_0", blob) ||
        FAILED(dev->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_vsFullscreen)))
        return false;

    struct PsEntry { const char* name; ComPtr<ID3D11PixelShader>* target; };
    PsEntry entries[] = {
        { "PSBuildMask",     &m_psBuildMask },
        { "PSMaskChoke",     &m_psMaskChoke },
        { "PSGaussianBlur",  &m_psGaussianBlur },
        { "PSRgbEdgeSnap",   &m_psRgbEdgeSnap },
        { "PSBgDownsample",  &m_psBgDownsample },
        { "PSBgBlur",        &m_psBgBlur },
        { "PSComposite",     &m_psComposite },
        { "PSPreviewDepth",  &m_psPreviewDepth },
        { "PSIrRaw",         &m_psIrRaw },
        { "PSDepthRaw",      &m_psDepthRaw },
        { "PSIrRgba",        &m_psIrRgba },
        { "PSDepthRgba",     &m_psDepthRgba },
        { "PSMaskMatte",     &m_psMaskMatte },
        { "PSPackedSensors", &m_psPackedSensors },
        { "PSHybridIrRgb",   &m_psHybridIrRgb },
    };

    for (auto& e : entries)
    {
        if (!CompileShaderFile(d3d, gsPath, e.name, "ps_5_0", blob) ||
            FAILED(dev->CreatePixelShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, e.target->ReleaseAndGetAddressOf())))
        {
            d3d.RecordError(std::string("Failed to create pixel shader: ") + e.name);
            return false;
        }
    }

    return true;
}

bool GpuPipeline::CreateFixedResources(D3D11Context& d3d)
{
    ID3D11Device* dev = d3d.GetDevice();

    auto makeCB = [&](UINT byteWidth, ComPtr<ID3D11Buffer>& outBuf) -> bool {
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth = byteWidth;
        bd.Usage = D3D11_USAGE_DEFAULT;
        bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        return SUCCEEDED(dev->CreateBuffer(&bd, nullptr, &outBuf));
    };

    if (!makeCB(sizeof(DepthCleanupCBData), m_cbDepthCleanup) ||
        !makeCB(sizeof(GreenscreenCBData), m_cbGreenscreen))
    {
        d3d.RecordError("Failed to create constant buffers");
        return false;
    }

    D3D11_SAMPLER_DESC sd{};
    sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.ComparisonFunc = D3D11_COMPARISON_NEVER;
    sd.MinLOD = 0.0f;
    sd.MaxLOD = D3D11_FLOAT32_MAX;

    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    if (FAILED(dev->CreateSamplerState(&sd, &m_linearClamp)))
        return false;

    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    if (FAILED(dev->CreateSamplerState(&sd, &m_pointClamp)))
        return false;

    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    if (FAILED(dev->CreateRasterizerState(&rd, &m_rasterNoCull)))
        return false;

    D3D11_BLEND_DESC bld{};
    bld.RenderTarget[0].BlendEnable = FALSE;
    bld.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(dev->CreateBlendState(&bld, &m_blendOpaque)))
        return false;

    D3D11_DEPTH_STENCIL_DESC dsd{};
    dsd.DepthEnable = FALSE;
    dsd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(dev->CreateDepthStencilState(&dsd, &m_depthDisabled)))
        return false;

    constexpr uint32_t CW = KinectCapture::kColorWidth;
    constexpr uint32_t CH = KinectCapture::kColorHeight;
    constexpr uint32_t DW = KinectCapture::kDepthWidth;
    constexpr uint32_t DH = KinectCapture::kDepthHeight;

    if (!CreateTex2D(dev, CW, CH, DXGI_FORMAT_B8G8R8A8_UNORM, D3D11_BIND_SHADER_RESOURCE, m_colorTex, &m_colorSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R16_UINT, D3D11_BIND_SHADER_RESOURCE, m_rawDepthTex, &m_rawDepthSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R16_UINT, D3D11_BIND_SHADER_RESOURCE, m_irTex, &m_irSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R8_UNORM, D3D11_BIND_SHADER_RESOURCE, m_bodyIndexTex, &m_bodyIndexSRV) ||
        !CreateTex2D(dev, CW, CH, DXGI_FORMAT_R32G32_FLOAT, D3D11_BIND_SHADER_RESOURCE, m_depthMapTex, &m_depthMapSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32G32_FLOAT, D3D11_BIND_SHADER_RESOURCE, m_colorMapTex, &m_colorMapSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R8G8_UNORM, D3D11_BIND_SHADER_RESOURCE, m_visMaskTex, &m_visMaskSRV))
    {
        d3d.RecordError("Failed to create Kinect input textures");
        return false;
    }

    m_visMaskCpu.assign(static_cast<size_t>(DW) * DH * 2, 0);
    m_visMaskDirty = true;
    m_visMaskHasStrokes = false;

    std::vector<uint8_t> initBi(static_cast<size_t>(DW) * DH, 255);
    d3d.GetContext()->UpdateSubresource(m_bodyIndexTex.Get(), 0, nullptr, initBi.data(), DW, 0);

    std::vector<float> initMapColor(static_cast<size_t>(CW) * CH * 2, -1.0f);
    d3d.GetContext()->UpdateSubresource(m_depthMapTex.Get(), 0, nullptr, initMapColor.data(), CW * 8, 0);

    std::vector<float> initMapDepth(static_cast<size_t>(DW) * DH * 2, -1.0f);
    d3d.GetContext()->UpdateSubresource(m_colorMapTex.Get(), 0, nullptr, initMapDepth.data(), DW * 8, 0);

    std::vector<uint8_t> initColor(static_cast<size_t>(CW) * CH * 4, 0);
    for (size_t i = 3; i < initColor.size(); i += 4)
        initColor[i] = 255;
    d3d.GetContext()->UpdateSubresource(m_colorTex.Get(), 0, nullptr, initColor.data(), CW * 4, 0);

    const UINT csFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS;
    for (int i = 0; i < 2; ++i)
    {
        if (!CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32G32_FLOAT, csFlags, m_temporalTex[i], &m_temporalSRV[i], nullptr, &m_temporalUAV[i]))
        {
            d3d.RecordError("Failed to create temporal depth state textures");
            return false;
        }
    }
    if (!CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32_FLOAT, csFlags, m_holeClosedTex, &m_holeClosedSRV, nullptr, &m_holeClosedUAV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32_FLOAT, csFlags, m_cleanDepthTex, &m_cleanDepthSRV, nullptr, &m_cleanDepthUAV))
    {
        d3d.RecordError("Failed to create clean depth textures");
        return false;
    }

    const float zero4[4] = { 0, 0, 0, 0 };
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_temporalUAV[0].Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_temporalUAV[1].Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_holeClosedUAV.Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_cleanDepthUAV.Get(), zero4);

    // Fixed native 512x424 raw specialty & preview textures
    const UINT rtFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    if (!CreateTex2D(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_depthVisTex, &m_depthVisSRV, &m_depthVisRTV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_irRawTex, &m_irRawSRV, &m_irRawRTV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_depthRaw8Tex, &m_depthRaw8SRV, &m_depthRaw8RTV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R16G16B16A16_UNORM, rtFlags, m_depthRaw16Tex, &m_depthRaw16SRV, &m_depthRaw16RTV))
    {
        d3d.RecordError("Failed to create raw native textures");
        return false;
    }

    return true;
}

bool GpuPipeline::EnsureOutputResources(D3D11Context& d3d, uint32_t w, uint32_t h)
{
    if (w == m_outWidth && h == m_outHeight && m_outputRgbaTex)
        return true;

    m_maskPingRTV.Reset(); m_maskPingSRV.Reset(); m_maskPingTex.Reset();
    m_maskPongRTV.Reset(); m_maskPongSRV.Reset(); m_maskPongTex.Reset();
    m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
    m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
    m_outputRgbaRTV.Reset(); m_outputRgbaSRV.Reset(); m_outputRgbaTex.Reset();
    m_irRgbaRTV.Reset(); m_irRgbaSRV.Reset(); m_irRgbaTex.Reset();
    m_depthRgbaRTV.Reset(); m_depthRgbaSRV.Reset(); m_depthRgbaTex.Reset();
    m_maskMatteRTV.Reset(); m_maskMatteSRV.Reset(); m_maskMatteTex.Reset();
    m_sensorsRTV.Reset(); m_sensorsSRV.Reset(); m_sensorsTex.Reset();
    m_hybridRTV.Reset(); m_hybridSRV.Reset(); m_hybridTex.Reset();

    ID3D11Device* dev = d3d.GetDevice();
    const UINT rtFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    const uint32_t bgW = std::max(1u, w / 2u);
    const uint32_t bgH = std::max(1u, h / 2u);

    if (!CreateTex2D(dev, w, h, DXGI_FORMAT_R16_FLOAT, rtFlags, m_maskPingTex, &m_maskPingSRV, &m_maskPingRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_R16_FLOAT, rtFlags, m_maskPongTex, &m_maskPongSRV, &m_maskPongRTV) ||
        !CreateTex2D(dev, bgW, bgH, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_bgPingTex, &m_bgPingSRV, &m_bgPingRTV) ||
        !CreateTex2D(dev, bgW, bgH, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_bgPongTex, &m_bgPongSRV, &m_bgPongRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_outputRgbaTex, &m_outputRgbaSRV, &m_outputRgbaRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_irRgbaTex, &m_irRgbaSRV, &m_irRgbaRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_depthRgbaTex, &m_depthRgbaSRV, &m_depthRgbaRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_maskMatteTex, &m_maskMatteSRV, &m_maskMatteRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_sensorsTex, &m_sensorsSRV, &m_sensorsRTV) ||
        !CreateTex2D(dev, w, h, DXGI_FORMAT_B8G8R8A8_UNORM, rtFlags, m_hybridTex, &m_hybridSRV, &m_hybridRTV))
    {
        d3d.RecordError("Failed to create output-resolution textures");
        return false;
    }

    m_outWidth = w;
    m_outHeight = h;
    m_bgWidth = bgW;
    m_bgHeight = bgH;
    return true;
}

void GpuPipeline::RunFullscreenPass(
    ID3D11DeviceContext* ctx,
    ID3D11PixelShader* ps,
    ID3D11RenderTargetView* rtv,
    uint32_t width,
    uint32_t height,
    ID3D11ShaderResourceView* const* srvs,
    UINT srvCount)
{
    D3D11_VIEWPORT vp{};
    vp.Width = static_cast<float>(width);
    vp.Height = static_cast<float>(height);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;

    ID3D11RenderTargetView* rtvArr[1] = { rtv };
    ctx->OMSetRenderTargets(1, rtvArr, nullptr);
    ctx->RSSetViewports(1, &vp);
    ctx->PSSetShader(ps, nullptr, 0);
    if (srvs && srvCount > 0)
        ctx->PSSetShaderResources(0, srvCount, srvs);
    ctx->Draw(3, 0);

    ID3D11ShaderResourceView* nullSrvs[9]{};
    ctx->PSSetShaderResources(0, 9, nullSrvs);
    ID3D11RenderTargetView* nullRtv[1] = { nullptr };
    ctx->OMSetRenderTargets(1, nullRtv, nullptr);
}

void GpuPipeline::PaintVisibilityMask(float depthX, float depthY, float radiusPx, VisibilityBrushMode mode)
{
    if (mode == VisibilityBrushMode::Off)
        return;

    constexpr int DW = static_cast<int>(KinectCapture::kDepthWidth);
    constexpr int DH = static_cast<int>(KinectCapture::kDepthHeight);
    if (m_visMaskCpu.size() != static_cast<size_t>(DW) * DH * 2)
        m_visMaskCpu.assign(static_cast<size_t>(DW) * DH * 2, 0);

    const float r = std::clamp(radiusPx, 1.5f, 80.0f);
    const int minX = std::max(0, static_cast<int>(std::floor(depthX - r)));
    const int maxX = std::min(DW - 1, static_cast<int>(std::ceil(depthX + r)));
    const int minY = std::max(0, static_cast<int>(std::floor(depthY - r)));
    const int maxY = std::min(DH - 1, static_cast<int>(std::ceil(depthY + r)));

    const float r2 = r * r;
    const float softStart = std::max(0.0f, r - 2.0f);

    for (int y = minY; y <= maxY; ++y)
    {
        for (int x = minX; x <= maxX; ++x)
        {
            const float dx = static_cast<float>(x) - depthX;
            const float dy = static_cast<float>(y) - depthY;
            const float d2 = dx * dx + dy * dy;
            if (d2 > r2)
                continue;

            const float dist = std::sqrt(d2);
            const float falloff = (dist <= softStart) ? 1.0f : std::clamp(1.0f - (dist - softStart) / std::max(0.5f, r - softStart), 0.0f, 1.0f);
            const size_t idx = (static_cast<size_t>(y) * DW + static_cast<size_t>(x)) * 2;

            if (mode == VisibilityBrushMode::Erase)
            {
                const float curG = static_cast<float>(m_visMaskCpu[idx + 1]) / 255.0f;
                const float newG = curG * (1.0f - falloff);
                m_visMaskCpu[idx + 1] = static_cast<uint8_t>(std::round(newG * 255.0f));
                if (m_visMaskCpu[idx + 1] == 0)
                    m_visMaskCpu[idx] = 0;
            }
            else
            {
                const uint8_t targetR = (mode == VisibilityBrushMode::Keep) ? 255u : 0u;
                const uint8_t targetG = static_cast<uint8_t>(std::round(falloff * 255.0f));
                if (targetG >= m_visMaskCpu[idx + 1] || m_visMaskCpu[idx] != targetR)
                {
                    m_visMaskCpu[idx] = targetR;
                    m_visMaskCpu[idx + 1] = std::max(m_visMaskCpu[idx + 1], targetG);
                }
                m_visMaskHasStrokes = true;
            }
        }
    }
    m_visMaskDirty = true;
}

void GpuPipeline::ClearVisibilityMask()
{
    constexpr size_t bytes = static_cast<size_t>(KinectCapture::kDepthWidth) * KinectCapture::kDepthHeight * 2;
    m_visMaskCpu.assign(bytes, 0);
    m_visMaskDirty = true;
    m_visMaskHasStrokes = false;
}

bool GpuPipeline::LoadVisibilityMask(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open())
        return false;

    char magic[4]{};
    uint32_t w = 0, h = 0;
    in.read(magic, 4);
    in.read(reinterpret_cast<char*>(&w), 4);
    in.read(reinterpret_cast<char*>(&h), 4);
    if (!in || std::memcmp(magic, "KV2M", 4) != 0 ||
        w != KinectCapture::kDepthWidth || h != KinectCapture::kDepthHeight)
        return false;

    const size_t bytes = static_cast<size_t>(w) * h * 2;
    std::vector<uint8_t> buf(bytes, 0);
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(bytes));
    if (!in)
        return false;

    m_visMaskCpu.swap(buf);
    m_visMaskDirty = true;
    m_visMaskHasStrokes = false;
    for (size_t i = 1; i < m_visMaskCpu.size(); i += 2)
    {
        if (m_visMaskCpu[i] > 0)
        {
            m_visMaskHasStrokes = true;
            break;
        }
    }
    return true;
}

bool GpuPipeline::SaveVisibilityMask(const std::filesystem::path& path) const
{
    const uint32_t w = KinectCapture::kDepthWidth;
    const uint32_t h = KinectCapture::kDepthHeight;
    const size_t bytes = static_cast<size_t>(w) * h * 2;
    if (m_visMaskCpu.size() != bytes)
        return false;

    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open())
        return false;

    const char magic[4] = { 'K', 'V', '2', 'M' };
    out.write(magic, 4);
    out.write(reinterpret_cast<const char*>(&w), 4);
    out.write(reinterpret_cast<const char*>(&h), 4);
    out.write(reinterpret_cast<const char*>(m_visMaskCpu.data()), static_cast<std::streamsize>(bytes));
    return static_cast<bool>(out);
}

bool GpuPipeline::UpdateAndExecute(
    D3D11Context& d3d,
    const KinectFrameSnapshot& snap,
    const AppSettings& settings,
    const FeedRenderDemand& demand)
{
    uint32_t outW = 1920, outH = 1080;
    settings.GetOutputDimensions(outW, outH);
    if (!EnsureOutputResources(d3d, outW, outH))
        return false;

    ID3D11DeviceContext* ctx = d3d.GetContext();
    constexpr uint32_t CW = KinectCapture::kColorWidth;
    constexpr uint32_t CH = KinectCapture::kColorHeight;
    constexpr uint32_t DW = KinectCapture::kDepthWidth;
    constexpr uint32_t DH = KinectCapture::kDepthHeight;

    // 1. Upload only changed streams
    if (snap.hasNewColor && snap.colorBgra.size() == static_cast<size_t>(CW) * CH * 4)
        ctx->UpdateSubresource(m_colorTex.Get(), 0, nullptr, snap.colorBgra.data(), CW * 4, 0);
    if (snap.hasNewDepth && snap.depthMm.size() == static_cast<size_t>(DW) * DH)
        ctx->UpdateSubresource(m_rawDepthTex.Get(), 0, nullptr, snap.depthMm.data(), DW * 2, 0);
    if (snap.hasNewIr && snap.irData.size() == static_cast<size_t>(DW) * DH)
        ctx->UpdateSubresource(m_irTex.Get(), 0, nullptr, snap.irData.data(), DW * 2, 0);
    if (snap.hasNewBodyIndex && snap.bodyIndex.size() == static_cast<size_t>(DW) * DH)
        ctx->UpdateSubresource(m_bodyIndexTex.Get(), 0, nullptr, snap.bodyIndex.data(), DW, 0);
    if (snap.hasNewDepthMap && snap.depthMapRG32.size() == static_cast<size_t>(CW) * CH * 2)
        ctx->UpdateSubresource(m_depthMapTex.Get(), 0, nullptr, snap.depthMapRG32.data(), CW * 8, 0);
    if (snap.hasNewColorMap && snap.colorMapRG32.size() == static_cast<size_t>(DW) * DH * 2)
        ctx->UpdateSubresource(m_colorMapTex.Get(), 0, nullptr, snap.colorMapRG32.data(), DW * 8, 0);
    if (m_visMaskDirty && m_visMaskCpu.size() == static_cast<size_t>(DW) * DH * 2)
    {
        ctx->UpdateSubresource(m_visMaskTex.Get(), 0, nullptr, m_visMaskCpu.data(), DW * 2, 0);
        m_visMaskDirty = false;
    }

    // 2. Depth Cleanup Compute Pipeline (512x424)
    {
        DepthCleanupCBData dcb{};
        dcb.dims[0] = DW;
        dcb.dims[1] = DH;
        dcb.emaStrength = settings.temporalEma;
        dcb.jumpThresholdMm = settings.temporalJumpMm;
        dcb.dirtyHoldFrames = static_cast<float>(settings.dirtyDepthHoldFrames);
        dcb.holeCloseEnabled = settings.holeCloseEnabled ? 1u : 0u;
        dcb.bilateralEnabled = settings.bilateralEnabled ? 1u : 0u;
        dcb.bilateralSigmaRangeMm = settings.bilateralSigmaRangeMm;
        dcb.bilateralStrength = settings.bilateralStrength;
        dcb.cleanupEnabled = settings.depthCleanupEnabled ? 1u : 0u;
        ctx->UpdateSubresource(m_cbDepthCleanup.Get(), 0, nullptr, &dcb, 0, 0);

        ID3D11Buffer* cb0 = m_cbDepthCleanup.Get();
        ctx->CSSetConstantBuffers(0, 1, &cb0);

        const UINT gx = (DW + 15) / 16;
        const UINT gy = (DH + 15) / 16;

        if (snap.hasNewDepth || !m_depthInitialized)
        {
            const int prevIdx = 1 - m_temporalWriteIdx;
            ID3D11ShaderResourceView* srvs[2] = { m_rawDepthSRV.Get(), m_temporalSRV[prevIdx].Get() };
            ID3D11UnorderedAccessView* uav = m_temporalUAV[m_temporalWriteIdx].Get();

            ctx->CSSetShader(m_csTemporal.Get(), nullptr, 0);
            ctx->CSSetShaderResources(0, 2, srvs);
            ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
            ctx->Dispatch(gx, gy, 1);

            ID3D11UnorderedAccessView* nullUav = nullptr;
            ID3D11ShaderResourceView* nullSrvs[2] = { nullptr, nullptr };
            ctx->CSSetUnorderedAccessViews(0, 1, &nullUav, nullptr);
            ctx->CSSetShaderResources(0, 2, nullSrvs);

            m_temporalWriteIdx = prevIdx;
            m_depthInitialized = true;
        }

        const int latestTemporalIdx = 1 - m_temporalWriteIdx;

        {
            ID3D11ShaderResourceView* srv = m_temporalSRV[latestTemporalIdx].Get();
            ID3D11UnorderedAccessView* uav = m_holeClosedUAV.Get();
            ctx->CSSetShader(m_csHoleClose.Get(), nullptr, 0);
            ctx->CSSetShaderResources(0, 1, &srv);
            ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
            ctx->Dispatch(gx, gy, 1);

            ID3D11UnorderedAccessView* nullUav = nullptr;
            ID3D11ShaderResourceView* nullSrv = nullptr;
            ctx->CSSetUnorderedAccessViews(0, 1, &nullUav, nullptr);
            ctx->CSSetShaderResources(0, 1, &nullSrv);
        }

        {
            ID3D11ShaderResourceView* srv = m_holeClosedSRV.Get();
            ID3D11UnorderedAccessView* uav = m_cleanDepthUAV.Get();
            ctx->CSSetShader(m_csBilateral.Get(), nullptr, 0);
            ctx->CSSetShaderResources(0, 1, &srv);
            ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
            ctx->Dispatch(gx, gy, 1);

            ID3D11UnorderedAccessView* nullUav = nullptr;
            ID3D11ShaderResourceView* nullSrv = nullptr;
            ctx->CSSetUnorderedAccessViews(0, 1, &nullUav, nullptr);
            ctx->CSSetShaderResources(0, 1, &nullSrv);
        }
        ctx->CSSetShader(nullptr, nullptr, 0);
    }

    // 3. Common graphics state
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(m_vsFullscreen.Get(), nullptr, 0);
    ctx->RSSetState(m_rasterNoCull.Get());
    const float blendFactor[4] = { 0, 0, 0, 0 };
    ctx->OMSetBlendState(m_blendOpaque.Get(), blendFactor, 0xFFFFFFFF);
    ctx->OMSetDepthStencilState(m_depthDisabled.Get(), 0);

    ID3D11SamplerState* samplers[2] = { m_linearClamp.Get(), m_pointClamp.Get() };
    ctx->PSSetSamplers(0, 2, samplers);

    const bool useDepthMap = settings.UsesDepthMapping();

    GreenscreenCBData gcb{};
    gcb.invOutputSize[0] = 1.0f / static_cast<float>(m_outWidth);
    gcb.invOutputSize[1] = 1.0f / static_cast<float>(m_outHeight);
    gcb.invDepthSize[0] = 1.0f / static_cast<float>(DW);
    gcb.invDepthSize[1] = 1.0f / static_cast<float>(DH);
    gcb.invColorSize[0] = 1.0f / static_cast<float>(CW);
    gcb.invColorSize[1] = 1.0f / static_cast<float>(CH);
    gcb.minDepthMm = settings.minDepthMm;
    gcb.maxDepthMm = settings.maxDepthMm;
    gcb.farFadeMm = settings.farFadeMm;
    gcb.irThreshold = settings.irThreshold;
    gcb.irSoftness = settings.irSoftness;
    gcb.mode = static_cast<int>(settings.greenscreenMode);
    gcb.useDepthMapping = useDepthMap ? 1 : 0;
    gcb.chokeRadius = settings.maskChoke;
    gcb.filterDir[0] = 1.0f;
    gcb.filterDir[1] = 0.0f;
    gcb.edgeSnapStrength = settings.rgbEdgeSnapStrength;
    gcb.edgeSnapColorSigma = settings.rgbEdgeSnapColorSigma;
    gcb.premultiply = settings.premultiplyAlpha ? 1 : 0;
    gcb.exposureMul = std::pow(2.0f, settings.exposureEv);
    gcb.gain = settings.gain;
    gcb.irPreviewGain = settings.irPreviewGain;
    gcb.depthFeedStyle = static_cast<int>(settings.depthFeedStyle);
    gcb.sensorsPackMode = static_cast<int>(settings.sensorsPackMode);
    gcb.hybridIrBlend = settings.hybridIrBlend;
    gcb.hybridChromaBoost = settings.hybridChromaBoost;
    gcb.hybridApplyMask = settings.hybridApplyMask ? 1 : 0;

    // Unified Crop / Fit / Stretch UV scale & crop offset when using Custom output resolution
    gcb.customUvScale[0] = 1.0f;
    gcb.customUvScale[1] = 1.0f;
    gcb.customUvOffset[0] = 0.0f;
    gcb.customUvOffset[1] = 0.0f;
    if (settings.outputResolution == OutputResolution::Custom && settings.customScaleMode != CustomScaleMode::Stretch)
    {
        const float srcAspect = static_cast<float>(CW) / static_cast<float>(CH);
        const float dstAspect = static_cast<float>(m_outWidth) / static_cast<float>(m_outHeight);
        if (settings.customScaleMode == CustomScaleMode::Crop)
        {
            if (dstAspect < srcAspect)
            {
                gcb.customUvScale[0] = dstAspect / srcAspect;
                gcb.customUvOffset[0] = std::clamp(settings.customCropOffsetX, -1.0f, 1.0f) * 0.5f * (1.0f - gcb.customUvScale[0]);
            }
            else if (dstAspect > srcAspect)
            {
                gcb.customUvScale[1] = srcAspect / dstAspect;
                gcb.customUvOffset[1] = std::clamp(settings.customCropOffsetY, -1.0f, 1.0f) * 0.5f * (1.0f - gcb.customUvScale[1]);
            }
        }
        else // Fit (letterbox / pillarbox)
        {
            if (dstAspect < srcAspect)
                gcb.customUvScale[1] = srcAspect / dstAspect;
            else
                gcb.customUvScale[0] = dstAspect / srcAspect;
        }
    }

    gcb.visMaskEnabled = settings.visMaskEnabled ? 1 : 0;
    gcb.bgEffect = static_cast<int>(settings.bgEffect);
    gcb.invBgSize[0] = 1.0f / static_cast<float>(std::max(1u, m_bgWidth));
    gcb.invBgSize[1] = 1.0f / static_cast<float>(std::max(1u, m_bgHeight));
    gcb.bgSolidColor[0] = settings.bgSolidColor[0];
    gcb.bgSolidColor[1] = settings.bgSolidColor[1];
    gcb.bgSolidColor[2] = settings.bgSolidColor[2];
    gcb.pad4 = 0.0f;

    ID3D11Buffer* gcbBuf = m_cbGreenscreen.Get();
    ctx->PSSetConstantBuffers(0, 1, &gcbBuf);
    auto uploadGcb = [&]() {
        ctx->UpdateSubresource(m_cbGreenscreen.Get(), 0, nullptr, &gcb, 0, 0);
    };

    // Pass A: Build unified mask at output resolution -> m_maskPing
    {
        uploadGcb();
        ID3D11ShaderResourceView* srvs[8] = {
            m_colorSRV.Get(), m_cleanDepthSRV.Get(), m_irSRV.Get(),
            m_bodyIndexSRV.Get(), m_depthMapSRV.Get(), m_colorMapSRV.Get(),
            nullptr, m_visMaskSRV.Get()
        };
        RunFullscreenPass(ctx, m_psBuildMask.Get(), m_maskPingRTV.Get(), m_outWidth, m_outHeight, srvs, 8);
    }

    ID3D11ShaderResourceView* currMaskSRV = m_maskPingSRV.Get();
    ID3D11RenderTargetView*   currMaskRTV = m_maskPingRTV.Get();
    ID3D11ShaderResourceView* otherMaskSRV = m_maskPongSRV.Get();
    ID3D11RenderTargetView*   otherMaskRTV = m_maskPongRTV.Get();
    auto swapMasks = [&]() {
        std::swap(currMaskSRV, otherMaskSRV);
        std::swap(currMaskRTV, otherMaskRTV);
    };

    // Pass B: Separable Mask Choke
    if (settings.maskChoke != 0)
    {
        gcb.filterDir[0] = 1.0f; gcb.filterDir[1] = 0.0f;
        uploadGcb();
        ID3D11ShaderResourceView* srvsH[7] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV };
        RunFullscreenPass(ctx, m_psMaskChoke.Get(), otherMaskRTV, m_outWidth, m_outHeight, srvsH, 7);
        swapMasks();

        gcb.filterDir[0] = 0.0f; gcb.filterDir[1] = 1.0f;
        uploadGcb();
        ID3D11ShaderResourceView* srvsV[7] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV };
        RunFullscreenPass(ctx, m_psMaskChoke.Get(), otherMaskRTV, m_outWidth, m_outHeight, srvsV, 7);
        swapMasks();
    }

    // Pass C: Separable Gaussian Blur (0..8 passes)
    const int blurPasses = std::clamp(settings.maskBlurPasses, 0, 8);
    for (int p = 0; p < blurPasses; ++p)
    {
        gcb.filterDir[0] = 1.0f; gcb.filterDir[1] = 0.0f;
        uploadGcb();
        ID3D11ShaderResourceView* srvsH[7] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV };
        RunFullscreenPass(ctx, m_psGaussianBlur.Get(), otherMaskRTV, m_outWidth, m_outHeight, srvsH, 7);
        swapMasks();

        gcb.filterDir[0] = 0.0f; gcb.filterDir[1] = 1.0f;
        uploadGcb();
        ID3D11ShaderResourceView* srvsV[7] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV };
        RunFullscreenPass(ctx, m_psGaussianBlur.Get(), otherMaskRTV, m_outWidth, m_outHeight, srvsV, 7);
        swapMasks();
    }

    // Pass D: Optional RGB-Guided Edge Snap (available in 1080p / 720p / Custom)
    if (settings.rgbEdgeSnapEnabled && useDepthMap)
    {
        uploadGcb();
        ID3D11ShaderResourceView* srvs[7] = {
            m_colorSRV.Get(), nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV
        };
        RunFullscreenPass(ctx, m_psRgbEdgeSnap.Get(), otherMaskRTV, m_outWidth, m_outHeight, srvs, 7);
        swapMasks();
    }

    // Optional Pass D2: Blurred Background pyramid (half-res separable Gaussian)
    ID3D11ShaderResourceView* currBgSRV = nullptr;
    if (settings.bgEffect == BackgroundEffect::BlurBackground)
    {
        uploadGcb();
        ID3D11ShaderResourceView* dsSrvs[9] = {
            m_colorSRV.Get(), nullptr, nullptr, nullptr,
            m_depthMapSRV.Get(), m_colorMapSRV.Get(), nullptr, nullptr, nullptr
        };
        RunFullscreenPass(ctx, m_psBgDownsample.Get(), m_bgPingRTV.Get(), m_bgWidth, m_bgHeight, dsSrvs, 9);

        currBgSRV = m_bgPingSRV.Get();
        ID3D11RenderTargetView* currBgRTV = m_bgPingRTV.Get();
        ID3D11ShaderResourceView* otherBgSRV = m_bgPongSRV.Get();
        ID3D11RenderTargetView* otherBgRTV = m_bgPongRTV.Get();
        auto swapBg = [&]() {
            std::swap(currBgSRV, otherBgSRV);
            std::swap(currBgRTV, otherBgRTV);
        };

        const int bgPasses = std::clamp(settings.bgBlurPasses, 1, 8);
        for (int p = 0; p < bgPasses; ++p)
        {
            gcb.filterDir[0] = 1.0f; gcb.filterDir[1] = 0.0f;
            uploadGcb();
            ID3D11ShaderResourceView* bSrvsH[9] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currBgSRV };
            RunFullscreenPass(ctx, m_psBgBlur.Get(), otherBgRTV, m_bgWidth, m_bgHeight, bSrvsH, 9);
            swapBg();

            gcb.filterDir[0] = 0.0f; gcb.filterDir[1] = 1.0f;
            uploadGcb();
            ID3D11ShaderResourceView* bSrvsV[9] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, currBgSRV };
            RunFullscreenPass(ctx, m_psBgBlur.Get(), otherBgRTV, m_bgWidth, m_bgHeight, bSrvsV, 9);
            swapBg();
        }
    }

    // Pass E: All 6 processed feeds at unified (m_outWidth x m_outHeight) sharing currMaskSRV
    {
        uploadGcb();
        ID3D11ShaderResourceView* srvs[9] = {
            m_colorSRV.Get(), m_cleanDepthSRV.Get(), m_irSRV.Get(),
            m_bodyIndexSRV.Get(), m_depthMapSRV.Get(), m_colorMapSRV.Get(),
            currMaskSRV, m_visMaskSRV.Get(), currBgSRV
        };

        RunFullscreenPass(ctx, m_psComposite.Get(), m_outputRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);

        if (demand.irRgba)
            RunFullscreenPass(ctx, m_psIrRgba.Get(), m_irRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);

        if (demand.depthRgba)
            RunFullscreenPass(ctx, m_psDepthRgba.Get(), m_depthRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);

        if (demand.maskMatte)
            RunFullscreenPass(ctx, m_psMaskMatte.Get(), m_maskMatteRTV.Get(), m_outWidth, m_outHeight, srvs, 9);

        if (demand.sensors)
            RunFullscreenPass(ctx, m_psPackedSensors.Get(), m_sensorsRTV.Get(), m_outWidth, m_outHeight, srvs, 9);

        if (demand.hybrid)
            RunFullscreenPass(ctx, m_psHybridIrRgb.Get(), m_hybridRTV.Get(), m_outWidth, m_outHeight, srvs, 9);
    }

    // Pass F: Raw native 512x424 specialty & preview outputs (never warped)
    {
        ID3D11ShaderResourceView* rawSrvs[7] = {
            nullptr, m_cleanDepthSRV.Get(), m_irSRV.Get(),
            nullptr, nullptr, nullptr, nullptr
        };

        if (demand.depthVis)
            RunFullscreenPass(ctx, m_psPreviewDepth.Get(), m_depthVisRTV.Get(), DW, DH, rawSrvs, 7);

        if (demand.irRaw)
            RunFullscreenPass(ctx, m_psIrRaw.Get(), m_irRawRTV.Get(), DW, DH, rawSrvs, 7);

        if (demand.depthRaw)
        {
            ID3D11RenderTargetView* depthRawRTV = (settings.depthFeedStyle == DepthFeedStyle::Raw16Bit)
                ? m_depthRaw16RTV.Get()
                : m_depthRaw8RTV.Get();
            RunFullscreenPass(ctx, m_psDepthRaw.Get(), depthRawRTV, DW, DH, rawSrvs, 7);
        }
    }

    return true;
}
