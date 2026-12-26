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
        float    bodyHoldFrames;
        float    pad;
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
        int   visMaskEnabled;

        float customUvScale[2];
        float customUvOffset[2];

        int   bgEffect;
        float padBg;
        float invBgSize[2];

        float bgSolidColor[3];
        float pad4;
    };

    struct GsPipelineStateKey
    {
        GreenscreenCBData cb;
        uint32_t outW;
        uint32_t outH;
        int maskBlurPasses;
        int rgbEdgeSnapEnabled;
        int bgBlurPasses;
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
    // Output dimensions are set lazily on first UpdateAndExecute (0 wasted VRAM for disabled feeds)
    return true;
}

void GpuPipeline::Shutdown()
{
    m_csTemporal.Reset();
    m_csHoleClose.Reset();
    m_csBilateral.Reset();
    m_csBodyIndexHold.Reset();

    m_vsFullscreen.Reset();
    m_psBuildMask.Reset();
    m_psMaskChoke.Reset();
    m_psGaussianBlur.Reset();
    m_psRgbEdgeSnap.Reset();
    m_psBgDownsample.Reset();
    m_psBgBlur.Reset();
    m_psComposite.Reset();
    m_psIrRaw.Reset();
    m_psDepthRaw.Reset();
    m_psIrRgba.Reset();
    m_psDepthRgba.Reset();
    m_psMaskMatte.Reset();
    m_psVisOverlayProc.Reset();
    m_psVisOverlayNative.Reset();

    m_cbDepthCleanup.Reset();
    m_cbGreenscreen.Reset();
    m_linearClamp.Reset();
    m_pointClamp.Reset();
    m_rasterNoCull.Reset();
    m_blendOpaque.Reset();
    m_depthDisabled.Reset();

    m_colorSRV.Reset(); m_colorTex.Reset();
    m_rawDepthSRV.Reset(); m_rawDepthTex.Reset();
    m_irUintSRV.Reset(); m_irUnormSRV.Reset(); m_irTex.Reset();
    m_bodyIndexSRV.Reset(); m_bodyIndexTex.Reset();
    m_depthMapSRV.Reset(); m_depthMapTex.Reset();
    m_colorMapSRV.Reset(); m_colorMapTex.Reset();
    m_visMaskSRV.Reset(); m_visMaskTex.Reset();

    for (int i = 0; i < 2; ++i)
    {
        m_temporalUAV[i].Reset();
        m_temporalSRV[i].Reset();
        m_temporalTex[i].Reset();

        m_bodyTemporalUAV[i].Reset();
        m_bodyTemporalSRV[i].Reset();
        m_bodyTemporalTex[i].Reset();
    }
    m_holeClosedUAV.Reset(); m_holeClosedSRV.Reset(); m_holeClosedTex.Reset();
    m_cleanDepthUAV.Reset(); m_cleanDepthSRV.Reset(); m_cleanDepthTex.Reset();

    m_irRawRTV.Reset(); m_irRawSRV.Reset(); m_irRawTex.Reset();
    m_depthRaw8RTV.Reset(); m_depthRaw8SRV.Reset(); m_depthRaw8Tex.Reset();
    m_depthRaw16RTV.Reset(); m_depthRaw16SRV.Reset(); m_depthRaw16Tex.Reset();
    m_visOverlayNativeRTV.Reset(); m_visOverlayNativeSRV.Reset(); m_visOverlayNativeTex.Reset();

    m_maskPingRTV.Reset(); m_maskPingSRV.Reset(); m_maskPingTex.Reset();
    m_maskPongRTV.Reset(); m_maskPongSRV.Reset(); m_maskPongTex.Reset();
    m_currMaskSRV = nullptr;
    m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
    m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
    m_currBgSRV = nullptr;
    m_bgWidth = 0;
    m_bgHeight = 0;
    m_outputRgbaRTV.Reset(); m_outputRgbaSRV.Reset(); m_outputRgbaTex.Reset();
    m_irRgbaRTV.Reset(); m_irRgbaSRV.Reset(); m_irRgbaTex.Reset();
    m_depthRgbaRTV.Reset(); m_depthRgbaSRV.Reset(); m_depthRgbaTex.Reset();
    m_maskMatteRTV.Reset(); m_maskMatteSRV.Reset(); m_maskMatteTex.Reset();
    m_visOverlayProcRTV.Reset(); m_visOverlayProcSRV.Reset(); m_visOverlayProcTex.Reset();

    m_outWidth = 0;
    m_outHeight = 0;
    m_depthInitialized = false;
    m_bodyInitialized = false;
    m_hasLastDepthKey = false;
    m_hasLastGsKey = false;
    m_maskValid = false;
    m_bgValid = false;
    m_validOutputRgba = false;
    m_validIrRgba = false;
    m_validDepthRgba = false;
    m_validMaskMatte = false;
    m_validVisOverlayProc = false;
    m_validIrRaw = false;
    m_validDepthRaw8 = false;
    m_validDepthRaw16 = false;
    m_validVisOverlayNative = false;
    m_hasOutputRgbaTime = false;
}

void GpuPipeline::Release2dOutputs()
{
    m_maskPingRTV.Reset(); m_maskPingSRV.Reset(); m_maskPingTex.Reset();
    m_maskPongRTV.Reset(); m_maskPongSRV.Reset(); m_maskPongTex.Reset();
    m_currMaskSRV = nullptr;
    m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
    m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
    m_currBgSRV = nullptr;
    m_outputRgbaRTV.Reset(); m_outputRgbaSRV.Reset(); m_outputRgbaTex.Reset();
    m_irRgbaRTV.Reset(); m_irRgbaSRV.Reset(); m_irRgbaTex.Reset();
    m_depthRgbaRTV.Reset(); m_depthRgbaSRV.Reset(); m_depthRgbaTex.Reset();
    m_maskMatteRTV.Reset(); m_maskMatteSRV.Reset(); m_maskMatteTex.Reset();
    m_visOverlayProcRTV.Reset(); m_visOverlayProcSRV.Reset(); m_visOverlayProcTex.Reset();
    m_maskValid = false;
    m_bgValid = false;
    m_validOutputRgba = false;
    m_validIrRgba = false;
    m_validDepthRgba = false;
    m_validMaskMatte = false;
    m_validVisOverlayProc = false;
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

    if (!CompileShaderFile(d3d, depthPath, "CSBodyIndexHold", "cs_5_0", blob) ||
        FAILED(dev->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_csBodyIndexHold)))
        return false;

    if (!CompileShaderFile(d3d, gsPath, "VSFullscreen", "vs_5_0", blob) ||
        FAILED(dev->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &m_vsFullscreen)))
        return false;

    struct PsEntry { const char* name; ComPtr<ID3D11PixelShader>* target; };
    PsEntry entries[] = {
        { "PSBuildMask",            &m_psBuildMask },
        { "PSMaskChoke",            &m_psMaskChoke },
        { "PSGaussianBlur",         &m_psGaussianBlur },
        { "PSRgbEdgeSnap",          &m_psRgbEdgeSnap },
        { "PSBgDownsample",         &m_psBgDownsample },
        { "PSBgBlur",               &m_psBgBlur },
        { "PSComposite",            &m_psComposite },
        { "PSIrRaw",                &m_psIrRaw },
        { "PSDepthRaw",             &m_psDepthRaw },
        { "PSIrRgba",               &m_psIrRgba },
        { "PSDepthRgba",            &m_psDepthRgba },
        { "PSMaskMatte",            &m_psMaskMatte },
        { "PSVisMaskOverlayProc",   &m_psVisOverlayProc },
        { "PSVisMaskOverlayNative", &m_psVisOverlayNative },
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
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R8_UNORM, D3D11_BIND_SHADER_RESOURCE, m_bodyIndexTex, &m_bodyIndexSRV) ||
        !CreateTex2D(dev, CW, CH, DXGI_FORMAT_R32G32_FLOAT, D3D11_BIND_SHADER_RESOURCE, m_depthMapTex, &m_depthMapSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32G32_FLOAT, D3D11_BIND_SHADER_RESOURCE, m_colorMapTex, &m_colorMapSRV) ||
        !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R8G8_UNORM, D3D11_BIND_SHADER_RESOURCE, m_visMaskTex, &m_visMaskSRV))
    {
        d3d.RecordError("Failed to create Kinect input textures");
        return false;
    }

    // Create IR texture as R16_TYPELESS with both R16_UINT (Stage3D) and R16_UNORM (bilinear greenscreen) SRVs
    {
        D3D11_TEXTURE2D_DESC irDesc{};
        irDesc.Width = DW;
        irDesc.Height = DH;
        irDesc.MipLevels = 1;
        irDesc.ArraySize = 1;
        irDesc.Format = DXGI_FORMAT_R16_TYPELESS;
        irDesc.SampleDesc.Count = 1;
        irDesc.Usage = D3D11_USAGE_DEFAULT;
        irDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        if (FAILED(dev->CreateTexture2D(&irDesc, nullptr, &m_irTex)))
        {
            d3d.RecordError("Failed to create R16_TYPELESS IR texture");
            return false;
        }

        D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
        srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        srvDesc.Texture2D.MipLevels = 1;

        srvDesc.Format = DXGI_FORMAT_R16_UINT;
        if (FAILED(dev->CreateShaderResourceView(m_irTex.Get(), &srvDesc, &m_irUintSRV)))
        {
            d3d.RecordError("Failed to create R16_UINT IR SRV");
            return false;
        }

        srvDesc.Format = DXGI_FORMAT_R16_UNORM;
        if (FAILED(dev->CreateShaderResourceView(m_irTex.Get(), &srvDesc, &m_irUnormSRV)))
        {
            d3d.RecordError("Failed to create R16_UNORM IR SRV");
            return false;
        }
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
        if (!CreateTex2D(dev, DW, DH, DXGI_FORMAT_R32G32_FLOAT, csFlags, m_temporalTex[i], &m_temporalSRV[i], nullptr, &m_temporalUAV[i]) ||
            !CreateTex2D(dev, DW, DH, DXGI_FORMAT_R8G8_UNORM, csFlags, m_bodyTemporalTex[i], &m_bodyTemporalSRV[i], nullptr, &m_bodyTemporalUAV[i]))
        {
            d3d.RecordError("Failed to create temporal cleanup state textures");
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
    const float initBody[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_temporalUAV[0].Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_temporalUAV[1].Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_bodyTemporalUAV[0].Get(), initBody);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_bodyTemporalUAV[1].Get(), initBody);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_holeClosedUAV.Get(), zero4);
    d3d.GetContext()->ClearUnorderedAccessViewFloat(m_cleanDepthUAV.Get(), zero4);

    return true;
}

bool GpuPipeline::EnsureLazyRT(
    ID3D11Device* dev,
    uint32_t w,
    uint32_t h,
    DXGI_FORMAT fmt,
    ComPtr<ID3D11Texture2D>& tex,
    ComPtr<ID3D11ShaderResourceView>& srv,
    ComPtr<ID3D11RenderTargetView>& rtv,
    bool& outCreated)
{
    outCreated = false;
    if (tex && srv && rtv)
        return true;

    const UINT rtFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    if (!CreateTex2D(dev, w, h, fmt, rtFlags, tex, &srv, &rtv))
        return false;

    outCreated = true;
    return true;
}

bool GpuPipeline::EnsureOutputDimensions(D3D11Context& d3d, uint32_t w, uint32_t h)
{
    if (w == m_outWidth && h == m_outHeight)
        return true;

    // Release all output-resolution RTs; only demanded ones will be re-allocated lazily
    m_maskPingRTV.Reset(); m_maskPingSRV.Reset(); m_maskPingTex.Reset();
    m_maskPongRTV.Reset(); m_maskPongSRV.Reset(); m_maskPongTex.Reset();
    m_currMaskSRV = nullptr;
    m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
    m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
    m_currBgSRV = nullptr;
    m_outputRgbaRTV.Reset(); m_outputRgbaSRV.Reset(); m_outputRgbaTex.Reset();
    m_irRgbaRTV.Reset(); m_irRgbaSRV.Reset(); m_irRgbaTex.Reset();
    m_depthRgbaRTV.Reset(); m_depthRgbaSRV.Reset(); m_depthRgbaTex.Reset();
    m_maskMatteRTV.Reset(); m_maskMatteSRV.Reset(); m_maskMatteTex.Reset();
    m_visOverlayProcRTV.Reset(); m_visOverlayProcSRV.Reset(); m_visOverlayProcTex.Reset();

    m_outWidth = w;
    m_outHeight = h;
    m_bgWidth = std::max(1u, w / 2u);
    m_bgHeight = std::max(1u, h / 2u);

    m_maskValid = false;
    m_bgValid = false;
    m_validOutputRgba = false;
    m_validIrRgba = false;
    m_validDepthRgba = false;
    m_validMaskMatte = false;
    m_validVisOverlayProc = false;
    (void)d3d;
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

GpuUpdateResult GpuPipeline::UpdateAndExecute(
    D3D11Context& d3d,
    const KinectFrameSnapshot& snap,
    const AppSettings& settings,
    const FeedRenderDemand& demand)
{
    GpuUpdateResult result{};

    uint32_t outW = 1920, outH = 1080;
    settings.GetOutputDimensions(outW, outH);
    const bool dimsChanged = (outW != m_outWidth || outH != m_outHeight);
    if (!EnsureOutputDimensions(d3d, outW, outH))
        return result;

    ID3D11Device* dev = d3d.GetDevice();
    ID3D11DeviceContext* ctx = d3d.GetContext();
    constexpr uint32_t CW = KinectCapture::kColorWidth;
    constexpr uint32_t CH = KinectCapture::kColorHeight;
    constexpr uint32_t DW = KinectCapture::kDepthWidth;
    constexpr uint32_t DH = KinectCapture::kDepthHeight;

    const bool anyGpuDemand = demand.needDepthCleanup ||
                              demand.outputRgba || demand.irRgba || demand.depthRgba || demand.maskMatte ||
                              demand.irRaw || demand.depthRaw || demand.depthRawPreview ||
                              demand.visOverlayProc || demand.visOverlayNative;
    if (!anyGpuDemand)
    {
        // Still allow raw Color upload if Color Spout/NDI is active on its own
        if (snap.hasNewColor && snap.colorBgra.size() == static_cast<size_t>(CW) * CH * 4)
            ctx->UpdateSubresource(m_colorTex.Get(), 0, nullptr, snap.colorBgra.data(), CW * 4, 0);
        d3d.MarkGpuTimestamp(1);
        d3d.MarkGpuTimestamp(2);
        result.ok = true;
        return result;
    }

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

    bool visMaskUploaded = false;
    if (m_visMaskDirty && m_visMaskCpu.size() == static_cast<size_t>(DW) * DH * 2)
    {
        ctx->UpdateSubresource(m_visMaskTex.Get(), 0, nullptr, m_visMaskCpu.data(), DW * 2, 0);
        m_visMaskDirty = false;
        visMaskUploaded = true;
    }

    // 2. Depth & BodyIndex Cleanup Compute Pipeline (512x424, dirty-gated to ~30 Hz / settings change)
    if (demand.needDepthCleanup)
    {
        DepthCleanupCBData dcb;
        std::memset(&dcb, 0, sizeof(dcb));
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
        dcb.bodyHoldFrames = static_cast<float>(settings.bodyIndexHoldFrames);
        dcb.pad = 0.0f;

        bool depthCbChanged = !m_hasLastDepthKey ||
            m_lastDepthKey.size() != sizeof(dcb) ||
            std::memcmp(m_lastDepthKey.data(), &dcb, sizeof(dcb)) != 0;

        const bool runDepthTemporal = snap.hasNewDepth || !m_depthInitialized;
        const bool runDepthSpatial  = runDepthTemporal || depthCbChanged;
        const bool runBodyHold      = snap.hasNewBodyIndex || !m_bodyInitialized || depthCbChanged;

        if (runDepthTemporal || runDepthSpatial || runBodyHold)
        {
            ctx->UpdateSubresource(m_cbDepthCleanup.Get(), 0, nullptr, &dcb, 0, 0);
            m_lastDepthKey.resize(sizeof(dcb));
            std::memcpy(m_lastDepthKey.data(), &dcb, sizeof(dcb));
            m_hasLastDepthKey = true;

            ID3D11Buffer* cb0 = m_cbDepthCleanup.Get();
            ctx->CSSetConstantBuffers(0, 1, &cb0);

            const UINT gx = (DW + 15) / 16;
            const UINT gy = (DH + 15) / 16;

            if (runDepthTemporal)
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

            if (runDepthSpatial)
            {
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
                result.updatedCleanDepth = true;
            }

            if (runBodyHold)
            {
                const int prevBodyIdx = 1 - m_bodyTemporalWriteIdx;
                ID3D11ShaderResourceView* srvs[2] = { m_bodyIndexSRV.Get(), m_bodyTemporalSRV[prevBodyIdx].Get() };
                ID3D11UnorderedAccessView* uav = m_bodyTemporalUAV[m_bodyTemporalWriteIdx].Get();

                ctx->CSSetShader(m_csBodyIndexHold.Get(), nullptr, 0);
                ctx->CSSetShaderResources(0, 2, srvs);
                ctx->CSSetUnorderedAccessViews(0, 1, &uav, nullptr);
                ctx->Dispatch(gx, gy, 1);

                ID3D11UnorderedAccessView* nullUav = nullptr;
                ID3D11ShaderResourceView* nullSrvs[2] = { nullptr, nullptr };
                ctx->CSSetUnorderedAccessViews(0, 1, &nullUav, nullptr);
                ctx->CSSetShaderResources(0, 2, nullSrvs);

                m_bodyTemporalWriteIdx = prevBodyIdx;
                m_bodyInitialized = true;
                result.updatedBodyIndex = true;
            }

            ctx->CSSetShader(nullptr, nullptr, 0);
        }
    }
    d3d.MarkGpuTimestamp(1);

    // Build GreenscreenCBData
    const bool useDepthMap = settings.UsesDepthMapping();
    GreenscreenCBData gcb;
    std::memset(&gcb, 0, sizeof(gcb));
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
    gcb.visMaskEnabled = settings.visMaskEnabled ? 1 : 0;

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

    gcb.bgEffect = static_cast<int>(settings.bgEffect);
    gcb.padBg = 0.0f;
    gcb.invBgSize[0] = 1.0f / static_cast<float>(std::max(1u, m_bgWidth));
    gcb.invBgSize[1] = 1.0f / static_cast<float>(std::max(1u, m_bgHeight));
    gcb.bgSolidColor[0] = settings.bgSolidColor[0];
    gcb.bgSolidColor[1] = settings.bgSolidColor[1];
    gcb.bgSolidColor[2] = settings.bgSolidColor[2];
    gcb.pad4 = 0.0f;

    GsPipelineStateKey gsKey;
    std::memset(&gsKey, 0, sizeof(gsKey));
    gsKey.cb = gcb;
    gsKey.outW = m_outWidth;
    gsKey.outH = m_outHeight;
    gsKey.maskBlurPasses = std::clamp(settings.maskBlurPasses, 0, 8);
    gsKey.rgbEdgeSnapEnabled = settings.rgbEdgeSnapEnabled ? 1 : 0;
    gsKey.bgBlurPasses = std::clamp(settings.bgBlurPasses, 1, 8);

    const bool gsChanged = !m_hasLastGsKey ||
        m_lastGsKey.size() != sizeof(gsKey) ||
        std::memcmp(m_lastGsKey.data(), &gsKey, sizeof(gsKey)) != 0;

    // Decouple Color-dirty vs. Depth/Mask-dirty so out-of-phase 30 Hz Color & Depth
    // do NOT defeat the dirty-gate and run the entire GPU pipeline at 60 Hz!
    const bool maskSensorChanged =
        result.updatedCleanDepth ||
        result.updatedBodyIndex ||
        snap.hasNewDepthMap ||
        visMaskUploaded ||
        (snap.hasNewIr && settings.greenscreenMode == GreenscreenMode::IrIntensity) ||
        (snap.hasNewColor && settings.rgbEdgeSnapEnabled && useDepthMap);

    const bool colorSensorChanged = snap.hasNewColor || (!useDepthMap && snap.hasNewColorMap);

    if (gsChanged || dimsChanged)
    {
        m_maskValid = false;
        m_bgValid = false;
        m_validOutputRgba = false;
        m_validIrRgba = false;
        m_validDepthRgba = false;
        m_validMaskMatte = false;
        m_validVisOverlayProc = false;
    }
    else
    {
        if (maskSensorChanged)
        {
            m_maskValid = false;
            m_validIrRgba = false;
            m_validDepthRgba = false;
            m_validMaskMatte = false;
            if (visMaskUploaded || snap.hasNewDepthMap)
                m_validVisOverlayProc = false;

            // Keep OutputRgba locked to true 30 Hz when Color is streaming at 30 FPS;
            // if Color is slower (e.g. 15 FPS low light) or absent, refresh OutputRgba on mask arrival too.
            const auto now = std::chrono::steady_clock::now();
            const double sinceOutMs = m_hasOutputRgbaTime
                ? std::chrono::duration<double, std::milli>(now - m_lastOutputRgbaTime).count()
                : 1000.0;
            if (visMaskUploaded || snap.colorFrameCount == 0 || sinceOutMs >= 34.0)
                m_validOutputRgba = false;
        }
        if (snap.hasNewIr)
            m_validIrRgba = false;
        if (colorSensorChanged)
        {
            m_validOutputRgba = false;
            m_bgValid = false;
        }
    }

    const bool irGainChanged = (std::fabs(settings.irPreviewGain - m_lastIrPreviewGain) > 1e-4f);
    const bool depthRawParamsChanged = (static_cast<int>(settings.depthFeedStyle) != m_lastDepthStyle) ||
        (std::fabs(settings.minDepthMm - m_lastDepthMinMm) > 1e-3f) ||
        (std::fabs(settings.maxDepthMm - m_lastDepthMaxMm) > 1e-3f);

    if (snap.hasNewIr || irGainChanged)
        m_validIrRaw = false;
    if (result.updatedCleanDepth || depthRawParamsChanged)
    {
        m_validDepthRaw8 = false;
        m_validDepthRaw16 = false;
    }
    if (visMaskUploaded)
        m_validVisOverlayNative = false;

    const bool need2dProcessed = demand.outputRgba || demand.irRgba || demand.depthRgba || demand.maskMatte;
    const bool needAny2dPass =
        (need2dProcessed && (!m_maskValid ||
            (demand.outputRgba && !m_validOutputRgba) ||
            (demand.irRgba && !m_validIrRgba) ||
            (demand.depthRgba && !m_validDepthRgba) ||
            (demand.maskMatte && !m_validMaskMatte))) ||
        (demand.visOverlayProc && !m_validVisOverlayProc);

    const bool needIrRawPass = demand.irRaw && !m_validIrRaw;
    const bool needDepthRaw16Pass = demand.depthRaw && (settings.depthFeedStyle == DepthFeedStyle::Raw16Bit) && !m_validDepthRaw16;
    const bool needDepthRaw8Pass = (demand.depthRawPreview || (demand.depthRaw && settings.depthFeedStyle != DepthFeedStyle::Raw16Bit)) && !m_validDepthRaw8;
    const bool needVisNativePass = demand.visOverlayNative && !m_validVisOverlayNative;

    if (!needAny2dPass && !needIrRawPass && !needDepthRaw16Pass && !needDepthRaw8Pass && !needVisNativePass)
    {
        d3d.MarkGpuTimestamp(2);
        result.ok = true;
        return result;
    }

    // 3. Common graphics state (bound only when at least one pixel pass is actually running)
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(m_vsFullscreen.Get(), nullptr, 0);
    ctx->RSSetState(m_rasterNoCull.Get());
    const float blendFactor[4] = { 0, 0, 0, 0 };
    ctx->OMSetBlendState(m_blendOpaque.Get(), blendFactor, 0xFFFFFFFF);
    ctx->OMSetDepthStencilState(m_depthDisabled.Get(), 0);

    ID3D11SamplerState* samplers[2] = { m_linearClamp.Get(), m_pointClamp.Get() };
    ctx->PSSetSamplers(0, 2, samplers);

    ID3D11Buffer* gcbBuf = m_cbGreenscreen.Get();
    ctx->PSSetConstantBuffers(0, 1, &gcbBuf);
    auto uploadGcb = [&]() {
        ctx->UpdateSubresource(m_cbGreenscreen.Get(), 0, nullptr, &gcb, 0, 0);
    };

    ID3D11ShaderResourceView* activeBodySRV = GetBodyIndexSRV();

    // 4. Processed 2D Pipeline (Passes A-E) — skipped 100% when no 2D processed feed is demanded!
    if (need2dProcessed)
    {
        bool createdMaskA = false, createdMaskB = false;
        if (!EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_R16_FLOAT, m_maskPingTex, m_maskPingSRV, m_maskPingRTV, createdMaskA) ||
            !EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_R16_FLOAT, m_maskPongTex, m_maskPongSRV, m_maskPongRTV, createdMaskB))
        {
            d3d.RecordError("Failed to allocate mask ping-pong textures");
            return result;
        }
        if (createdMaskA || createdMaskB)
            m_maskValid = false;

        // Passes A-D: Build & refine mask only when dirty
        if (!m_maskValid)
        {
            uploadGcb();
            ID3D11ShaderResourceView* srvs[8] = {
                m_colorSRV.Get(), m_cleanDepthSRV.Get(), m_irUnormSRV.Get(),
                activeBodySRV, m_depthMapSRV.Get(), m_colorMapSRV.Get(),
                nullptr, m_visMaskSRV.Get()
            };
            RunFullscreenPass(ctx, m_psBuildMask.Get(), m_maskPingRTV.Get(), m_outWidth, m_outHeight, srvs, 8);

            ID3D11ShaderResourceView* currMaskSRV = m_maskPingSRV.Get();
            ID3D11RenderTargetView*   currMaskRTV = m_maskPingRTV.Get();
            ID3D11ShaderResourceView* otherMaskSRV = m_maskPongSRV.Get();
            ID3D11RenderTargetView*   otherMaskRTV = m_maskPongRTV.Get();
            auto swapMasks = [&]() {
                std::swap(currMaskSRV, otherMaskSRV);
                std::swap(currMaskRTV, otherMaskRTV);
            };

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

            if (settings.rgbEdgeSnapEnabled && useDepthMap)
            {
                uploadGcb();
                ID3D11ShaderResourceView* snapSrvs[7] = {
                    m_colorSRV.Get(), nullptr, nullptr, nullptr, nullptr, nullptr, currMaskSRV
                };
                RunFullscreenPass(ctx, m_psRgbEdgeSnap.Get(), otherMaskRTV, m_outWidth, m_outHeight, snapSrvs, 7);
                swapMasks();
            }

            m_currMaskSRV = currMaskSRV;
            m_maskValid = true;

            m_lastGsKey.resize(sizeof(gsKey));
            std::memcpy(m_lastGsKey.data(), &gsKey, sizeof(gsKey));
            m_hasLastGsKey = true;
        }

        // Optional Pass D2: Half-res Blurred Background (lazy-allocated ONLY when BlurBackground + outputRgba)
        if (demand.outputRgba && settings.bgEffect == BackgroundEffect::BlurBackground)
        {
            bool createdBgA = false, createdBgB = false;
            if (!EnsureLazyRT(dev, m_bgWidth, m_bgHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_bgPingTex, m_bgPingSRV, m_bgPingRTV, createdBgA) ||
                !EnsureLazyRT(dev, m_bgWidth, m_bgHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_bgPongTex, m_bgPongSRV, m_bgPongRTV, createdBgB))
            {
                d3d.RecordError("Failed to allocate background blur textures");
                return result;
            }
            if (createdBgA || createdBgB)
                m_bgValid = false;

            if (!m_bgValid)
            {
                uploadGcb();
                ID3D11ShaderResourceView* dsSrvs[9] = {
                    m_colorSRV.Get(), nullptr, nullptr, nullptr,
                    m_depthMapSRV.Get(), m_colorMapSRV.Get(), nullptr, nullptr, nullptr
                };
                RunFullscreenPass(ctx, m_psBgDownsample.Get(), m_bgPingRTV.Get(), m_bgWidth, m_bgHeight, dsSrvs, 9);

                ID3D11ShaderResourceView* currBgSRV = m_bgPingSRV.Get();
                ID3D11RenderTargetView*   currBgRTV = m_bgPingRTV.Get();
                ID3D11ShaderResourceView* otherBgSRV = m_bgPongSRV.Get();
                ID3D11RenderTargetView*   otherBgRTV = m_bgPongRTV.Get();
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

                m_currBgSRV = currBgSRV;
                m_bgValid = true;
            }
        }
        else if (settings.bgEffect != BackgroundEffect::BlurBackground && m_bgPingTex)
        {
            // Release half-res blur pyramid when switched away from BlurBackground
            m_bgPingRTV.Reset(); m_bgPingSRV.Reset(); m_bgPingTex.Reset();
            m_bgPongRTV.Reset(); m_bgPongSRV.Reset(); m_bgPongTex.Reset();
            m_currBgSRV = nullptr;
            m_bgValid = false;
        }

        // Pass E: Lazy-allocate and render only demanded & dirty processed feeds
        const bool runOut   = demand.outputRgba && !m_validOutputRgba;
        const bool runIr    = demand.irRgba && !m_validIrRgba;
        const bool runDepth = demand.depthRgba && !m_validDepthRgba;
        const bool runMask  = demand.maskMatte && !m_validMaskMatte;

        if (runOut || runIr || runDepth || runMask)
        {
            uploadGcb();
            ID3D11ShaderResourceView* srvs[9] = {
                m_colorSRV.Get(), m_cleanDepthSRV.Get(), m_irUnormSRV.Get(),
                activeBodySRV, m_depthMapSRV.Get(), m_colorMapSRV.Get(),
                m_currMaskSRV, m_visMaskSRV.Get(), m_currBgSRV
            };

            bool created = false;
            if (runOut)
            {
                if (!EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_outputRgbaTex, m_outputRgbaSRV, m_outputRgbaRTV, created))
                    return result;
                RunFullscreenPass(ctx, m_psComposite.Get(), m_outputRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);
                m_validOutputRgba = true;
                m_lastOutputRgbaTime = std::chrono::steady_clock::now();
                m_hasOutputRgbaTime = true;
                result.updatedOutputRgba = true;
            }

            if (runIr)
            {
                if (!EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_irRgbaTex, m_irRgbaSRV, m_irRgbaRTV, created))
                    return result;
                RunFullscreenPass(ctx, m_psIrRgba.Get(), m_irRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);
                m_validIrRgba = true;
                result.updatedIrRgba = true;
            }

            if (runDepth)
            {
                if (!EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_depthRgbaTex, m_depthRgbaSRV, m_depthRgbaRTV, created))
                    return result;
                RunFullscreenPass(ctx, m_psDepthRgba.Get(), m_depthRgbaRTV.Get(), m_outWidth, m_outHeight, srvs, 9);
                m_validDepthRgba = true;
                result.updatedDepthRgba = true;
            }

            if (runMask)
            {
                if (!EnsureLazyRT(dev, m_outWidth, m_outHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_maskMatteTex, m_maskMatteSRV, m_maskMatteRTV, created))
                    return result;
                RunFullscreenPass(ctx, m_psMaskMatte.Get(), m_maskMatteRTV.Get(), m_outWidth, m_outHeight, srvs, 9);
                m_validMaskMatte = true;
                result.updatedMaskMatte = true;
            }
        }
    }

    // Preview-only painted Visibility Mask overlay (processed space, half-res lazy RT)
    if (demand.visOverlayProc && !m_validVisOverlayProc)
    {
        bool created = false;
        if (EnsureLazyRT(dev, m_bgWidth, m_bgHeight, DXGI_FORMAT_B8G8R8A8_UNORM, m_visOverlayProcTex, m_visOverlayProcSRV, m_visOverlayProcRTV, created))
        {
            uploadGcb();
            ID3D11ShaderResourceView* ovSrvs[8] = {
                nullptr, nullptr, nullptr, nullptr,
                m_depthMapSRV.Get(), nullptr, nullptr, m_visMaskSRV.Get()
            };
            RunFullscreenPass(ctx, m_psVisOverlayProc.Get(), m_visOverlayProcRTV.Get(), m_bgWidth, m_bgHeight, ovSrvs, 8);
            m_validVisOverlayProc = true;
        }
    }

    // 5. Pass F: Raw native 512x424 specialty & preview outputs (lazy-allocated & dirty-gated)
    if (needIrRawPass || needDepthRaw8Pass || needDepthRaw16Pass || needVisNativePass)
    {
        uploadGcb();
        ID3D11ShaderResourceView* rawSrvs[8] = {
            nullptr, m_cleanDepthSRV.Get(), m_irUnormSRV.Get(),
            nullptr, nullptr, nullptr, nullptr, m_visMaskSRV.Get()
        };

        bool created = false;
        if (needIrRawPass)
        {
            if (EnsureLazyRT(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, m_irRawTex, m_irRawSRV, m_irRawRTV, created))
            {
                RunFullscreenPass(ctx, m_psIrRaw.Get(), m_irRawRTV.Get(), DW, DH, rawSrvs, 8);
                m_validIrRaw = true;
                m_lastIrPreviewGain = settings.irPreviewGain;
                result.updatedIrRaw = true;
            }
        }

        if (needDepthRaw16Pass)
        {
            if (EnsureLazyRT(dev, DW, DH, DXGI_FORMAT_R16G16B16A16_UNORM, m_depthRaw16Tex, m_depthRaw16SRV, m_depthRaw16RTV, created))
            {
                RunFullscreenPass(ctx, m_psDepthRaw.Get(), m_depthRaw16RTV.Get(), DW, DH, rawSrvs, 8);
                m_validDepthRaw16 = true;
                result.updatedDepthRaw = true;
            }
        }

        if (needDepthRaw8Pass)
        {
            if (EnsureLazyRT(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, m_depthRaw8Tex, m_depthRaw8SRV, m_depthRaw8RTV, created))
            {
                // When Raw16Bit is chosen, render a clean normalized 8-bit preview into m_depthRaw8Tex for UI/NDI
                if (settings.depthFeedStyle == DepthFeedStyle::Raw16Bit)
                {
                    gcb.depthFeedStyle = 0;
                    uploadGcb();
                }
                RunFullscreenPass(ctx, m_psDepthRaw.Get(), m_depthRaw8RTV.Get(), DW, DH, rawSrvs, 8);
                m_validDepthRaw8 = true;
                if (settings.depthFeedStyle != DepthFeedStyle::Raw16Bit)
                    result.updatedDepthRaw = true;
            }
        }

        if (needDepthRaw8Pass || needDepthRaw16Pass)
        {
            m_lastDepthStyle = static_cast<int>(settings.depthFeedStyle);
            m_lastDepthMinMm = settings.minDepthMm;
            m_lastDepthMaxMm = settings.maxDepthMm;
        }

        if (needVisNativePass)
        {
            if (EnsureLazyRT(dev, DW, DH, DXGI_FORMAT_B8G8R8A8_UNORM, m_visOverlayNativeTex, m_visOverlayNativeSRV, m_visOverlayNativeRTV, created))
            {
                RunFullscreenPass(ctx, m_psVisOverlayNative.Get(), m_visOverlayNativeRTV.Get(), DW, DH, rawSrvs, 8);
                m_validVisOverlayNative = true;
            }
        }
    }

    d3d.MarkGpuTimestamp(2);
    result.ok = true;
    return result;
}
