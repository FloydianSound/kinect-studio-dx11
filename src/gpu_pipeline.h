#pragma once

#include "d3d11_context.h"
#include "kinect_capture.h"
#include "settings.h"

#include <d3d11.h>
#include <wrl/client.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <vector>

struct FeedRenderDemand
{
    bool needDepthCleanup = true;  // Depth & BodyIndex CS (needed by 2D or 3D)
    bool outputRgba       = true;
    bool irRgba           = false;
    bool depthRgba        = false;
    bool irRaw            = false;
    bool depthRaw         = false; // Spout raw depth (8-bit or 16-bit)
    bool depthRawPreview  = false; // UI preview / NDI 8-bit depth
    bool maskMatte        = false;
    bool visOverlayProc   = false; // Preview-only painted visibility mask overlay (processed space)
    bool visOverlayNative = false; // Preview-only painted visibility mask overlay (512x424 space)
};

struct GpuUpdateResult
{
    bool ok                = false;
    bool updatedCleanDepth = false;
    bool updatedBodyIndex  = false;
    bool updatedOutputRgba = false;
    bool updatedIrRgba     = false;
    bool updatedDepthRgba  = false;
    bool updatedIrRaw      = false;
    bool updatedDepthRaw   = false;
    bool updatedMaskMatte  = false;
};

class GpuPipeline
{
public:
    bool Initialize(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    void Shutdown();

    GpuUpdateResult UpdateAndExecute(
        D3D11Context& d3d,
        const KinectFrameSnapshot& snap,
        const AppSettings& settings,
        const FeedRenderDemand& demand);

    // SRVs for Studio UI preview (7 honest live feeds)
    ID3D11ShaderResourceView* GetOutputRgbaSRV() const { return m_outputRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetIrRgbaSRV() const { return m_irRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetDepthRgbaSRV() const { return m_depthRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetColorSRV() const { return m_colorSRV.Get(); }
    ID3D11ShaderResourceView* GetIrRawSRV() const { return m_irRawSRV.Get(); }
    ID3D11ShaderResourceView* GetDepthPreviewSRV() const { return m_depthRaw8SRV.Get(); }
    ID3D11ShaderResourceView* GetMaskMatteSRV() const { return m_maskMatteSRV.Get(); }

    // Preview-only Visibility Mask overlay SRVs (never sent to Spout2/NDI)
    ID3D11ShaderResourceView* GetVisOverlayProcSRV() const { return m_visOverlayProcSRV.Get(); }
    ID3D11ShaderResourceView* GetVisOverlayNativeSRV() const { return m_visOverlayNativeSRV.Get(); }

    // Textures for zero-copy Spout2 DX11 senders
    // Processed feeds (all follow OutputResolution: 1080p / 720p / 512x424 / Custom)
    ID3D11Texture2D* GetOutputRgbaTexture() const { return m_outputRgbaTex.Get(); }
    ID3D11Texture2D* GetIrRgbaTexture() const { return m_irRgbaTex.Get(); }
    ID3D11Texture2D* GetDepthRgbaTexture() const { return m_depthRgbaTex.Get(); }
    ID3D11Texture2D* GetMaskMatteTexture() const { return m_maskMatteTex.Get(); }

    // Raw specialty feeds (always native hardware resolution)
    ID3D11Texture2D* GetColorTexture() const { return m_colorTex.Get(); }
    ID3D11Texture2D* GetIrRawTexture() const { return m_irRawTex.Get(); }
    ID3D11Texture2D* GetDepthRaw8Texture() const { return m_depthRaw8Tex.Get(); }
    ID3D11Texture2D* GetDepthRawTexture(const AppSettings& s) const
    {
        return (s.depthFeedStyle == DepthFeedStyle::Raw16Bit) ? m_depthRaw16Tex.Get() : m_depthRaw8Tex.Get();
    }

    // Read-only sensor SRVs for Stage3D HLSL point cloud renderer
    ID3D11ShaderResourceView* GetCleanDepthSRV() const { return m_cleanDepthSRV.Get(); }
    ID3D11ShaderResourceView* GetRawDepthSRV() const { return m_rawDepthSRV.Get(); }
    ID3D11ShaderResourceView* GetIrSensorSRV() const { return m_irUintSRV.Get(); }
    ID3D11ShaderResourceView* GetBodyIndexSRV() const { return m_bodyTemporalSRV[1 - m_bodyTemporalWriteIdx].Get(); }
    ID3D11ShaderResourceView* GetColorMapSRV() const { return m_colorMapSRV.Get(); }

    // Paintable static Visibility Mask (512x424 R8G8_UNORM: R=keep/hide, G=weight)
    void PaintVisibilityMask(float depthX, float depthY, float radiusPx, VisibilityBrushMode mode);
    void ClearVisibilityMask();
    bool LoadVisibilityMask(const std::filesystem::path& path);
    bool SaveVisibilityMask(const std::filesystem::path& path) const;
    bool HasVisibilityMaskStrokes() const { return m_visMaskHasStrokes; }
    ID3D11ShaderResourceView* GetVisibilityMaskSRV() const { return m_visMaskSRV.Get(); }

    uint32_t GetOutputWidth() const { return m_outWidth; }
    uint32_t GetOutputHeight() const { return m_outHeight; }
    void Release2dOutputs();

private:
    bool CompileShaders(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    bool CreateFixedResources(D3D11Context& d3d);
    bool EnsureOutputDimensions(D3D11Context& d3d, uint32_t w, uint32_t h);
    bool EnsureLazyRT(
        ID3D11Device* dev,
        uint32_t w,
        uint32_t h,
        DXGI_FORMAT fmt,
        Microsoft::WRL::ComPtr<ID3D11Texture2D>& tex,
        Microsoft::WRL::ComPtr<ID3D11ShaderResourceView>& srv,
        Microsoft::WRL::ComPtr<ID3D11RenderTargetView>& rtv,
        bool& outCreated);

    void RunFullscreenPass(
        ID3D11DeviceContext* ctx,
        ID3D11PixelShader* ps,
        ID3D11RenderTargetView* rtv,
        uint32_t width,
        uint32_t height,
        ID3D11ShaderResourceView* const* srvs,
        UINT srvCount);

    // Shaders
    Microsoft::WRL::ComPtr<ID3D11ComputeShader> m_csTemporal;
    Microsoft::WRL::ComPtr<ID3D11ComputeShader> m_csHoleClose;
    Microsoft::WRL::ComPtr<ID3D11ComputeShader> m_csBilateral;
    Microsoft::WRL::ComPtr<ID3D11ComputeShader> m_csBodyIndexHold;

    Microsoft::WRL::ComPtr<ID3D11VertexShader> m_vsFullscreen;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBuildMask;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psMaskChoke;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psGaussianBlur;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psRgbEdgeSnap;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBgDownsample;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBgBlur;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psComposite;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psIrRaw;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psDepthRaw;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psIrRgba;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psDepthRgba;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psMaskMatte;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psVisOverlayProc;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psVisOverlayNative;

    // Constant buffers & pipeline states
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_cbDepthCleanup;
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_cbGreenscreen;
    Microsoft::WRL::ComPtr<ID3D11SamplerState> m_linearClamp;
    Microsoft::WRL::ComPtr<ID3D11SamplerState> m_pointClamp;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState> m_rasterNoCull;
    Microsoft::WRL::ComPtr<ID3D11BlendState> m_blendOpaque;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> m_depthDisabled;

    // Input sensor textures (fixed native sizes)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_colorTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_colorSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_rawDepthTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_rawDepthSRV;

    // R16_TYPELESS IR texture with both R16_UINT (Stage3D) and R16_UNORM (bilinear greenscreen) SRVs
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_irTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irUintSRV;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irUnormSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bodyIndexTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bodyIndexSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthMapTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthMapSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_colorMapTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_colorMapSRV;

    // Static paintable visibility mask (512x424 R8G8_UNORM)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_visMaskTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_visMaskSRV;
    std::vector<uint8_t> m_visMaskCpu;
    bool m_visMaskDirty = true;
    bool m_visMaskHasStrokes = false;

    // Depth & BodyIndex cleanup CS intermediate textures (512x424)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_temporalTex[2];
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_temporalSRV[2];
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_temporalUAV[2];
    int m_temporalWriteIdx = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bodyTemporalTex[2];
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bodyTemporalSRV[2];
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_bodyTemporalUAV[2];
    int m_bodyTemporalWriteIdx = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_holeClosedTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_holeClosedSRV;
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_holeClosedUAV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_cleanDepthTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_cleanDepthSRV;
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_cleanDepthUAV;

    // Fixed native 512x424 raw specialty & preview textures (lazy-allocated on demand)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_irRawTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irRawSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_irRawRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthRaw8Tex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthRaw8SRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthRaw8RTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthRaw16Tex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthRaw16SRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthRaw16RTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_visOverlayNativeTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_visOverlayNativeSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_visOverlayNativeRTV;

    // Unified output-resolution textures (lazy-allocated on demand; reset on resize)
    uint32_t m_outWidth = 0;
    uint32_t m_outHeight = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_maskPingTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_maskPingSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_maskPingRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_maskPongTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_maskPongSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_maskPongRTV;
    ID3D11ShaderResourceView* m_currMaskSRV = nullptr;

    // Half-res background blur ping-pong (lazy-allocated only when bgEffect == BlurBackground)
    uint32_t m_bgWidth = 0;
    uint32_t m_bgHeight = 0;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bgPingTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bgPingSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_bgPingRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bgPongTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bgPongSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_bgPongRTV;
    ID3D11ShaderResourceView* m_currBgSRV = nullptr;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_outputRgbaTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_outputRgbaSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_outputRgbaRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_irRgbaTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irRgbaSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_irRgbaRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthRgbaTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthRgbaSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthRgbaRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_maskMatteTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_maskMatteSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_maskMatteRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_visOverlayProcTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_visOverlayProcSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_visOverlayProcRTV;

    // Dirty-tracking state (skip redundant 60 Hz GPU work on 30 Hz Kinect data)
    bool m_depthInitialized = false;
    bool m_bodyInitialized = false;
    bool m_hasLastDepthKey = false;
    bool m_hasLastGsKey = false;
    std::vector<uint8_t> m_lastDepthKey;
    std::vector<uint8_t> m_lastGsKey;
    float m_lastIrPreviewGain = -1.0f;
    int   m_lastDepthStyle = -1;
    float m_lastDepthMinMm = -1.0f;
    float m_lastDepthMaxMm = -1.0f;

    bool m_maskValid = false;
    bool m_bgValid = false;
    bool m_validOutputRgba = false;
    bool m_validIrRgba = false;
    bool m_validDepthRgba = false;
    bool m_validMaskMatte = false;
    bool m_validVisOverlayProc = false;
    bool m_validIrRaw = false;
    bool m_validDepthRaw8 = false;
    bool m_validDepthRaw16 = false;
    bool m_validVisOverlayNative = false;
    std::chrono::steady_clock::time_point m_lastOutputRgbaTime{};
    bool m_hasOutputRgbaTime = false;
};
