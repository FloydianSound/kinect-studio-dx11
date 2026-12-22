#pragma once

#include "d3d11_context.h"
#include "kinect_capture.h"
#include "settings.h"

#include <d3d11.h>
#include <wrl/client.h>

#include <cstdint>
#include <filesystem>

struct FeedRenderDemand
{
    bool irRgba    = true;
    bool depthRgba = true;
    bool irRaw     = false;
    bool depthRaw  = false;
    bool depthVis  = false;
    bool maskMatte = false;
    bool sensors   = false;
    bool hybrid    = false;
};

class GpuPipeline
{
public:
    bool Initialize(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    void Shutdown();

    bool UpdateAndExecute(
        D3D11Context& d3d,
        const KinectFrameSnapshot& snap,
        const AppSettings& settings,
        const FeedRenderDemand& demand);

    // SRVs for Studio UI preview (all 9 feeds)
    ID3D11ShaderResourceView* GetOutputRgbaSRV() const { return m_outputRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetIrRgbaSRV() const { return m_irRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetDepthRgbaSRV() const { return m_depthRgbaSRV.Get(); }
    ID3D11ShaderResourceView* GetColorSRV() const { return m_colorSRV.Get(); }
    ID3D11ShaderResourceView* GetIrRawSRV() const { return m_irRawSRV.Get(); }
    ID3D11ShaderResourceView* GetDepthVisSRV() const { return m_depthVisSRV.Get(); }
    ID3D11ShaderResourceView* GetMaskMatteSRV() const { return m_maskMatteSRV.Get(); }
    ID3D11ShaderResourceView* GetSensorsSRV() const { return m_sensorsSRV.Get(); }
    ID3D11ShaderResourceView* GetHybridSRV() const { return m_hybridSRV.Get(); }

    // Textures for zero-copy Spout2 DX11 senders
    // Processed feeds (all follow OutputResolution: 1080p / 720p / 512x424 / Custom)
    ID3D11Texture2D* GetOutputRgbaTexture() const { return m_outputRgbaTex.Get(); }
    ID3D11Texture2D* GetIrRgbaTexture() const { return m_irRgbaTex.Get(); }
    ID3D11Texture2D* GetDepthRgbaTexture() const { return m_depthRgbaTex.Get(); }
    ID3D11Texture2D* GetMaskMatteTexture() const { return m_maskMatteTex.Get(); }
    ID3D11Texture2D* GetSensorsTexture() const { return m_sensorsTex.Get(); }
    ID3D11Texture2D* GetHybridTexture() const { return m_hybridTex.Get(); }

    // Raw specialty feeds (always native hardware resolution)
    ID3D11Texture2D* GetColorTexture() const { return m_colorTex.Get(); }
    ID3D11Texture2D* GetIrRawTexture() const { return m_irRawTex.Get(); }
    ID3D11Texture2D* GetDepthVisTexture() const { return m_depthVisTex.Get(); }
    ID3D11Texture2D* GetDepthRaw8Texture() const { return m_depthRaw8Tex.Get(); }
    ID3D11Texture2D* GetDepthRawTexture(const AppSettings& s) const
    {
        return (s.depthFeedStyle == DepthFeedStyle::Raw16Bit) ? m_depthRaw16Tex.Get() : m_depthRaw8Tex.Get();
    }

    // Read-only sensor SRVs for Stage3D HLSL point cloud renderer
    ID3D11ShaderResourceView* GetCleanDepthSRV() const { return m_cleanDepthSRV.Get(); }
    ID3D11ShaderResourceView* GetRawDepthSRV() const { return m_rawDepthSRV.Get(); }
    ID3D11ShaderResourceView* GetIrSensorSRV() const { return m_irSRV.Get(); }
    ID3D11ShaderResourceView* GetBodyIndexSRV() const { return m_bodyIndexSRV.Get(); }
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

private:
    bool CompileShaders(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    bool CreateFixedResources(D3D11Context& d3d);
    bool EnsureOutputResources(D3D11Context& d3d, uint32_t w, uint32_t h);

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

    Microsoft::WRL::ComPtr<ID3D11VertexShader> m_vsFullscreen;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBuildMask;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psMaskChoke;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psGaussianBlur;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psRgbEdgeSnap;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBgDownsample;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psBgBlur;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psComposite;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psPreviewDepth;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psIrRaw;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psDepthRaw;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psIrRgba;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psDepthRgba;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psMaskMatte;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psPackedSensors;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psHybridIrRgb;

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

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_irTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irSRV;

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

    // Depth cleanup CS intermediate textures (512x424)
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_temporalTex[2];
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_temporalSRV[2];
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_temporalUAV[2];
    int m_temporalWriteIdx = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_holeClosedTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_holeClosedSRV;
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_holeClosedUAV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_cleanDepthTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_cleanDepthSRV;
    Microsoft::WRL::ComPtr<ID3D11UnorderedAccessView> m_cleanDepthUAV;

    // Fixed native 512x424 raw specialty & preview textures
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthVisTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthVisSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthVisRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_irRawTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_irRawSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_irRawRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthRaw8Tex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthRaw8SRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthRaw8RTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_depthRaw16Tex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_depthRaw16SRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_depthRaw16RTV;

    // Unified output-resolution textures (all 6 processed feeds + mask ping-pong)
    uint32_t m_outWidth = 0;
    uint32_t m_outHeight = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_maskPingTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_maskPingSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_maskPingRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_maskPongTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_maskPongSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_maskPongRTV;

    // Half-res background blur ping-pong (for BackgroundEffect::BlurBackground)
    uint32_t m_bgWidth = 0;
    uint32_t m_bgHeight = 0;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bgPingTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bgPingSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_bgPingRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bgPongTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_bgPongSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_bgPongRTV;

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

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_sensorsTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_sensorsSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_sensorsRTV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_hybridTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_hybridSRV;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_hybridRTV;

    bool m_depthInitialized = false;
};
