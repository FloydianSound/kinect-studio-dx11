#pragma once

#include "d3d11_context.h"
#include "gpu_pipeline.h"
#include "hd_face_tracker.h"
#include "kinect_capture.h"
#include "settings.h"

#include <d3d11.h>
#include <wrl/client.h>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

class Stage3D
{
public:
    bool Initialize(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    void Shutdown();

    bool Render(
        D3D11Context& d3d,
        const GpuPipeline& gpu,
        const KinectFrameSnapshot& snap,
        const HdFaceSnapshot& hdFace,
        const AppSettings& settings,
        bool previewTabOpen,
        bool sensorUpdated,
        bool* outRendered = nullptr);

    void RequestRansacRelevel() { m_requestRansac = true; }
    void ReleaseRenderTargets();

    ID3D11Texture2D* GetOutputTexture() const { return m_rtTex.Get(); }
    ID3D11ShaderResourceView* GetOutputSRV() const { return m_rtSRV.Get(); }
    ID3D11ShaderResourceView* GetPreviewSRV() const { return m_previewUsesOutput ? m_rtSRV.Get() : m_previewSRV.Get(); }
    uint32_t GetWidth() const { return m_width; }
    uint32_t GetHeight() const { return m_height; }
    const std::string& GetFloorSourceText() const { return m_floorSourceText; }

private:
    struct GizmoVertex
    {
        float x, y, z;
        float r, g, b, a;
    };

    bool CompileShaders(D3D11Context& d3d, const std::filesystem::path& shaderDir);
    bool CreateResources(D3D11Context& d3d);
    bool EnsureRenderTargets(D3D11Context& d3d, uint32_t w, uint32_t h);
    bool EnsurePreviewTarget(D3D11Context& d3d, uint32_t w, uint32_t h);
    void EstimateRansacFloor(const KinectFrameSnapshot& snap);

    Microsoft::WRL::ComPtr<ID3D11VertexShader> m_vsPoint;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psPoint;
    Microsoft::WRL::ComPtr<ID3D11VertexShader> m_vsGizmo;
    Microsoft::WRL::ComPtr<ID3D11PixelShader>  m_psGizmo;
    Microsoft::WRL::ComPtr<ID3D11InputLayout>  m_ilGizmo;

    Microsoft::WRL::ComPtr<ID3D11Buffer> m_cbStage;
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_gizmoVB;
    static constexpr size_t kMaxGizmoVertices = 32768;

    Microsoft::WRL::ComPtr<ID3D11SamplerState>      m_linearClamp;
    Microsoft::WRL::ComPtr<ID3D11RasterizerState>   m_rasterNoCull;
    Microsoft::WRL::ComPtr<ID3D11BlendState>        m_blendOpaque;
    Microsoft::WRL::ComPtr<ID3D11BlendState>        m_blendAlpha;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilState> m_depthReadWrite;

    Microsoft::WRL::ComPtr<ID3D11Texture2D>          m_camTableTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_camTableSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D>          m_rtTex;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView>   m_rtRTV;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_rtSRV;

    Microsoft::WRL::ComPtr<ID3D11Texture2D>          m_previewTex;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView>   m_previewRTV;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_previewSRV;
    bool m_previewUsesOutput = false;

    Microsoft::WRL::ComPtr<ID3D11Texture2D>        m_dsTex;
    Microsoft::WRL::ComPtr<ID3D11DepthStencilView> m_dsDSV;

    uint32_t m_width = 0;
    uint32_t m_height = 0;

    std::vector<GizmoVertex> m_gizmoVerts;
    bool  m_hasRansacFloor = false;
    float m_ransacFloor[4] = { 0.0f, 1.0f, 0.0f, 0.0f };
    bool  m_requestRansac = false;
    bool  m_hasRenderedOnce = false;
    std::vector<uint8_t> m_lastRenderKey;
    std::string m_floorSourceText = "Off";
};
