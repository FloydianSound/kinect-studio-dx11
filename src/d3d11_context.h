#pragma once

#include <Windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <wrl/client.h>

#include <cstdint>
#include <string>
#include <vector>

struct GpuTimings
{
    float totalMs    = 0.0f;
    float depthCsMs  = 0.0f;
    float pass2dMs   = 0.0f;
    float stage3dMs  = 0.0f;
    bool  valid      = false;
};

class D3D11Context
{
public:
    bool Initialize(HWND hwnd, uint32_t width, uint32_t height, bool tryDebugLayer);
    void Shutdown();

    bool Resize(uint32_t width, uint32_t height);
    void BeginFrame(const float clearColor[4]);
    void Present(bool vsync);

    // Lightweight non-blocking GPU timestamp profiler (5-frame ring buffer, zero GPU stall)
    // Measures pure offscreen shader time (exempt from DXGI backbuffer VSync wait):
    // Stages: 0=frame start (auto), 1=after Depth/Body CS, 2=after 2D passes, 3=after 3D stage
    void BeginGpuTimings();
    void MarkGpuTimestamp(int stage);
    void EndGpuTimings();
    const GpuTimings& GetGpuTimings() const { return m_gpuTimings; }

    uint32_t DrainInfoQueueErrors();
    void RecordError(const std::string& msg);

    ID3D11Device* GetDevice() const { return m_device.Get(); }
    ID3D11DeviceContext* GetContext() const { return m_context.Get(); }
    ID3D11RenderTargetView* GetBackBufferRTV() const { return m_backBufferRTV.Get(); }
    uint32_t GetWidth() const { return m_width; }
    uint32_t GetHeight() const { return m_height; }
    uint32_t GetErrorCount() const { return m_errorCount; }
    bool HasDebugLayer() const { return m_debugLayerActive; }
    const std::vector<std::string>& GetRecentErrors() const { return m_recentErrors; }

private:
    bool CreateBackBufferRTV();
    void InitGpuQueries();
    void ReleaseGpuQueries();

    static constexpr int kQueryRingSize = 5;
    static constexpr int kTimestampCount = 4;

    Microsoft::WRL::ComPtr<ID3D11Device> m_device;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> m_context;
    Microsoft::WRL::ComPtr<IDXGISwapChain> m_swapChain;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_backBufferRTV;
    Microsoft::WRL::ComPtr<ID3D11InfoQueue> m_infoQueue;

    Microsoft::WRL::ComPtr<ID3D11Query> m_disjointQueries[kQueryRingSize];
    Microsoft::WRL::ComPtr<ID3D11Query> m_timestampQueries[kQueryRingSize][kTimestampCount];
    bool m_queryUsed[kQueryRingSize] = {};
    int  m_queryWriteIdx = 0;
    bool m_inGpuFrame = false;
    bool m_stageMarked[kTimestampCount] = {};
    GpuTimings m_gpuTimings{};

    uint32_t m_width = 0;
    uint32_t m_height = 0;
    uint32_t m_errorCount = 0;
    bool m_debugLayerActive = false;
    std::vector<std::string> m_recentErrors;
};
