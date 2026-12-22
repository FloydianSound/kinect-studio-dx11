#include "d3d11_context.h"

#include <cstdio>
#include <vector>

using Microsoft::WRL::ComPtr;

bool D3D11Context::Initialize(HWND hwnd, uint32_t width, uint32_t height, bool tryDebugLayer)
{
    m_width = width > 0 ? width : 1280;
    m_height = height > 0 ? height : 720;
    m_errorCount = 0;
    m_debugLayerActive = false;
    m_recentErrors.clear();

    const D3D_FEATURE_LEVEL featureLevels[] = {
        D3D_FEATURE_LEVEL_11_1,
        D3D_FEATURE_LEVEL_11_0
    };
    D3D_FEATURE_LEVEL createdLevel = D3D_FEATURE_LEVEL_11_0;

    UINT baseFlags = D3D11_CREATE_DEVICE_BGRA_SUPPORT;
    HRESULT hr = E_FAIL;

    if (tryDebugLayer)
    {
        hr = D3D11CreateDevice(
            nullptr,
            D3D_DRIVER_TYPE_HARDWARE,
            nullptr,
            baseFlags | D3D11_CREATE_DEVICE_DEBUG,
            featureLevels,
            static_cast<UINT>(std::size(featureLevels)),
            D3D11_SDK_VERSION,
            &m_device,
            &createdLevel,
            &m_context);

        if (SUCCEEDED(hr))
        {
            m_debugLayerActive = true;
            m_device.As(&m_infoQueue);
        }
    }

    if (FAILED(hr))
    {
        hr = D3D11CreateDevice(
            nullptr,
            D3D_DRIVER_TYPE_HARDWARE,
            nullptr,
            baseFlags,
            featureLevels,
            static_cast<UINT>(std::size(featureLevels)),
            D3D11_SDK_VERSION,
            &m_device,
            &createdLevel,
            &m_context);
    }

    if (FAILED(hr))
    {
        RecordError("D3D11CreateDevice failed");
        return false;
    }

    ComPtr<IDXGIDevice> dxgiDevice;
    ComPtr<IDXGIAdapter> adapter;
    ComPtr<IDXGIFactory> factory;
    if (FAILED(m_device.As(&dxgiDevice)) ||
        FAILED(dxgiDevice->GetAdapter(&adapter)) ||
        FAILED(adapter->GetParent(IID_PPV_ARGS(&factory))))
    {
        RecordError("Failed to query DXGI factory");
        return false;
    }

    auto createSwapChain = [&](DXGI_SWAP_EFFECT effect) -> HRESULT {
        DXGI_SWAP_CHAIN_DESC sd{};
        sd.BufferCount = 2;
        sd.BufferDesc.Width = m_width;
        sd.BufferDesc.Height = m_height;
        sd.BufferDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        sd.BufferDesc.RefreshRate.Numerator = 60;
        sd.BufferDesc.RefreshRate.Denominator = 1;
        sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        sd.OutputWindow = hwnd;
        sd.SampleDesc.Count = 1;
        sd.SampleDesc.Quality = 0;
        sd.Windowed = TRUE;
        sd.SwapEffect = effect;
        return factory->CreateSwapChain(m_device.Get(), &sd, &m_swapChain);
    };

    hr = createSwapChain(DXGI_SWAP_EFFECT_FLIP_DISCARD);
    if (FAILED(hr))
        hr = createSwapChain(DXGI_SWAP_EFFECT_DISCARD);

    if (FAILED(hr))
    {
        RecordError("CreateSwapChain failed");
        return false;
    }

    factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);

    return CreateBackBufferRTV();
}

void D3D11Context::Shutdown()
{
    if (m_context)
    {
        m_context->ClearState();
        m_context->Flush();
    }
    m_backBufferRTV.Reset();
    m_swapChain.Reset();
    m_infoQueue.Reset();
    m_context.Reset();
    m_device.Reset();
}

bool D3D11Context::CreateBackBufferRTV()
{
    ComPtr<ID3D11Texture2D> backBuffer;
    HRESULT hr = m_swapChain->GetBuffer(0, IID_PPV_ARGS(&backBuffer));
    if (FAILED(hr))
    {
        RecordError("SwapChain GetBuffer failed");
        return false;
    }

    hr = m_device->CreateRenderTargetView(backBuffer.Get(), nullptr, &m_backBufferRTV);
    if (FAILED(hr))
    {
        RecordError("CreateRenderTargetView failed");
        return false;
    }
    return true;
}

bool D3D11Context::Resize(uint32_t width, uint32_t height)
{
    if (!m_swapChain || width == 0 || height == 0)
        return false;
    if (width == m_width && height == m_height)
        return true;

    m_backBufferRTV.Reset();
    m_width = width;
    m_height = height;

    HRESULT hr = m_swapChain->ResizeBuffers(0, width, height, DXGI_FORMAT_UNKNOWN, 0);
    if (FAILED(hr))
    {
        RecordError("SwapChain ResizeBuffers failed");
        return false;
    }

    return CreateBackBufferRTV();
}

void D3D11Context::BeginFrame(const float clearColor[4])
{
    if (!m_context || !m_backBufferRTV)
        return;

    ID3D11RenderTargetView* rtv = m_backBufferRTV.Get();
    m_context->OMSetRenderTargets(1, &rtv, nullptr);
    m_context->ClearRenderTargetView(rtv, clearColor);

    D3D11_VIEWPORT vp{};
    vp.Width = static_cast<float>(m_width);
    vp.Height = static_cast<float>(m_height);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    m_context->RSSetViewports(1, &vp);
}

void D3D11Context::Present(bool vsync)
{
    if (!m_swapChain)
        return;
    HRESULT hr = m_swapChain->Present(vsync ? 1 : 0, 0);
    if (FAILED(hr))
        RecordError("SwapChain Present failed");
}

uint32_t D3D11Context::DrainInfoQueueErrors()
{
    if (!m_infoQueue)
        return 0;

    uint32_t newErrors = 0;
    const UINT64 count = m_infoQueue->GetNumStoredMessagesAllowedByRetrievalFilter();
    for (UINT64 i = 0; i < count; ++i)
    {
        SIZE_T len = 0;
        m_infoQueue->GetMessage(i, nullptr, &len);
        if (len == 0)
            continue;

        std::vector<uint8_t> buf(len);
        auto* msg = reinterpret_cast<D3D11_MESSAGE*>(buf.data());
        if (SUCCEEDED(m_infoQueue->GetMessage(i, msg, &len)))
        {
            if (msg->Severity == D3D11_MESSAGE_SEVERITY_CORRUPTION ||
                msg->Severity == D3D11_MESSAGE_SEVERITY_ERROR)
            {
                ++newErrors;
                RecordError(std::string("[D3D11] ") + (msg->pDescription ? msg->pDescription : "Error"));
            }
        }
    }
    m_infoQueue->ClearStoredMessages();
    return newErrors;
}

void D3D11Context::RecordError(const std::string& msg)
{
    ++m_errorCount;
    std::fprintf(stderr, "%s\n", msg.c_str());
    if (m_recentErrors.size() < 32)
        m_recentErrors.push_back(msg);
}
