#include "ndi_output.h"

#include <Windows.h>

#include <algorithm>
#include <cstring>
#include <filesystem>

#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
#include <Processing.NDI.Lib.h>
#endif

struct NdiOutput::Impl
{
    HMODULE dll = nullptr;
#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
    const NDIlib_v6* ndi = nullptr;
    NDIlib_send_instance_t sender = nullptr;
#endif
    bool runtimeLoaded = false;
    bool active = false;
    uint32_t width = 0;
    uint32_t height = 0;
    int connections = 0;
    std::string version;
    std::string errorText;
    std::string activeSenderName;

    // Double-buffered D3D11 staging textures + double-buffered CPU frames for async NDI send
    Microsoft::WRL::ComPtr<ID3D11Texture2D> staging[2];
    bool stagingReady[2] = { false, false };
    int writeIdx = 0;

    std::vector<uint8_t> cpuBuf[2];
    int cpuWriteIdx = 0;
    uint32_t stagingW = 0;
    uint32_t stagingH = 0;
    uint64_t frameCounter = 0;

    void ReleaseSender()
    {
#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
        if (ndi && sender)
        {
            // Flush any pending async video frame before destroying sender
            ndi->send_send_video_async_v2(sender, nullptr);
            ndi->send_destroy(sender);
            sender = nullptr;
        }
#endif
        active = false;
        width = 0;
        height = 0;
        connections = 0;
        activeSenderName.clear();
        ResetStaging();
    }

    void ResetStaging()
    {
        staging[0].Reset();
        staging[1].Reset();
        stagingReady[0] = false;
        stagingReady[1] = false;
        writeIdx = 0;
        stagingW = 0;
        stagingH = 0;
    }

    bool EnsureStaging(ID3D11Device* device, uint32_t w, uint32_t h)
    {
        if (stagingW == w && stagingH == h && staging[0] && staging[1])
            return true;

        ResetStaging();

        D3D11_TEXTURE2D_DESC desc{};
        desc.Width = w;
        desc.Height = h;
        desc.MipLevels = 1;
        desc.ArraySize = 1;
        desc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        desc.SampleDesc.Count = 1;
        desc.Usage = D3D11_USAGE_STAGING;
        desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;

        for (int i = 0; i < 2; ++i)
        {
            if (FAILED(device->CreateTexture2D(&desc, nullptr, &staging[i])))
            {
                ResetStaging();
                return false;
            }
            cpuBuf[i].resize(static_cast<size_t>(w) * h * 4, 0);
        }

        stagingW = w;
        stagingH = h;
        return true;
    }
};

NdiOutput::NdiOutput()
    : m_impl(new Impl())
{
}

NdiOutput::~NdiOutput()
{
    Shutdown();
    delete m_impl;
    m_impl = nullptr;
}

bool NdiOutput::Initialize()
{
#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
    if (m_impl->runtimeLoaded)
        return true;

    std::vector<std::filesystem::path> candidates;
    wchar_t envBuf[MAX_PATH * 4]{};
    if (GetEnvironmentVariableW(L"NDI_RUNTIME_DIR_V6", envBuf, static_cast<DWORD>(std::size(envBuf))) > 0)
        candidates.push_back(std::filesystem::path(envBuf) / L"Processing.NDI.Lib.x64.dll");
    if (GetEnvironmentVariableW(L"NDI_RUNTIME_DIR_V5", envBuf, static_cast<DWORD>(std::size(envBuf))) > 0)
        candidates.push_back(std::filesystem::path(envBuf) / L"Processing.NDI.Lib.x64.dll");
    candidates.push_back(L"C:\\Program Files\\NDI\\NDI 6 Tools\\Runtime\\Processing.NDI.Lib.x64.dll");
    candidates.push_back(L"C:\\Program Files\\NDI\\NDI 6 Runtime\\v6\\Processing.NDI.Lib.x64.dll");
    candidates.push_back(L"Processing.NDI.Lib.x64.dll");

    for (const auto& path : candidates)
    {
        HMODULE mod = LoadLibraryW(path.c_str());
        if (mod)
        {
            m_impl->dll = mod;
            break;
        }
    }

    if (!m_impl->dll)
    {
        m_impl->errorText = "NDI 6 Runtime DLL not found";
        return false;
    }

    using LoadV6Fn = const NDIlib_v6* (*)(void);
    auto loadFn = reinterpret_cast<LoadV6Fn>(GetProcAddress(m_impl->dll, "NDIlib_v6_load"));
    if (!loadFn)
        loadFn = reinterpret_cast<LoadV6Fn>(GetProcAddress(m_impl->dll, "NDIlib_v5_load"));

    if (!loadFn)
    {
        m_impl->errorText = "NDIlib_v6_load export not found";
        FreeLibrary(m_impl->dll);
        m_impl->dll = nullptr;
        return false;
    }

    m_impl->ndi = loadFn();
    if (!m_impl->ndi || !m_impl->ndi->initialize())
    {
        m_impl->errorText = "NDIlib initialize() failed";
        m_impl->ndi = nullptr;
        FreeLibrary(m_impl->dll);
        m_impl->dll = nullptr;
        return false;
    }

    if (m_impl->ndi->version)
        m_impl->version = m_impl->ndi->version();

    m_impl->runtimeLoaded = true;
    m_impl->errorText.clear();
    return true;
#else
    m_impl->errorText = "Built without NDI 6 SDK";
    return false;
#endif
}

void NdiOutput::Shutdown()
{
    if (!m_impl)
        return;

    m_impl->ReleaseSender();

#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
    if (m_impl->ndi)
    {
        m_impl->ndi->destroy();
        m_impl->ndi = nullptr;
    }
#endif
    if (m_impl->dll)
    {
        FreeLibrary(m_impl->dll);
        m_impl->dll = nullptr;
    }
    m_impl->runtimeLoaded = false;
}

bool NdiOutput::SendTexture(
    ID3D11Device* device,
    ID3D11DeviceContext* context,
    ID3D11Texture2D* srcTex,
    bool enabled,
    const char* senderName)
{
#if defined(HAS_NDI_SDK) && HAS_NDI_SDK
    if (!m_impl || !m_impl->runtimeLoaded || !m_impl->ndi)
        return false;

    if (!enabled || !srcTex || !device || !context)
    {
        if (m_impl->sender)
            m_impl->ReleaseSender();
        return false;
    }

    D3D11_TEXTURE2D_DESC srcDesc{};
    srcTex->GetDesc(&srcDesc);
    if (srcDesc.Format != DXGI_FORMAT_B8G8R8A8_UNORM || srcDesc.Width == 0 || srcDesc.Height == 0)
        return false;

    const char* targetName = (senderName && senderName[0]) ? senderName : "KinectV2-Studio";
    if (!m_impl->sender || m_impl->activeSenderName != targetName)
    {
        m_impl->ReleaseSender();
        NDIlib_send_create_t createDesc{};
        createDesc.p_ndi_name = targetName;
        createDesc.p_groups = nullptr;
        createDesc.clock_video = false;
        createDesc.clock_audio = false;
        m_impl->sender = m_impl->ndi->send_create(&createDesc);
        if (!m_impl->sender)
        {
            m_impl->errorText = "Failed to create NDI sender";
            return false;
        }
        m_impl->activeSenderName = targetName;
    }

    if (!m_impl->EnsureStaging(device, srcDesc.Width, srcDesc.Height))
        return false;

    const int wIdx = m_impl->writeIdx;
    const int rIdx = 1 - wIdx;

    // 1. Queue async GPU copy of current frame into staging[wIdx]
    context->CopyResource(m_impl->staging[wIdx].Get(), srcTex);

    // 2. Non-blocking readback of previous frame from staging[rIdx]
    if (m_impl->stagingReady[rIdx])
    {
        D3D11_MAPPED_SUBRESOURCE mapped{};
        HRESULT hr = context->Map(m_impl->staging[rIdx].Get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped);
        if (SUCCEEDED(hr))
        {
            const uint32_t w = m_impl->stagingW;
            const uint32_t h = m_impl->stagingH;
            const size_t rowBytes = static_cast<size_t>(w) * 4;
            uint8_t* dst = m_impl->cpuBuf[m_impl->cpuWriteIdx].data();
            const uint8_t* src = static_cast<const uint8_t*>(mapped.pData);

            if (mapped.RowPitch == rowBytes)
            {
                std::memcpy(dst, src, rowBytes * h);
            }
            else
            {
                for (uint32_t y = 0; y < h; ++y)
                    std::memcpy(dst + y * rowBytes, src + static_cast<size_t>(y) * mapped.RowPitch, rowBytes);
            }
            context->Unmap(m_impl->staging[rIdx].Get(), 0);

            NDIlib_video_frame_v2_t vf{};
            vf.xres = static_cast<int>(w);
            vf.yres = static_cast<int>(h);
            vf.FourCC = NDIlib_FourCC_video_type_BGRA;
            vf.frame_rate_N = 30000;
            vf.frame_rate_D = 1001;
            vf.picture_aspect_ratio = static_cast<float>(w) / static_cast<float>(h);
            vf.frame_format_type = NDIlib_frame_format_type_progressive;
            vf.timecode = NDIlib_send_timecode_synthesize;
            vf.p_data = dst;
            vf.line_stride_in_bytes = static_cast<int>(rowBytes);

            m_impl->ndi->send_send_video_async_v2(m_impl->sender, &vf);
            m_impl->cpuWriteIdx = 1 - m_impl->cpuWriteIdx;
            m_impl->width = w;
            m_impl->height = h;
            m_impl->active = true;
        }
    }

    m_impl->stagingReady[wIdx] = true;
    m_impl->writeIdx = rIdx;

    // Query active NDI receiver count periodically (~every 30 frames)
    if ((++m_impl->frameCounter % 30) == 0 && m_impl->sender)
        m_impl->connections = m_impl->ndi->send_get_no_connections(m_impl->sender, 0);

    return m_impl->active;
#else
    (void)device; (void)context; (void)srcTex; (void)enabled; (void)senderName;
    return false;
#endif
}

bool NdiOutput::IsRuntimeLoaded() const
{
    return m_impl && m_impl->runtimeLoaded;
}

NdiStatus NdiOutput::GetStatus() const
{
    NdiStatus s{};
    if (!m_impl)
        return s;
    s.runtimeLoaded = m_impl->runtimeLoaded;
    s.active = m_impl->active;
    s.width = m_impl->width;
    s.height = m_impl->height;
    s.connections = m_impl->connections;
    s.version = m_impl->version;
    s.errorText = m_impl->errorText;
    return s;
}
