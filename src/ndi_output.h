#pragma once

#include <d3d11.h>
#include <wrl/client.h>

#include <cstdint>
#include <string>
#include <vector>

struct NdiStatus
{
    bool        runtimeLoaded = false;
    bool        active = false;
    uint32_t    width = 0;
    uint32_t    height = 0;
    int         connections = 0;
    std::string version;
    std::string errorText;
};

class NdiOutput
{
public:
    NdiOutput();
    ~NdiOutput();

    bool Initialize();
    void Shutdown();

    // Async double-buffered D3D11 staging readback + NDIlib_send_send_video_async_v2.
    // srcTex must be DXGI_FORMAT_B8G8R8A8_UNORM. Never stalls the render loop.
    bool SendTexture(
        ID3D11Device* device,
        ID3D11DeviceContext* context,
        ID3D11Texture2D* srcTex,
        bool enabled,
        const char* senderName = "KinectV2-Studio");

    bool IsRuntimeLoaded() const;
    NdiStatus GetStatus() const;

private:
    struct Impl;
    Impl* m_impl = nullptr;
};
