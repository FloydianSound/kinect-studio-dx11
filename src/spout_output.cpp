#include "spout_output.h"

#include "SpoutDX.h"

#include <array>

namespace
{
    constexpr std::array<const char*, SpoutOutput::kFeedCount> kFeedNames = {
        "kinect_v2_rgba",
        "kinect_v2_ir_rgba",
        "kinect_v2_depth_rgba",
        "kinect_v2_color",
        "kinect_v2_ir",
        "kinect_v2_depth",
        "kinect_v2_mask",
        "kinect_v2_sensors",
        "kinect_v2_hybrid",
        "kinect_v2_3d"
    };
}

const char* SpoutOutput::GetFeedName(SpoutFeedId id)
{
    const int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kFeedCount)
        return "";
    return kFeedNames[idx];
}

struct SpoutOutput::Impl
{
    std::array<spoutDX, SpoutOutput::kFeedCount> senders;
    bool initialized = false;
};

SpoutOutput::SpoutOutput() : m_impl(std::make_unique<Impl>()) {}

SpoutOutput::~SpoutOutput()
{
    Shutdown();
}

bool SpoutOutput::Initialize(ID3D11Device* device)
{
    if (!device)
        return false;

    if (m_impl->initialized)
        Shutdown();

    for (int i = 0; i < kFeedCount; ++i)
    {
        if (!m_impl->senders[i].OpenDirectX11(device))
        {
            for (int j = 0; j < i; ++j)
                m_impl->senders[j].CloseDirectX11();
            return false;
        }
        m_impl->senders[i].SetSenderName(kFeedNames[i]);
    }

    m_impl->initialized = true;
    return true;
}

void SpoutOutput::Shutdown()
{
    if (!m_impl || !m_impl->initialized)
        return;

    for (int i = 0; i < kFeedCount; ++i)
    {
        m_impl->senders[i].ReleaseSender();
        m_impl->senders[i].CloseDirectX11();
    }

    m_impl->initialized = false;
}

void SpoutOutput::SendFeed(SpoutFeedId id, ID3D11Texture2D* tex, bool enabled)
{
    if (!m_impl || !m_impl->initialized)
        return;
    const int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kFeedCount)
        return;

    auto& sender = m_impl->senders[idx];
    if (enabled && tex)
    {
        // IMPORTANT: spoutDX::ReleaseSender() clears m_SenderName[0] = 0!
        // Always restore the exact sender name before re-initializing after a toggle off/on.
        if (!sender.IsInitialized())
            sender.SetSenderName(kFeedNames[idx]);
        sender.SendTexture(tex);
    }
    else if (sender.IsInitialized())
    {
        sender.ReleaseSender();
    }
}

std::vector<SpoutSenderInfo> SpoutOutput::GetActiveSenders() const
{
    std::vector<SpoutSenderInfo> result;
    if (!m_impl || !m_impl->initialized)
        return result;

    auto list = m_impl->senders[0].GetSenderList();
    for (const auto& name : list)
    {
        unsigned int w = 0, h = 0;
        HANDLE hShare = nullptr;
        DWORD dwFormat = 0;
        if (m_impl->senders[0].GetSenderInfo(name.c_str(), w, h, hShare, dwFormat))
        {
            result.push_back({ name, w, h, true });
        }
    }
    return result;
}

bool SpoutOutput::IsSenderActive(SpoutFeedId id, uint32_t* outWidth, uint32_t* outHeight) const
{
    if (!m_impl || !m_impl->initialized)
        return false;
    const int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kFeedCount)
        return false;

    if (!m_impl->senders[idx].IsInitialized())
        return false;

    const char* name = kFeedNames[idx];
    unsigned int w = 0, h = 0;
    HANDLE hShare = nullptr;
    DWORD dwFormat = 0;
    if (m_impl->senders[idx].GetSenderInfo(name, w, h, hShare, dwFormat) && w > 0 && h > 0)
    {
        if (outWidth) *outWidth = w;
        if (outHeight) *outHeight = h;
        return true;
    }
    return false;
}

SpoutFeedStatus SpoutOutput::GetFeedStatus(SpoutFeedId id) const
{
    SpoutFeedStatus s{};
    s.active = IsSenderActive(id, &s.width, &s.height);
    return s;
}
