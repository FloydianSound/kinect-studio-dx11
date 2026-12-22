#pragma once

#include <d3d11.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

enum class SpoutFeedId : int
{
    // Primary keyed RGBA feeds (defaults ON)
    Rgba = 0,     // kinect_v2_rgba       (Color RGB + Keyed Alpha)
    IrRgba,       // kinect_v2_ir_rgba    (Active IR + Keyed Alpha)
    DepthRgba,    // kinect_v2_depth_rgba (Depth + Keyed Alpha)

    // Specialty / advanced feeds (defaults OFF)
    Color,        // kinect_v2_color      (Raw unkeyed Color)
    Ir,           // kinect_v2_ir         (Raw unkeyed Active IR)
    Depth,        // kinect_v2_depth      (Raw unkeyed Depth: Grayscale/Colormap/16-bit)
    Mask,         // kinect_v2_mask       (Standalone opaque silhouette matte)
    Sensors,      // kinect_v2_sensors    (Packed multi-sensor RGBA)
    Hybrid,       // kinect_v2_hybrid     (Active IR Luma + RGB Chroma)
    Stage3D,      // kinect_v2_3d         (3D Point Cloud Stage 1280x720)

    Count
};

struct SpoutFeedStatus
{
    bool     active = false;
    uint32_t width = 0;
    uint32_t height = 0;
};

struct SpoutSenderInfo
{
    std::string name;
    uint32_t width = 0;
    uint32_t height = 0;
    bool active = false;
};

class SpoutOutput
{
public:
    static constexpr int kFeedCount = static_cast<int>(SpoutFeedId::Count);
    static const char* GetFeedName(SpoutFeedId id);

    SpoutOutput();
    ~SpoutOutput();

    bool Initialize(ID3D11Device* device);
    void Shutdown();

    void SendFeed(SpoutFeedId id, ID3D11Texture2D* tex, bool enabled);

    std::vector<SpoutSenderInfo> GetActiveSenders() const;
    bool IsSenderActive(SpoutFeedId id, uint32_t* outWidth = nullptr, uint32_t* outHeight = nullptr) const;
    SpoutFeedStatus GetFeedStatus(SpoutFeedId id) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};
