#pragma once

#include "gpu_pipeline.h"
#include "kinect_capture.h"
#include "settings.h"
#include "spout_output.h"

#include <imgui.h>

#include <array>
#include <cstdint>
#include <string>

struct StudioTelemetry
{
    float    renderFps = 0.0f;
    float    colorFps = 0.0f;
    float    depthFps = 0.0f;
    int      trackedBodies = 0;
    float    workingSetMb = 0.0f;
    uint32_t d3d11Errors = 0;
    bool     kinectConnected = false;
    bool     kinectAvailable = false;
    std::array<SpoutFeedStatus, SpoutOutput::kFeedCount> spoutStatus{};
    bool     hwControlAvailable = false;
    float    hwExposureMs = 0.0f;
    float    hwFrameIntervalMs = 0.0f;
    float    hwGain = 0.0f;
    std::string statusText;
};

struct StudioActions
{
    bool requestConnect = false;
    bool requestDisconnect = false;
    bool requestSaveSettings = false;
    bool requestResetSettings = false;
    bool resolutionChanged = false;
    bool cameraControlChanged = false;
    bool requestReapplyCamera = false;
};

class StudioUI
{
public:
    void ApplyTheme(float dpiScale);
    StudioActions Render(
        AppSettings& settings,
        const GpuPipeline& gpu,
        const StudioTelemetry& telemetry,
        float dpiScale);

private:
    bool DrawDualRangeSlider(
        const char* label,
        float* minVal,
        float* maxVal,
        float rangeMin,
        float rangeMax,
        const char* unit,
        float dpiScale);

    void DrawFeedTile(
        const char* id,
        const char* title,
        ID3D11ShaderResourceView* srv,
        uint32_t texW,
        uint32_t texH,
        const ImVec2& tileSize,
        bool drawCheckerboard,
        bool spoutLive,
        bool& outDoubleClicked,
        float dpiScale);

    int m_activeDualHandle = 0;
    ImGuiID m_activeDualId = 0;
    bool m_customDraftInit = false;
    int m_customDraftW = 1280;
    int m_customDraftH = 720;
};
