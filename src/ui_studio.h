#pragma once

#include "d3d11_context.h"
#include "fusion_scanner.h"
#include "gpu_pipeline.h"
#include "hd_face_tracker.h"
#include "kinect_capture.h"
#include "ndi_output.h"
#include "settings.h"
#include "spout_output.h"
#include "stage_3d.h"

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
    NdiStatus ndiStatus{};
    bool     hwControlAvailable = false;
    float    hwExposureMs = 0.0f;
    float    hwFrameIntervalMs = 0.0f;
    float    hwGain = 0.0f;
    GpuTimings gpuTimings{};
    bool     active2d = false;
    bool     active3d = false;
    bool     activeAudio = false;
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
    bool requestClearVisMask = false;
    bool requestSaveVisMask = false;
    bool requestRansacFloor = false;
    bool audioBeamChanged = false;
    bool hdFaceChanged = false;
    bool requestFusionStart = false;
    bool requestFusionStop = false;
    bool requestFusionReset = false;
    bool requestFusionTogglePause = false;
    bool requestFusionExportPly = false;
    bool requestFusionExportObj = false;
    bool requestFusionOpenScans = false;
};

enum class TileCoordSpace : int
{
    Processed   = 0, // Output-resolution space (Color-mapped with Custom Crop/Fit/Offset, or 512x424 when Native)
    ColorRaw    = 1, // Native 1920x1080 color space
    DepthNative = 2  // Native 512x424 depth/IR space
};

class StudioUI
{
public:
    void Initialize(ID3D11Device* device);
    void Shutdown();
    void ApplyTheme(float dpiScale);
    StudioActions Render(
        AppSettings& settings,
        GpuPipeline& gpu,
        Stage3D& stage3d,
        const HdFaceSnapshot& hdFace,
        const FusionSnapshot& fusion,
        ID3D11ShaderResourceView* fusionPreviewSrv,
        const KinectCapture& kinect,
        const KinectFrameSnapshot& snapshot,
        const StudioTelemetry& telemetry,
        float dpiScale);

    int GetActiveTab() const { return m_activeTab; }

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
        TileCoordSpace coordSpace,
        const ImVec2& tileSize,
        bool drawCheckerboard,
        bool spoutLive,
        AppSettings& settings,
        GpuPipeline& gpu,
        const KinectCapture& kinect,
        const KinectFrameSnapshot& snapshot,
        bool& outDoubleClicked,
        bool& outPaintedStrokeFinished,
        float dpiScale);

    void DrawCheckerboardFast(ImDrawList* dl, const ImVec2& pMin, const ImVec2& pMax, float cellSize) const;

    Microsoft::WRL::ComPtr<ID3D11Texture2D>          m_checkerTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_checkerSRV;

    int m_activeDualHandle = 0;
    ImGuiID m_activeDualId = 0;
    bool m_customDraftInit = false;
    int m_customDraftW = 1280;
    int m_customDraftH = 720;
    bool m_wasPainting = false;
    int m_activeTab = 0; // 0=Live Studio, 1=3D Studio, 2=Audio & Beam, 3=Fusion Scanner
};
