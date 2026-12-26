#pragma once

#include <cstdint>
#include <filesystem>

enum class OutputResolution : int
{
    HD_1920x1080   = 0,
    HD_1280x720    = 1,
    Native_512x424 = 2,
    Custom         = 3
};

enum class CustomScaleMode : int
{
    Crop    = 0, // Fill custom frame, center-cropping source (1:1 aspect) — default
    Fit     = 1, // Show full 16:9 frame inside custom frame with bars (1:1 aspect)
    Stretch = 2  // Stretch full 16:9 source to fill custom WxH
};

enum class GreenscreenMode : int
{
    BodyOrDepth = 0,
    BodyIndex = 1,
    BodyIndexDepthGate = 2,
    DepthKey = 3,
    DepthKeyInverted = 4,
    IrIntensity = 5,
    Opaque = 6
};

enum class HardwareExposureMode : int
{
    FullyAuto = 0, // Kinect firmware auto (drops to 15 FPS in low light)
    SemiAuto  = 1, // Fixed exposure time + auto gain (DEFAULT: locks 30 FPS)
    Manual    = 2  // Fixed integration time + manual analog & digital gain
};

enum class HardwareWhiteBalanceMode : int
{
    Auto   = 0,
    Manual = 1
};

struct CameraControlSettings
{
    HardwareExposureMode exposureMode = HardwareExposureMode::SemiAuto;
    float exposureCompensation = 0.0f;
    float semiAutoExposure = 25.0f;
    float manualIntegrationMs = 30.0f;
    float manualAnalogGain = 5.33f;
    float manualDigitalGain = 1.0f;
    HardwareWhiteBalanceMode whiteBalanceMode = HardwareWhiteBalanceMode::Auto;
    float redGain = 1.0f;
    float greenGain = 1.0f;
    float blueGain = 1.0f;
    int   powerlineHz = 60;
};

enum class StudioViewMode : int
{
    Grid2x2      = 0, // Primary 2x2: Output RGBA, Color, IR+Alpha, Depth+Alpha
    GridAllFeeds = 1, // All 7 live feeds
    SingleHero   = 2
};

enum class DepthFeedStyle : int
{
    GrayscaleNearWhite = 0, // BGRA8: Near=1.0, Far=0.0
    Colormap           = 1, // BGRA8: cyan-teal-amber preview colormap
    Raw16Bit           = 2  // RGBA16_UNORM: mm/65535 precision for TouchDesigner (kinect_v2_depth only)
};

enum class NdiFeedSource : int
{
    OutputLayer = 0,
    Color       = 1,
    Depth       = 2,
    ActiveIr    = 3,
    Stage3D     = 4
};

enum class PointColorMode : int
{
    LiveRgb       = 0,
    ActiveIr      = 1,
    DepthGradient = 2,
    BodyColor     = 3,
    SolidColor    = 4,
    Clay          = 5
};

enum class BackgroundEffect : int
{
    RemoveBg       = 0, // Transparent RGBA (default)
    BlurBackground = 1, // Blurred live RGB background (opaque)
    SolidColor     = 2  // Solid RGB backdrop color (opaque)
};

enum class VisibilityBrushMode : int
{
    Off   = 0,
    Keep  = 1,
    Hide  = 2,
    Erase = 3
};

struct AppSettings
{
    // Sensor & Performance Power Controls
    bool autoConnect = true;
    bool tab2dEnabled = true;      // Master power toggle for 2D Greenscreen & 2D Spout/NDI
    bool tab3dEnabled = true;      // Master power toggle for 3D Point Cloud Stage
    bool tabAudioEnabled = true;   // Master power toggle for AudioBeam DSP/radar
    bool soloActiveTab = false;    // When ON, pauses inactive tabs' GPU/Spout/NDI work
    bool pausePreview = false;     // Live Show Mode: hides UI preview tiles while Spout/NDI run at 30 FPS

    // Output resolution (shared across all 6 processed Spout2 feeds; raw extras stay native)
    OutputResolution outputResolution = OutputResolution::HD_1920x1080;
    int customWidth = 1280;
    int customHeight = 720;
    CustomScaleMode customScaleMode = CustomScaleMode::Crop;
    float customCropOffsetX = 0.0f; // -1.0 (left) .. +1.0 (right) when cropping horizontally
    float customCropOffsetY = 0.0f; // -1.0 (top)  .. +1.0 (bottom) when cropping vertically

    bool UsesDepthMapping() const { return outputResolution != OutputResolution::Native_512x424; }
    void GetOutputDimensions(uint32_t& outW, uint32_t& outH) const;

    // Spout2 DX11 primary keyed RGBA senders (only kinect_v2_rgba ON by default)
    bool spoutRgbaEnabled      = true;  // kinect_v2_rgba
    bool spoutIrRgbaEnabled    = false; // kinect_v2_ir_rgba
    bool spoutDepthRgbaEnabled = false; // kinect_v2_depth_rgba

    // Spout2 DX11 specialty / advanced senders (default OFF)
    bool spoutColorEnabled     = false; // kinect_v2_color
    bool spoutIrEnabled        = false; // kinect_v2_ir
    bool spoutDepthEnabled     = false; // kinect_v2_depth
    bool spoutMaskEnabled      = false; // kinect_v2_mask
    bool spout3dEnabled        = false; // kinect_v2_3d

    // NDI 6 Output
    bool          ndiEnabled    = false;
    NdiFeedSource ndiFeedSource = NdiFeedSource::OutputLayer;

    // Multi-feed formatting
    DepthFeedStyle depthFeedStyle = DepthFeedStyle::GrayscaleNearWhite;

    // Hardware Color Camera Exposure (NuiSensorLib) — defaults to Semi-Auto 30 FPS lock
    HardwareExposureMode hwExposureMode = HardwareExposureMode::SemiAuto;
    float hwExposureCompensation = 0.0f;   // -2.0 .. +2.0 (FullyAuto)
    float hwSemiAutoExposure = 25.0f;      // 1.0 .. 100.0 (25.0 -> 160.0 -> ~16 ms, 30 FPS)
    float hwManualIntegrationMs = 30.0f;   // 1.0 .. 100.0 ms (<= 33.3 keeps 30 FPS)
    float hwManualAnalogGain = 5.33f;      // 1.0 .. 8.0
    float hwManualDigitalGain = 1.0f;      // 1.0 .. 4.0
    HardwareWhiteBalanceMode hwWhiteBalanceMode = HardwareWhiteBalanceMode::Auto;
    float hwRedGain = 1.0f;                // 1.0 .. 4.0
    float hwGreenGain = 1.0f;              // 1.0 .. 4.0
    float hwBlueGain = 1.0f;               // 1.0 .. 4.0
    int   hwPowerlineHz = 60;              // 50 or 60

    CameraControlSettings ToCameraControlSettings() const
    {
        CameraControlSettings c{};
        c.exposureMode = hwExposureMode;
        c.exposureCompensation = hwExposureCompensation;
        c.semiAutoExposure = hwSemiAutoExposure;
        c.manualIntegrationMs = hwManualIntegrationMs;
        c.manualAnalogGain = hwManualAnalogGain;
        c.manualDigitalGain = hwManualDigitalGain;
        c.whiteBalanceMode = hwWhiteBalanceMode;
        c.redGain = hwRedGain;
        c.greenGain = hwGreenGain;
        c.blueGain = hwBlueGain;
        c.powerlineHz = hwPowerlineHz;
        return c;
    }

    // HLSL Compute Depth & BodyIndex Cleanup
    bool  depthCleanupEnabled = true;
    float temporalEma = 0.45f;
    float temporalJumpMm = 120.0f;
    int   dirtyDepthHoldFrames = 3;
    int   bodyIndexHoldFrames = 2;
    bool  holeCloseEnabled = true;
    bool  bilateralEnabled = true;
    float bilateralSigmaRangeMm = 45.0f;
    float bilateralStrength = 0.70f;

    // obs-kinect HLSL Greenscreen pipeline
    GreenscreenMode greenscreenMode = GreenscreenMode::BodyOrDepth;
    bool  extendedDepthRange = false;
    float minDepthMm = 500.0f;
    float maxDepthMm = 3200.0f;
    float farFadeMm = 150.0f;
    float irThreshold = 0.15f;
    float irSoftness = 0.08f;
    int   maskChoke = 0;
    int   maskBlurPasses = 2;
    bool  rgbEdgeSnapEnabled = false;
    float rgbEdgeSnapStrength = 0.65f;
    float rgbEdgeSnapColorSigma = 0.12f;
    bool  premultiplyAlpha = false;
    float exposureEv = 0.0f;
    float gain = 1.0f;
    float irPreviewGain = 4.0f;

    // Background Effects (applied to Output RGBA layer)
    BackgroundEffect bgEffect = BackgroundEffect::RemoveBg;
    int   bgBlurPasses = 4;
    float bgSolidColor[3] = { 0.0f, 0.694f, 0.251f }; // #00B140 chroma green

    // Static Paintable Visibility Mask (512x424 sensor space, persisted to visibility_mask.bin)
    bool                visMaskEnabled = true;
    bool                showVisMaskOverlay = true;
    VisibilityBrushMode visBrushMode = VisibilityBrushMode::Off;
    float               visBrushRadius = 18.0f;

    // UI
    StudioViewMode viewMode = StudioViewMode::Grid2x2;
    int  heroFeedIndex = 0; // 0..6 across all 7 live feeds
    bool showCheckerboard = true;
    bool showSkeletonOverlay = true;
    bool showPixelProbe = true;

    // Phase 3: 3D Point Cloud Stage
    float          cam3dYawDeg = 0.0f;
    float          cam3dPitchDeg = 14.0f;
    float          cam3dDistance = 3.2f;
    float          cam3dTarget[3] = { 0.0f, 0.9f, 2.0f };
    int            stage3dStride = 2;              // 1=Full 217k, 2=Fast 54k, 3=Light 24k
    float          stage3dPointSizeMm = 8.0f;      // 2.0..24.0
    bool           stage3dSphereImpostor = true;
    PointColorMode stage3dColorMode = PointColorMode::LiveRgb;
    float          stage3dPointColor[3] = { 0.86f, 0.90f, 0.96f }; // Used by Solid Color mode
    float          stage3dGradNear[3]   = { 0.92f, 0.98f, 1.00f }; // Used by Depth Gradient mode
    float          stage3dGradMid[3]    = { 0.16f, 0.72f, 0.68f };
    float          stage3dGradFar[3]    = { 0.95f, 0.48f, 0.14f };
    bool           stage3dTransparentBg = true;    // true = RGBA alpha=0 background on Spout/NDI output
    bool           stage3dForegroundOnly = false;
    bool           stage3dFloorLevelEnabled = true;
    bool           stage3dUseSdkFloor = true;
    float          stage3dFloorHeightTrim = 0.0f;  // -1.0..+1.0 m
    float          stage3dFloorYawTrimDeg = 0.0f;  // -180..+180 deg
    bool           stage3dGizmoGrid = true;
    bool           stage3dGizmoFrustum = true;
    bool           stage3dGizmoSkeleton = true;
    bool           stage3dGizmoMicField = true;
    bool           stage3dGizmoHdFace = true;
    bool           stage3dOutputGizmos = false;    // false = preview only (clean Spout/NDI output)

    // Phase 3: Audio & Beam Steering
    bool  audioBeamManual = false;
    float audioBeamManualAngleDeg = 0.0f;          // -50..+50

    // Phase 3: Optional lazy-loaded HD Face (Kinect20.Face.dll)
    bool  hdFaceEnabled = false;

    // Phase 4: Optional lazy-loaded Kinect Fusion 3D Scanner (Kinect20.Fusion.dll)
    bool  fusionUseGpuAmp = true;
    float fusionVoxelsPerMeter = 128.0f;           // 64..256
    int   fusionVoxelCount = 384;                  // 256 / 384 / 512
    float fusionMinDepthM = 0.5f;                  // 0.35..4.0 m
    float fusionMaxDepthM = 4.5f;                  // 1.0..8.0 m

    void ClampDepthRangeToMode();
    float MinAllowedDepthMm() const { return extendedDepthRange ? 350.0f : 500.0f; }
    float MaxAllowedDepthMm() const { return extendedDepthRange ? 8000.0f : 4500.0f; }
};

std::filesystem::path GetExecutableDir();
std::filesystem::path GetSettingsPath();
std::filesystem::path GetVisibilityMaskPath();
bool LoadSettings(AppSettings& outSettings);
bool SaveSettings(const AppSettings& settings);
