#pragma once

#include "settings.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct JointPoint
{
    float   camX = 0.0f;
    float   camY = 0.0f;
    float   camZ = 0.0f;
    float   depthX = -1.0f;
    float   depthY = -1.0f;
    float   colorX = -1.0f;
    float   colorY = -1.0f;
    uint8_t trackingState = 0; // 0=NotTracked, 1=Inferred, 2=Tracked
};

struct TrackedBodyData
{
    static constexpr int kJointCount = 25;
    bool     tracked = false;
    uint64_t trackingId = 0;
    uint8_t  leftHandState = 0;  // 0=Unknown, 1=NotTracked, 2=Open, 3=Closed, 4=Lasso
    uint8_t  rightHandState = 0;
    std::array<JointPoint, kJointCount> joints{};
};

struct AudioBeamSnapshot
{
    static constexpr size_t kWaveformSamples = 1024;
    static constexpr size_t kHistoryCount = 64;

    bool     active = false;
    bool     manualMode = false;
    float    beamAngleRad = 0.0f;
    float    beamConfidence = 0.0f;
    float    rms = 0.0f;
    float    peak = 0.0f;
    float    rmsDb = -96.0f;
    float    peakDb = -96.0f;
    uint64_t frameCount = 0;

    std::array<float, kWaveformSamples> waveform{};
    std::array<float, kHistoryCount>    angleHistory{};
    std::array<float, kHistoryCount>    confHistory{};
};

struct KinectFrameSnapshot
{
    uint64_t colorSeq = 0;
    uint64_t depthSeq = 0;
    uint64_t irSeq = 0;
    uint64_t bodyIndexSeq = 0;
    uint64_t depthMapSeq = 0;
    uint64_t colorMapSeq = 0;
    uint64_t cameraTableSeq = 0;

    bool hasNewColor = false;
    bool hasNewDepth = false;
    bool hasNewIr = false;
    bool hasNewBodyIndex = false;
    bool hasNewDepthMap = false;
    bool hasNewColorMap = false;
    bool hasNewCameraTable = false;

    std::vector<uint8_t>  colorBgra;            // 1920 * 1080 * 4
    std::vector<uint16_t> depthMm;              // 512 * 424
    std::vector<uint16_t> irData;               // 512 * 424
    std::vector<uint8_t>  bodyIndex;            // 512 * 424
    std::vector<float>    depthMapRG32;         // 1920 * 1080 * 2 (Color -> Depth px)
    std::vector<float>    colorMapRG32;         // 512 * 424 * 2   (Depth -> Color px)
    std::vector<float>    cameraSpaceTableRG32; // 512 * 424 * 2   (Depth px -> X/Z, Y/Z)

    bool  hasFloorClipPlane = false;
    float floorClipPlane[4] = { 0.0f, 1.0f, 0.0f, 0.0f };

    AudioBeamSnapshot audio{};

    int      trackedBodies = 0;
    std::array<TrackedBodyData, 6> bodies{};
    bool     isConnected = false;
    bool     isAvailable = false;
    float    colorFps = 0.0f;
    float    depthFps = 0.0f;
    uint64_t colorFrameCount = 0;
    uint64_t depthFrameCount = 0;
    uint64_t irFrameCount = 0;
    uint64_t bodyIndexFrameCount = 0;

    // Live hardware color camera telemetry (IColorCameraSettings + NuiSensorLib status)
    bool  hwControlAvailable = false;
    float hwExposureMs = 0.0f;
    float hwFrameIntervalMs = 0.0f;
    float hwGain = 0.0f;
    float hwGamma = 0.0f;
};

class KinectCapture
{
public:
    static constexpr uint32_t kColorWidth  = 1920;
    static constexpr uint32_t kColorHeight = 1080;
    static constexpr uint32_t kDepthWidth  = 512;
    static constexpr uint32_t kDepthHeight = 424;

    KinectCapture();
    ~KinectCapture();

    bool Connect();
    void Disconnect();
    bool IsConnected() const { return m_connected.load(); }

    void SetOutputResolution(OutputResolution res);
    void SetNeedDepthMap(bool needed);
    void SetNeedColorMap(bool needed);
    void SetCameraControlSettings(const CameraControlSettings& cfg);
    void RequestReapplyCameraSettings();
    void SetAudioBeamControl(bool manualMode, float manualAngleRad);
    void* GetRawSensorPtr() const { return m_connected.load() ? m_sensor : nullptr; }

    // O(1) swap of only streams whose sequence number increased relative to `snap`
    void AcquireSnapshot(KinectFrameSnapshot& snap);

    // Exact camera-space XYZ (meters) from a depth pixel (uses ICoordinateMapper with pinhole fallback)
    bool MapDepthPointToCamera(float depthX, float depthY, uint16_t depthMm, float& outX, float& outY, float& outZ) const;

    std::string GetStatusText() const;

private:
    void DepthWorkerLoop(void* depthReaderPtr, void* irReaderPtr, void* bodyIndexReaderPtr, void* bodyReaderPtr, void* mapperPtr, void* sensorPtr);
    void ColorWorkerLoop(void* colorReaderPtr, std::wstring uniqueId);
    void AudioWorkerLoop(void* audioReaderPtr, void* audioBeamPtr);
    void ReleaseSensor();

    std::atomic<bool> m_running{false};
    std::atomic<bool> m_connected{false};
    std::atomic<int>  m_targetResolution{static_cast<int>(OutputResolution::HD_1920x1080)};
    std::atomic<bool> m_needDepthMap{true};
    std::atomic<bool> m_needColorMap{true};
    std::atomic<uint64_t> m_camSettingsVersion{1};
    std::atomic<bool> m_audioManualMode{false};
    std::atomic<float> m_audioManualAngleRad{0.0f};
    std::atomic<uint64_t> m_audioControlVersion{1};

    std::thread m_depthThread;
    std::thread m_colorThread;
    std::thread m_audioThread;

    // Raw COM pointers owned between Connect() and Disconnect() (released after all threads join)
    void* m_sensor = nullptr;
    void* m_mapper = nullptr;
    void* m_depthReader = nullptr;
    void* m_colorReader = nullptr;
    void* m_irReader = nullptr;
    void* m_bodyIndexReader = nullptr;
    void* m_bodyReader = nullptr;
    void* m_audioReader = nullptr;
    void* m_audioBeam = nullptr;

    mutable std::mutex m_statusMutex;
    std::string m_statusText = "Disconnected";

    // Dedicated Color mutex + buffers (zero contention with Depth/Mapping)
    mutable std::mutex m_colorMutex;
    CameraControlSettings m_camSettings{};
    uint64_t m_colorSeq = 0;
    std::vector<uint8_t> m_colorBgra;
    float    m_colorFps = 0.0f;
    uint64_t m_colorFrameCount = 0;
    bool     m_hwControlAvailable = false;
    float    m_hwExposureMs = 0.0f;
    float    m_hwFrameIntervalMs = 0.0f;
    float    m_hwGain = 0.0f;
    float    m_hwGamma = 0.0f;

    // Dedicated Depth/IR/Body/Mapping mutex + buffers
    mutable std::mutex m_depthMutex;
    uint64_t m_depthSeq = 0;
    uint64_t m_irSeq = 0;
    uint64_t m_bodyIndexSeq = 0;
    uint64_t m_depthMapSeq = 0;
    uint64_t m_colorMapSeq = 0;
    uint64_t m_cameraTableSeq = 0;
    std::vector<uint16_t> m_depthMm;
    std::vector<uint16_t> m_irData;
    std::vector<uint8_t>  m_bodyIndex;
    std::vector<float>    m_depthMapRG32;
    std::vector<float>    m_colorMapRG32;
    std::vector<float>    m_cameraSpaceTableRG32;
    bool     m_hasFloorClipPlane = false;
    float    m_floorClipPlane[4] = { 0.0f, 1.0f, 0.0f, 0.0f };
    int      m_trackedBodies = 0;
    std::array<TrackedBodyData, 6> m_bodies{};
    bool     m_isAvailable = false;
    float    m_depthFps = 0.0f;
    uint64_t m_depthFrameCount = 0;
    uint64_t m_irFrameCount = 0;
    uint64_t m_bodyIndexFrameCount = 0;

    // Dedicated Audio Beam mutex + snapshot
    mutable std::mutex m_audioMutex;
    AudioBeamSnapshot m_audio{};
};
