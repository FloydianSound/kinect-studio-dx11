#include "kinect_capture.h"
#include "kinect_camera_control.h"

#include <Windows.h>
#include <Kinect.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{
    template <typename T>
    void SafeRelease(T*& ptr)
    {
        if (ptr)
        {
            ptr->Release();
            ptr = nullptr;
        }
    }

    constexpr size_t kColorPixels = static_cast<size_t>(KinectCapture::kColorWidth) * KinectCapture::kColorHeight;
    constexpr size_t kDepthPixels = static_cast<size_t>(KinectCapture::kDepthWidth) * KinectCapture::kDepthHeight;

    void NameCurrentThread(const wchar_t* name)
    {
        using FnSetThreadDescription = HRESULT(WINAPI*)(HANDLE, PCWSTR);
        static auto fn = reinterpret_cast<FnSetThreadDescription>(
            GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription"));
        if (fn && name)
            fn(GetCurrentThread(), name);
    }
}

KinectCapture::KinectCapture()
{
    m_colorBgra.resize(kColorPixels * 4, 0);
    m_depthMm.resize(kDepthPixels, 0);
    m_irData.resize(kDepthPixels, 0);
    m_bodyIndex.resize(kDepthPixels, 255);
    m_depthMapRG32.resize(kColorPixels * 2, -1.0f);
    m_colorMapRG32.resize(kDepthPixels * 2, -1.0f);
    m_cameraSpaceTableRG32.resize(kDepthPixels * 2, 0.0f);
    for (uint32_t y = 0; y < kDepthHeight; ++y)
    {
        for (uint32_t x = 0; x < kDepthWidth; ++x)
        {
            const size_t idx = (static_cast<size_t>(y) * kDepthWidth + x) * 2;
            m_cameraSpaceTableRG32[idx]     = (static_cast<float>(x) - 256.0f) / 365.456f;
            m_cameraSpaceTableRG32[idx + 1] = (212.0f - static_cast<float>(y)) / 365.456f;
        }
    }
}

KinectCapture::~KinectCapture()
{
    Disconnect();
}

void KinectCapture::ReleaseSensor()
{
    auto* audioBeam = static_cast<IAudioBeam*>(m_audioBeam);
    auto* audioReader = static_cast<IAudioBeamFrameReader*>(m_audioReader);
    auto* colorReader = static_cast<IColorFrameReader*>(m_colorReader);
    auto* multiReader = static_cast<IMultiSourceFrameReader*>(m_multiReader);
    auto* mapper = static_cast<ICoordinateMapper*>(m_mapper);
    auto* sensor = static_cast<IKinectSensor*>(m_sensor);

    SafeRelease(audioBeam);
    SafeRelease(audioReader);
    SafeRelease(colorReader);
    SafeRelease(multiReader);
    SafeRelease(mapper);
    if (sensor)
    {
        sensor->Close();
        SafeRelease(sensor);
    }

    m_audioBeam = nullptr;
    m_audioReader = nullptr;
    m_colorReader = nullptr;
    m_multiReader = nullptr;
    m_mapper = nullptr;
    m_sensor = nullptr;
}

bool KinectCapture::Connect()
{
    if (m_running.load())
        return true;

    auto setStatus = [&](const std::string& s) {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_statusText = s;
    };
    setStatus("Connecting...");

    IKinectSensor* sensor = nullptr;
    if (FAILED(GetDefaultKinectSensor(&sensor)) || !sensor)
    {
        setStatus("No Kinect v2 sensor found");
        return false;
    }
    if (FAILED(sensor->Open()))
    {
        setStatus("Failed to open Kinect v2 sensor");
        SafeRelease(sensor);
        return false;
    }

    ICoordinateMapper* mapper = nullptr;
    if (FAILED(sensor->get_CoordinateMapper(&mapper)) || !mapper)
    {
        setStatus("Failed to get ICoordinateMapper");
        sensor->Close();
        SafeRelease(sensor);
        return false;
    }

    // Hardware-synced MultiSource reader for Depth + IR + BodyIndex + Body (all 30 FPS);
    // Color stays on its own independent reader so low-light 15 FPS color never throttles depth/body.
    IMultiSourceFrameReader* multiReader = nullptr;
    sensor->OpenMultiSourceFrameReader(
        FrameSourceTypes_Depth | FrameSourceTypes_Infrared | FrameSourceTypes_BodyIndex | FrameSourceTypes_Body,
        &multiReader);

    IColorFrameReader* colorReader = nullptr;
    IAudioBeamFrameReader* audioReader = nullptr;
    IAudioBeam* audioBeam = nullptr;

    {
        IColorFrameSource* src = nullptr;
        if (SUCCEEDED(sensor->get_ColorFrameSource(&src)) && src)
        {
            src->OpenReader(&colorReader);
            SafeRelease(src);
        }
    }
    {
        IAudioSource* src = nullptr;
        if (SUCCEEDED(sensor->get_AudioSource(&src)) && src)
        {
            src->OpenReader(&audioReader);
            IAudioBeamList* beamList = nullptr;
            if (SUCCEEDED(src->get_AudioBeams(&beamList)) && beamList)
            {
                beamList->OpenAudioBeam(0, &audioBeam);
                SafeRelease(beamList);
            }
            SafeRelease(src);
        }
    }

    m_sensor = sensor;
    m_mapper = mapper;
    m_multiReader = multiReader;
    m_colorReader = colorReader;
    m_audioReader = audioReader;
    m_audioBeam = audioBeam;

    if (!multiReader)
    {
        setStatus("Failed to open IMultiSourceFrameReader");
        ReleaseSensor();
        return false;
    }

    wchar_t uniqueId[256]{};
    sensor->get_UniqueKinectId(static_cast<UINT>(std::size(uniqueId)), uniqueId);

    m_connected.store(true);
    m_running.store(true);
    setStatus("Connected");

    m_depthThread = std::thread(
        &KinectCapture::DepthWorkerLoop, this,
        m_multiReader, m_mapper, m_sensor);

    if (colorReader)
    {
        m_colorThread = std::thread(
            &KinectCapture::ColorWorkerLoop, this,
            m_colorReader, std::wstring(uniqueId));
    }
    if (audioReader)
    {
        m_audioThread = std::thread(
            &KinectCapture::AudioWorkerLoop, this,
            m_audioReader, m_audioBeam);
    }

    return true;
}

void KinectCapture::Disconnect()
{
    if (!m_running.exchange(false))
        return;

    if (m_audioThread.joinable())
        m_audioThread.join();
    if (m_colorThread.joinable())
        m_colorThread.join();
    if (m_depthThread.joinable())
        m_depthThread.join();

    ReleaseSensor();
    m_connected.store(false);

    {
        std::lock_guard<std::mutex> lock(m_depthMutex);
        m_isAvailable = false;
        m_depthFps = 0.0f;
        m_trackedBodies = 0;
        m_bodies = {};
        m_hasFloorClipPlane = false;
    }
    {
        std::lock_guard<std::mutex> lock(m_colorMutex);
        m_colorFps = 0.0f;
    }
    {
        std::lock_guard<std::mutex> lock(m_audioMutex);
        m_audio = {};
    }
    {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_statusText = "Disconnected";
    }
}

void KinectCapture::SetOutputResolution(OutputResolution res)
{
    m_targetResolution.store(static_cast<int>(res));
}

void KinectCapture::SetNeedColor(bool needed)
{
    m_needColor.store(needed);
}

void KinectCapture::SetNeedDepthMap(bool needed)
{
    m_needDepthMap.store(needed);
}

void KinectCapture::SetNeedColorMap(bool needed)
{
    m_needColorMap.store(needed);
}

void KinectCapture::SetNeedAudio(bool needed)
{
    m_needAudio.store(needed);
}

void KinectCapture::SetCameraControlSettings(const CameraControlSettings& cfg)
{
    {
        std::lock_guard<std::mutex> lock(m_colorMutex);
        m_camSettings = cfg;
    }
    m_camSettingsVersion.fetch_add(1);
}

void KinectCapture::RequestReapplyCameraSettings()
{
    m_camSettingsVersion.fetch_add(1);
}

void KinectCapture::SetAudioBeamControl(bool manualMode, float manualAngleRad)
{
    m_audioManualMode.store(manualMode);
    m_audioManualAngleRad.store(std::clamp(manualAngleRad, -0.8726646f, 0.8726646f));
    m_audioControlVersion.fetch_add(1);
}

std::string KinectCapture::GetStatusText() const
{
    std::lock_guard<std::mutex> lock(m_statusMutex);
    return m_statusText;
}

bool KinectCapture::MapDepthPointToCamera(float depthX, float depthY, uint16_t depthMm, float& outX, float& outY, float& outZ) const
{
    if (depthMm == 0)
        return false;

    if (m_connected.load() && m_mapper)
    {
        auto* mapper = static_cast<ICoordinateMapper*>(m_mapper);
        DepthSpacePoint dp{ depthX, depthY };
        CameraSpacePoint cp{};
        if (SUCCEEDED(mapper->MapDepthPointToCameraSpace(dp, depthMm, &cp)) &&
            std::isfinite(cp.X) && std::isfinite(cp.Y) && std::isfinite(cp.Z))
        {
            outX = cp.X;
            outY = cp.Y;
            outZ = cp.Z;
            return true;
        }
    }

    // Fallback: nominal Kinect v2 depth pinhole intrinsics
    const float z = static_cast<float>(depthMm) * 0.001f;
    outX = (depthX - 256.0f) * z / 365.456f;
    outY = (212.0f - depthY) * z / 365.456f;
    outZ = z;
    return true;
}

void KinectCapture::AcquireSnapshot(KinectFrameSnapshot& snap)
{
    // Pre-size snapshot buffers once so O(1) swap keeps all worker buffers at full capacity
    if (snap.colorBgra.size() != kColorPixels * 4)
        snap.colorBgra.resize(kColorPixels * 4, 0);
    if (snap.depthMm.size() != kDepthPixels)
        snap.depthMm.resize(kDepthPixels, 0);
    if (snap.irData.size() != kDepthPixels)
        snap.irData.resize(kDepthPixels, 0);
    if (snap.bodyIndex.size() != kDepthPixels)
        snap.bodyIndex.resize(kDepthPixels, 255);
    if (snap.depthMapRG32.size() != kColorPixels * 2)
        snap.depthMapRG32.resize(kColorPixels * 2, -1.0f);
    if (snap.colorMapRG32.size() != kDepthPixels * 2)
        snap.colorMapRG32.resize(kDepthPixels * 2, -1.0f);
    if (snap.cameraSpaceTableRG32.size() != kDepthPixels * 2)
        snap.cameraSpaceTableRG32.resize(kDepthPixels * 2, 0.0f);

    snap.hasNewColor = false;
    snap.hasNewDepth = false;
    snap.hasNewIr = false;
    snap.hasNewBodyIndex = false;
    snap.hasNewDepthMap = false;
    snap.hasNewColorMap = false;
    snap.hasNewCameraTable = false;
    snap.isConnected = m_connected.load();

    // 1. Color + HW telemetry (dedicated lock)
    {
        std::lock_guard<std::mutex> lock(m_colorMutex);
        snap.colorFps = m_colorFps;
        snap.colorFrameCount = m_colorFrameCount;
        snap.hwControlAvailable = m_hwControlAvailable;
        snap.hwExposureMs = m_hwExposureMs;
        snap.hwFrameIntervalMs = m_hwFrameIntervalMs;
        snap.hwGain = m_hwGain;
        snap.hwGamma = m_hwGamma;

        if (m_colorSeq != snap.colorSeq)
        {
            snap.colorBgra.swap(m_colorBgra);
            snap.colorSeq = m_colorSeq;
            snap.hasNewColor = true;
        }
    }

    // 2. Depth + IR + BodyIndex + Mapping (dedicated lock)
    {
        std::lock_guard<std::mutex> lock(m_depthMutex);
        snap.isAvailable = m_isAvailable;
        snap.trackedBodies = m_trackedBodies;
        snap.bodies = m_bodies;
        snap.depthFps = m_depthFps;
        snap.depthFrameCount = m_depthFrameCount;
        snap.irFrameCount = m_irFrameCount;
        snap.bodyIndexFrameCount = m_bodyIndexFrameCount;

        if (m_depthSeq != snap.depthSeq)
        {
            snap.depthMm.swap(m_depthMm);
            snap.depthSeq = m_depthSeq;
            snap.hasNewDepth = true;
        }
        if (m_irSeq != snap.irSeq)
        {
            snap.irData.swap(m_irData);
            snap.irSeq = m_irSeq;
            snap.hasNewIr = true;
        }
        if (m_bodyIndexSeq != snap.bodyIndexSeq)
        {
            snap.bodyIndex.swap(m_bodyIndex);
            snap.bodyIndexSeq = m_bodyIndexSeq;
            snap.hasNewBodyIndex = true;
        }
        if (m_depthMapSeq != snap.depthMapSeq)
        {
            snap.depthMapRG32.swap(m_depthMapRG32);
            snap.depthMapSeq = m_depthMapSeq;
            snap.hasNewDepthMap = true;
        }
        if (m_colorMapSeq != snap.colorMapSeq)
        {
            snap.colorMapRG32.swap(m_colorMapRG32);
            snap.colorMapSeq = m_colorMapSeq;
            snap.hasNewColorMap = true;
        }
        if (m_cameraTableSeq != snap.cameraTableSeq)
        {
            snap.cameraSpaceTableRG32 = m_cameraSpaceTableRG32;
            snap.cameraTableSeq = m_cameraTableSeq;
            snap.hasNewCameraTable = true;
        }
        snap.hasFloorClipPlane = m_hasFloorClipPlane;
        if (m_hasFloorClipPlane)
        {
            for (int i = 0; i < 4; ++i)
                snap.floorClipPlane[i] = m_floorClipPlane[i];
        }
    }

    // 3. Audio beam telemetry + waveform (dedicated lock)
    {
        std::lock_guard<std::mutex> lock(m_audioMutex);
        snap.audio = m_audio;
    }
}

void KinectCapture::ColorWorkerLoop(void* colorReaderPtr, std::wstring uniqueId)
{
    NameCurrentThread(L"KinectColor");
    auto* colorReader = static_cast<IColorFrameReader*>(colorReaderPtr);
    WAITABLE_HANDLE colorEvent = 0;
    colorReader->SubscribeFrameArrived(&colorEvent);

    // Open direct NuiSensorLib handle for hardware RGB exposure/WB/anti-flicker control
    KinectCameraControl cameraControl;
    const bool hwCtrlOpen = cameraControl.Open(uniqueId.c_str());
    {
        std::lock_guard<std::mutex> lock(m_colorMutex);
        m_hwControlAvailable = hwCtrlOpen;
    }
    if (!hwCtrlOpen)
    {
        std::fprintf(stderr, "Warning: NuiSensorLib camera control unavailable (%s)\n", cameraControl.GetLastError().c_str());
    }

    std::vector<uint8_t> localColor(kColorPixels * 4, 0);
    bool firstColorFrameSeen = false;
    uint64_t appliedCamSettingsVer = 0;

    auto fpsWindowStart = std::chrono::steady_clock::now();
    uint32_t winColorCount = 0;

    while (m_running.load())
    {
        if (colorEvent)
        {
            const DWORD waitRes = WaitForSingleObject(reinterpret_cast<HANDLE>(colorEvent), 50);
            if (waitRes == WAIT_OBJECT_0)
            {
                IColorFrameArrivedEventArgs* args = nullptr;
                if (SUCCEEDED(colorReader->GetFrameArrivedEventData(colorEvent, &args)) && args)
                    SafeRelease(args);
                else
                    Sleep(5); // Guard against busy-spin if event handle fails to reset
            }
        }
        else
            Sleep(10);

        if (!m_running.load())
            break;

        bool gotColor = false;
        bool gotHwTelemetry = false;
        float hwExposureMs = 0.0f;
        float hwFrameIntervalMs = 0.0f;
        float hwGain = 0.0f;
        float hwGamma = 0.0f;

        IColorFrame* frame = nullptr;
        if (SUCCEEDED(colorReader->AcquireLatestFrame(&frame)) && frame)
        {
            firstColorFrameSeen = true;
            ++winColorCount;

            if (m_needColor.load())
            {
                if (SUCCEEDED(frame->CopyConvertedFrameDataToArray(
                        static_cast<UINT>(localColor.size()), localColor.data(), ColorImageFormat_Bgra)))
                {
                    gotColor = true;
                }
            }

            IColorCameraSettings* cs = nullptr;
            if (SUCCEEDED(frame->get_ColorCameraSettings(&cs)) && cs)
            {
                TIMESPAN expTs = 0, intTs = 0;
                if (SUCCEEDED(cs->get_ExposureTime(&expTs)))
                    hwExposureMs = static_cast<float>(expTs) / 10000.0f;
                if (SUCCEEDED(cs->get_FrameInterval(&intTs)))
                    hwFrameIntervalMs = static_cast<float>(intTs) / 10000.0f;
                cs->get_Gain(&hwGain);
                cs->get_Gamma(&hwGamma);
                gotHwTelemetry = true;
                SafeRelease(cs);
            }

            SafeRelease(frame);
        }

        // Wait until first Color frame arrives so KinectService.exe won't overwrite initial settings
        if (hwCtrlOpen && firstColorFrameSeen)
        {
            const uint64_t targetVer = m_camSettingsVersion.load();
            if (targetVer != appliedCamSettingsVer)
            {
                CameraControlSettings cfgCopy;
                {
                    std::lock_guard<std::mutex> lock(m_colorMutex);
                    cfgCopy = m_camSettings;
                }
                cameraControl.ApplySettings(cfgCopy);
                appliedCamSettingsVer = targetVer;
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - fpsWindowStart).count();
        bool updateFps = false;
        float newColorFps = 0.0f;
        if (elapsed >= 0.5)
        {
            newColorFps = static_cast<float>(winColorCount / elapsed);
            winColorCount = 0;
            fpsWindowStart = now;
            updateFps = true;
        }

        if (gotColor || gotHwTelemetry || updateFps)
        {
            std::lock_guard<std::mutex> lock(m_colorMutex);
            if (gotColor)
            {
                m_colorBgra.swap(localColor); // O(1) pointer swap!
                ++m_colorSeq;
                ++m_colorFrameCount;
            }
            if (gotHwTelemetry)
            {
                m_hwExposureMs = hwExposureMs;
                m_hwFrameIntervalMs = hwFrameIntervalMs;
                m_hwGain = hwGain;
                m_hwGamma = hwGamma;
            }
            if (updateFps)
            {
                m_colorFps = newColorFps;
            }
        }
    }

    cameraControl.Close(true);
    if (colorEvent)
        colorReader->UnsubscribeFrameArrived(colorEvent);
}

void KinectCapture::DepthWorkerLoop(
    void* multiReaderPtr,
    void* mapperPtr,
    void* sensorPtr)
{
    NameCurrentThread(L"KinectDepth");
    auto* multiReader = static_cast<IMultiSourceFrameReader*>(multiReaderPtr);
    auto* mapper = static_cast<ICoordinateMapper*>(mapperPtr);
    auto* sensor = static_cast<IKinectSensor*>(sensorPtr);

    WAITABLE_HANDLE multiEvent = 0;
    multiReader->SubscribeMultiSourceFrameArrived(&multiEvent);

    std::vector<uint16_t> localDepth(kDepthPixels, 0);
    std::vector<uint16_t> localDepthForMap(kDepthPixels, 0);
    std::vector<uint16_t> localIr(kDepthPixels, 0);
    std::vector<uint8_t>  localBodyIndex(kDepthPixels, 255);
    std::vector<float>    localDepthMap(kColorPixels * 2, -1.0f);
    std::vector<float>    localColorMap(kDepthPixels * 2, -1.0f);

    static_assert(sizeof(DepthSpacePoint) == sizeof(float) * 2, "DepthSpacePoint layout mismatch");
    static_assert(sizeof(ColorSpacePoint) == sizeof(float) * 2, "ColorSpacePoint layout mismatch");

    bool haveDepth = false;
    bool haveSdkCameraTable = false;
    bool lastNeedDepthMap = false;
    bool lastNeedColorMap = false;
    auto lastCamTableTry = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    std::vector<float> localCameraTable(kDepthPixels * 2, 0.0f);

    auto fpsWindowStart = std::chrono::steady_clock::now();
    uint32_t winDepthCount = 0;

    while (m_running.load())
    {
        if (multiEvent)
        {
            const DWORD waitRes = WaitForSingleObject(reinterpret_cast<HANDLE>(multiEvent), 50);
            if (waitRes == WAIT_OBJECT_0)
            {
                IMultiSourceFrameArrivedEventArgs* args = nullptr;
                if (SUCCEEDED(multiReader->GetMultiSourceFrameArrivedEventData(multiEvent, &args)) && args)
                    SafeRelease(args);
                else
                    Sleep(5); // Guard against busy-spin if event handle fails to reset
            }
        }
        else
            Sleep(10);

        if (!m_running.load())
            break;

        BOOLEAN avail = FALSE;
        sensor->get_IsAvailable(&avail);

        bool gotDepth = false;
        bool gotIr = false;
        bool gotBodyIndex = false;
        bool gotDepthMap = false;
        bool gotColorMap = false;
        bool gotCameraTable = false;
        bool gotFloorPlane = false;
        float localFloorPlane[4] = { 0.0f, 1.0f, 0.0f, 0.0f };
        int trackedBodies = -1;
        std::array<TrackedBodyData, 6> localBodies{};

        // Acquire hardware-synced Depth + IR + BodyIndex + Body together in one multi-source frame
        IMultiSourceFrame* multiFrame = nullptr;
        if (SUCCEEDED(multiReader->AcquireLatestFrame(&multiFrame)) && multiFrame)
        {
            // 1. Depth frame
            {
                IDepthFrameReference* ref = nullptr;
                if (SUCCEEDED(multiFrame->get_DepthFrameReference(&ref)) && ref)
                {
                    IDepthFrame* frame = nullptr;
                    if (SUCCEEDED(ref->AcquireFrame(&frame)) && frame)
                    {
                        if (SUCCEEDED(frame->CopyFrameDataToArray(static_cast<UINT>(kDepthPixels), localDepthForMap.data())))
                        {
                            localDepth = localDepthForMap;
                            gotDepth = true;
                            haveDepth = true;
                            ++winDepthCount;
                        }
                        SafeRelease(frame);
                    }
                    SafeRelease(ref);
                }
            }

            // 2. Infrared frame (hardware-synced with depth)
            {
                IInfraredFrameReference* ref = nullptr;
                if (SUCCEEDED(multiFrame->get_InfraredFrameReference(&ref)) && ref)
                {
                    IInfraredFrame* frame = nullptr;
                    if (SUCCEEDED(ref->AcquireFrame(&frame)) && frame)
                    {
                        if (SUCCEEDED(frame->CopyFrameDataToArray(static_cast<UINT>(kDepthPixels), localIr.data())))
                            gotIr = true;
                        SafeRelease(frame);
                    }
                    SafeRelease(ref);
                }
            }

            // 3. BodyIndex frame (hardware-synced with depth — zero 33 ms mask lag)
            {
                IBodyIndexFrameReference* ref = nullptr;
                if (SUCCEEDED(multiFrame->get_BodyIndexFrameReference(&ref)) && ref)
                {
                    IBodyIndexFrame* frame = nullptr;
                    if (SUCCEEDED(ref->AcquireFrame(&frame)) && frame)
                    {
                        if (SUCCEEDED(frame->CopyFrameDataToArray(static_cast<UINT>(kDepthPixels), localBodyIndex.data())))
                            gotBodyIndex = true;
                        SafeRelease(frame);
                    }
                    SafeRelease(ref);
                }
            }

            // 4. Body frame (6-body skeletons + FloorClipPlane, hardware-synced with depth)
            {
                IBodyFrameReference* ref = nullptr;
                if (SUCCEEDED(multiFrame->get_BodyFrameReference(&ref)) && ref)
                {
                    IBodyFrame* frame = nullptr;
                    if (SUCCEEDED(ref->AcquireFrame(&frame)) && frame)
                    {
                        Vector4 fcp{};
                        if (SUCCEEDED(frame->get_FloorClipPlane(&fcp)))
                        {
                            const float n2 = fcp.x * fcp.x + fcp.y * fcp.y + fcp.z * fcp.z;
                            if (std::isfinite(fcp.x) && std::isfinite(fcp.y) && std::isfinite(fcp.z) &&
                                std::isfinite(fcp.w) && n2 > 0.25f)
                            {
                                localFloorPlane[0] = fcp.x;
                                localFloorPlane[1] = fcp.y;
                                localFloorPlane[2] = fcp.z;
                                localFloorPlane[3] = fcp.w;
                                gotFloorPlane = true;
                            }
                        }

                        IBody* bodies[BODY_COUNT]{};
                        if (SUCCEEDED(frame->GetAndRefreshBodyData(BODY_COUNT, bodies)))
                        {
                            int count = 0;
                            for (int i = 0; i < BODY_COUNT; ++i)
                            {
                                if (bodies[i])
                                {
                                    BOOLEAN tracked = FALSE;
                                    if (SUCCEEDED(bodies[i]->get_IsTracked(&tracked)) && tracked)
                                    {
                                        ++count;
                                        TrackedBodyData& bd = localBodies[i];
                                        bd.tracked = true;
                                        UINT64 tid = 0;
                                        if (SUCCEEDED(bodies[i]->get_TrackingId(&tid)))
                                            bd.trackingId = tid;
                                        HandState lh = HandState_Unknown, rh = HandState_Unknown;
                                        if (SUCCEEDED(bodies[i]->get_HandLeftState(&lh)))
                                            bd.leftHandState = static_cast<uint8_t>(lh);
                                        if (SUCCEEDED(bodies[i]->get_HandRightState(&rh)))
                                            bd.rightHandState = static_cast<uint8_t>(rh);

                                        Joint joints[JointType_Count]{};
                                        if (SUCCEEDED(bodies[i]->GetJoints(JointType_Count, joints)))
                                        {
                                            for (int j = 0; j < JointType_Count; ++j)
                                            {
                                                JointPoint& jp = bd.joints[j];
                                                jp.trackingState = static_cast<uint8_t>(joints[j].TrackingState);
                                                jp.camX = joints[j].Position.X;
                                                jp.camY = joints[j].Position.Y;
                                                jp.camZ = joints[j].Position.Z;

                                                if (joints[j].TrackingState != TrackingState_NotTracked)
                                                {
                                                    DepthSpacePoint dp{};
                                                    if (SUCCEEDED(mapper->MapCameraPointToDepthSpace(joints[j].Position, &dp)) &&
                                                        std::isfinite(dp.X) && std::isfinite(dp.Y))
                                                    {
                                                        jp.depthX = dp.X;
                                                        jp.depthY = dp.Y;
                                                    }
                                                    ColorSpacePoint cp{};
                                                    if (SUCCEEDED(mapper->MapCameraPointToColorSpace(joints[j].Position, &cp)) &&
                                                        std::isfinite(cp.X) && std::isfinite(cp.Y))
                                                    {
                                                        jp.colorX = cp.X;
                                                        jp.colorY = cp.Y;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    SafeRelease(bodies[i]);
                                }
                            }
                            trackedBodies = count;
                        }
                        SafeRelease(frame);
                    }
                    SafeRelease(ref);
                }
            }

            SafeRelease(multiFrame);
        }

        // 5. Coordinate mapping directly into RG32F buffers (HLSL handles isfinite checks on GPU!)
        const bool wantDepthMap = m_needDepthMap.load();
        const bool wantColorMap = m_needColorMap.load();
        if (haveDepth && (gotDepth || wantDepthMap != lastNeedDepthMap || wantColorMap != lastNeedColorMap))
        {
            if (wantDepthMap)
            {
                if (SUCCEEDED(mapper->MapColorFrameToDepthSpace(
                        static_cast<UINT>(kDepthPixels), localDepthForMap.data(),
                        static_cast<UINT>(kColorPixels),
                        reinterpret_cast<DepthSpacePoint*>(localDepthMap.data()))))
                {
                    gotDepthMap = true;
                }
            }
            if (wantColorMap)
            {
                if (SUCCEEDED(mapper->MapDepthFrameToColorSpace(
                        static_cast<UINT>(kDepthPixels), localDepthForMap.data(),
                        static_cast<UINT>(kDepthPixels),
                        reinterpret_cast<ColorSpacePoint*>(localColorMap.data()))))
                {
                    gotColorMap = true;
                }
            }
            lastNeedDepthMap = wantDepthMap;
            lastNeedColorMap = wantColorMap;
        }

        // 5b. Camera-space LUT from SDK (fetched once after depth stream starts)
        if (haveDepth && !haveSdkCameraTable)
        {
            const auto nowTry = std::chrono::steady_clock::now();
            if (nowTry - lastCamTableTry >= std::chrono::seconds(1))
            {
                lastCamTableTry = nowTry;
                UINT32 entryCount = 0;
                PointF* table = nullptr;
                if (SUCCEEDED(mapper->GetDepthFrameToCameraSpaceTable(&entryCount, &table)) &&
                    table && entryCount == static_cast<UINT32>(kDepthPixels))
                {
                    bool finiteOk = false;
                    for (size_t i = 0; i < kDepthPixels; ++i)
                    {
                        const float x = table[i].X;
                        const float y = table[i].Y;
                        const float qnan = std::numeric_limits<float>::quiet_NaN();
                        localCameraTable[i * 2]     = std::isfinite(x) ? x : qnan;
                        localCameraTable[i * 2 + 1] = std::isfinite(y) ? y : qnan;
                        if (std::isfinite(x) && std::isfinite(y) && (std::fabs(x) > 0.01f || std::fabs(y) > 0.01f))
                            finiteOk = true;
                    }
                    CoTaskMemFree(table);
                    if (finiteOk)
                    {
                        haveSdkCameraTable = true;
                        gotCameraTable = true;
                    }
                }
                else if (table)
                {
                    CoTaskMemFree(table);
                }
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - fpsWindowStart).count();
        bool updateFps = false;
        float newDepthFps = 0.0f;
        if (elapsed >= 0.5)
        {
            newDepthFps = static_cast<float>(winDepthCount / elapsed);
            winDepthCount = 0;
            fpsWindowStart = now;
            updateFps = true;
        }

        {
            std::lock_guard<std::mutex> lock(m_depthMutex);
            m_isAvailable = (avail != FALSE);
            if (gotDepth)
            {
                m_depthMm.swap(localDepth);
                ++m_depthSeq;
                ++m_depthFrameCount;
            }
            if (gotIr)
            {
                m_irData.swap(localIr);
                ++m_irSeq;
                ++m_irFrameCount;
            }
            if (gotBodyIndex)
            {
                m_bodyIndex.swap(localBodyIndex);
                ++m_bodyIndexSeq;
                ++m_bodyIndexFrameCount;
            }
            if (gotDepthMap)
            {
                m_depthMapRG32.swap(localDepthMap);
                ++m_depthMapSeq;
            }
            if (gotColorMap)
            {
                m_colorMapRG32.swap(localColorMap);
                ++m_colorMapSeq;
            }
            if (gotCameraTable)
            {
                m_cameraSpaceTableRG32.swap(localCameraTable);
                ++m_cameraTableSeq;
            }
            if (gotFloorPlane)
            {
                for (int i = 0; i < 4; ++i)
                    m_floorClipPlane[i] = localFloorPlane[i];
                m_hasFloorClipPlane = true;
            }
            if (trackedBodies >= 0)
            {
                m_trackedBodies = trackedBodies;
                m_bodies = localBodies;
            }
            if (updateFps)
            {
                m_depthFps = newDepthFps;
            }
        }
        {
            std::lock_guard<std::mutex> lock(m_statusMutex);
            m_statusText = (avail != FALSE) ? "Live" : "Waiting for sensor...";
        }
    }

    if (multiEvent)
        multiReader->UnsubscribeMultiSourceFrameArrived(multiEvent);
}

void KinectCapture::AudioWorkerLoop(void* audioReaderPtr, void* audioBeamPtr)
{
    NameCurrentThread(L"KinectAudio");
    auto* audioReader = static_cast<IAudioBeamFrameReader*>(audioReaderPtr);
    auto* audioBeam = static_cast<IAudioBeam*>(audioBeamPtr);
    if (!audioReader)
        return;

    WAITABLE_HANDLE audioEvent = 0;
    audioReader->SubscribeFrameArrived(&audioEvent);

    uint64_t appliedControlVer = 0;
    AudioBeamSnapshot localAudio{};

    while (m_running.load())
    {
        if (audioEvent)
        {
            const DWORD waitRes = WaitForSingleObject(reinterpret_cast<HANDLE>(audioEvent), 50);
            if (waitRes == WAIT_OBJECT_0)
            {
                IAudioBeamFrameArrivedEventArgs* args = nullptr;
                if (SUCCEEDED(audioReader->GetFrameArrivedEventData(audioEvent, &args)) && args)
                    SafeRelease(args);
                else
                    Sleep(5); // Guard against busy-spin if event handle fails to reset
            }
        }
        else
            Sleep(16);

        if (!m_running.load())
            break;

        if (!m_needAudio.load())
            continue;

        // Apply beam mode / manual steering when requested
        if (audioBeam)
        {
            const uint64_t targetVer = m_audioControlVersion.load();
            if (targetVer != appliedControlVer)
            {
                const bool manual = m_audioManualMode.load();
                audioBeam->put_AudioBeamMode(manual ? AudioBeamMode_Manual : AudioBeamMode_Automatic);
                if (manual)
                {
                    const float angle = std::clamp(m_audioManualAngleRad.load(), -0.8726646f, 0.8726646f);
                    audioBeam->put_BeamAngle(angle);
                }
                appliedControlVer = targetVer;
            }
        }

        bool updated = false;
        IAudioBeamFrameList* frameList = nullptr;
        if (SUCCEEDED(audioReader->AcquireLatestBeamFrames(&frameList)) && frameList)
        {
            IAudioBeamFrame* beamFrame = nullptr;
            if (SUCCEEDED(frameList->OpenAudioBeamFrame(0, &beamFrame)) && beamFrame)
            {
                UINT32 subCount = 0;
                if (SUCCEEDED(beamFrame->get_SubFrameCount(&subCount)))
                {
                    for (UINT32 s = 0; s < subCount; ++s)
                    {
                        IAudioBeamSubFrame* sub = nullptr;
                        if (SUCCEEDED(beamFrame->GetSubFrame(s, &sub)) && sub)
                        {
                            float angle = 0.0f;
                            float conf = 0.0f;
                            AudioBeamMode mode = AudioBeamMode_Automatic;
                            sub->get_BeamAngle(&angle);
                            sub->get_BeamAngleConfidence(&conf);
                            sub->get_AudioBeamMode(&mode);

                            UINT capBytes = 0;
                            BYTE* buf = nullptr;
                            float sumSq = 0.0f;
                            float peak = 0.0f;
                            if (SUCCEEDED(sub->AccessUnderlyingBuffer(&capBytes, &buf)) && buf && capBytes >= sizeof(float))
                            {
                                const size_t sampleCount = static_cast<size_t>(capBytes) / sizeof(float);
                                const float* samples = reinterpret_cast<const float*>(buf);

                                for (size_t i = 0; i < sampleCount; ++i)
                                {
                                    const float v = std::isfinite(samples[i]) ? samples[i] : 0.0f;
                                    sumSq += v * v;
                                    const float av = std::fabs(v);
                                    if (av > peak) peak = av;
                                }
                                const float rms = std::sqrt(sumSq / static_cast<float>(sampleCount));

                                // Shift waveform ring left and append new subframe
                                constexpr size_t W = AudioBeamSnapshot::kWaveformSamples;
                                if (sampleCount >= W)
                                {
                                    std::memcpy(localAudio.waveform.data(), samples + (sampleCount - W), W * sizeof(float));
                                }
                                else
                                {
                                    std::memmove(
                                        localAudio.waveform.data(),
                                        localAudio.waveform.data() + sampleCount,
                                        (W - sampleCount) * sizeof(float));
                                    std::memcpy(
                                        localAudio.waveform.data() + (W - sampleCount),
                                        samples,
                                        sampleCount * sizeof(float));
                                }

                                // Smooth decay meters slightly on quiet frames
                                localAudio.rms = rms;
                                localAudio.peak = peak;
                                localAudio.rmsDb = 20.0f * std::log10(std::max(rms, 1e-5f));
                                localAudio.peakDb = 20.0f * std::log10(std::max(peak, 1e-5f));
                            }

                            localAudio.active = true;
                            localAudio.manualMode = (mode == AudioBeamMode_Manual);
                            localAudio.beamAngleRad = std::isfinite(angle) ? angle : 0.0f;
                            localAudio.beamConfidence = std::isfinite(conf) ? std::clamp(conf, 0.0f, 1.0f) : 0.0f;
                            ++localAudio.frameCount;

                            // Push to polar trail history
                            constexpr size_t H = AudioBeamSnapshot::kHistoryCount;
                            std::memmove(localAudio.angleHistory.data(), localAudio.angleHistory.data() + 1, (H - 1) * sizeof(float));
                            std::memmove(localAudio.confHistory.data(), localAudio.confHistory.data() + 1, (H - 1) * sizeof(float));
                            localAudio.angleHistory[H - 1] = localAudio.beamAngleRad;
                            localAudio.confHistory[H - 1] = localAudio.beamConfidence;

                            updated = true;
                            SafeRelease(sub);
                        }
                    }
                }
                SafeRelease(beamFrame);
            }
            SafeRelease(frameList);
        }

        if (updated)
        {
            std::lock_guard<std::mutex> lock(m_audioMutex);
            m_audio = localAudio;
        }
    }

    if (audioEvent)
        audioReader->UnsubscribeFrameArrived(audioEvent);
}
