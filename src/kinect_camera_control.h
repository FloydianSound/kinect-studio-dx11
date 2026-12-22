#pragma once

#include "settings.h"

#include <string>

class KinectCameraControl
{
public:
    KinectCameraControl() = default;
    ~KinectCameraControl();

    KinectCameraControl(const KinectCameraControl&) = delete;
    KinectCameraControl& operator=(const KinectCameraControl&) = delete;

    // Optionally pass the Kinect v2 unique ID string to match when multiple sensors are attached.
    bool Open(const wchar_t* uniqueKinectId = nullptr);
    void Close(bool resetToAuto = true);
    bool IsOpen() const { return m_handle != nullptr; }

    bool ApplySettings(const CameraControlSettings& cfg);
    const std::string& GetLastError() const { return m_lastError; }

private:
    void* m_handle = nullptr; // NUISENSOR_HANDLE (isolated from header)
    bool m_locked30Fps = false;
    HardwareExposureMode m_lastAppliedMode = HardwareExposureMode::FullyAuto;
    std::string m_lastError;
};
