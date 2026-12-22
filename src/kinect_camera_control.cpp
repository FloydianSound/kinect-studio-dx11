#include "kinect_camera_control.h"

#include <Windows.h>
#include <initguid.h>
#include <NuiSensorLib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <cwchar>

namespace
{
    std::atomic_uint32_t g_sequenceId{1};

    uint32_t FloatToBits(float f)
    {
        uint32_t u = 0;
        std::memcpy(&u, &f, sizeof(u));
        return u;
    }

    struct CommandBatch
    {
        std::array<uint8_t, NUISENSOR_MAX_USB_COMMAND_SIZE> cmdBuf{};
        std::array<uint8_t, NUISENSOR_MAX_USB_COMMAND_SIZE> replyBuf{};

        CommandBatch()
        {
            auto* s = reinterpret_cast<NUISENSOR_RGB_CHANGE_STREAM_SETTING*>(cmdBuf.data());
            s->NumCommands = 0;
            s->SequenceId = 0;
        }

        void Reset()
        {
            auto* s = reinterpret_cast<NUISENSOR_RGB_CHANGE_STREAM_SETTING*>(cmdBuf.data());
            s->NumCommands = 0;
        }

        void Add(NUISENSOR_RGB_COMMAND_TYPE cmd, uint32_t arg)
        {
            auto* s = reinterpret_cast<NUISENSOR_RGB_CHANGE_STREAM_SETTING*>(cmdBuf.data());
            if (s->NumCommands >= NUISENSOR_RGB_CHANGE_SETTING_MAX_NUM_CMD)
                return;
            s->Commands[s->NumCommands].Cmd = cmd;
            s->Commands[s->NumCommands].Arg = arg;
            ++s->NumCommands;
        }

        void AddFloat(NUISENSOR_RGB_COMMAND_TYPE cmd, float arg)
        {
            Add(cmd, FloatToBits(arg));
        }

        bool Execute(NUISENSOR_HANDLE handle)
        {
            auto* s = reinterpret_cast<NUISENSOR_RGB_CHANGE_STREAM_SETTING*>(cmdBuf.data());
            if (!handle || s->NumCommands == 0)
                return false;

            auto* r = reinterpret_cast<NUISENSOR_RGB_CHANGE_STREAM_SETTING_REPLY*>(replyBuf.data());
            s->SequenceId = g_sequenceId.fetch_add(1);
            r->NumStatus = s->NumCommands;
            r->CommandListStatus = 0;

            const DWORD settingsSize = static_cast<DWORD>(
                sizeof(*s) + sizeof(s->Commands) * (s->NumCommands - 1));
            const DWORD replySize = static_cast<DWORD>(
                sizeof(*r) + sizeof(r->Status) * (r->NumStatus - 1));

            std::array<uint8_t, NUISENSOR_SEND_SCRATCH_SPACE_REQUIRED> scratch{};
            HANDLE evt = CreateEventW(nullptr, FALSE, FALSE, nullptr);
            if (!evt)
                return false;

            OVERLAPPED ov{};
            ov.hEvent = evt;

            BOOL ok = NuiSensor_ColorChangeCameraSettings(
                handle,
                scratch.data(),
                static_cast<DWORD>(scratch.size()),
                s,
                settingsSize,
                r,
                replySize,
                &ov);

            if (!ok && GetLastError() == ERROR_IO_PENDING)
            {
                DWORD transferred = 0;
                ok = GetOverlappedResult(handle, &ov, &transferred, TRUE);
            }

            CloseHandle(evt);
            return ok != FALSE;
        }
    };
}

KinectCameraControl::~KinectCameraControl()
{
    Close(true);
}

bool KinectCameraControl::Open(const wchar_t* uniqueKinectId)
{
    Close(false);
    m_lastError.clear();

    std::array<NUISENSOR_DEVICE_INFO, 16> devices{};
    ULONG count = NuiSensor_FindAllDevices(devices.data(), static_cast<ULONG>(devices.size()));
    if (count == 0)
    {
        m_lastError = "No NuiSensor device found";
        return false;
    }

    NUISENSOR_HANDLE chosen = nullptr;

    if (count > 1 && uniqueKinectId && uniqueKinectId[0] != L'\0')
    {
        const size_t idLen = std::wcslen(uniqueKinectId);
        for (ULONG i = 0; i < count; ++i)
        {
            NUISENSOR_HANDLE candidate = nullptr;
            if (!NuiSensor_InitializeEx(&candidate, devices[i].DevicePath) || !candidate)
                continue;

            NUISENSOR_SERIAL_NUMBER serial{};
            if (NuiSensor_GetSerialNumber(candidate, &serial))
            {
                const size_t cmpBytes = std::min(sizeof(serial.Data), idLen * sizeof(wchar_t));
                if (std::memcmp(serial.Data, uniqueKinectId, cmpBytes) == 0)
                {
                    chosen = candidate;
                    break;
                }
            }
            NuiSensor_Shutdown(candidate);
        }
    }

    if (!chosen)
    {
        NUISENSOR_HANDLE candidate = nullptr;
        if (NuiSensor_InitializeEx(&candidate, devices[0].DevicePath) && candidate)
        {
            chosen = candidate;
        }
    }

    if (!chosen)
    {
        m_lastError = "NuiSensor_InitializeEx failed";
        return false;
    }

    m_handle = chosen;
    m_locked30Fps = false;
    m_lastAppliedMode = HardwareExposureMode::FullyAuto;
    return true;
}

void KinectCameraControl::Close(bool resetToAuto)
{
    if (!m_handle)
        return;

    auto handle = static_cast<NUISENSOR_HANDLE>(m_handle);
    if (resetToAuto)
    {
        CommandBatch batch;
        batch.Add(NUISENSOR_RGB_COMMAND_SET_ACS, 0);
        batch.Add(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_MODE, 0); // Fully Auto
        batch.Add(NUISENSOR_RGB_COMMAND_SET_WHITE_BALANCE_MODE, 1); // Auto
        batch.Execute(handle);
    }

    NuiSensor_Shutdown(handle);
    m_handle = nullptr;
    m_locked30Fps = false;
    m_lastAppliedMode = HardwareExposureMode::FullyAuto;
}

bool KinectCameraControl::ApplySettings(const CameraControlSettings& cfg)
{
    if (!m_handle)
        return false;

    auto handle = static_cast<NUISENSOR_HANDLE>(m_handle);
    bool allOk = true;

    // 1. Powerline anti-flicker frequency
    {
        CommandBatch batch;
        batch.Add(NUISENSOR_RGB_COMMAND_SET_FLICKER_FREE_FREQUENCY, (cfg.powerlineHz == 50) ? 50u : 60u);
        allOk = batch.Execute(handle) && allOk;
    }

    // 2. Exposure mode & parameters
    if (cfg.exposureMode == HardwareExposureMode::FullyAuto)
    {
        CommandBatch batch;
        batch.Add(NUISENSOR_RGB_COMMAND_SET_ACS, 0);
        batch.Add(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_MODE, 0); // 0 = FullyAuto
        batch.AddFloat(
            NUISENSOR_RGB_COMMAND_SET_EXPOSURE_COMPENSATION,
            std::clamp(cfg.exposureCompensation, -2.0f, 2.0f));
        allOk = batch.Execute(handle) && allOk;
        m_locked30Fps = false;
        m_lastAppliedMode = HardwareExposureMode::FullyAuto;
    }
    else if (cfg.exposureMode == HardwareExposureMode::SemiAuto)
    {
        const float clampedVal = std::clamp(cfg.semiAutoExposure, 1.0f, 100.0f);
        // MixedRealityCompanionKit / obs-kinect mapping: 640 * val / 100 (25.0 -> 160.0 -> ~16 ms, 30 FPS lock)
        const float hwArg = 640.0f * clampedVal / 100.0f;

        CommandBatch batch;
        batch.Add(NUISENSOR_RGB_COMMAND_SET_ACS, 0);
        batch.Add(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_MODE, 3); // 3 = SemiAuto
        batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_TIME_MS, hwArg);
        allOk = batch.Execute(handle) && allOk;
        m_locked30Fps = (clampedVal <= 52.0f);
        m_lastAppliedMode = HardwareExposureMode::SemiAuto;
    }
    else // Manual
    {
        const float integrationMs = std::clamp(cfg.manualIntegrationMs, 1.0f, 100.0f);
        // If switching into Manual with <= 33.5 ms integration while not already locked to 30 FPS,
        // kick SemiAuto at 25.0 (160.0) first so firmware drops frame interval from 66.7 ms to 33.3 ms.
        if (integrationMs <= 33.5f && !m_locked30Fps)
        {
            CommandBatch kick;
            kick.Add(NUISENSOR_RGB_COMMAND_SET_ACS, 0);
            kick.Add(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_MODE, 3);
            kick.AddFloat(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_TIME_MS, 160.0f);
            kick.Execute(handle);
            Sleep(60);
            m_locked30Fps = true;
        }

        CommandBatch batch;
        batch.Add(NUISENSOR_RGB_COMMAND_SET_ACS, 0);
        batch.Add(NUISENSOR_RGB_COMMAND_SET_EXPOSURE_MODE, 4); // 4 = Manual
        batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_INTEGRATION_TIME, integrationMs);
        batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_ANALOG_GAIN, std::clamp(cfg.manualAnalogGain, 1.0f, 8.0f));
        batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_DIGITAL_GAIN, std::clamp(cfg.manualDigitalGain, 1.0f, 4.0f));
        allOk = batch.Execute(handle) && allOk;
        m_lastAppliedMode = HardwareExposureMode::Manual;
    }

    // 3. White balance
    {
        CommandBatch batch;
        if (cfg.whiteBalanceMode == HardwareWhiteBalanceMode::Auto)
        {
            batch.Add(NUISENSOR_RGB_COMMAND_SET_WHITE_BALANCE_MODE, 1); // 1 = Auto
        }
        else
        {
            batch.Add(NUISENSOR_RGB_COMMAND_SET_WHITE_BALANCE_MODE, 3); // 3 = Manual
            batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_RED_CHANNEL_GAIN, std::clamp(cfg.redGain, 1.0f, 4.0f));
            batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_GREEN_CHANNEL_GAIN, std::clamp(cfg.greenGain, 1.0f, 4.0f));
            batch.AddFloat(NUISENSOR_RGB_COMMAND_SET_BLUE_CHANNEL_GAIN, std::clamp(cfg.blueGain, 1.0f, 4.0f));
        }
        allOk = batch.Execute(handle) && allOk;
    }

    if (!allOk)
        m_lastError = "One or more NuiSensorLib camera commands failed";
    else
        m_lastError.clear();

    return allOk;
}
