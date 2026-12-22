#pragma once

#include "kinect_capture.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

struct HdFaceSnapshot
{
    bool     dllLoaded = false;
    bool     active = false;
    bool     faceTracked = false;
    uint64_t trackingId = 0;

    float headPivot[3] = { 0.0f, 0.0f, 0.0f };
    float orientationQuat[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    float yawDeg = 0.0f;
    float pitchDeg = 0.0f;
    float rollDeg = 0.0f;

    float jawOpen = 0.0f;
    float mouthSmile = 0.0f;
    float leftEyeClosed = 0.0f;
    float rightEyeClosed = 0.0f;

    std::vector<float>    verticesXYZ;     // vertexCount * 3 (camera-space meters)
    std::vector<uint32_t> triangleIndices; // triangleCount * 3
    std::string statusText = "Disabled (not loaded)";
};

class HdFaceTracker
{
public:
    HdFaceTracker();
    ~HdFaceTracker();

    // Lazy-loads Kinect20.Face.dll only when enabled == true.
    void Update(bool enabled, void* rawSensorPtr, const std::array<TrackedBodyData, 6>& bodies);

    // MUST be called before KinectCapture::Disconnect() so COM refs release before sensor Close().
    void Shutdown();

    const HdFaceSnapshot& GetSnapshot() const { return m_snapshot; }

private:
    bool EnsureDllLoaded();
    bool EnsureSession(void* rawSensorPtr);
    void ReleaseSession();

    void* m_dllModule = nullptr;
    void* m_fnCreateSource = nullptr;
    void* m_fnCreateAlignment = nullptr;
    void* m_fnCreateModel = nullptr;
    void* m_fnGetVertexCount = nullptr;
    void* m_fnGetTriangleCount = nullptr;
    void* m_fnGetTriangles = nullptr;

    void* m_boundSensor = nullptr;
    void* m_faceSource = nullptr;
    void* m_faceReader = nullptr;
    void* m_faceAlignment = nullptr;
    void* m_faceModel = nullptr;

    uint32_t m_vertexCount = 0;
    uint32_t m_triangleCount = 0;
    std::vector<uint32_t> m_triangleIndices;
    bool m_loadFailed = false;

    HdFaceSnapshot m_snapshot{};
};
