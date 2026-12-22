#include "hd_face_tracker.h"
#include "settings.h"

#include <Windows.h>
#include <Kinect.h>
#include <Kinect.Face.h>

#include <algorithm>
#include <cmath>

namespace
{
    using FnCreateSource     = HRESULT(WINAPI*)(IKinectSensor*, IHighDefinitionFaceFrameSource**);
    using FnCreateAlignment  = HRESULT(WINAPI*)(IFaceAlignment**);
    using FnCreateModel      = HRESULT(WINAPI*)(float, UINT32, float*, IFaceModel**);
    using FnGetVertexCount   = HRESULT(WINAPI*)(UINT32*);
    using FnGetTriangleCount = HRESULT(WINAPI*)(UINT32*);
    using FnGetTriangles     = HRESULT(WINAPI*)(UINT32, UINT32*);

    template <typename T>
    void SafeRelease(T*& ptr)
    {
        if (ptr)
        {
            ptr->Release();
            ptr = nullptr;
        }
    }

    constexpr float kRadToDeg = 57.2957795f;

    void QuatToEulerDeg(const Vector4& q, float& yawDeg, float& pitchDeg, float& rollDeg)
    {
        const double x = q.x, y = q.y, z = q.z, w = q.w;
        const double sinp = 2.0 * (w * x - y * z);
        const double pitch = (std::fabs(sinp) >= 1.0)
            ? std::copysign(1.5707963267948966, sinp)
            : std::asin(sinp);
        const double yaw = std::atan2(2.0 * (w * y + z * x), 1.0 - 2.0 * (x * x + y * y));
        const double roll = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (x * x + z * z));
        yawDeg   = static_cast<float>(yaw) * kRadToDeg;
        pitchDeg = static_cast<float>(pitch) * kRadToDeg;
        rollDeg  = static_cast<float>(roll) * kRadToDeg;
    }
}

HdFaceTracker::HdFaceTracker() = default;

HdFaceTracker::~HdFaceTracker()
{
    Shutdown();
}

bool HdFaceTracker::EnsureDllLoaded()
{
    if (m_dllModule)
        return true;
    if (m_loadFailed)
        return false;

    HMODULE mod = nullptr;
    const auto localDll = GetExecutableDir() / L"Kinect20.Face.dll";
    if (std::filesystem::exists(localDll))
        mod = LoadLibraryExW(localDll.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);

    if (!mod)
    {
        const wchar_t* sdkDll = L"C:\\Program Files\\Microsoft SDKs\\Kinect\\v2.0_1409\\Redist\\Face\\x64\\Kinect20.Face.dll";
        mod = LoadLibraryExW(sdkDll, nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    }

    if (!mod)
    {
        m_loadFailed = true;
        m_snapshot.statusText = "Kinect20.Face.dll not found";
        return false;
    }

    m_fnCreateSource     = reinterpret_cast<void*>(GetProcAddress(mod, "CreateHighDefinitionFaceFrameSource"));
    m_fnCreateAlignment  = reinterpret_cast<void*>(GetProcAddress(mod, "CreateFaceAlignment"));
    m_fnCreateModel      = reinterpret_cast<void*>(GetProcAddress(mod, "CreateFaceModel"));
    m_fnGetVertexCount   = reinterpret_cast<void*>(GetProcAddress(mod, "GetFaceModelVertexCount"));
    m_fnGetTriangleCount = reinterpret_cast<void*>(GetProcAddress(mod, "GetFaceModelTriangleCount"));
    m_fnGetTriangles     = reinterpret_cast<void*>(GetProcAddress(mod, "GetFaceModelTriangles"));

    if (!m_fnCreateSource || !m_fnCreateAlignment || !m_fnCreateModel ||
        !m_fnGetVertexCount || !m_fnGetTriangleCount || !m_fnGetTriangles)
    {
        FreeLibrary(mod);
        m_loadFailed = true;
        m_snapshot.statusText = "Kinect20.Face.dll missing exports";
        return false;
    }

    auto fnVC = reinterpret_cast<FnGetVertexCount>(m_fnGetVertexCount);
    auto fnTC = reinterpret_cast<FnGetTriangleCount>(m_fnGetTriangleCount);
    auto fnTri = reinterpret_cast<FnGetTriangles>(m_fnGetTriangles);

    UINT32 vc = 0, tc = 0;
    if (FAILED(fnVC(&vc)) || FAILED(fnTC(&tc)) || vc == 0 || tc == 0)
    {
        FreeLibrary(mod);
        m_loadFailed = true;
        m_snapshot.statusText = "Failed to query HD Face model topology";
        return false;
    }

    std::vector<UINT32> tri(static_cast<size_t>(tc) * 3, 0);
    if (FAILED(fnTri(static_cast<UINT32>(tri.size()), tri.data())))
    {
        FreeLibrary(mod);
        m_loadFailed = true;
        m_snapshot.statusText = "Failed to read HD Face triangles";
        return false;
    }

    m_dllModule = mod;
    m_vertexCount = vc;
    m_triangleCount = tc;
    m_triangleIndices.assign(tri.begin(), tri.end());
    m_snapshot.dllLoaded = true;
    m_snapshot.triangleIndices = m_triangleIndices;
    m_snapshot.statusText = "Loaded (waiting for tracked body)";
    return true;
}

bool HdFaceTracker::EnsureSession(void* rawSensorPtr)
{
    if (!rawSensorPtr)
        return false;
    if (m_faceSource && m_faceReader && m_faceAlignment && m_faceModel && m_boundSensor == rawSensorPtr)
        return true;

    ReleaseSession();

    auto* sensor = static_cast<IKinectSensor*>(rawSensorPtr);
    auto fnCreateSource    = reinterpret_cast<FnCreateSource>(m_fnCreateSource);
    auto fnCreateAlignment = reinterpret_cast<FnCreateAlignment>(m_fnCreateAlignment);
    auto fnCreateModel     = reinterpret_cast<FnCreateModel>(m_fnCreateModel);

    IHighDefinitionFaceFrameSource* source = nullptr;
    if (FAILED(fnCreateSource(sensor, &source)) || !source)
    {
        m_snapshot.statusText = "CreateHighDefinitionFaceFrameSource failed";
        return false;
    }

    IHighDefinitionFaceFrameReader* reader = nullptr;
    if (FAILED(source->OpenReader(&reader)) || !reader)
    {
        SafeRelease(source);
        m_snapshot.statusText = "HD Face OpenReader failed";
        return false;
    }

    IFaceAlignment* alignment = nullptr;
    if (FAILED(fnCreateAlignment(&alignment)) || !alignment)
    {
        SafeRelease(reader);
        SafeRelease(source);
        m_snapshot.statusText = "CreateFaceAlignment failed";
        return false;
    }

    float zeroDeforms[FaceShapeDeformations_Count]{};
    IFaceModel* model = nullptr;
    if (FAILED(fnCreateModel(1.0f, FaceShapeDeformations_Count, zeroDeforms, &model)) || !model)
    {
        SafeRelease(alignment);
        SafeRelease(reader);
        SafeRelease(source);
        m_snapshot.statusText = "CreateFaceModel failed";
        return false;
    }

    m_boundSensor = rawSensorPtr;
    m_faceSource = source;
    m_faceReader = reader;
    m_faceAlignment = alignment;
    m_faceModel = model;
    m_snapshot.active = true;
    m_snapshot.statusText = "Active (searching for face)";
    return true;
}

void HdFaceTracker::ReleaseSession()
{
    auto* model = static_cast<IFaceModel*>(m_faceModel);
    auto* alignment = static_cast<IFaceAlignment*>(m_faceAlignment);
    auto* reader = static_cast<IHighDefinitionFaceFrameReader*>(m_faceReader);
    auto* source = static_cast<IHighDefinitionFaceFrameSource*>(m_faceSource);

    SafeRelease(model);
    SafeRelease(alignment);
    SafeRelease(reader);
    SafeRelease(source);

    m_faceModel = nullptr;
    m_faceAlignment = nullptr;
    m_faceReader = nullptr;
    m_faceSource = nullptr;
    m_boundSensor = nullptr;

    m_snapshot.active = false;
    m_snapshot.faceTracked = false;
    m_snapshot.trackingId = 0;
    m_snapshot.verticesXYZ.clear();
}

void HdFaceTracker::Shutdown()
{
    ReleaseSession();
    if (m_dllModule)
    {
        FreeLibrary(static_cast<HMODULE>(m_dllModule));
        m_dllModule = nullptr;
    }
    m_fnCreateSource = nullptr;
    m_fnCreateAlignment = nullptr;
    m_fnCreateModel = nullptr;
    m_fnGetVertexCount = nullptr;
    m_fnGetTriangleCount = nullptr;
    m_fnGetTriangles = nullptr;
    m_snapshot.dllLoaded = false;
    m_snapshot.statusText = "Disabled (not loaded)";
}

void HdFaceTracker::Update(bool enabled, void* rawSensorPtr, const std::array<TrackedBodyData, 6>& bodies)
{
    if (!enabled)
    {
        if (m_faceSource)
            ReleaseSession();
        m_snapshot.statusText = m_dllModule ? "Disabled (DLL resident)" : "Disabled (not loaded)";
        return;
    }

    if (!rawSensorPtr)
    {
        if (m_faceSource)
            ReleaseSession();
        m_snapshot.statusText = "Waiting for Kinect sensor...";
        return;
    }

    if (!EnsureDllLoaded())
        return;
    if (!EnsureSession(rawSensorPtr))
        return;

    auto* source = static_cast<IHighDefinitionFaceFrameSource*>(m_faceSource);
    auto* reader = static_cast<IHighDefinitionFaceFrameReader*>(m_faceReader);
    auto* alignment = static_cast<IFaceAlignment*>(m_faceAlignment);
    auto* model = static_cast<IFaceModel*>(m_faceModel);

    // Ensure tracking ID points to the closest tracked body if current ID is invalid
    BOOLEAN validId = FALSE;
    source->get_IsTrackingIdValid(&validId);
    if (!validId)
    {
        uint64_t bestId = 0;
        float bestZ = 1e9f;
        for (const auto& b : bodies)
        {
            if (!b.tracked || b.trackingId == 0)
                continue;
            const auto& head = b.joints[3]; // JointType_Head
            const float z = (head.trackingState != 0 && head.camZ > 0.1f) ? head.camZ : b.joints[0].camZ;
            if (z > 0.1f && z < bestZ)
            {
                bestZ = z;
                bestId = b.trackingId;
            }
        }
        if (bestId != 0)
        {
            source->put_TrackingId(bestId);
            m_snapshot.trackingId = bestId;
        }
        else
        {
            m_snapshot.faceTracked = false;
            m_snapshot.statusText = "Waiting for tracked body...";
            return;
        }
    }

    IHighDefinitionFaceFrame* frame = nullptr;
    if (SUCCEEDED(reader->AcquireLatestFrame(&frame)) && frame)
    {
        BOOLEAN tracked = FALSE;
        if (SUCCEEDED(frame->get_IsFaceTracked(&tracked)) && tracked)
        {
            if (SUCCEEDED(frame->GetAndRefreshFaceAlignmentResult(alignment)))
            {
                CameraSpacePoint pivot{};
                if (SUCCEEDED(alignment->get_HeadPivotPoint(&pivot)))
                {
                    m_snapshot.headPivot[0] = pivot.X;
                    m_snapshot.headPivot[1] = pivot.Y;
                    m_snapshot.headPivot[2] = pivot.Z;
                }
                Vector4 ori{};
                if (SUCCEEDED(alignment->get_FaceOrientation(&ori)))
                {
                    m_snapshot.orientationQuat[0] = ori.x;
                    m_snapshot.orientationQuat[1] = ori.y;
                    m_snapshot.orientationQuat[2] = ori.z;
                    m_snapshot.orientationQuat[3] = ori.w;
                    QuatToEulerDeg(ori, m_snapshot.yawDeg, m_snapshot.pitchDeg, m_snapshot.rollDeg);
                }
                float aus[FaceShapeAnimations_Count]{};
                if (SUCCEEDED(alignment->GetAnimationUnits(FaceShapeAnimations_Count, aus)))
                {
                    m_snapshot.jawOpen        = std::clamp(aus[FaceShapeAnimations_JawOpen], 0.0f, 1.0f);
                    m_snapshot.mouthSmile     = std::clamp(0.5f * (aus[FaceShapeAnimations_LipCornerPullerLeft] + aus[FaceShapeAnimations_LipCornerPullerRight]), 0.0f, 1.0f);
                    m_snapshot.leftEyeClosed  = std::clamp(aus[FaceShapeAnimations_LefteyeClosed], 0.0f, 1.0f);
                    m_snapshot.rightEyeClosed = std::clamp(aus[FaceShapeAnimations_RighteyeClosed], 0.0f, 1.0f);
                }

                std::vector<CameraSpacePoint> verts(m_vertexCount);
                if (SUCCEEDED(model->CalculateVerticesForAlignment(alignment, m_vertexCount, verts.data())))
                {
                    m_snapshot.verticesXYZ.resize(static_cast<size_t>(m_vertexCount) * 3);
                    for (uint32_t i = 0; i < m_vertexCount; ++i)
                    {
                        m_snapshot.verticesXYZ[i * 3 + 0] = verts[i].X;
                        m_snapshot.verticesXYZ[i * 3 + 1] = verts[i].Y;
                        m_snapshot.verticesXYZ[i * 3 + 2] = verts[i].Z;
                    }
                    m_snapshot.faceTracked = true;
                    m_snapshot.statusText = "Tracking HD Face (1347 verts)";
                }
            }
        }
        else
        {
            m_snapshot.faceTracked = false;
            m_snapshot.statusText = "Body locked — searching for face...";
        }
        SafeRelease(frame);
    }
}
