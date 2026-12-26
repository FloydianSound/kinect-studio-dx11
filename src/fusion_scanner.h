#pragma once

#include "kinect_capture.h"
#include "settings.h"

#include <d3d11.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

struct FusionSnapshot
{
    bool     dllLoaded = false;
    bool     volumeActive = false;
    bool     paused = false;
    bool     trackingOk = false;
    bool     exportInProgress = false;
    uint32_t framesIntegrated = 0;
    uint32_t consecutiveTrackFailures = 0;
    float    alignmentEnergy = 0.0f;
    uint32_t previewWidth = 512;
    uint32_t previewHeight = 424;

    std::string deviceText = "Not loaded";
    std::string statusText = "Idle (Kinect20.Fusion.dll not loaded)";
    std::string lastExportPath;
    uint32_t    lastExportVerts = 0;
    uint32_t    lastExportTris = 0;
};

class FusionScanner
{
public:
    FusionScanner();
    ~FusionScanner();

    // Lazy-loads Kinect20.Fusion.dll and creates the TSDF reconstruction volume.
    bool Start(bool useGpuAmp, float voxelsPerMeter, uint32_t voxelCount, float minDepthM, float maxDepthM);

    // Stops and releases the active TSDF volume (keeps DLL loaded for fast restart).
    void Stop();

    // Resets the TSDF volume and camera pose back to identity.
    bool Reset();

    void SetPaused(bool paused);
    bool IsActive() const { return m_snapshot.volumeActive; }

    // Polls background export thread completion and refreshes snapshot status.
    void PollExport();

    // Integrates new depth frames and refreshes the shaded preview SRV.
    void Update(
        ID3D11Device* device,
        ID3D11DeviceContext* ctx,
        const KinectFrameSnapshot& snap,
        const AppSettings& settings);

    // Extracts mesh on main thread (COM-safe) and writes ASCII .ply / .obj asynchronously on a worker thread.
    bool ExportPly(const std::filesystem::path& path);
    bool ExportObj(const std::filesystem::path& path);

    // Releases all COM/Fusion resources and unloads Kinect20.Fusion.dll.
    void Shutdown();

    ID3D11ShaderResourceView* GetPreviewSRV() const { return m_previewSrv; }
    const FusionSnapshot& GetSnapshot() const { return m_snapshot; }

private:
    bool EnsureDllLoaded();
    bool EnsurePreviewTexture(ID3D11Device* device, uint32_t w, uint32_t h);
    void ReleaseFrames();
    void ReleaseVolume();
    void ReleasePreviewTexture();
    bool UpdatePreviewImage(ID3D11Device* device, ID3D11DeviceContext* ctx);
    bool StartAsyncExport(const std::filesystem::path& path, bool isObj);
    void JoinExportThread();

    void* m_dllModule = nullptr;
    void* m_fnGetDeviceInfo = nullptr;
    void* m_fnCreateReconstruction = nullptr;
    void* m_fnCreateImageFrame = nullptr;
    void* m_fnReleaseImageFrame = nullptr;
    void* m_fnShadePointCloud = nullptr;
    bool  m_loadFailed = false;

    void* m_recon = nullptr;            // INuiFusionReconstruction*
    void* m_depthFloatFrame = nullptr;  // NUI_FUSION_IMAGE_FRAME*
    void* m_pointCloudFrame = nullptr;  // NUI_FUSION_IMAGE_FRAME*
    void* m_shadedFrame = nullptr;      // NUI_FUSION_IMAGE_FRAME*

    // Stored as 16 floats (Matrix4) in header so callers don't pull in Fusion headers.
    float    m_worldToCamera[16] = {
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };

    uint64_t m_lastDepthFrameCount = 0;
    bool     m_hasFirstFrame = false;

    ID3D11Texture2D*          m_previewTex = nullptr;
    ID3D11ShaderResourceView* m_previewSrv = nullptr;
    uint32_t                  m_previewW = 0;
    uint32_t                  m_previewH = 0;

    // Async disk export state
    std::thread       m_exportThread;
    std::atomic<bool> m_exportInProgress{ false };
    std::atomic<bool> m_exportDone{ false };
    std::mutex        m_exportMutex;
    bool              m_exportOk = false;
    std::string       m_exportStatus;
    std::string       m_exportPath;
    uint32_t          m_exportVerts = 0;
    uint32_t          m_exportTris = 0;

    FusionSnapshot m_snapshot{};
};
