#include "fusion_scanner.h"

#include <Windows.h>

// Define FUSIONAPI without __declspec(dllimport) so we resolve symbols dynamically
// via LoadLibraryExW + GetProcAddress without linking Kinect20.Fusion.lib.
#define FUSIONAPI WINAPI
#include <NuiKinectFusionApi.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

namespace
{
    using FnGetDeviceInfo = HRESULT(WINAPI*)(
        NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE,
        INT,
        PWSTR,
        UINT,
        PWSTR,
        UINT,
        UINT*);

    using FnCreateReconstruction = HRESULT(WINAPI*)(
        const NUI_FUSION_RECONSTRUCTION_PARAMETERS*,
        NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE,
        INT,
        const Matrix4*,
        INuiFusionReconstruction**);

    using FnCreateImageFrame = HRESULT(WINAPI*)(
        NUI_FUSION_IMAGE_TYPE,
        UINT,
        UINT,
        const NUI_FUSION_CAMERA_PARAMETERS*,
        NUI_FUSION_IMAGE_FRAME**);

    using FnReleaseImageFrame = HRESULT(WINAPI*)(NUI_FUSION_IMAGE_FRAME*);

    using FnShadePointCloud = HRESULT(WINAPI*)(
        const NUI_FUSION_IMAGE_FRAME*,
        const Matrix4*,
        const Matrix4*,
        const NUI_FUSION_IMAGE_FRAME*,
        const NUI_FUSION_IMAGE_FRAME*);

    Matrix4 MakeIdentityMatrix4()
    {
        Matrix4 m{};
        m.M11 = 1.0f;
        m.M22 = 1.0f;
        m.M33 = 1.0f;
        m.M44 = 1.0f;
        return m;
    }

    template <typename T>
    void SafeRelease(T*& ptr)
    {
        if (ptr)
        {
            ptr->Release();
            ptr = nullptr;
        }
    }

    std::string WideToUtf8(const wchar_t* wide)
    {
        if (!wide || !*wide)
            return {};
        const int len = WideCharToMultiByte(CP_UTF8, 0, wide, -1, nullptr, 0, nullptr, nullptr);
        if (len <= 1)
            return {};
        std::string out(static_cast<size_t>(len - 1), '\0');
        WideCharToMultiByte(CP_UTF8, 0, wide, -1, out.data(), len, nullptr, nullptr);
        return out;
    }

    constexpr UINT kFusionWidth = 512;
    constexpr UINT kFusionHeight = 424;
}

FusionScanner::FusionScanner() = default;

FusionScanner::~FusionScanner()
{
    Shutdown();
}

bool FusionScanner::EnsureDllLoaded()
{
    if (m_dllModule)
        return true;
    if (m_loadFailed)
        return false;

    HMODULE mod = nullptr;
    const auto localDll = GetExecutableDir() / L"Kinect20.Fusion.dll";
    if (std::filesystem::exists(localDll))
        mod = LoadLibraryExW(localDll.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);

    if (!mod)
    {
        const wchar_t* sdkDll = L"C:\\Program Files\\Microsoft SDKs\\Kinect\\v2.0_1409\\Redist\\Fusion\\x64\\Kinect20.Fusion.dll";
        mod = LoadLibraryExW(sdkDll, nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    }

    if (!mod)
    {
        m_loadFailed = true;
        m_snapshot.statusText = "Kinect20.Fusion.dll not found";
        return false;
    }

    m_fnGetDeviceInfo        = reinterpret_cast<void*>(GetProcAddress(mod, "NuiFusionGetDeviceInfo"));
    m_fnCreateReconstruction = reinterpret_cast<void*>(GetProcAddress(mod, "NuiFusionCreateReconstruction"));
    m_fnCreateImageFrame     = reinterpret_cast<void*>(GetProcAddress(mod, "NuiFusionCreateImageFrame"));
    m_fnReleaseImageFrame    = reinterpret_cast<void*>(GetProcAddress(mod, "NuiFusionReleaseImageFrame"));
    m_fnShadePointCloud      = reinterpret_cast<void*>(GetProcAddress(mod, "NuiFusionShadePointCloud"));

    if (!m_fnGetDeviceInfo || !m_fnCreateReconstruction ||
        !m_fnCreateImageFrame || !m_fnReleaseImageFrame || !m_fnShadePointCloud)
    {
        FreeLibrary(mod);
        m_loadFailed = true;
        m_snapshot.statusText = "Kinect20.Fusion.dll missing required exports";
        return false;
    }

    m_dllModule = mod;
    m_snapshot.dllLoaded = true;
    m_snapshot.statusText = "DLL loaded (ready)";
    return true;
}

bool FusionScanner::Start(bool useGpuAmp, float voxelsPerMeter, uint32_t voxelCount, float minDepthM, float maxDepthM)
{
    (void)minDepthM;
    (void)maxDepthM;

    if (!EnsureDllLoaded())
        return false;

    ReleaseVolume();
    ReleaseFrames();

    // Ensure voxelCount is a multiple of 32 and sane.
    voxelCount = std::clamp(voxelCount, 128u, 512u);
    voxelCount = (voxelCount / 32u) * 32u;
    voxelsPerMeter = std::clamp(voxelsPerMeter, 32.0f, 512.0f);

    NUI_FUSION_RECONSTRUCTION_PARAMETERS params{};
    params.voxelsPerMeter = voxelsPerMeter;
    params.voxelCountX = voxelCount;
    params.voxelCountY = voxelCount;
    params.voxelCountZ = voxelCount;

    const auto fnGetInfo = reinterpret_cast<FnGetDeviceInfo>(m_fnGetDeviceInfo);
    const auto fnCreate = reinterpret_cast<FnCreateReconstruction>(m_fnCreateReconstruction);
    const auto fnCreateFrame = reinterpret_cast<FnCreateImageFrame>(m_fnCreateImageFrame);

    NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE procType = useGpuAmp
        ? NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE_AMP
        : NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE_CPU;

    Matrix4 identity = MakeIdentityMatrix4();
    INuiFusionReconstruction* recon = nullptr;
    HRESULT hr = fnCreate(&params, procType, -1, &identity, &recon);
    if (FAILED(hr) && useGpuAmp)
    {
        // Graceful fallback to CPU if GPU AMP fails.
        procType = NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE_CPU;
        hr = fnCreate(&params, procType, -1, &identity, &recon);
    }

    if (FAILED(hr) || !recon)
    {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "NuiFusionCreateReconstruction failed (0x%08X)", static_cast<unsigned>(hr));
        m_snapshot.statusText = buf;
        return false;
    }

    wchar_t desc[260] = {};
    UINT memKb = 0;
    if (SUCCEEDED(fnGetInfo(procType, -1, desc, 260, nullptr, 0, &memKb)))
    {
        char devBuf[320];
        std::snprintf(devBuf, sizeof(devBuf), "%s: %s (%u MB)",
            (procType == NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE_AMP) ? "GPU AMP" : "CPU",
            WideToUtf8(desc).c_str(),
            memKb / 1024u);
        m_snapshot.deviceText = devBuf;
    }
    else
    {
        m_snapshot.deviceText = (procType == NUI_FUSION_RECONSTRUCTION_PROCESSOR_TYPE_AMP) ? "GPU AMP" : "CPU";
    }

    NUI_FUSION_IMAGE_FRAME* depthFloat = nullptr;
    NUI_FUSION_IMAGE_FRAME* pointCloud = nullptr;
    NUI_FUSION_IMAGE_FRAME* shaded = nullptr;

    hr = fnCreateFrame(NUI_FUSION_IMAGE_TYPE_FLOAT, kFusionWidth, kFusionHeight, nullptr, &depthFloat);
    if (SUCCEEDED(hr))
        hr = fnCreateFrame(NUI_FUSION_IMAGE_TYPE_POINT_CLOUD, kFusionWidth, kFusionHeight, nullptr, &pointCloud);
    if (SUCCEEDED(hr))
        hr = fnCreateFrame(NUI_FUSION_IMAGE_TYPE_COLOR, kFusionWidth, kFusionHeight, nullptr, &shaded);

    if (FAILED(hr) || !depthFloat || !pointCloud || !shaded)
    {
        const auto fnRel = reinterpret_cast<FnReleaseImageFrame>(m_fnReleaseImageFrame);
        if (depthFloat) fnRel(depthFloat);
        if (pointCloud) fnRel(pointCloud);
        if (shaded) fnRel(shaded);
        recon->Release();
        m_snapshot.statusText = "Failed to allocate Fusion image frames";
        return false;
    }

    m_recon = recon;
    m_depthFloatFrame = depthFloat;
    m_pointCloudFrame = pointCloud;
    m_shadedFrame = shaded;

    std::memcpy(m_worldToCamera, &identity, sizeof(Matrix4));
    m_lastDepthFrameCount = 0;
    m_hasFirstFrame = false;

    m_snapshot.volumeActive = true;
    m_snapshot.paused = false;
    m_snapshot.trackingOk = false;
    m_snapshot.framesIntegrated = 0;
    m_snapshot.consecutiveTrackFailures = 0;
    m_snapshot.alignmentEnergy = 0.0f;
    m_snapshot.previewWidth = kFusionWidth;
    m_snapshot.previewHeight = kFusionHeight;
    m_snapshot.statusText = "Scanning — move Kinect slowly around scene";
    return true;
}

void FusionScanner::Stop()
{
    ReleaseVolume();
    ReleaseFrames();
    m_snapshot.volumeActive = false;
    m_snapshot.paused = false;
    m_snapshot.trackingOk = false;
    m_snapshot.framesIntegrated = 0;
    m_snapshot.consecutiveTrackFailures = 0;
    m_snapshot.alignmentEnergy = 0.0f;
    m_snapshot.statusText = m_snapshot.dllLoaded ? "Stopped (DLL cached)" : "Idle (Kinect20.Fusion.dll not loaded)";
}

bool FusionScanner::Reset()
{
    if (!m_recon)
        return false;

    auto* recon = static_cast<INuiFusionReconstruction*>(m_recon);
    Matrix4 identity = MakeIdentityMatrix4();
    const HRESULT hr = recon->ResetReconstruction(&identity, nullptr);
    if (FAILED(hr))
    {
        m_snapshot.statusText = "ResetReconstruction failed";
        return false;
    }

    std::memcpy(m_worldToCamera, &identity, sizeof(Matrix4));
    m_hasFirstFrame = false;
    m_snapshot.framesIntegrated = 0;
    m_snapshot.consecutiveTrackFailures = 0;
    m_snapshot.alignmentEnergy = 0.0f;
    m_snapshot.trackingOk = false;
    m_snapshot.statusText = "Volume reset — scanning";
    return true;
}

void FusionScanner::SetPaused(bool paused)
{
    m_snapshot.paused = paused;
    if (m_snapshot.volumeActive)
        m_snapshot.statusText = paused ? "Paused (ready to export)" : "Scanning";
}

bool FusionScanner::EnsurePreviewTexture(ID3D11Device* device, uint32_t w, uint32_t h)
{
    if (!device || w == 0 || h == 0)
        return false;
    if (m_previewTex && m_previewSrv && m_previewW == w && m_previewH == h)
        return true;

    ReleasePreviewTexture();

    D3D11_TEXTURE2D_DESC td{};
    td.Width = w;
    td.Height = h;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DYNAMIC;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    td.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;

    if (FAILED(device->CreateTexture2D(&td, nullptr, &m_previewTex)) || !m_previewTex)
        return false;

    if (FAILED(device->CreateShaderResourceView(m_previewTex, nullptr, &m_previewSrv)) || !m_previewSrv)
    {
        SafeRelease(m_previewTex);
        return false;
    }

    m_previewW = w;
    m_previewH = h;
    return true;
}

bool FusionScanner::UpdatePreviewImage(ID3D11Device* device, ID3D11DeviceContext* ctx)
{
    if (!m_recon || !m_pointCloudFrame || !m_shadedFrame || !device || !ctx)
        return false;

    auto* recon = static_cast<INuiFusionReconstruction*>(m_recon);
    auto* pcFrame = static_cast<NUI_FUSION_IMAGE_FRAME*>(m_pointCloudFrame);
    auto* shadedFrame = static_cast<NUI_FUSION_IMAGE_FRAME*>(m_shadedFrame);
    const auto fnShade = reinterpret_cast<FnShadePointCloud>(m_fnShadePointCloud);

    Matrix4 pose{};
    std::memcpy(&pose, m_worldToCamera, sizeof(Matrix4));

    if (FAILED(recon->CalculatePointCloud(pcFrame, &pose)))
        return false;

    if (FAILED(fnShade(pcFrame, &pose, nullptr, shadedFrame, nullptr)))
        return false;

    if (!shadedFrame->pFrameBuffer || !shadedFrame->pFrameBuffer->pBits)
        return false;

    if (!EnsurePreviewTexture(device, shadedFrame->width, shadedFrame->height))
        return false;

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(ctx->Map(m_previewTex, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)))
        return false;

    const UINT srcPitch = shadedFrame->pFrameBuffer->Pitch;
    const UINT rowBytes = shadedFrame->width * 4u;
    const BYTE* src = shadedFrame->pFrameBuffer->pBits;
    BYTE* dst = static_cast<BYTE*>(mapped.pData);
    for (UINT y = 0; y < shadedFrame->height; ++y)
    {
        std::memcpy(dst + y * mapped.RowPitch, src + y * srcPitch, rowBytes);
    }

    ctx->Unmap(m_previewTex, 0);
    return true;
}

void FusionScanner::Update(
    ID3D11Device* device,
    ID3D11DeviceContext* ctx,
    const KinectFrameSnapshot& snap,
    const AppSettings& settings)
{
    if (!m_snapshot.volumeActive || !m_recon || !m_depthFloatFrame)
        return;

    if (m_snapshot.paused)
        return;

    if (!snap.isConnected || snap.depthFrameCount == 0 || snap.depthFrameCount == m_lastDepthFrameCount)
        return;

    const size_t expectedPixels = static_cast<size_t>(kFusionWidth) * kFusionHeight;
    if (snap.depthMm.size() < expectedPixels)
        return;

    m_lastDepthFrameCount = snap.depthFrameCount;

    auto* recon = static_cast<INuiFusionReconstruction*>(m_recon);
    auto* depthFloat = static_cast<NUI_FUSION_IMAGE_FRAME*>(m_depthFloatFrame);

    const float minClip = std::clamp(settings.fusionMinDepthM, 0.35f, 4.0f);
    const float maxClip = std::clamp(settings.fusionMaxDepthM, minClip + 0.25f, 8.0f);

    HRESULT hr = recon->DepthToDepthFloatFrame(
        snap.depthMm.data(),
        static_cast<UINT>(expectedPixels * sizeof(UINT16)),
        depthFloat,
        minClip,
        maxClip,
        FALSE);
    if (FAILED(hr))
    {
        m_snapshot.statusText = "DepthToDepthFloatFrame failed";
        return;
    }

    Matrix4 pose{};
    std::memcpy(&pose, m_worldToCamera, sizeof(Matrix4));

    if (!m_hasFirstFrame)
    {
        hr = recon->IntegrateFrame(depthFloat, NUI_FUSION_DEFAULT_INTEGRATION_WEIGHT, &pose);
        if (SUCCEEDED(hr))
        {
            m_hasFirstFrame = true;
            m_snapshot.trackingOk = true;
            m_snapshot.framesIntegrated = 1;
            m_snapshot.consecutiveTrackFailures = 0;
            m_snapshot.statusText = "Scanning";
        }
    }
    else
    {
        FLOAT energy = 0.0f;
        hr = recon->ProcessFrame(
            depthFloat,
            NUI_FUSION_DEFAULT_ALIGN_ITERATION_COUNT,
            NUI_FUSION_DEFAULT_INTEGRATION_WEIGHT,
            &energy,
            &pose);

        if (SUCCEEDED(hr))
        {
            Matrix4 updated{};
            if (SUCCEEDED(recon->GetCurrentWorldToCameraTransform(&updated)))
                std::memcpy(m_worldToCamera, &updated, sizeof(Matrix4));
            m_snapshot.trackingOk = true;
            m_snapshot.alignmentEnergy = energy;
            m_snapshot.consecutiveTrackFailures = 0;
            ++m_snapshot.framesIntegrated;
            m_snapshot.statusText = "Scanning";
        }
        else if (hr == E_NUI_FUSION_TRACKING_ERROR)
        {
            m_snapshot.trackingOk = false;
            ++m_snapshot.consecutiveTrackFailures;
            m_snapshot.statusText = "Tracking lost — move back to a known view or Reset";
        }
        else
        {
            m_snapshot.trackingOk = false;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "ProcessFrame error (0x%08X)", static_cast<unsigned>(hr));
            m_snapshot.statusText = buf;
        }
    }

    UpdatePreviewImage(device, ctx);
}

void FusionScanner::PollExport()
{
    m_snapshot.exportInProgress = m_exportInProgress.load(std::memory_order_acquire);
    if (m_exportDone.exchange(false, std::memory_order_acq_rel))
    {
        if (m_exportThread.joinable())
            m_exportThread.join();

        std::lock_guard<std::mutex> lock(m_exportMutex);
        m_snapshot.exportInProgress = false;
        m_snapshot.statusText = m_exportStatus;
        if (m_exportOk)
        {
            m_snapshot.lastExportPath = m_exportPath;
            m_snapshot.lastExportVerts = m_exportVerts;
            m_snapshot.lastExportTris = m_exportTris;
        }
    }
}

void FusionScanner::JoinExportThread()
{
    if (m_exportThread.joinable())
        m_exportThread.join();
    m_exportInProgress.store(false, std::memory_order_release);
    m_exportDone.store(false, std::memory_order_release);
    m_snapshot.exportInProgress = false;
}

bool FusionScanner::StartAsyncExport(const std::filesystem::path& path, bool isObj)
{
    PollExport();
    if (m_exportInProgress.load(std::memory_order_acquire))
    {
        m_snapshot.statusText = "Export already in progress...";
        return false;
    }
    if (!m_recon)
    {
        m_snapshot.statusText = "Cannot export: scanner not active";
        return false;
    }

    auto* recon = static_cast<INuiFusionReconstruction*>(m_recon);
    INuiFusionMesh* mesh = nullptr;
    const HRESULT hr = recon->CalculateMesh(1, &mesh);
    if (FAILED(hr) || !mesh)
    {
        m_snapshot.statusText = "CalculateMesh failed";
        return false;
    }

    const UINT vertCount = mesh->VertexCount();
    const UINT normCount = mesh->NormalCount();
    const UINT idxCount = mesh->TriangleVertexIndexCount();
    const UINT triCount = idxCount / 3u;

    const Vector3* verts = nullptr;
    const Vector3* norms = nullptr;
    const int* indices = nullptr;

    if (vertCount == 0 || triCount == 0 ||
        FAILED(mesh->GetVertices(&verts)) ||
        FAILED(mesh->GetTriangleIndices(&indices)) ||
        !verts || !indices)
    {
        mesh->Release();
        m_snapshot.statusText = "Export failed: empty mesh";
        return false;
    }

    const bool hasNormals = (normCount == vertCount && SUCCEEDED(mesh->GetNormals(&norms)) && norms != nullptr);

    // Copy mesh buffers into plain host vectors so COM mesh releases immediately and worker thread needs no COM/Fusion refs
    std::vector<float> vertsCopy(static_cast<size_t>(vertCount) * 3);
    for (UINT i = 0; i < vertCount; ++i)
    {
        vertsCopy[static_cast<size_t>(i) * 3 + 0] =  verts[i].x;
        vertsCopy[static_cast<size_t>(i) * 3 + 1] = -verts[i].y;
        vertsCopy[static_cast<size_t>(i) * 3 + 2] = -verts[i].z;
    }

    std::vector<float> normsCopy;
    if (hasNormals)
    {
        normsCopy.resize(static_cast<size_t>(vertCount) * 3);
        for (UINT i = 0; i < vertCount; ++i)
        {
            normsCopy[static_cast<size_t>(i) * 3 + 0] =  norms[i].x;
            normsCopy[static_cast<size_t>(i) * 3 + 1] = -norms[i].y;
            normsCopy[static_cast<size_t>(i) * 3 + 2] = -norms[i].z;
        }
    }

    std::vector<int> indicesCopy(indices, indices + static_cast<size_t>(triCount) * 3);
    mesh->Release();

    if (m_exportThread.joinable())
        m_exportThread.join();

    m_exportInProgress.store(true, std::memory_order_release);
    m_exportDone.store(false, std::memory_order_release);
    m_snapshot.exportInProgress = true;
    m_snapshot.statusText = isObj ? "Exporting OBJ in background..." : "Exporting PLY in background...";

    m_exportThread = std::thread(
        [this, path, isObj, vertCount, triCount, hasNormals,
         v = std::move(vertsCopy), n = std::move(normsCopy), idx = std::move(indicesCopy)]()
        {
            bool ok = false;
            std::string status;

            std::error_code ec;
            std::filesystem::create_directories(path.parent_path(), ec);

            std::ofstream out(path, std::ios::out | std::ios::binary | std::ios::trunc);
            if (!out.is_open())
            {
                status = "Export failed: could not open file";
            }
            else
            {
                std::string chunk;
                chunk.reserve(1 << 20); // 1 MB write batch buffer
                auto flushChunk = [&]() {
                    if (!chunk.empty())
                    {
                        out.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
                        chunk.clear();
                    }
                };
                char line[160];

                if (!isObj)
                {
                    chunk += "ply\nformat ascii 1.0\ncomment Exported by Kinect v2 Studio DX11 (Kinect20.Fusion.dll)\n";
                    int len = std::snprintf(line, sizeof(line),
                        "element vertex %u\nproperty float x\nproperty float y\nproperty float z\n", vertCount);
                    chunk.append(line, len);
                    if (hasNormals)
                        chunk += "property float nx\nproperty float ny\nproperty float nz\n";
                    len = std::snprintf(line, sizeof(line),
                        "element face %u\nproperty list uchar int vertex_indices\nend_header\n", triCount);
                    chunk.append(line, len);

                    for (UINT i = 0; i < vertCount; ++i)
                    {
                        const size_t b = static_cast<size_t>(i) * 3;
                        if (hasNormals)
                            len = std::snprintf(line, sizeof(line), "%.6g %.6g %.6g %.6g %.6g %.6g\n",
                                v[b], v[b + 1], v[b + 2], n[b], n[b + 1], n[b + 2]);
                        else
                            len = std::snprintf(line, sizeof(line), "%.6g %.6g %.6g\n",
                                v[b], v[b + 1], v[b + 2]);
                        chunk.append(line, len);
                        if (chunk.size() >= (512u << 10)) flushChunk();
                    }
                    for (UINT t = 0; t < triCount; ++t)
                    {
                        const size_t b = static_cast<size_t>(t) * 3;
                        len = std::snprintf(line, sizeof(line), "3 %d %d %d\n", idx[b], idx[b + 1], idx[b + 2]);
                        chunk.append(line, len);
                        if (chunk.size() >= (512u << 10)) flushChunk();
                    }
                }
                else
                {
                    int len = std::snprintf(line, sizeof(line),
                        "# Exported by Kinect v2 Studio DX11 (Kinect20.Fusion.dll)\n# Vertices: %u, Triangles: %u\n",
                        vertCount, triCount);
                    chunk.append(line, len);

                    for (UINT i = 0; i < vertCount; ++i)
                    {
                        const size_t b = static_cast<size_t>(i) * 3;
                        len = std::snprintf(line, sizeof(line), "v %.6g %.6g %.6g\n", v[b], v[b + 1], v[b + 2]);
                        chunk.append(line, len);
                        if (chunk.size() >= (512u << 10)) flushChunk();
                    }
                    if (hasNormals)
                    {
                        for (UINT i = 0; i < vertCount; ++i)
                        {
                            const size_t b = static_cast<size_t>(i) * 3;
                            len = std::snprintf(line, sizeof(line), "vn %.6g %.6g %.6g\n", n[b], n[b + 1], n[b + 2]);
                            chunk.append(line, len);
                            if (chunk.size() >= (512u << 10)) flushChunk();
                        }
                    }
                    for (UINT t = 0; t < triCount; ++t)
                    {
                        const size_t b = static_cast<size_t>(t) * 3;
                        const int a = idx[b] + 1;
                        const int bIdx = idx[b + 1] + 1;
                        const int c = idx[b + 2] + 1;
                        if (hasNormals)
                            len = std::snprintf(line, sizeof(line), "f %d//%d %d//%d %d//%d\n", a, a, bIdx, bIdx, c, c);
                        else
                            len = std::snprintf(line, sizeof(line), "f %d %d %d\n", a, bIdx, c);
                        chunk.append(line, len);
                        if (chunk.size() >= (512u << 10)) flushChunk();
                    }
                }
                flushChunk();
                out.close();

                if (out)
                {
                    ok = true;
                    status = (isObj ? "Exported OBJ: " : "Exported PLY: ") + path.filename().string();
                }
                else
                {
                    status = "Export failed: disk write error";
                }
            }

            {
                std::lock_guard<std::mutex> lock(m_exportMutex);
                m_exportOk = ok;
                m_exportStatus = status;
                m_exportPath = path.string();
                m_exportVerts = vertCount;
                m_exportTris = triCount;
            }
            m_exportInProgress.store(false, std::memory_order_release);
            m_exportDone.store(true, std::memory_order_release);
        });

    return true;
}

bool FusionScanner::ExportPly(const std::filesystem::path& path)
{
    return StartAsyncExport(path, false);
}

bool FusionScanner::ExportObj(const std::filesystem::path& path)
{
    return StartAsyncExport(path, true);
}

void FusionScanner::ReleaseFrames()
{
    if (!m_fnReleaseImageFrame)
    {
        m_depthFloatFrame = nullptr;
        m_pointCloudFrame = nullptr;
        m_shadedFrame = nullptr;
        return;
    }

    const auto fnRel = reinterpret_cast<FnReleaseImageFrame>(m_fnReleaseImageFrame);
    if (m_depthFloatFrame)
    {
        fnRel(static_cast<NUI_FUSION_IMAGE_FRAME*>(m_depthFloatFrame));
        m_depthFloatFrame = nullptr;
    }
    if (m_pointCloudFrame)
    {
        fnRel(static_cast<NUI_FUSION_IMAGE_FRAME*>(m_pointCloudFrame));
        m_pointCloudFrame = nullptr;
    }
    if (m_shadedFrame)
    {
        fnRel(static_cast<NUI_FUSION_IMAGE_FRAME*>(m_shadedFrame));
        m_shadedFrame = nullptr;
    }
}

void FusionScanner::ReleaseVolume()
{
    if (m_recon)
    {
        static_cast<INuiFusionReconstruction*>(m_recon)->Release();
        m_recon = nullptr;
    }
}

void FusionScanner::ReleasePreviewTexture()
{
    SafeRelease(m_previewSrv);
    SafeRelease(m_previewTex);
    m_previewW = 0;
    m_previewH = 0;
}

void FusionScanner::Shutdown()
{
    JoinExportThread();
    ReleaseVolume();
    ReleaseFrames();
    ReleasePreviewTexture();

    if (m_dllModule)
    {
        FreeLibrary(static_cast<HMODULE>(m_dllModule));
        m_dllModule = nullptr;
    }

    m_fnGetDeviceInfo = nullptr;
    m_fnCreateReconstruction = nullptr;
    m_fnCreateImageFrame = nullptr;
    m_fnReleaseImageFrame = nullptr;
    m_fnShadePointCloud = nullptr;

    m_snapshot.dllLoaded = false;
    m_snapshot.volumeActive = false;
    m_snapshot.paused = false;
    m_snapshot.trackingOk = false;
    m_snapshot.statusText = "Idle (Kinect20.Fusion.dll not loaded)";
}
