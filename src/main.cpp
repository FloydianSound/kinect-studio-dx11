#include <Windows.h>
#include <dwmapi.h>
#include <psapi.h>
#include <shellapi.h>

#include <imgui.h>
#include <imgui_impl_dx11.h>
#include <imgui_impl_win32.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "d3d11_context.h"
#include "fusion_scanner.h"
#include "gpu_pipeline.h"
#include "hd_face_tracker.h"
#include "kinect_capture.h"
#include "ndi_output.h"
#include "settings.h"
#include "spout_output.h"
#include "stage_3d.h"
#include "ui_studio.h"

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

namespace
{
    uint32_t g_pendingResizeW = 0;
    uint32_t g_pendingResizeH = 0;

    LRESULT WINAPI WndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam)
    {
        if (ImGui_ImplWin32_WndProcHandler(hWnd, msg, wParam, lParam))
            return true;

        switch (msg)
        {
        case WM_SIZE:
            if (wParam != SIZE_MINIMIZED)
            {
                g_pendingResizeW = static_cast<uint32_t>(LOWORD(lParam));
                g_pendingResizeH = static_cast<uint32_t>(HIWORD(lParam));
            }
            return 0;
        case WM_SYSCOMMAND:
            if ((wParam & 0xfff0) == SC_KEYMENU)
                return 0;
            break;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        }
        return DefWindowProcW(hWnd, msg, wParam, lParam);
    }

    float QueryWorkingSetMB()
    {
        PROCESS_MEMORY_COUNTERS pmc{};
        if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc)))
            return static_cast<float>(pmc.WorkingSetSize) / (1024.0f * 1024.0f);
        return 0.0f;
    }

    double ParseSmokeTestSeconds(int argc, char** argv)
    {
        for (int i = 1; i < argc; ++i)
        {
            if (std::strcmp(argv[i], "--smoke-test") == 0)
            {
                if (i + 1 < argc)
                {
                    double secs = std::atof(argv[i + 1]);
                    return secs > 0.5 ? secs : 4.0;
                }
                return 4.0;
            }
        }
        return 0.0;
    }

    void HideConsoleIfStandaloneGui()
    {
        DWORD pidList[2]{};
        DWORD count = GetConsoleProcessList(pidList, 2);
        if (count == 1)
        {
            if (HWND cw = GetConsoleWindow())
                ShowWindow(cw, SW_HIDE);
        }
    }
}

int main(int argc, char** argv)
{
    {
        using FnSetThreadDescription = HRESULT(WINAPI*)(HANDLE, PCWSTR);
        if (auto fn = reinterpret_cast<FnSetThreadDescription>(
                GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription")))
            fn(GetCurrentThread(), L"StudioMain");
    }

    const double smokeTestSeconds = ParseSmokeTestSeconds(argc, argv);
    const bool isSmokeTest = (smokeTestSeconds > 0.0);

    if (!isSmokeTest)
        HideConsoleIfStandaloneGui();

    // Per-Monitor-V2 DPI awareness
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    const wchar_t* className = L"KinectStudioDX11Wnd";
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_CLASSDC;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = className;
    RegisterClassExW(&wc);

    // Compute DPI-scaled initial window size
    const UINT sysDpi = GetDpiForSystem();
    const float dpiScale = std::max(1.0f, static_cast<float>(sysDpi) / 96.0f);
    const int initW = static_cast<int>(1560.0f * dpiScale);
    const int initH = static_cast<int>(920.0f * dpiScale);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"Kinect v2 Studio DX11",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT,
        initW, initH,
        nullptr, nullptr, wc.hInstance, nullptr);

    if (!hwnd)
    {
        std::fprintf(stderr, "Failed to create Win32 window\n");
        return 1;
    }

    // Dark Windows 11 title bar
    BOOL darkMode = TRUE;
    DwmSetWindowAttribute(hwnd, 20 /* DWMWA_USE_IMMERSIVE_DARK_MODE */, &darkMode, sizeof(darkMode));

    RECT clientRect{};
    GetClientRect(hwnd, &clientRect);
    uint32_t clientW = static_cast<uint32_t>(std::max<LONG>(1, clientRect.right - clientRect.left));
    uint32_t clientH = static_cast<uint32_t>(std::max<LONG>(1, clientRect.bottom - clientRect.top));

    D3D11Context d3d;
    if (!d3d.Initialize(hwnd, clientW, clientH, isSmokeTest))
    {
        std::fprintf(stderr, "Failed to initialize Direct3D 11\n");
        DestroyWindow(hwnd);
        UnregisterClassW(className, wc.hInstance);
        return 1;
    }

    ShowWindow(hwnd, isSmokeTest ? SW_SHOWMINNOACTIVE : SW_SHOWDEFAULT);
    UpdateWindow(hwnd);

    // Settings
    AppSettings settings;
    LoadSettings(settings);

    // Dear ImGui setup (Win32 + DX11, docking enabled)
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

    const std::string iniPath = (GetExecutableDir() / L"imgui.ini").string();
    io.IniFilename = iniPath.c_str();

    // Load crisp Windows Segoe UI font scaled to DPI
    const std::filesystem::path segoePath = L"C:\\Windows\\Fonts\\segoeui.ttf";
    if (std::filesystem::exists(segoePath))
        io.Fonts->AddFontFromFileTTF(segoePath.string().c_str(), 16.0f * dpiScale);
    else
        io.Fonts->AddFontDefault();

    StudioUI ui;
    ui.Initialize(d3d.GetDevice());
    ui.ApplyTheme(dpiScale);

    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(d3d.GetDevice(), d3d.GetContext());

    // GPU HLSL pipeline
    GpuPipeline gpu;
    const auto shaderDir = GetExecutableDir() / L"shaders";
    if (!gpu.Initialize(d3d, shaderDir))
    {
        std::fprintf(stderr, "Failed to initialize GPU HLSL pipeline (shaders: %s)\n", shaderDir.string().c_str());
        ImGui_ImplDX11_Shutdown();
        ImGui_ImplWin32_Shutdown();
        ImGui::DestroyContext();
        d3d.Shutdown();
        DestroyWindow(hwnd);
        UnregisterClassW(className, wc.hInstance);
        return 1;
    }

    // Load persisted static visibility mask (if present next to exe)
    gpu.LoadVisibilityMask(GetVisibilityMaskPath());

    // 3D Point Cloud Stage (HLSL 1280x720)
    Stage3D stage3d;
    if (!stage3d.Initialize(d3d, shaderDir))
    {
        std::fprintf(stderr, "Warning: Stage3D initialization failed\n");
    }

    // Optional lazy-loaded HD Face tracker (Kinect20.Face.dll loaded only when enabled)
    HdFaceTracker hdFace;

    // Optional lazy-loaded Kinect Fusion 3D Scanner (Kinect20.Fusion.dll loaded only when started)
    FusionScanner fusion;

    // Spout2 DX11 senders
    SpoutOutput spout;
    if (!spout.Initialize(d3d.GetDevice()))
    {
        std::fprintf(stderr, "Warning: Spout2 DX11 initialization failed\n");
    }

    // NDI 6 async sender (dynamic runtime load)
    NdiOutput ndi;
    ndi.Initialize();

    // Kinect SDK 2.0 capture
    KinectCapture kinect;
    kinect.SetOutputResolution(settings.outputResolution);
    kinect.SetNeedDepthMap(settings.UsesDepthMapping());
    kinect.SetNeedColorMap(!settings.UsesDepthMapping());
    kinect.SetCameraControlSettings(settings.ToCameraControlSettings());
    kinect.SetAudioBeamControl(settings.audioBeamManual, settings.audioBeamManualAngleDeg * 0.0174532925f);
    if (settings.autoConnect || isSmokeTest)
        kinect.Connect();

    KinectFrameSnapshot snapshot;
    const auto startTime = std::chrono::steady_clock::now();
    uint64_t renderFrames = 0;
    bool running = true;

    std::array<SpoutFeedStatus, SpoutOutput::kFeedCount> smokeSpout{};
    float smokeRamMb = 0.0f;
    bool smokeToggleSelfTestRan = false;
    bool smokeToggleSelfTestPassed = false;
    bool smokeResSelfTestRan = false;
    bool smokeResSelfTestPassed = false;
    bool smoke3dSelfTestPassed = false;
    uint32_t smoke3dW = 0;
    uint32_t smoke3dH = 0;
    std::string smokeFloorSource;

    while (running)
    {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
        {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
            if (msg.message == WM_QUIT)
                running = false;
        }
        if (!running)
            break;

        if (g_pendingResizeW > 0 && g_pendingResizeH > 0)
        {
            d3d.Resize(g_pendingResizeW, g_pendingResizeH);
            g_pendingResizeW = 0;
            g_pendingResizeH = 0;
        }

        // Compute effective power & preview gates
        const bool isMinimized = (IsIconic(hwnd) != FALSE) && !isSmokeTest;
        const bool previewPaused = (settings.pausePreview || isMinimized) && !isSmokeTest;

        const bool liveTab = (ui.GetActiveTab() == 0);
        const bool stage3dTab = (ui.GetActiveTab() == 1);
        const bool audioTab = (ui.GetActiveTab() == 2);

        const bool allow2d = isSmokeTest || (settings.tab2dEnabled && (!settings.soloActiveTab || liveTab));
        const bool allow3d = isSmokeTest || (settings.tab3dEnabled && (!settings.soloActiveTab || stage3dTab));
        const bool allowAudio = isSmokeTest || (settings.tabAudioEnabled && (audioTab || (allow3d && settings.stage3dGizmoMicField)));

        const bool effSpoutRgba      = allow2d && settings.spoutRgbaEnabled;
        const bool effSpoutIrRgba    = allow2d && settings.spoutIrRgbaEnabled;
        const bool effSpoutDepthRgba = allow2d && settings.spoutDepthRgbaEnabled;
        const bool effSpoutColor     = allow2d && settings.spoutColorEnabled;
        const bool effSpoutIr        = allow2d && settings.spoutIrEnabled;
        const bool effSpoutDepth     = allow2d && settings.spoutDepthEnabled;
        const bool effSpoutMask      = allow2d && settings.spoutMaskEnabled;
        const bool effSpout3d        = allow3d && settings.spout3dEnabled;

        const bool livePreview = allow2d && liveTab && !previewPaused;
        const bool stage3dPreview = allow3d && stage3dTab && !previewPaused;

        const bool allTiles = livePreview && (settings.viewMode == StudioViewMode::GridAllFeeds);
        const bool isGrid2x2 = livePreview && (settings.viewMode == StudioViewMode::Grid2x2);
        const bool isHero = livePreview && (settings.viewMode == StudioViewMode::SingleHero);

        const bool ndiWantsOut   = allow2d && settings.ndiEnabled && (settings.ndiFeedSource == NdiFeedSource::OutputLayer);
        const bool ndiWantsColor = allow2d && settings.ndiEnabled && (settings.ndiFeedSource == NdiFeedSource::Color);
        const bool ndiWantsIr    = allow2d && settings.ndiEnabled && (settings.ndiFeedSource == NdiFeedSource::ActiveIr);
        const bool ndiWantsDepth = allow2d && settings.ndiEnabled && (settings.ndiFeedSource == NdiFeedSource::Depth);
        const bool ndiWants3d    = allow3d && settings.ndiEnabled && (settings.ndiFeedSource == NdiFeedSource::Stage3D);
        const bool effNdiEnabled = settings.ndiEnabled && (ndiWantsOut || ndiWantsColor || ndiWantsIr || ndiWantsDepth || ndiWants3d);

        const bool wantVisOverlay = livePreview && settings.showVisMaskOverlay && settings.visMaskEnabled && gpu.HasVisibilityMaskStrokes();

        FeedRenderDemand demand{};
        demand.outputRgba       = effSpoutRgba || ndiWantsOut || isGrid2x2 || allTiles || (isHero && settings.heroFeedIndex == 0) || isSmokeTest;
        demand.irRgba           = effSpoutIrRgba || isGrid2x2 || allTiles || (isHero && settings.heroFeedIndex == 1);
        demand.depthRgba        = effSpoutDepthRgba || isGrid2x2 || allTiles || (isHero && settings.heroFeedIndex == 2);
        demand.irRaw            = effSpoutIr || ndiWantsIr || allTiles || (isHero && settings.heroFeedIndex == 4);
        demand.depthRaw         = effSpoutDepth || (ndiWantsDepth && settings.depthFeedStyle != DepthFeedStyle::Raw16Bit);
        demand.depthRawPreview  = allTiles || (isHero && settings.heroFeedIndex == 5) || ndiWantsDepth;
        demand.maskMatte        = effSpoutMask || allTiles || (isHero && settings.heroFeedIndex == 6);
        demand.visOverlayProc   = wantVisOverlay && (isGrid2x2 || allTiles || (isHero && (settings.heroFeedIndex <= 2 || settings.heroFeedIndex == 6)));
        demand.visOverlayNative = wantVisOverlay && (allTiles || (isHero && (settings.heroFeedIndex == 4 || settings.heroFeedIndex == 5)));

        // Release inactive tab VRAM immediately when powered OFF
        if (!allow2d)
            gpu.Release2dOutputs();
        if (!allow3d)
            stage3d.ReleaseRenderTargets();

        // Keep Color / Depth / Color-map / Audio capture gated strictly on active tabs & live outputs
        const bool stage3dActive = stage3dPreview || effSpout3d || ndiWants3d || isSmokeTest;
        const bool need2dProcessed = demand.outputRgba ||
                                     demand.irRgba ||
                                     demand.depthRgba ||
                                     demand.maskMatte ||
                                     demand.visOverlayProc;
        demand.needDepthCleanup = need2dProcessed ||
                                  demand.irRaw ||
                                  demand.depthRaw ||
                                  demand.depthRawPreview ||
                                  stage3dActive;
        const bool needColor = demand.outputRgba ||
                               (livePreview && (isGrid2x2 || allTiles || (isHero && settings.heroFeedIndex == 3))) ||
                               effSpoutColor ||
                               ndiWantsColor ||
                               (stage3dActive && settings.stage3dColorMode == PointColorMode::LiveRgb) ||
                               isSmokeTest;
        const bool needDepthMapForProbe = livePreview && (settings.showPixelProbe || (settings.visBrushMode != VisibilityBrushMode::Off));
        kinect.SetNeedColor(needColor);
        kinect.SetNeedDepthMap((need2dProcessed && settings.UsesDepthMapping()) || needDepthMapForProbe);
        kinect.SetNeedColorMap((need2dProcessed && !settings.UsesDepthMapping()) ||
                               (stage3dActive && settings.stage3dColorMode == PointColorMode::LiveRgb));
        kinect.SetNeedAudio(allowAudio);

        // Pull latest decoupled Kinect streams
        kinect.AcquireSnapshot(snapshot);

        // Update optional lazy-loaded HD Face tracker (zero overhead when disabled)
        hdFace.Update(settings.hdFaceEnabled && allow3d, kinect.GetRawSensorPtr(), snapshot.bodies);

        // Poll background Fusion mesh export & update active Fusion scanner (zero overhead when inactive)
        fusion.PollExport();
        if (fusion.IsActive())
            fusion.Update(d3d.GetDevice(), d3d.GetContext(), snapshot, settings);

        d3d.BeginGpuTimings();

        // Execute dirty-gated HLSL depth/body cleanup + obs-kinect greenscreen + demand-gated multi-feed pipeline
        const GpuUpdateResult gpuRes = gpu.UpdateAndExecute(d3d, snapshot, settings, demand);

        // Render 3D Point Cloud Stage when previewed or published (true 30 Hz depth-locked dirty-gate)
        bool stage3dRendered = false;
        if (stage3dActive)
        {
            const bool stage3dSensorUpdated =
                gpuRes.updatedCleanDepth ||
                gpuRes.updatedBodyIndex ||
                (settings.stage3dColorMode == PointColorMode::LiveRgb && snapshot.hasNewColorMap) ||
                (settings.stage3dColorMode == PointColorMode::ActiveIr && snapshot.hasNewIr);
            stage3d.Render(d3d, gpu, snapshot, hdFace.GetSnapshot(), settings, stage3dPreview, stage3dSensorUpdated, &stage3dRendered);
        }
        d3d.MarkGpuTimestamp(3);
        d3d.EndGpuTimings();

        // Helper: publish Spout2 + NDI 6 at end of frame (avoids mid-frame SpoutDX::Flush() splits)
        auto publishOutputs = [&]() {
            auto sendSpoutIfNeeded = [&](SpoutFeedId id, ID3D11Texture2D* tex, bool enabled, bool dirty) {
                if (!enabled)
                {
                    spout.SendFeed(id, nullptr, false);
                    return;
                }
                if (tex && (dirty || !spout.IsSenderActive(id)))
                    spout.SendFeed(id, tex, true);
            };
            sendSpoutIfNeeded(SpoutFeedId::Rgba,      gpu.GetOutputRgbaTexture(),       effSpoutRgba,      gpuRes.updatedOutputRgba);
            sendSpoutIfNeeded(SpoutFeedId::IrRgba,    gpu.GetIrRgbaTexture(),           effSpoutIrRgba,    gpuRes.updatedIrRgba);
            sendSpoutIfNeeded(SpoutFeedId::DepthRgba, gpu.GetDepthRgbaTexture(),        effSpoutDepthRgba, gpuRes.updatedDepthRgba);
            sendSpoutIfNeeded(SpoutFeedId::Color,     gpu.GetColorTexture(),            effSpoutColor,     snapshot.hasNewColor);
            sendSpoutIfNeeded(SpoutFeedId::Ir,        gpu.GetIrRawTexture(),            effSpoutIr,        gpuRes.updatedIrRaw);
            sendSpoutIfNeeded(SpoutFeedId::Depth,     gpu.GetDepthRawTexture(settings), effSpoutDepth,     gpuRes.updatedDepthRaw);
            sendSpoutIfNeeded(SpoutFeedId::Mask,      gpu.GetMaskMatteTexture(),        effSpoutMask,      gpuRes.updatedMaskMatte);
            sendSpoutIfNeeded(SpoutFeedId::Stage3D,   stage3d.GetOutputTexture(),       effSpout3d,        stage3dRendered);

            ID3D11Texture2D* ndiTex = gpu.GetOutputRgbaTexture();
            bool ndiSourceUpdated = false;
            switch (settings.ndiFeedSource)
            {
            case NdiFeedSource::Color:
                ndiTex = gpu.GetColorTexture();
                ndiSourceUpdated = snapshot.hasNewColor;
                break;
            case NdiFeedSource::Depth:
                ndiTex = gpu.GetDepthRaw8Texture();
                ndiSourceUpdated = gpuRes.updatedCleanDepth || gpuRes.updatedDepthRaw;
                break;
            case NdiFeedSource::ActiveIr:
                ndiTex = gpu.GetIrRawTexture();
                ndiSourceUpdated = gpuRes.updatedIrRaw;
                break;
            case NdiFeedSource::Stage3D:
                ndiTex = stage3d.GetOutputTexture();
                ndiSourceUpdated = stage3dRendered;
                break;
            case NdiFeedSource::OutputLayer:
            default:
                ndiTex = gpu.GetOutputRgbaTexture();
                ndiSourceUpdated = gpuRes.updatedOutputRgba;
                break;
            }
            if (!effNdiEnabled || (ndiTex && (ndiSourceUpdated || !ndi.GetStatus().active)))
                ndi.SendTexture(d3d.GetDevice(), d3d.GetContext(), ndiTex, effNdiEnabled, "KinectV2-Studio");
        };

        // When minimized to taskbar, skip ImGui & swapchain Present completely (0% UI GPU) while Spout2/NDI run at 30 FPS
        if (isMinimized)
        {
            publishOutputs();
            Sleep(8);
            continue;
        }

        // Query live sender info
        StudioTelemetry tel{};
        tel.renderFps = io.Framerate;
        tel.colorFps = snapshot.colorFps;
        tel.depthFps = snapshot.depthFps;
        tel.trackedBodies = snapshot.trackedBodies;
        tel.workingSetMb = QueryWorkingSetMB();
        if (d3d.HasDebugLayer())
            d3d.DrainInfoQueueErrors();
        tel.d3d11Errors = d3d.GetErrorCount();
        tel.kinectConnected = snapshot.isConnected;
        tel.kinectAvailable = snapshot.isAvailable;
        tel.statusText = kinect.GetStatusText();
        for (int i = 0; i < SpoutOutput::kFeedCount; ++i)
            tel.spoutStatus[i] = spout.GetFeedStatus(static_cast<SpoutFeedId>(i));
        tel.ndiStatus = ndi.GetStatus();
        tel.hwControlAvailable = snapshot.hwControlAvailable;
        tel.hwExposureMs = snapshot.hwExposureMs;
        tel.hwFrameIntervalMs = snapshot.hwFrameIntervalMs;
        tel.hwGain = snapshot.hwGain;
        tel.gpuTimings = d3d.GetGpuTimings();
        tel.active2d = need2dProcessed || demand.irRaw || demand.depthRaw || demand.depthRawPreview || effSpoutColor || ndiWantsColor;
        tel.active3d = stage3dActive;
        tel.activeAudio = allowAudio;

        // Render ImGui Live Studio
        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();

        StudioActions actions = ui.Render(settings, gpu, stage3d, hdFace.GetSnapshot(), fusion.GetSnapshot(), fusion.GetPreviewSRV(), kinect, snapshot, tel, dpiScale);

        if (actions.requestConnect)
            kinect.Connect();
        if (actions.requestDisconnect)
        {
            hdFace.Shutdown();
            kinect.Disconnect();
        }
        if (actions.resolutionChanged)
            kinect.SetOutputResolution(settings.outputResolution);
        if (actions.cameraControlChanged)
            kinect.SetCameraControlSettings(settings.ToCameraControlSettings());
        if (actions.requestReapplyCamera)
            kinect.RequestReapplyCameraSettings();
        if (actions.requestRansacFloor)
            stage3d.RequestRansacRelevel();
        if (actions.audioBeamChanged)
            kinect.SetAudioBeamControl(settings.audioBeamManual, settings.audioBeamManualAngleDeg * 0.0174532925f);
        if (actions.requestFusionStart)
        {
            fusion.Start(
                settings.fusionUseGpuAmp,
                settings.fusionVoxelsPerMeter,
                static_cast<uint32_t>(settings.fusionVoxelCount),
                settings.fusionMinDepthM,
                settings.fusionMaxDepthM);
        }
        if (actions.requestFusionStop)
            fusion.Stop();
        if (actions.requestFusionReset)
            fusion.Reset();
        if (actions.requestFusionTogglePause)
            fusion.SetPaused(!fusion.GetSnapshot().paused);
        if (actions.requestFusionExportPly || actions.requestFusionExportObj)
        {
            const auto scansDir = GetExecutableDir() / L"scans";
            SYSTEMTIME st{};
            GetLocalTime(&st);
            wchar_t fname[96];
            std::swprintf(
                fname,
                96,
                L"fusion_%04u%02u%02u_%02u%02u%02u.%s",
                st.wYear, st.wMonth, st.wDay,
                st.wHour, st.wMinute, st.wSecond,
                actions.requestFusionExportPly ? L"ply" : L"obj");
            const auto outPath = scansDir / fname;
            if (actions.requestFusionExportPly)
                fusion.ExportPly(outPath);
            else
                fusion.ExportObj(outPath);
        }
        if (actions.requestFusionOpenScans)
        {
            const auto scansDir = GetExecutableDir() / L"scans";
            std::error_code ec;
            std::filesystem::create_directories(scansDir, ec);
            ShellExecuteW(hwnd, L"open", scansDir.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
        }
        if (actions.requestClearVisMask)
        {
            gpu.ClearVisibilityMask();
            gpu.SaveVisibilityMask(GetVisibilityMaskPath());
        }
        if (actions.requestSaveVisMask)
            gpu.SaveVisibilityMask(GetVisibilityMaskPath());
        if (actions.requestSaveSettings)
            SaveSettings(settings);
        if (actions.requestResetSettings)
        {
            settings = AppSettings{};
            kinect.SetOutputResolution(settings.outputResolution);
            kinect.SetCameraControlSettings(settings.ToCameraControlSettings());
            SaveSettings(settings);
        }

        ImGui::Render();
        const float clearCol[4] = { 0.06f, 0.07f, 0.09f, 1.0f };
        d3d.BeginFrame(clearCol);
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        publishOutputs();
        d3d.Present(true);

        ++renderFrames;

        if (isSmokeTest)
        {
            const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
            if (elapsed >= smokeTestSeconds)
            {
                // Verify toggle ON -> OFF -> restore on kinect_v2_ir_rgba (exercises lazy RT allocation too!)
                FeedRenderDemand toggleDemand = demand;
                toggleDemand.irRgba = true;
                gpu.UpdateAndExecute(d3d, snapshot, settings, toggleDemand);
                spout.SendFeed(SpoutFeedId::IrRgba, gpu.GetIrRgbaTexture(), true);
                const bool onOk = spout.IsSenderActive(SpoutFeedId::IrRgba);
                spout.SendFeed(SpoutFeedId::IrRgba, gpu.GetIrRgbaTexture(), false);
                const bool offOk = !spout.IsSenderActive(SpoutFeedId::IrRgba);
                spout.SendFeed(SpoutFeedId::IrRgba, gpu.GetIrRgbaTexture(), settings.spoutIrRgbaEnabled);
                const bool restoreOk = (spout.IsSenderActive(SpoutFeedId::IrRgba) == settings.spoutIrRgbaEnabled);
                smokeToggleSelfTestRan = true;
                smokeToggleSelfTestPassed = (onOk && offOk && restoreOk);

                for (int i = 0; i < SpoutOutput::kFeedCount; ++i)
                    smokeSpout[i] = spout.GetFeedStatus(static_cast<SpoutFeedId>(i));
                smokeRamMb = tel.workingSetMb;

                // Resolution switch self-test: Custom 960x540 (processed feeds follow, raw extras stay native)
                {
                    AppSettings testSettings = settings;
                    testSettings.outputResolution = OutputResolution::Custom;
                    testSettings.customWidth = 960;
                    testSettings.customHeight = 540;
                    gpu.UpdateAndExecute(d3d, snapshot, testSettings, demand);
                    stage3d.Render(d3d, gpu, snapshot, hdFace.GetSnapshot(), testSettings, false, true);
                    spout.SendFeed(SpoutFeedId::Rgba,      gpu.GetOutputRgbaTexture(),           testSettings.spoutRgbaEnabled);
                    spout.SendFeed(SpoutFeedId::IrRgba,    gpu.GetIrRgbaTexture(),               testSettings.spoutIrRgbaEnabled);
                    spout.SendFeed(SpoutFeedId::DepthRgba, gpu.GetDepthRgbaTexture(),            testSettings.spoutDepthRgbaEnabled);
                    spout.SendFeed(SpoutFeedId::Color,     gpu.GetColorTexture(),                testSettings.spoutColorEnabled);
                    spout.SendFeed(SpoutFeedId::Ir,        gpu.GetIrRawTexture(),                testSettings.spoutIrEnabled);
                    spout.SendFeed(SpoutFeedId::Depth,     gpu.GetDepthRawTexture(testSettings), testSettings.spoutDepthEnabled);
                    spout.SendFeed(SpoutFeedId::Mask,      gpu.GetMaskMatteTexture(),            testSettings.spoutMaskEnabled);

                    bool resOk = (gpu.GetOutputWidth() == 960 && gpu.GetOutputHeight() == 540 &&
                                  stage3d.GetWidth() == 960 && stage3d.GetHeight() == 540);
                    auto checkDims = [&](SpoutFeedId id, bool enabled, uint32_t expW, uint32_t expH) {
                        if (!enabled) return;
                        auto st = spout.GetFeedStatus(id);
                        if (!st.active || st.width != expW || st.height != expH)
                            resOk = false;
                    };
                    checkDims(SpoutFeedId::Rgba,      testSettings.spoutRgbaEnabled,      960, 540);
                    checkDims(SpoutFeedId::IrRgba,    testSettings.spoutIrRgbaEnabled,    960, 540);
                    checkDims(SpoutFeedId::DepthRgba, testSettings.spoutDepthRgbaEnabled, 960, 540);
                    checkDims(SpoutFeedId::Mask,      testSettings.spoutMaskEnabled,      960, 540);
                    checkDims(SpoutFeedId::Color,     testSettings.spoutColorEnabled,     1920, 1080);
                    checkDims(SpoutFeedId::Ir,        testSettings.spoutIrEnabled,        512, 424);
                    checkDims(SpoutFeedId::Depth,     testSettings.spoutDepthEnabled,     512, 424);

                    smokeResSelfTestRan = true;
                    smokeResSelfTestPassed = resOk;
                }

                // 3D Stage self-test: activate kinect_v2_3d at active output resolution, verify sender, then restore
                {
                    uint32_t exp3dW = 0, exp3dH = 0;
                    settings.GetOutputDimensions(exp3dW, exp3dH);
                    stage3d.Render(d3d, gpu, snapshot, hdFace.GetSnapshot(), settings, false, true);
                    spout.SendFeed(SpoutFeedId::Stage3D, stage3d.GetOutputTexture(), true);
                    auto st3d = spout.GetFeedStatus(SpoutFeedId::Stage3D);
                    smoke3dW = st3d.width;
                    smoke3dH = st3d.height;
                    smoke3dSelfTestPassed = (st3d.active && st3d.width == exp3dW && st3d.height == exp3dH);
                    smokeFloorSource = stage3d.GetFloorSourceText();
                    spout.SendFeed(SpoutFeedId::Stage3D, stage3d.GetOutputTexture(), settings.spout3dEnabled);
                }
                break;
            }
        }
    }

    if (d3d.HasDebugLayer())
        d3d.DrainInfoQueueErrors();

    const uint32_t finalD3dErrors = d3d.GetErrorCount();
    const double totalElapsed = std::max(0.001, std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count());

    // Save settings on normal interactive exit
    if (!isSmokeTest)
        SaveSettings(settings);

    // Deterministic teardown order: SpoutDX/NDI/Stage3D release before ID3D11Device,
    // and HdFaceTracker releases COM refs BEFORE KinectCapture::Disconnect()!
    const NdiStatus smokeNdiStatus = ndi.GetStatus();
    ndi.Shutdown();
    spout.Shutdown();
    stage3d.Shutdown();
    gpu.Shutdown();
    fusion.Shutdown();
    hdFace.Shutdown();
    ui.Shutdown();
    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    kinect.Disconnect();
    d3d.Shutdown();
    DestroyWindow(hwnd);
    UnregisterClassW(className, wc.hInstance);

    if (isSmokeTest)
    {
        std::printf("=== kinect-studio-dx11 Smoke Test Summary (%.2f s) ===\n", totalElapsed);
        std::printf("D3D11 Debug Layer: %s\n", d3d.HasDebugLayer() ? "ENABLED" : "UNAVAILABLE");
        std::printf("D3D11 Errors: %u\n", finalD3dErrors);
        std::printf("Kinect Connected: %s (Available: %s)\n",
            snapshot.isConnected ? "YES" : "NO",
            snapshot.isAvailable ? "YES" : "NO");
        std::printf("HW Camera Control: %s\n", snapshot.hwControlAvailable ? "ACTIVE" : "UNAVAILABLE");
        std::printf("HW Color Settings: Exposure=%.2f ms | Interval=%.2f ms | Gain=%.2fx\n",
            snapshot.hwExposureMs, snapshot.hwFrameIntervalMs, snapshot.hwGain);
        std::printf("Frames: Render=%llu (%.1f FPS) | Color=%llu (%.1f FPS) | Depth=%llu (%.1f FPS) | IR=%llu | BodyIdx=%llu\n",
            static_cast<unsigned long long>(renderFrames), static_cast<double>(renderFrames) / totalElapsed,
            static_cast<unsigned long long>(snapshot.colorFrameCount), snapshot.colorFps,
            static_cast<unsigned long long>(snapshot.depthFrameCount), snapshot.depthFps,
            static_cast<unsigned long long>(snapshot.irFrameCount),
            static_cast<unsigned long long>(snapshot.bodyIndexFrameCount));
        std::printf("Tracked Bodies: %d\n", snapshot.trackedBodies);
        std::printf("Working Set RAM: %.1f MB\n", smokeRamMb);
        const auto& gt = d3d.GetGpuTimings();
        if (gt.valid)
        {
            std::printf("GPU Shaders (EMA): Total=%.2f ms (DepthCS=%.2f | 2D=%.2f | 3D=%.2f)\n",
                gt.totalMs, gt.depthCsMs, gt.pass2dMs, gt.stage3dMs);
        }
        std::printf("NDI 6 Runtime: %s%s%s\n",
            smokeNdiStatus.runtimeLoaded ? "LOADED" : "UNAVAILABLE",
            smokeNdiStatus.version.empty() ? "" : " — ",
            smokeNdiStatus.version.c_str());
        const bool enabledFlags[SpoutOutput::kFeedCount] = {
            settings.spoutRgbaEnabled,
            settings.spoutIrRgbaEnabled,
            settings.spoutDepthRgbaEnabled,
            settings.spoutColorEnabled,
            settings.spoutIrEnabled,
            settings.spoutDepthEnabled,
            settings.spoutMaskEnabled,
            settings.spout3dEnabled
        };
        bool allEnabledMatch = true;
        for (int i = 0; i < SpoutOutput::kFeedCount; ++i)
        {
            const auto id = static_cast<SpoutFeedId>(i);
            std::printf("Spout2 [%s]: %s (%ux%u) [enabled=%s]\n",
                SpoutOutput::GetFeedName(id),
                smokeSpout[i].active ? "ACTIVE" : "INACTIVE",
                smokeSpout[i].width, smokeSpout[i].height,
                enabledFlags[i] ? "ON" : "OFF");
            if (smokeSpout[i].active != enabledFlags[i])
                allEnabledMatch = false;
        }
        std::printf("Audio Beam: frames=%llu | angle=%+.1f deg | conf=%.2f | rms=%.1f dBFS\n",
            static_cast<unsigned long long>(snapshot.audio.frameCount),
            snapshot.audio.beamAngleRad * 57.2957795f,
            snapshot.audio.beamConfidence,
            snapshot.audio.rmsDb);
        std::printf("Floor Plane Source: %s (hasSdkPlane=%s)\n",
            smokeFloorSource.c_str(), snapshot.hasFloorClipPlane ? "YES" : "NO");
        std::printf("HD Face DLL in dist: %s (lazy-load=%s)\n",
            std::filesystem::exists(GetExecutableDir() / L"Kinect20.Face.dll") ? "YES" : "NO",
            settings.hdFaceEnabled ? "ON" : "OFF");
        std::printf("Fusion DLL in dist: %s (lazy-load=%s)\n",
            std::filesystem::exists(GetExecutableDir() / L"Kinect20.Fusion.dll") ? "YES" : "NO",
            fusion.GetSnapshot().dllLoaded ? "ON" : "OFF");
        std::printf("Toggle Self-Test (kinect_v2_ir_rgba OFF->ON): %s\n",
            (smokeToggleSelfTestRan && smokeToggleSelfTestPassed) ? "PASS" : "FAIL");
        std::printf("Resolution Switch Self-Test (Custom 960x540): %s\n",
            (smokeResSelfTestRan && smokeResSelfTestPassed) ? "PASS" : "FAIL");
        std::printf("3D Stage Self-Test (kinect_v2_3d %ux%u): %s\n",
            smoke3dW, smoke3dH,
            smoke3dSelfTestPassed ? "PASS" : "FAIL");

        const bool ok = (finalD3dErrors == 0) &&
                        snapshot.isConnected &&
                        (snapshot.depthFrameCount > 0) &&
                        (snapshot.colorFrameCount > 0) &&
                        allEnabledMatch &&
                        smokeToggleSelfTestPassed &&
                        smokeResSelfTestPassed &&
                        smoke3dSelfTestPassed;
        std::printf("Smoke Test Result: %s\n", ok ? "PASS" : "FAIL");
        return ok ? 0 : 1;
    }

    return 0;
}
