# Kinect v2 Studio DX11

Standalone, pure Windows-native C++17 Kinect v2 bridge and studio app built on **Direct3D 11**, **HLSL**, **Dear ImGui**, the official **Microsoft Kinect for Windows SDK 2.0**, **Spout2 DX11 (zero-copy)**, and **NDI 6**.

Designed to combine `obs-kinect`'s GPU greenscreen pipeline with Kinect SDK 2.0's native tracking, 3D point cloud, audio beamforming, Kinect Fusion scanning, and hardware exposure control—exposing aligned multi-feed textures directly to **Resolume Arena**, **TouchDesigner**, **Synesthesia**, **OBS**, and other creative apps, with zero OpenGL, GLSL, GLFW, Python, OpenCV, or vcpkg dependencies.

![Kinect v2 Studio DX11 — Live Studio](assets/screenshot.png)

![Kinect v2 Studio DX11 — 3D Studio Point Cloud Stage](assets/screenshot_3d.png)

## Features

### Core Native Bridge & Greenscreen (`v0.1`–`v0.6`)
- **Hybrid MultiSource Sync + Decoupled Color (`~0.35%` CPU):** Combines `Depth | Infrared | BodyIndex | Body` on one hardware-synced `IMultiSourceFrameReader` (zero 33 ms BodyIndex lag) while keeping `IColorFrameReader` independent so low-light 15 FPS color never throttles depth, skeletons, or 3D.
- **Hardware Color Camera Exposure (30 FPS Lock):** Direct `NuiSensorLib` camera control supporting `Fully Auto`, `Semi-Auto` (default, locks 30 FPS at `33.3 ms` interval with auto analog gain), and `Manual` (integration time + analog/digital gain), plus Auto/Manual white balance and `50 Hz / 60 Hz` anti-flicker.
- **HLSL Compute Depth & BodyIndex Cleanup (`cs_5_0`):**
  - Temporal EMA smoothing with jump-threshold reset and Dirty-Depth Hold (`0–8` frames)
  - BodyIndex Temporal Hold (`0–8` frames) to eliminate single-frame body-tracking dropout flicker
  - 3×3 interior hole-closing (unrolled compare-swap sorting network)
  - 3×3 spatial bilateral filter
- **`obs-kinect` HLSL Greenscreen Pipeline:**
  - Modes: `Body or Depth`, `BodyIndex`, `BodyIndex + Depth Gate`, `Depth Key`, `Depth Key (Inverted)`, `IR Intensity`, `Opaque`
  - Exact `+0.5` texel-center coordinate mapping, branch-before-sample keying, and bilinear `R16_UNORM` IR sampling with parallax-hole edge fallback
  - Dual-handle Depth Range slider (`500–4500 mm`, opt-in `350–8000 mm`) + Far Fade
  - Separable Mask Choke (`-8..+8`), separable Gaussian Blur (`0–8` passes), optional `RGB-Guided Edge Snap`, Premultiply Alpha, GPU Exposure (EV) & Gain
- **Unified Output Resolution & Custom Crop Offset:**
  - Choose `1920×1080 (1080p)`, `1280×720 (720p)`, `512×424 (Native)`, or `Custom` (`64–3840 × 64–2160`).
  - All processed Spout2 feeds (including the 3D Stage) share the exact same aligned resolution.
  - Custom resolution supports `Crop (Fill)` (with `Crop Offset X/Y` slider + `Center` button), `Fit (Letterbox)`, and `Stretch`.
- **8 Lean, Zero-Copy Spout2 DX11 Feeds (Lazy-Allocated):**
  - **Primary Keyed RGBA:** `kinect_v2_rgba` (default ON), `kinect_v2_ir_rgba` (default OFF), `kinect_v2_depth_rgba` (default OFF)
  - **3D Stage:** `kinect_v2_3d` (default OFF, transparent RGBA background by default, dynamically matches output resolution)
  - **Specialty / Advanced (default OFF):**
    - Processed (aligned to output resolution): `kinect_v2_mask` (standalone luma matte)
    - Raw hardware native: `kinect_v2_color` (`1920×1080`), `kinect_v2_ir` (`512×424`), `kinect_v2_depth` (`512×424`, grayscale / colormap / `RGBA16_UNORM` 16-bit)

### Performance & Live Show Controls (`v0.5`–`v0.6`)
- **Global Power Bar (`[RUN]` / `[IDLE]` / `[OFF]`):** Master toggles for `2D`, `3D`, and `Audio` with live execution badges, immediate VRAM release when powered off, and a **Solo Tab** toggle to automatically pause inactive tabs while experimenting.
- **Live Show Mode (`Pause Preview`) & Auto-Minimize Sleep:** Hides ImGui preview tiles (and skips UI rendering/swapchain Present automatically when minimized to the taskbar) so Resolume gets maximum GPU headroom while active Spout2 / NDI 6 outputs keep streaming at full 30 FPS.
- **True 30 Hz Decoupled Dirty-Gating & Lazy RTs:** Separates Color-dirty vs. Depth/Mask-dirty execution so GPU passes, Spout2 copies, and NDI 6 readbacks run strictly at sensor cadence (~30 Hz), with zero VRAM allocated for disabled feeds or an unopened 3D tab.
- **Live GPU Shader Telemetry:** Non-blocking D3D11 timestamp queries (`GPU X.XX ms`) with hover breakdown (`Depth/Body CS`, `2D Greenscreen`, `3D Stage`).

### NDI 6 & Studio Polish (`v0.2`–`v0.6`)
- **NDI 6 Output (`KinectV2-Studio`):** Async double-buffered D3D11 staging readback with dynamic runtime loading (`NDI_RUNTIME_DIR_V6` / `Processing.NDI.Lib.x64.dll`) and feed selector (`Output Layer`, `Color`, `Depth`, `Active IR`, `3D Stage`).
- **Paintable Static Visibility Mask + Live Overlay:** `Keep` / `Hide` / `Erase` brush saved locally to `visibility_mask.bin`, with a preview-only green/red overlay toggle (`Show Overlay`, never baked into live Spout/NDI outputs).
- **Background Effects:** `Remove BG (RGBA)`, `Blur Background`, and `Solid Color Backdrop`.
- **Preview-Only 2D Skeleton Overlay & Live Pixel Probe:** Kinect Studio 2.0-style 24-bone skeleton overlay and hover readout for Depth, XYZ, IR, and Body index kept strictly in the preview UI.
- **Studio UI:** Dark Win11 DPI-scaled Dear ImGui interface with `2×2 Primary`, `All Feeds (7)`, and `Single Hero` views (double-click any tile to toggle hero view), GPU tiled alpha checkerboard, live `W×H` badges, and persistent `settings.json` next to the executable.

### 3D Studio, Audio Beamforming & HD Face (`v0.3`–`v0.5`)
- **`3D Studio` Tab (HLSL Point Cloud & Sphere Impostors):** Real-time GPU 3D point cloud / shaded sphere-impostor renderer outputting transparent RGBA `kinect_v2_3d` over Spout2 DX11 and NDI 6 at the unified output resolution.
- **Point Shading & Color Modes:** `Live RGB`, `Active IR`, customizable 3-stop `Depth Gradient` (with live preview bar + `Default` / `Thermal` / `Mono` / `Neon` presets), `Body Color`, `Solid Color` (inline color picker), and matte sculpted `Clay` shading.
- **4-DOF Floor Leveling & Camera Presets:** Automatic floor leveling using SDK `FloorClipPlane` with RANSAC fallback plus Height/Yaw trim; orbit/pan/zoom camera with `Front`, `Side`, `Top`, `POV`, and `Reset` presets.
- **Preview-Only 3D Gizmos:** `Floor Grid`, `Frustum`, `3D Skeleton`, `Mic Field`, and `HD Face Mesh` render in the preview viewport by default, with an opt-in **Include Gizmos in Spout / NDI** toggle (`stage3dOutputGizmos`).
- **`Audio & Beam` Tab:** Native `IAudioBeam` polar beam radar, live 16 kHz PCM waveform, RMS/Peak dBFS meters, beam angle history, and Automatic/Manual steering (`-50°..+50°`).
- **Optional Lazy-Loaded HD Face:** Dynamically loads `Kinect20.Face.dll` on demand (zero overhead when disabled) for 1347-vertex face mesh, head pose (Yaw/Pitch/Roll), and animation units.

### Kinect Fusion 3D Scanner (`v0.4`–`v0.6`)
- **Lazy-Loaded `Kinect20.Fusion.dll`:** Dynamically loads Kinect Fusion only when you click **Start / Load Scanner** (zero overhead when idle).
- **GPU (C++ AMP) with CPU Fallback:** Configurable `Density` (`64`/`128`/`256` vpm), `Grid Size` (`256³`/`384³`/`512³`), and `Min/Max Depth` clip, with live `512×424` shaded preview.
- **Async Mesh Export:** Non-blocking background export to **ASCII `.ply`** and **Wavefront `.obj`** (with normals) saved to `scans\` next to the executable, keeping UI, Spout2, and NDI responsive during export.

## Requirements

- **OS:** Windows 10 / 11 (x64)
- **Hardware:** Microsoft Kinect for Windows v2 sensor + USB 3.0 adapter
- **SDK:** [Kinect for Windows SDK 2.0](https://www.microsoft.com/en-us/download/details.aspx?id=44561) (expected at `C:/Program Files/Microsoft SDKs/Kinect/v2.0_1409`)
- **Optional Runtime:** NDI 6 Runtime (for `KinectV2-Studio` NDI output)
- **Build Tools:** Visual Studio 2022 (or Build Tools, MSVC v143), Windows SDK, CMake 3.20+, Ninja, Git

All other dependencies are fetched automatically by CMake `FetchContent`:
- `nlohmann/json` (`v3.11.3`)
- `ocornut/imgui` (`docking` branch, Win32 + DX11 backends only)
- `leadedge/Spout2` (`master`, pure DX11 `SpoutDX` sources only)
- `NuiSensorLib.h` / `NuiSensorLib.lib` (x64, Microsoft `MixedRealityCompanionKit`)

## Build & Run

From a VS 2022 **x64 Native Tools Command Prompt** (or after calling `vcvars64.bat`):

```cmd
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --target package_dist
```

This builds `build\kinect-studio-dx11.exe` and packages a portable copy into `dist\` (`dist\kinect-studio-dx11.exe`, `dist\shaders\*.hlsl`, `dist\Kinect20.Face.dll`, `dist\NuiDatabase\`, and `dist\Kinect20.Fusion.dll`).

Run the app:

```cmd
dist\kinect-studio-dx11.exe
```

Or run a headless-exit smoke test against a live Kinect v2:

```cmd
dist\kinect-studio-dx11.exe --smoke-test 5
```
