# Kinect v2 Studio DX11

Standalone, pure Windows-native C++17 Kinect v2 bridge and studio app built on **Direct3D 11**, **HLSL**, **Dear ImGui**, the official **Microsoft Kinect for Windows SDK 2.0**, **Spout2 DX11 (zero-copy)**, and **NDI 6**.

Designed to combine `obs-kinect`'s GPU greenscreen pipeline with Kinect SDK 2.0's native tracking, 3D point cloud, audio beamforming, and hardware exposure control—exposing aligned multi-feed textures directly to **Resolume Arena**, **TouchDesigner**, **Synesthesia**, **OBS**, and other creative apps, with zero OpenGL, GLSL, GLFW, Python, OpenCV, or vcpkg dependencies.

![Kinect v2 Studio DX11 — Live Studio 3×3 All Feeds](assets/screenshot.png)

![Kinect v2 Studio DX11 — 3D Studio Point Cloud Stage](assets/screenshot_3d.png)

## Features

### Phase 1 — Core Native Bridge & Greenscreen
- **Decoupled Native Capture:** Independent event-driven `Color` (`1920×1080`) and `Depth` (`512×424`) worker threads using `IColorFrameReader`, `IDepthFrameReader`, non-blocking `IInfrared`, `IBodyIndex`, and `IBody`, plus `ICoordinateMapper` `RG32F` mapping. Depth/IR/Body keep running full speed even if Color slows down.
- **Hardware Color Camera Exposure (30 FPS Lock):** Direct `NuiSensorLib` camera control supporting `Fully Auto`, `Semi-Auto` (default, locks 30 FPS at `33.3 ms` interval with auto analog gain), and `Manual` (integration time + analog/digital gain), plus Auto/Manual white balance and `50 Hz / 60 Hz` anti-flicker.
- **HLSL Compute Depth Cleanup (`cs_5_0`):**
  - Temporal EMA smoothing with jump-threshold reset and Dirty-Depth Hold (`0–8` frames)
  - 3×3 interior hole-closing (unrolled compare-swap sorting network)
  - 3×3 spatial bilateral filter
- **`obs-kinect` HLSL Greenscreen Pipeline:**
  - Modes: `Body or Depth`, `BodyIndex`, `BodyIndex + Depth Gate`, `Depth Key`, `Depth Key (Inverted)`, `IR Intensity`, `Opaque`
  - Dual-handle Depth Range slider (`500–4500 mm`, opt-in `350–8000 mm`) + Far Fade
  - Separable Mask Choke (`-8..+8`), separable Gaussian Blur (`0–8` passes), optional `RGB-Guided Edge Snap`, Premultiply Alpha, GPU Exposure (EV) & Gain
- **Unified Output Resolution & Custom Crop Offset:**
  - Choose `1920×1080 (1080p)`, `1280×720 (720p)`, `512×424 (Native)`, or `Custom` (`64–3840 × 64–2160`).
  - All processed Spout2 feeds (including the 3D Stage) share the exact same aligned resolution.
  - Custom resolution supports `Crop (Fill)` (with `Crop Offset X/Y` slider + `Center` button), `Fit (Letterbox)`, and `Stretch`.
- **10 Zero-Copy Spout2 DX11 Feeds:**
  - **Primary Keyed RGBA (default ON):** `kinect_v2_rgba`, `kinect_v2_ir_rgba`, `kinect_v2_depth_rgba`
  - **3D Stage:** `kinect_v2_3d` (dynamically matches the unified output resolution)
  - **Specialty / Advanced (default OFF):**
    - Processed (aligned to output resolution): `kinect_v2_mask`, `kinect_v2_sensors`, `kinect_v2_hybrid`
    - Raw hardware native: `kinect_v2_color` (`1920×1080`), `kinect_v2_ir` (`512×424`), `kinect_v2_depth` (`512×424`, grayscale / colormap / `RGBA16_UNORM` 16-bit)
- **Studio UI:** Dark Win11 DPI-scaled Dear ImGui interface with `2×2 Primary`, `3×3 All Feeds`, and `Single Hero` views (double-click any tile to toggle hero view), live `W×H` badges with green Spout active indicators, alpha checkerboard, and persistent `settings.json` next to the executable.

### Phase 2 — NDI 6 & Studio Polish
- **NDI 6 Output (`KinectV2-Studio`):** Async double-buffered D3D11 staging readback with dynamic runtime loading (`NDI_RUNTIME_DIR_V6` / `Processing.NDI.Lib.x64.dll`) and feed selector (`Output Layer`, `Color`, `Depth`, `Active IR`, `3D Stage`).
- **Paintable Static Visibility Mask:** `Keep` / `Hide` / `Erase` brush saved locally to `visibility_mask.bin` next to the executable.
- **Background Effects:** `Remove BG (RGBA)`, `Blur Background`, and `Solid Color Backdrop`.
- **Preview-Only 2D Skeleton Overlay & Live Pixel Probe:** Kinect Studio 2.0-style 24-bone skeleton overlay and hover readout for Depth, XYZ, IR, and Body index kept strictly in the preview UI (never baked into live Spout/NDI outputs).

### Phase 3 — 3D Studio, Audio Beamforming & HD Face
- **`3D Studio` Tab (HLSL Point Cloud & Sphere Impostors):** Real-time GPU 3D point cloud / shaded sphere-impostor renderer outputting `kinect_v2_3d` over Spout2 DX11 and NDI 6 at the unified output resolution.
- **4-DOF Floor Leveling & Camera Presets:** Automatic floor leveling using SDK `FloorClipPlane` with RANSAC fallback plus Height/Yaw trim; orbit/pan/zoom camera with `Front`, `Side`, `Top`, `POV`, and `Reset` presets.
- **Preview-Only 3D Gizmos:** `Floor Grid`, `Frustum`, `3D Skeleton`, `Mic Field`, and `HD Face Mesh` render in the preview viewport by default, with an opt-in **Include Gizmos in Spout / NDI** toggle (`stage3dOutputGizmos`).
- **`Audio & Beam` Tab:** Native `IAudioBeam` polar beam radar, live 16 kHz PCM waveform, RMS/Peak dBFS meters, beam angle history, and Automatic/Manual steering (`-50°..+50°`).
- **Optional Lazy-Loaded HD Face:** Dynamically loads `Kinect20.Face.dll` on demand (zero overhead when disabled) for 1347-vertex face mesh, head pose (Yaw/Pitch/Roll), and animation units.

### Phase 4 — Kinect Fusion 3D Scanner
- **Lazy-Loaded `Kinect20.Fusion.dll`:** Dynamically loads Kinect Fusion only when you click **Start / Load Scanner** (zero overhead when idle).
- **GPU (C++ AMP) with CPU Fallback:** Configurable `Density` (`64`/`128`/`256` vpm), `Grid Size` (`256³`/`384³`/`512³`), and `Min/Max Depth` clip, with live `512×424` shaded preview.
- **Mesh Export:** One-click marching-cubes export to **ASCII `.ply`** and **Wavefront `.obj`** (with normals) saved to `scans\` next to the executable, plus **Open Scans Folder**.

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

## Roadmap

- **Optional Extras:** Extra `512×424` RGB+IR fusion shaders (`IR Luma + RGB Chroma`, `Hybrid Normals`, `Shader Seed`) as needed.
