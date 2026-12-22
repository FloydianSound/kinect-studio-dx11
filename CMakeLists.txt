cmake_minimum_required(VERSION 3.20)
project(kinect_studio_dx11 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(POLICY CMP0169)
    cmake_policy(SET CMP0169 OLD)
endif()

include(FetchContent)

# --- nlohmann/json 3.11.3 ---
set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
set(JSON_Install OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE
)

# --- Dear ImGui (docking branch) ---
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG docking
    GIT_SHALLOW TRUE
)

# --- Spout2 (pure DX11 SpoutDX sources only) ---
FetchContent_Declare(
    spout2
    GIT_REPOSITORY https://github.com/leadedge/Spout2.git
    GIT_TAG master
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(nlohmann_json)

FetchContent_GetProperties(imgui)
if(NOT imgui_POPULATED)
    FetchContent_Populate(imgui)
endif()

FetchContent_GetProperties(spout2)
if(NOT spout2_POPULATED)
    FetchContent_Populate(spout2)
endif()

# --- Static library: Dear ImGui (Win32 + DX11 backends) ---
add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp
)
target_include_directories(imgui PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_compile_definitions(imgui PUBLIC UNICODE _UNICODE NOMINMAX)
target_link_libraries(imgui PUBLIC d3d11 dxgi dwmapi)

# --- Static library: Spout2 DX11 (zero OpenGL) ---
set(SPOUTDX_ROOT ${spout2_SOURCE_DIR}/SPOUTSDK/SpoutDirectX/SpoutDX)
set(SPOUTGL_ROOT ${spout2_SOURCE_DIR}/SPOUTSDK/SpoutGL)
add_library(spoutdx STATIC
    ${SPOUTDX_ROOT}/SpoutDX.cpp
    ${SPOUTGL_ROOT}/SpoutCopy.cpp
    ${SPOUTGL_ROOT}/SpoutDirectX.cpp
    ${SPOUTGL_ROOT}/SpoutFrameCount.cpp
    ${SPOUTGL_ROOT}/SpoutSenderNames.cpp
    ${SPOUTGL_ROOT}/SpoutSharedMemory.cpp
    ${SPOUTGL_ROOT}/SpoutUtils.cpp
)
target_include_directories(spoutdx PUBLIC
    ${SPOUTDX_ROOT}
    ${SPOUTGL_ROOT}
)
target_compile_definitions(spoutdx PUBLIC SPOUT_BUILD_STATIC NOMINMAX)
if(MSVC)
    target_compile_options(spoutdx PRIVATE /EHsc)
endif()
target_link_libraries(spoutdx PUBLIC d3d11 dxgi psapi winmm shlwapi version)

# --- Kinect for Windows SDK 2.0 ---
set(KINECT_SDK_DIR "C:/Program Files/Microsoft SDKs/Kinect/v2.0_1409" CACHE PATH "Kinect SDK v2.0 root")
if(NOT EXISTS "${KINECT_SDK_DIR}/inc/Kinect.h")
    message(FATAL_ERROR "Kinect SDK 2.0 not found at ${KINECT_SDK_DIR}")
endif()
set(KINECT_LIB "${KINECT_SDK_DIR}/Lib/x64/Kinect20.lib")
if(NOT EXISTS "${KINECT_LIB}")
    message(FATAL_ERROR "Kinect20.lib not found at ${KINECT_LIB}")
endif()

# --- NuiSensorLib (MIT, Microsoft MixedRealityCompanionKit) for HW Color Camera Exposure ---
set(NUISENSORLIB_DIR "${CMAKE_BINARY_DIR}/_deps/nuisensorlib")
file(MAKE_DIRECTORY "${NUISENSORLIB_DIR}")
if(NOT EXISTS "${NUISENSORLIB_DIR}/NuiSensorLib.h")
    message(STATUS "Downloading NuiSensorLib.h...")
    file(DOWNLOAD
        "https://raw.githubusercontent.com/microsoft/MixedRealityCompanionKit/master/KinectIPD/NuiSensor/NuiSensorLib.h"
        "${NUISENSORLIB_DIR}/NuiSensorLib.h"
        STATUS NUISENSOR_HDR_STATUS
    )
    list(GET NUISENSOR_HDR_STATUS 0 NUISENSOR_HDR_CODE)
    if(NOT NUISENSOR_HDR_CODE EQUAL 0)
        message(FATAL_ERROR "Failed to download NuiSensorLib.h: ${NUISENSOR_HDR_STATUS}")
    endif()
endif()
if(NOT EXISTS "${NUISENSORLIB_DIR}/NuiSensorLib.lib")
    message(STATUS "Downloading NuiSensorLib.lib (x64)...")
    file(DOWNLOAD
        "https://raw.githubusercontent.com/microsoft/MixedRealityCompanionKit/master/KinectIPD/NuiSensor/NuiSensorLib.lib"
        "${NUISENSORLIB_DIR}/NuiSensorLib.lib"
        STATUS NUISENSOR_LIB_STATUS
    )
    list(GET NUISENSOR_LIB_STATUS 0 NUISENSOR_LIB_CODE)
    if(NOT NUISENSOR_LIB_CODE EQUAL 0)
        message(FATAL_ERROR "Failed to download NuiSensorLib.lib: ${NUISENSOR_LIB_STATUS}")
    endif()
endif()

# --- NDI 6 SDK (optional header-only dynamic load of Processing.NDI.Lib.x64.dll) ---
set(NDI_SDK_DIR "C:/Program Files/NDI/NDI 6 SDK" CACHE PATH "NDI 6 SDK root")
set(HAS_NDI_SDK 0)
if(EXISTS "${NDI_SDK_DIR}/Include/Processing.NDI.Lib.h")
    message(STATUS "Found NDI 6 SDK headers at ${NDI_SDK_DIR}/Include")
    set(HAS_NDI_SDK 1)
else()
    message(WARNING "NDI 6 SDK headers not found at ${NDI_SDK_DIR}/Include — NDI output will be disabled")
endif()

# --- Main executable ---
add_executable(kinect-studio-dx11
    src/main.cpp
    src/settings.cpp
    src/d3d11_context.cpp
    src/kinect_camera_control.cpp
    src/kinect_capture.cpp
    src/gpu_pipeline.cpp
    src/stage_3d.cpp
    src/hd_face_tracker.cpp
    src/fusion_scanner.cpp
    src/spout_output.cpp
    src/ndi_output.cpp
    src/ui_studio.cpp
)

target_include_directories(kinect-studio-dx11 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    "${KINECT_SDK_DIR}/inc"
    "${NUISENSORLIB_DIR}"
)
if(HAS_NDI_SDK)
    target_include_directories(kinect-studio-dx11 PRIVATE "${NDI_SDK_DIR}/Include")
endif()

target_compile_definitions(kinect-studio-dx11 PRIVATE
    UNICODE
    _UNICODE
    WIN32_LEAN_AND_MEAN
    NOMINMAX
    HAS_NUISENSOR_LIB=1
    HAS_NDI_SDK=${HAS_NDI_SDK}
)

if(MSVC)
    target_compile_options(kinect-studio-dx11 PRIVATE /W4 /EHsc /permissive- /Zc:__cplusplus /MP)
    target_compile_definitions(kinect-studio-dx11 PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

target_link_libraries(kinect-studio-dx11 PRIVATE
    imgui
    spoutdx
    nlohmann_json::nlohmann_json
    d3d11
    dxgi
    d3dcompiler
    dwmapi
    psapi
    setupapi
    advapi32
    legacy_stdio_definitions
    "${KINECT_LIB}"
    "${NUISENSORLIB_DIR}/NuiSensorLib.lib"
)

# Copy HLSL shaders next to the build executable
add_custom_command(TARGET kinect-studio-dx11 POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:kinect-studio-dx11>/shaders"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/shaders"
        "$<TARGET_FILE_DIR:kinect-studio-dx11>/shaders"
    COMMENT "Copying HLSL shaders next to executable"
)

# Optional Face redistributable (lazy-loaded only when HD Face is enabled)
set(KINECT_FACE_DLL "${KINECT_SDK_DIR}/Redist/Face/x64/Kinect20.Face.dll")
set(KINECT_FACE_DB  "${KINECT_SDK_DIR}/Redist/Face/x64/NuiDatabase")
if(EXISTS "${KINECT_FACE_DLL}")
    add_custom_command(TARGET kinect-studio-dx11 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${KINECT_FACE_DLL}"
            "$<TARGET_FILE_DIR:kinect-studio-dx11>/Kinect20.Face.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${KINECT_FACE_DB}"
            "$<TARGET_FILE_DIR:kinect-studio-dx11>/NuiDatabase"
        COMMENT "Copying Kinect20.Face.dll and NuiDatabase for lazy HD Face tracking"
    )
endif()

# Optional Fusion redistributable (lazy-loaded only when Fusion Scanner is started)
set(KINECT_FUSION_DLL "${KINECT_SDK_DIR}/Redist/Fusion/x64/Kinect20.Fusion.dll")
if(EXISTS "${KINECT_FUSION_DLL}")
    add_custom_command(TARGET kinect-studio-dx11 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${KINECT_FUSION_DLL}"
            "$<TARGET_FILE_DIR:kinect-studio-dx11>/Kinect20.Fusion.dll"
        COMMENT "Copying Kinect20.Fusion.dll for lazy Kinect Fusion scanning"
    )
endif()

# Package portable dist/ directory
set(DIST_DIR "${CMAKE_SOURCE_DIR}/dist")
add_custom_target(package_dist ALL
    DEPENDS kinect-studio-dx11
    COMMAND ${CMAKE_COMMAND} -E make_directory "${DIST_DIR}/shaders"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:kinect-studio-dx11>"
        "${DIST_DIR}/kinect-studio-dx11.exe"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/shaders"
        "${DIST_DIR}/shaders"
    COMMENT "Packaging portable dist/ directory"
)
if(EXISTS "${KINECT_FACE_DLL}")
    add_custom_command(TARGET package_dist POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${KINECT_FACE_DLL}"
            "${DIST_DIR}/Kinect20.Face.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${KINECT_FACE_DB}"
            "${DIST_DIR}/NuiDatabase"
    )
endif()
if(EXISTS "${KINECT_FUSION_DLL}")
    add_custom_command(TARGET package_dist POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${KINECT_FUSION_DLL}"
            "${DIST_DIR}/Kinect20.Fusion.dll"
    )
endif()
