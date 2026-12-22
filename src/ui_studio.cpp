#include "ui_studio.h"

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cstdio>

namespace
{
    void DrawCheckerboard(ImDrawList* dl, const ImVec2& pMin, const ImVec2& pMax, float cellSize)
    {
        const ImU32 c0 = IM_COL32(34, 37, 42, 255);
        const ImU32 c1 = IM_COL32(50, 54, 62, 255);
        dl->PushClipRect(pMin, pMax, true);
        dl->AddRectFilled(pMin, pMax, c0);
        int rows = static_cast<int>((pMax.y - pMin.y) / cellSize) + 1;
        int cols = static_cast<int>((pMax.x - pMin.x) / cellSize) + 1;
        for (int r = 0; r < rows; ++r)
        {
            for (int c = (r & 1); c < cols; c += 2)
            {
                ImVec2 a(pMin.x + c * cellSize, pMin.y + r * cellSize);
                ImVec2 b(std::min(a.x + cellSize, pMax.x), std::min(a.y + cellSize, pMax.y));
                dl->AddRectFilled(a, b, c1);
            }
        }
        dl->PopClipRect();
    }

    ImVec2 FitAspect(const ImVec2& avail, uint32_t texW, uint32_t texH)
    {
        if (texW == 0 || texH == 0 || avail.x <= 1.0f || avail.y <= 1.0f)
            return ImVec2(1.0f, 1.0f);
        const float aspect = static_cast<float>(texW) / static_cast<float>(texH);
        float w = avail.x;
        float h = w / aspect;
        if (h > avail.y)
        {
            h = avail.y;
            w = h * aspect;
        }
        return ImVec2(std::max(1.0f, w), std::max(1.0f, h));
    }

    void DrawSpoutRow(const char* label, bool* enabled, const SpoutFeedStatus& st)
    {
        ImGui::Checkbox(label, enabled);
        ImGui::SameLine();
        if (st.active)
            ImGui::TextColored(ImVec4(0.24f, 0.90f, 0.50f, 1.0f), "LIVE %ux%u", st.width, st.height);
        else
            ImGui::TextDisabled("OFF");
    }
}

void StudioUI::ApplyTheme(float dpiScale)
{
    ImGuiStyle& s = ImGui::GetStyle();
    s = ImGuiStyle{};
    ImGui::StyleColorsDark(&s);

    s.WindowRounding = 0.0f;
    s.ChildRounding = 6.0f;
    s.FrameRounding = 4.0f;
    s.GrabRounding = 4.0f;
    s.PopupRounding = 5.0f;
    s.TabRounding = 4.0f;
    s.ScrollbarRounding = 6.0f;
    s.FrameBorderSize = 1.0f;
    s.ChildBorderSize = 1.0f;
    s.WindowPadding = ImVec2(10.0f, 10.0f);
    s.FramePadding = ImVec2(8.0f, 4.0f);
    s.ItemSpacing = ImVec2(8.0f, 6.0f);

    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg]         = ImVec4(0.075f, 0.082f, 0.098f, 1.00f);
    c[ImGuiCol_ChildBg]          = ImVec4(0.095f, 0.105f, 0.125f, 1.00f);
    c[ImGuiCol_PopupBg]          = ImVec4(0.10f, 0.11f, 0.135f, 0.98f);
    c[ImGuiCol_Border]           = ImVec4(0.20f, 0.23f, 0.28f, 0.65f);
    c[ImGuiCol_FrameBg]          = ImVec4(0.13f, 0.145f, 0.175f, 1.00f);
    c[ImGuiCol_FrameBgHovered]   = ImVec4(0.17f, 0.195f, 0.235f, 1.00f);
    c[ImGuiCol_FrameBgActive]    = ImVec4(0.20f, 0.24f, 0.30f, 1.00f);
    c[ImGuiCol_Header]           = ImVec4(0.14f, 0.27f, 0.33f, 0.90f);
    c[ImGuiCol_HeaderHovered]    = ImVec4(0.16f, 0.36f, 0.44f, 0.95f);
    c[ImGuiCol_HeaderActive]     = ImVec4(0.14f, 0.48f, 0.56f, 1.00f);
    c[ImGuiCol_Button]           = ImVec4(0.15f, 0.175f, 0.215f, 1.00f);
    c[ImGuiCol_ButtonHovered]    = ImVec4(0.18f, 0.28f, 0.34f, 1.00f);
    c[ImGuiCol_ButtonActive]     = ImVec4(0.12f, 0.50f, 0.58f, 1.00f);
    c[ImGuiCol_SliderGrab]       = ImVec4(0.12f, 0.72f, 0.80f, 1.00f);
    c[ImGuiCol_SliderGrabActive] = ImVec4(0.28f, 0.88f, 0.95f, 1.00f);
    c[ImGuiCol_CheckMark]        = ImVec4(0.18f, 0.84f, 0.90f, 1.00f);
    c[ImGuiCol_Tab]              = ImVec4(0.11f, 0.125f, 0.15f, 1.00f);
    c[ImGuiCol_TabHovered]       = ImVec4(0.16f, 0.36f, 0.43f, 1.00f);
    c[ImGuiCol_TabSelected]      = ImVec4(0.12f, 0.45f, 0.53f, 1.00f);
    c[ImGuiCol_Text]             = ImVec4(0.91f, 0.94f, 0.97f, 1.00f);
    c[ImGuiCol_TextDisabled]     = ImVec4(0.50f, 0.55f, 0.62f, 1.00f);

    s.ScaleAllSizes(dpiScale);
}

bool StudioUI::DrawDualRangeSlider(
    const char* label,
    float* minVal,
    float* maxVal,
    float rangeMin,
    float rangeMax,
    const char* unit,
    float dpiScale)
{
    bool changed = false;
    ImGui::PushID(label);

    char headerBuf[128];
    std::snprintf(headerBuf, sizeof(headerBuf), "%s  (%.0f - %.0f %s)", label, *minVal, *maxVal, unit);
    ImGui::TextUnformatted(headerBuf);

    const float width = ImGui::GetContentRegionAvail().x;
    const float height = 24.0f * dpiScale;
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const ImGuiID id = ImGui::GetID("##dualtrack");

    ImGui::InvisibleButton("##dualtrack", ImVec2(width, height));
    const bool hovered = ImGui::IsItemHovered();
    const bool active = ImGui::IsItemActive();

    const float padX = 8.0f * dpiScale;
    const float trackL = pos.x + padX;
    const float trackR = pos.x + width - padX;
    const float trackW = std::max(1.0f, trackR - trackL);
    const float centerY = pos.y + height * 0.5f;
    const float span = std::max(1.0f, rangeMax - rangeMin);

    auto valToX = [&](float v) { return trackL + std::clamp((v - rangeMin) / span, 0.0f, 1.0f) * trackW; };
    auto xToVal = [&](float x) { return rangeMin + std::clamp((x - trackL) / trackW, 0.0f, 1.0f) * span; };

    float xMin = valToX(*minVal);
    float xMax = valToX(*maxVal);
    const float mouseX = ImGui::GetIO().MousePos.x;

    if (ImGui::IsItemActivated())
    {
        float dMin = std::abs(mouseX - xMin);
        float dMax = std::abs(mouseX - xMax);
        m_activeDualId = id;
        m_activeDualHandle = (dMin <= dMax) ? 1 : 2;
    }

    if (active && m_activeDualId == id)
    {
        float v = std::round(xToVal(mouseX) / 10.0f) * 10.0f;
        if (m_activeDualHandle == 1)
        {
            float clamped = std::clamp(v, rangeMin, *maxVal - 50.0f);
            if (clamped != *minVal) { *minVal = clamped; changed = true; }
        }
        else if (m_activeDualHandle == 2)
        {
            float clamped = std::clamp(v, *minVal + 50.0f, rangeMax);
            if (clamped != *maxVal) { *maxVal = clamped; changed = true; }
        }
        xMin = valToX(*minVal);
        xMax = valToX(*maxVal);
    }
    else if (!active && m_activeDualId == id)
    {
        m_activeDualHandle = 0;
        m_activeDualId = 0;
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float trackH = 6.0f * dpiScale;
    dl->AddRectFilled(
        ImVec2(trackL, centerY - trackH * 0.5f),
        ImVec2(trackR, centerY + trackH * 0.5f),
        IM_COL32(36, 42, 52, 255), trackH * 0.5f);
    dl->AddRectFilled(
        ImVec2(xMin, centerY - trackH * 0.5f),
        ImVec2(xMax, centerY + trackH * 0.5f),
        IM_COL32(30, 185, 204, 255), trackH * 0.5f);

    const float knobR = 7.0f * dpiScale;
    const bool minHi = (m_activeDualId == id && m_activeDualHandle == 1) || (hovered && std::abs(mouseX - xMin) <= std::abs(mouseX - xMax));
    const bool maxHi = (m_activeDualId == id && m_activeDualHandle == 2) || (hovered && std::abs(mouseX - xMax) < std::abs(mouseX - xMin));

    dl->AddCircleFilled(ImVec2(xMin, centerY), knobR, minHi ? IM_COL32(90, 235, 250, 255) : IM_COL32(220, 235, 242, 255));
    dl->AddCircle(ImVec2(xMin, centerY), knobR, IM_COL32(16, 20, 26, 255), 16, 1.5f);
    dl->AddCircleFilled(ImVec2(xMax, centerY), knobR, maxHi ? IM_COL32(255, 195, 90, 255) : IM_COL32(245, 165, 65, 255));
    dl->AddCircle(ImVec2(xMax, centerY), knobR, IM_COL32(16, 20, 26, 255), 16, 1.5f);

    ImGui::PopID();
    return changed;
}

void StudioUI::DrawFeedTile(
    const char* id,
    const char* title,
    ID3D11ShaderResourceView* srv,
    uint32_t texW,
    uint32_t texH,
    const ImVec2& tileSize,
    bool drawCheckerboard,
    bool spoutLive,
    bool& outDoubleClicked,
    float dpiScale)
{
    outDoubleClicked = false;
    ImGui::BeginChild(id, tileSize, ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 fitted = FitAspect(avail, texW, texH);
    const ImVec2 cursorStart = ImGui::GetCursorScreenPos();
    const ImVec2 imgMin(
        cursorStart.x + (avail.x - fitted.x) * 0.5f,
        cursorStart.y + (avail.y - fitted.y) * 0.5f);
    const ImVec2 imgMax(imgMin.x + fitted.x, imgMin.y + fitted.y);

    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (drawCheckerboard)
        DrawCheckerboard(dl, imgMin, imgMax, 12.0f * dpiScale);
    else
        dl->AddRectFilled(imgMin, imgMax, IM_COL32(10, 12, 16, 255));

    if (srv)
    {
        dl->AddImage(
            reinterpret_cast<ImTextureID>(srv),
            imgMin, imgMax,
            ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f));
    }

    ImGui::SetCursorScreenPos(imgMin);
    ImGui::InvisibleButton("##tilehit", fitted);
    if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        outDoubleClicked = true;

    char badge[96];
    std::snprintf(badge, sizeof(badge), "%s  %ux%u", title, texW, texH);
    const ImVec2 textSz = ImGui::CalcTextSize(badge);
    const ImVec2 pillPad(6.0f * dpiScale, 2.5f * dpiScale);
    const float dotSpace = spoutLive ? 12.0f * dpiScale : 0.0f;
    const ImVec2 pillMin(cursorStart.x + 2.0f * dpiScale, cursorStart.y + 2.0f * dpiScale);
    const ImVec2 pillMax(pillMin.x + textSz.x + pillPad.x * 2.0f + dotSpace, pillMin.y + textSz.y + pillPad.y * 2.0f);
    dl->AddRectFilled(pillMin, pillMax, IM_COL32(10, 14, 20, 210), 4.0f * dpiScale);
    dl->AddRect(pillMin, pillMax, spoutLive ? IM_COL32(55, 215, 125, 175) : IM_COL32(50, 175, 195, 130), 4.0f * dpiScale);
    if (spoutLive)
    {
        dl->AddCircleFilled(
            ImVec2(pillMin.x + pillPad.x + 3.5f * dpiScale, (pillMin.y + pillMax.y) * 0.5f),
            3.5f * dpiScale,
            IM_COL32(60, 230, 128, 255));
    }
    dl->AddText(ImVec2(pillMin.x + pillPad.x + dotSpace, pillMin.y + pillPad.y), IM_COL32(232, 244, 250, 255), badge);

    ImGui::EndChild();
}

StudioActions StudioUI::Render(
    AppSettings& settings,
    const GpuPipeline& gpu,
    const StudioTelemetry& tel,
    float dpiScale)
{
    StudioActions actions{};

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos);
    ImGui::SetNextWindowSize(vp->Size);

    const ImGuiWindowFlags rootFlags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f * dpiScale, 6.0f * dpiScale));
    ImGui::Begin("##StudioRoot", nullptr, rootFlags);
    ImGui::PopStyleVar();

    if (ImGui::BeginTabBar("##MainTabs"))
    {
        if (ImGui::BeginTabItem("Live Studio"))
        {
            ImGui::SameLine();
            int activeSpoutCount = 0;
            for (const auto& st : tel.spoutStatus)
                if (st.active) ++activeSpoutCount;

            char telBuf[240];
            std::snprintf(
                telBuf, sizeof(telBuf),
                "UI %.0f | Color %.1f | Depth %.1f | Bodies %d | Spout %d | RAM %.0f MB | D3D Err %u",
                tel.renderFps, tel.colorFps, tel.depthFps,
                tel.trackedBodies, activeSpoutCount,
                tel.workingSetMb, tel.d3d11Errors);
            const float rightStart = ImGui::GetWindowWidth() - ImGui::CalcTextSize(telBuf).x - 20.0f * dpiScale;
            if (rightStart > ImGui::GetCursorPosX() + 16.0f * dpiScale)
                ImGui::SetCursorPosX(rightStart);

            const ImVec4 telColor = (tel.d3d11Errors == 0)
                ? ImVec4(0.65f, 0.88f, 0.92f, 1.0f)
                : ImVec4(1.00f, 0.42f, 0.36f, 1.0f);
            ImGui::TextColored(telColor, "%s", telBuf);

            const float inspectorW = 355.0f * dpiScale;
            const ImVec2 bodyAvail = ImGui::GetContentRegionAvail();

            // Left Inspector
            ImGui::BeginChild("##Inspector", ImVec2(inspectorW, bodyAvail.y), ImGuiChildFlags_Borders);
            {
                // Sensor
                if (ImGui::CollapsingHeader("Kinect v2 Sensor", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    const ImVec4 dotCol = tel.kinectAvailable
                        ? ImVec4(0.22f, 0.90f, 0.48f, 1.0f)
                        : (tel.kinectConnected ? ImVec4(0.96f, 0.76f, 0.22f, 1.0f) : ImVec4(0.88f, 0.34f, 0.34f, 1.0f));
                    ImGui::TextColored(dotCol, "%s", tel.statusText.c_str());

                    if (tel.kinectConnected)
                    {
                        if (ImGui::Button("Disconnect", ImVec2(120.0f * dpiScale, 0)))
                            actions.requestDisconnect = true;
                    }
                    else
                    {
                        if (ImGui::Button("Connect", ImVec2(120.0f * dpiScale, 0)))
                            actions.requestConnect = true;
                    }
                    ImGui::SameLine();
                    ImGui::Checkbox("Auto-Connect", &settings.autoConnect);
                }

                // Output & Spout2 DX11
                if (ImGui::CollapsingHeader("Output & Spout2 DX11", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    if (!m_customDraftInit)
                    {
                        m_customDraftW = settings.customWidth;
                        m_customDraftH = settings.customHeight;
                        m_customDraftInit = true;
                    }

                    const char* resItems[] = {
                        "1920x1080 (1080p)",
                        "1280x720 (720p)",
                        "512x424 (Native)",
                        "Custom"
                    };
                    int resIdx = static_cast<int>(settings.outputResolution);
                    if (ImGui::Combo("Output Resolution", &resIdx, resItems, IM_ARRAYSIZE(resItems)))
                    {
                        settings.outputResolution = static_cast<OutputResolution>(resIdx);
                        m_customDraftW = settings.customWidth;
                        m_customDraftH = settings.customHeight;
                        actions.resolutionChanged = true;
                    }

                    if (settings.outputResolution == OutputResolution::Custom)
                    {
                        const float boxW = 92.0f * dpiScale;
                        ImGui::SetNextItemWidth(boxW);
                        bool enterW = ImGui::InputInt("W##customW", &m_customDraftW, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue);
                        bool blurW = ImGui::IsItemDeactivatedAfterEdit();
                        ImGui::SameLine();
                        ImGui::SetNextItemWidth(boxW);
                        bool enterH = ImGui::InputInt("H##customH", &m_customDraftH, 0, 0, ImGuiInputTextFlags_EnterReturnsTrue);
                        bool blurH = ImGui::IsItemDeactivatedAfterEdit();
                        ImGui::SameLine();
                        bool clickedApply = ImGui::Button("Apply");

                        if (enterW || blurW || enterH || blurH || clickedApply)
                        {
                            m_customDraftW = std::clamp(m_customDraftW, 64, 3840);
                            m_customDraftH = std::clamp(m_customDraftH, 64, 2160);
                            if (m_customDraftW != settings.customWidth || m_customDraftH != settings.customHeight)
                            {
                                settings.customWidth = m_customDraftW;
                                settings.customHeight = m_customDraftH;
                                actions.resolutionChanged = true;
                            }
                        }

                        const char* aspectItems[] = { "Crop (Fill)", "Fit (Letterbox)", "Stretch" };
                        int aspectIdx = static_cast<int>(settings.customScaleMode);
                        if (ImGui::Combo("Aspect Mode", &aspectIdx, aspectItems, IM_ARRAYSIZE(aspectItems)))
                            settings.customScaleMode = static_cast<CustomScaleMode>(aspectIdx);

                        if (settings.customScaleMode == CustomScaleMode::Crop)
                        {
                            const float srcAspect = static_cast<float>(KinectCapture::kColorWidth) / static_cast<float>(KinectCapture::kColorHeight);
                            const float dstAspect = static_cast<float>(settings.customWidth) / static_cast<float>(std::max(1, settings.customHeight));
                            if (dstAspect < srcAspect - 0.001f)
                            {
                                ImGui::SetNextItemWidth(170.0f * dpiScale);
                                ImGui::SliderFloat("Crop Offset X", &settings.customCropOffsetX, -1.0f, 1.0f, "%+.2f");
                                ImGui::SameLine();
                                if (ImGui::SmallButton("Center##cropX"))
                                    settings.customCropOffsetX = 0.0f;
                            }
                            else if (dstAspect > srcAspect + 0.001f)
                            {
                                ImGui::SetNextItemWidth(170.0f * dpiScale);
                                ImGui::SliderFloat("Crop Offset Y", &settings.customCropOffsetY, -1.0f, 1.0f, "%+.2f");
                                ImGui::SameLine();
                                if (ImGui::SmallButton("Center##cropY"))
                                    settings.customCropOffsetY = 0.0f;
                            }
                            else
                            {
                                ImGui::TextDisabled("Exact 16:9 (no crop to offset)");
                            }
                        }
                    }

                    ImGui::Separator();
                    ImGui::TextDisabled("Primary Keyed Feeds (%ux%u aligned):", gpu.GetOutputWidth(), gpu.GetOutputHeight());
                    DrawSpoutRow("kinect_v2_rgba",       &settings.spoutRgbaEnabled,      tel.spoutStatus[static_cast<int>(SpoutFeedId::Rgba)]);
                    DrawSpoutRow("kinect_v2_ir_rgba",    &settings.spoutIrRgbaEnabled,    tel.spoutStatus[static_cast<int>(SpoutFeedId::IrRgba)]);
                    DrawSpoutRow("kinect_v2_depth_rgba", &settings.spoutDepthRgbaEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::DepthRgba)]);

                    const char* depthStyles[] = { "Grayscale (Near=White)", "Colormap", "16-bit (TD Raw Depth)" };
                    int dStyle = static_cast<int>(settings.depthFeedStyle);
                    if (ImGui::Combo("Depth Style", &dStyle, depthStyles, IM_ARRAYSIZE(depthStyles)))
                        settings.depthFeedStyle = static_cast<DepthFeedStyle>(dStyle);

                    ImGui::Spacing();
                    if (ImGui::TreeNode("Specialty / Advanced Feeds"))
                    {
                        ImGui::TextDisabled("Processed (%ux%u aligned):", gpu.GetOutputWidth(), gpu.GetOutputHeight());
                        DrawSpoutRow("kinect_v2_mask",    &settings.spoutMaskEnabled,    tel.spoutStatus[static_cast<int>(SpoutFeedId::Mask)]);
                        DrawSpoutRow("kinect_v2_sensors", &settings.spoutSensorsEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Sensors)]);
                        DrawSpoutRow("kinect_v2_hybrid",  &settings.spoutHybridEnabled,  tel.spoutStatus[static_cast<int>(SpoutFeedId::Hybrid)]);

                        const char* packModes[] = { "R=Depth G=IR B=Mask A=1", "RG=Depth16 B=IR A=Mask" };
                        int pMode = static_cast<int>(settings.sensorsPackMode);
                        if (ImGui::Combo("Sensors Pack", &pMode, packModes, IM_ARRAYSIZE(packModes)))
                            settings.sensorsPackMode = static_cast<SensorsPackMode>(pMode);

                        ImGui::SliderFloat("Hybrid IR Blend", &settings.hybridIrBlend, 0.0f, 1.0f, "%.2f");
                        ImGui::SliderFloat("Hybrid Chroma", &settings.hybridChromaBoost, 0.0f, 2.0f, "%.2f");
                        ImGui::Checkbox("Mask Hybrid Alpha", &settings.hybridApplyMask);

                        ImGui::Separator();
                        ImGui::TextDisabled("Raw Sensor (native hardware res):");
                        DrawSpoutRow("kinect_v2_color", &settings.spoutColorEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Color)]);
                        DrawSpoutRow("kinect_v2_ir",    &settings.spoutIrEnabled,    tel.spoutStatus[static_cast<int>(SpoutFeedId::Ir)]);
                        DrawSpoutRow("kinect_v2_depth", &settings.spoutDepthEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Depth)]);
                        ImGui::TreePop();
                    }
                }

                // Hardware Color Camera Exposure (NuiSensorLib)
                if (ImGui::CollapsingHeader("Color Camera Exposure (HW)", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    if (tel.hwFrameIntervalMs > 0.1f)
                    {
                        const float estHz = 1000.0f / tel.hwFrameIntervalMs;
                        const ImVec4 hwCol = (tel.hwFrameIntervalMs <= 36.0f)
                            ? ImVec4(0.24f, 0.90f, 0.50f, 1.0f)
                            : ImVec4(0.96f, 0.72f, 0.22f, 1.0f);
                        ImGui::TextColored(hwCol, "HW: %.1f ms | %.1f ms (%.1f Hz) | Gain %.2fx",
                            tel.hwExposureMs, tel.hwFrameIntervalMs, estHz, tel.hwGain);
                    }
                    else
                    {
                        ImGui::TextDisabled("HW: waiting for color frame...");
                    }

                    if (!tel.hwControlAvailable && tel.kinectConnected)
                        ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.35f, 1.0f), "NuiSensorLib handle unavailable");

                    ImGui::BeginDisabled(!tel.hwControlAvailable && tel.kinectConnected);

                    const char* expModes[] = { "Fully Auto (15 FPS low light)", "Semi-Auto (30 FPS lock)", "Manual" };
                    int expIdx = static_cast<int>(settings.hwExposureMode);
                    if (ImGui::Combo("Exposure Mode", &expIdx, expModes, IM_ARRAYSIZE(expModes)))
                    {
                        settings.hwExposureMode = static_cast<HardwareExposureMode>(expIdx);
                        actions.cameraControlChanged = true;
                    }

                    if (settings.hwExposureMode == HardwareExposureMode::FullyAuto)
                    {
                        if (ImGui::SliderFloat("HW Exposure Comp", &settings.hwExposureCompensation, -2.0f, 2.0f, "%+.2f EV"))
                            actions.cameraControlChanged = true;
                    }
                    else if (settings.hwExposureMode == HardwareExposureMode::SemiAuto)
                    {
                        if (ImGui::SliderFloat("HW Exposure", &settings.hwSemiAutoExposure, 1.0f, 100.0f, "%.1f"))
                            actions.cameraControlChanged = true;

                        if (ImGui::SmallButton("Fast Shutter (10)"))
                        {
                            settings.hwSemiAutoExposure = 10.0f;
                            actions.cameraControlChanged = true;
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("30 FPS Max Light (25)"))
                        {
                            settings.hwSemiAutoExposure = 25.0f;
                            actions.cameraControlChanged = true;
                        }
                    }
                    else
                    {
                        if (ImGui::SliderFloat("Integration Time", &settings.hwManualIntegrationMs, 1.0f, 100.0f, "%.1f ms"))
                            actions.cameraControlChanged = true;
                        if (ImGui::SliderFloat("Analog Gain", &settings.hwManualAnalogGain, 1.0f, 8.0f, "%.2fx"))
                            actions.cameraControlChanged = true;
                        if (ImGui::SliderFloat("Digital Gain", &settings.hwManualDigitalGain, 1.0f, 4.0f, "%.2fx"))
                            actions.cameraControlChanged = true;
                    }

                    ImGui::Separator();
                    const char* wbModes[] = { "Auto", "Manual" };
                    int wbIdx = static_cast<int>(settings.hwWhiteBalanceMode);
                    if (ImGui::Combo("White Balance", &wbIdx, wbModes, IM_ARRAYSIZE(wbModes)))
                    {
                        settings.hwWhiteBalanceMode = static_cast<HardwareWhiteBalanceMode>(wbIdx);
                        actions.cameraControlChanged = true;
                    }
                    if (settings.hwWhiteBalanceMode == HardwareWhiteBalanceMode::Manual)
                    {
                        if (ImGui::SliderFloat("Red Gain", &settings.hwRedGain, 1.0f, 4.0f, "%.2f"))
                            actions.cameraControlChanged = true;
                        if (ImGui::SliderFloat("Green Gain", &settings.hwGreenGain, 1.0f, 4.0f, "%.2f"))
                            actions.cameraControlChanged = true;
                        if (ImGui::SliderFloat("Blue Gain", &settings.hwBlueGain, 1.0f, 4.0f, "%.2f"))
                            actions.cameraControlChanged = true;
                    }

                    ImGui::TextUnformatted("Anti-Flicker:");
                    ImGui::SameLine();
                    if (ImGui::RadioButton("60 Hz", settings.hwPowerlineHz == 60))
                    {
                        settings.hwPowerlineHz = 60;
                        actions.cameraControlChanged = true;
                    }
                    ImGui::SameLine();
                    if (ImGui::RadioButton("50 Hz", settings.hwPowerlineHz == 50))
                    {
                        settings.hwPowerlineHz = 50;
                        actions.cameraControlChanged = true;
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Re-apply"))
                        actions.requestReapplyCamera = true;

                    ImGui::EndDisabled();
                }

                // Depth Cleanup
                if (ImGui::CollapsingHeader("Depth Cleanup (HLSL CS)", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    ImGui::Checkbox("Enable Cleanup", &settings.depthCleanupEnabled);
                    ImGui::BeginDisabled(!settings.depthCleanupEnabled);
                    ImGui::SliderFloat("Temporal EMA", &settings.temporalEma, 0.0f, 0.9f, "%.2f");
                    ImGui::SliderInt("Dirty-Depth Hold", &settings.dirtyDepthHoldFrames, 0, 8, "%d frames");
                    ImGui::Checkbox("3x3 Hole-Closing", &settings.holeCloseEnabled);
                    ImGui::Checkbox("3x3 Spatial Bilateral", &settings.bilateralEnabled);
                    if (settings.bilateralEnabled)
                    {
                        ImGui::SliderFloat("Bilateral Range", &settings.bilateralSigmaRangeMm, 10.0f, 150.0f, "%.0f mm");
                        ImGui::SliderFloat("Bilateral Strength", &settings.bilateralStrength, 0.0f, 1.0f, "%.2f");
                    }
                    ImGui::EndDisabled();
                }

                // obs-kinect Greenscreen
                if (ImGui::CollapsingHeader("Greenscreen (obs-kinect HLSL)", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    const char* modes[] = {
                        "Body or Depth",
                        "BodyIndex",
                        "BodyIndex + Depth Gate",
                        "Depth Key",
                        "Depth Key (Inverted)",
                        "IR Intensity",
                        "Opaque"
                    };
                    int modeIdx = static_cast<int>(settings.greenscreenMode);
                    if (ImGui::Combo("Mode", &modeIdx, modes, IM_ARRAYSIZE(modes)))
                        settings.greenscreenMode = static_cast<GreenscreenMode>(modeIdx);

                    if (ImGui::Checkbox("Extended Depth (350-8000 mm)", &settings.extendedDepthRange))
                        settings.ClampDepthRangeToMode();

                    DrawDualRangeSlider(
                        "Depth Range",
                        &settings.minDepthMm,
                        &settings.maxDepthMm,
                        settings.MinAllowedDepthMm(),
                        settings.MaxAllowedDepthMm(),
                        "mm",
                        dpiScale);
                    ImGui::SliderFloat("Far Fade", &settings.farFadeMm, 0.0f, 1000.0f, "%.0f mm");

                    if (settings.greenscreenMode == GreenscreenMode::IrIntensity)
                    {
                        ImGui::SliderFloat("IR Threshold", &settings.irThreshold, 0.0f, 1.0f, "%.2f");
                        ImGui::SliderFloat("IR Softness", &settings.irSoftness, 0.005f, 0.5f, "%.3f");
                    }

                    ImGui::Separator();
                    ImGui::SliderInt("Mask Choke", &settings.maskChoke, -8, 8);
                    ImGui::SliderInt("Mask Blur", &settings.maskBlurPasses, 0, 8, "%d passes");

                    const bool useDepthMap = settings.UsesDepthMapping();
                    ImGui::BeginDisabled(!useDepthMap);
                    ImGui::Checkbox(useDepthMap ? "RGB-Guided Edge Snap" : "RGB-Guided Edge Snap (non-native only)", &settings.rgbEdgeSnapEnabled);
                    if (settings.rgbEdgeSnapEnabled && useDepthMap)
                    {
                        ImGui::SliderFloat("Snap Strength", &settings.rgbEdgeSnapStrength, 0.0f, 1.0f, "%.2f");
                        ImGui::SliderFloat("Color Sigma", &settings.rgbEdgeSnapColorSigma, 0.02f, 0.4f, "%.2f");
                    }
                    ImGui::EndDisabled();

                    ImGui::Checkbox("Premultiply Alpha", &settings.premultiplyAlpha);
                    ImGui::Separator();
                    ImGui::SliderFloat("GPU Exposure (EV)", &settings.exposureEv, -3.0f, 3.0f, "%+.2f EV");
                    ImGui::SliderFloat("GPU Gain", &settings.gain, 0.2f, 3.0f, "%.2f");
                    ImGui::SliderFloat("IR Preview Gain", &settings.irPreviewGain, 0.5f, 16.0f, "%.1fx");
                }

                ImGui::Spacing();
                ImGui::Separator();
                if (ImGui::Button("Save Settings", ImVec2(145.0f * dpiScale, 0)))
                    actions.requestSaveSettings = true;
                ImGui::SameLine();
                if (ImGui::Button("Reset Defaults", ImVec2(145.0f * dpiScale, 0)))
                    actions.requestResetSettings = true;
            }
            ImGui::EndChild();

            ImGui::SameLine();

            // Right Viewport Area
            ImGui::BeginChild("##ViewportArea", ImVec2(0, bodyAvail.y), false, ImGuiWindowFlags_NoScrollbar);
            {
                if (ImGui::RadioButton("2x2 Primary", settings.viewMode == StudioViewMode::Grid2x2))
                    settings.viewMode = StudioViewMode::Grid2x2;
                ImGui::SameLine();
                if (ImGui::RadioButton("3x3 All Feeds", settings.viewMode == StudioViewMode::Grid3x3All))
                    settings.viewMode = StudioViewMode::Grid3x3All;
                ImGui::SameLine();
                if (ImGui::RadioButton("Single Hero", settings.viewMode == StudioViewMode::SingleHero))
                    settings.viewMode = StudioViewMode::SingleHero;

                if (settings.viewMode == StudioViewMode::SingleHero)
                {
                    ImGui::SameLine();
                    ImGui::SetNextItemWidth(175.0f * dpiScale);
                    const char* feedNames[] = {
                        "Output RGBA", "IR + Alpha", "Depth + Alpha",
                        "Color (Raw)", "Active IR (Raw)", "Depth (Preview)",
                        "Mask Matte", "Packed Sensors", "Hybrid IR+RGB"
                    };
                    ImGui::Combo("##HeroFeed", &settings.heroFeedIndex, feedNames, IM_ARRAYSIZE(feedNames));
                }

                ImGui::SameLine();
                ImGui::Checkbox("Alpha Checkerboard", &settings.showCheckerboard);

                const ImVec2 gridAvail = ImGui::GetContentRegionAvail();
                struct FeedDesc { const char* id; const char* title; ID3D11ShaderResourceView* srv; uint32_t w; uint32_t h; bool checker; bool live; };
                auto isLive = [&](SpoutFeedId id) { return tel.spoutStatus[static_cast<int>(id)].active; };

                FeedDesc feeds[9] = {
                    { "##tile0", "Output RGBA",     gpu.GetOutputRgbaSRV(), gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       settings.showCheckerboard,                         isLive(SpoutFeedId::Rgba) },
                    { "##tile1", "IR + Alpha",      gpu.GetIrRgbaSRV(),     gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       settings.showCheckerboard,                         isLive(SpoutFeedId::IrRgba) },
                    { "##tile2", "Depth + Alpha",   gpu.GetDepthRgbaSRV(),  gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       settings.showCheckerboard,                         isLive(SpoutFeedId::DepthRgba) },
                    { "##tile3", "Color (Raw)",     gpu.GetColorSRV(),      KinectCapture::kColorWidth, KinectCapture::kColorHeight, false,                                             isLive(SpoutFeedId::Color) },
                    { "##tile4", "Active IR (Raw)", gpu.GetIrRawSRV(),      KinectCapture::kDepthWidth, KinectCapture::kDepthHeight, false,                                             isLive(SpoutFeedId::Ir) },
                    { "##tile5", "Depth (Raw)",     gpu.GetDepthVisSRV(),   KinectCapture::kDepthWidth, KinectCapture::kDepthHeight, false,                                             isLive(SpoutFeedId::Depth) },
                    { "##tile6", "Mask Matte",      gpu.GetMaskMatteSRV(),  gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       false,                                             isLive(SpoutFeedId::Mask) },
                    { "##tile7", "Packed Sensors",  gpu.GetSensorsSRV(),    gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       false,                                             isLive(SpoutFeedId::Sensors) },
                    { "##tile8", "Hybrid IR+RGB",   gpu.GetHybridSRV(),     gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       settings.showCheckerboard && settings.hybridApplyMask, isLive(SpoutFeedId::Hybrid) },
                };

                if (settings.viewMode == StudioViewMode::SingleHero)
                {
                    int idx = std::clamp(settings.heroFeedIndex, 0, 8);
                    bool dbl = false;
                    DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, gridAvail, feeds[idx].checker, feeds[idx].live, dbl, dpiScale);
                    if (dbl)
                        settings.viewMode = StudioViewMode::Grid2x2;
                }
                else if (settings.viewMode == StudioViewMode::Grid3x3All)
                {
                    const float gapX = ImGui::GetStyle().ItemSpacing.x;
                    const float gapY = ImGui::GetStyle().ItemSpacing.y;
                    const ImVec2 cellSize(
                        std::max(10.0f, (gridAvail.x - gapX * 2.0f) / 3.0f),
                        std::max(10.0f, (gridAvail.y - gapY * 2.0f) / 3.0f));

                    for (int r = 0; r < 3; ++r)
                    {
                        for (int c = 0; c < 3; ++c)
                        {
                            int idx = r * 3 + c;
                            if (c > 0) ImGui::SameLine();
                            bool dbl = false;
                            DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, cellSize, feeds[idx].checker, feeds[idx].live, dbl, dpiScale);
                            if (dbl)
                            {
                                settings.heroFeedIndex = idx;
                                settings.viewMode = StudioViewMode::SingleHero;
                            }
                        }
                    }
                }
                else
                {
                    // Primary 2x2: Output RGBA, Color (Raw), IR + Alpha, Depth + Alpha
                    const int order[4] = { 0, 3, 1, 2 };
                    const float gapX = ImGui::GetStyle().ItemSpacing.x;
                    const float gapY = ImGui::GetStyle().ItemSpacing.y;
                    const ImVec2 cellSize(
                        std::max(10.0f, (gridAvail.x - gapX) * 0.5f),
                        std::max(10.0f, (gridAvail.y - gapY) * 0.5f));

                    for (int r = 0; r < 2; ++r)
                    {
                        for (int c = 0; c < 2; ++c)
                        {
                            int idx = order[r * 2 + c];
                            if (c == 1) ImGui::SameLine();
                            bool dbl = false;
                            DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, cellSize, feeds[idx].checker, feeds[idx].live, dbl, dpiScale);
                            if (dbl)
                            {
                                settings.heroFeedIndex = idx;
                                settings.viewMode = StudioViewMode::SingleHero;
                            }
                        }
                    }
                }
            }
            ImGui::EndChild();

            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
    return actions;
}
