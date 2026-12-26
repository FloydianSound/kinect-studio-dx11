#include "ui_studio.h"

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
    void ComputeCustomUvTransform(
        const AppSettings& settings,
        uint32_t outW,
        uint32_t outH,
        float& scaleX,
        float& scaleY,
        float& offX,
        float& offY)
    {
        scaleX = 1.0f;
        scaleY = 1.0f;
        offX = 0.0f;
        offY = 0.0f;
        if (settings.outputResolution != OutputResolution::Custom ||
            settings.customScaleMode == CustomScaleMode::Stretch ||
            outW == 0 || outH == 0)
            return;

        const float srcAspect = static_cast<float>(KinectCapture::kColorWidth) / static_cast<float>(KinectCapture::kColorHeight);
        const float dstAspect = static_cast<float>(outW) / static_cast<float>(outH);
        if (settings.customScaleMode == CustomScaleMode::Crop)
        {
            if (dstAspect < srcAspect)
            {
                scaleX = dstAspect / srcAspect;
                offX = std::clamp(settings.customCropOffsetX, -1.0f, 1.0f) * 0.5f * (1.0f - scaleX);
            }
            else if (dstAspect > srcAspect)
            {
                scaleY = srcAspect / dstAspect;
                offY = std::clamp(settings.customCropOffsetY, -1.0f, 1.0f) * 0.5f * (1.0f - scaleY);
            }
        }
        else // Fit
        {
            if (dstAspect < srcAspect)
                scaleY = srcAspect / dstAspect;
            else
                scaleX = dstAspect / srcAspect;
        }
    }

    bool MapTileUvToSensorPixel(
        TileCoordSpace space,
        float u,
        float v,
        const AppSettings& settings,
        uint32_t outW,
        uint32_t outH,
        const KinectFrameSnapshot& snap,
        float& outDx,
        float& outDy)
    {
        if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f)
            return false;

        if (space == TileCoordSpace::DepthNative ||
            (space == TileCoordSpace::Processed && !settings.UsesDepthMapping()))
        {
            outDx = std::clamp(u * static_cast<float>(KinectCapture::kDepthWidth), 0.0f, static_cast<float>(KinectCapture::kDepthWidth - 1));
            outDy = std::clamp(v * static_cast<float>(KinectCapture::kDepthHeight), 0.0f, static_cast<float>(KinectCapture::kDepthHeight - 1));
            return true;
        }

        float cu = u;
        float cv = v;
        if (space == TileCoordSpace::Processed)
        {
            float sx, sy, ox, oy;
            ComputeCustomUvTransform(settings, outW, outH, sx, sy, ox, oy);
            cu = (u - 0.5f) * sx + 0.5f + ox;
            cv = (v - 0.5f) * sy + 0.5f + oy;
            if (cu < 0.0f || cu > 1.0f || cv < 0.0f || cv > 1.0f)
                return false;
        }

        constexpr uint32_t CW = KinectCapture::kColorWidth;
        constexpr uint32_t CH = KinectCapture::kColorHeight;
        if (snap.depthMapRG32.size() != static_cast<size_t>(CW) * CH * 2)
            return false;

        const uint32_t cx = std::min(CW - 1, static_cast<uint32_t>(cu * static_cast<float>(CW)));
        const uint32_t cy = std::min(CH - 1, static_cast<uint32_t>(cv * static_cast<float>(CH)));
        const size_t idx = (static_cast<size_t>(cy) * CW + cx) * 2;
        const float dx = snap.depthMapRG32[idx];
        const float dy = snap.depthMapRG32[idx + 1];
        if (!std::isfinite(dx) || !std::isfinite(dy) ||
            dx < 0.0f || dy < 0.0f ||
            dx >= static_cast<float>(KinectCapture::kDepthWidth) ||
            dy >= static_cast<float>(KinectCapture::kDepthHeight))
            return false;

        outDx = dx;
        outDy = dy;
        return true;
    }

    // Kinect Studio 2.0-style 24-bone skeleton topology (JointType 0..24)
    constexpr int kBonePairs[][2] = {
        // Torso
        { 3, 2 }, { 2, 20 }, { 20, 1 }, { 1, 0 },
        { 20, 4 }, { 20, 8 }, { 0, 12 }, { 0, 16 },
        // Left arm
        { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 21 }, { 6, 22 },
        // Right arm
        { 8, 9 }, { 9, 10 }, { 10, 11 }, { 11, 23 }, { 10, 24 },
        // Left leg
        { 12, 13 }, { 13, 14 }, { 14, 15 },
        // Right leg
        { 16, 17 }, { 17, 18 }, { 18, 19 }
    };

    const ImU32 kBodyColors[6] = {
        IM_COL32(60, 235, 190, 255),
        IM_COL32(255, 185, 65, 255),
        IM_COL32(115, 180, 255, 255),
        IM_COL32(255, 110, 170, 255),
        IM_COL32(180, 245, 90, 255),
        IM_COL32(205, 140, 255, 255)
    };

    void DrawSkeletonOverlay(
        ImDrawList* dl,
        const ImVec2& imgMin,
        const ImVec2& imgMax,
        TileCoordSpace space,
        const AppSettings& settings,
        uint32_t outW,
        uint32_t outH,
        const KinectFrameSnapshot& snap,
        float dpiScale)
    {
        if (snap.trackedBodies <= 0)
            return;

        const float w = imgMax.x - imgMin.x;
        const float h = imgMax.y - imgMin.y;
        const bool useDepthSpace = (space == TileCoordSpace::DepthNative) ||
                                   (space == TileCoordSpace::Processed && !settings.UsesDepthMapping());

        float sx = 1.0f, sy = 1.0f, ox = 0.0f, oy = 0.0f;
        if (space == TileCoordSpace::Processed && settings.UsesDepthMapping())
            ComputeCustomUvTransform(settings, outW, outH, sx, sy, ox, oy);

        auto projectJoint = [&](const JointPoint& jp, ImVec2& outPt) -> bool {
            if (jp.trackingState == 0)
                return false;
            float u = -1.0f, v = -1.0f;
            if (useDepthSpace)
            {
                if (jp.depthX < 0.0f || jp.depthY < 0.0f)
                    return false;
                u = jp.depthX / static_cast<float>(KinectCapture::kDepthWidth);
                v = jp.depthY / static_cast<float>(KinectCapture::kDepthHeight);
            }
            else
            {
                if (jp.colorX < 0.0f || jp.colorY < 0.0f)
                    return false;
                float cu = jp.colorX / static_cast<float>(KinectCapture::kColorWidth);
                float cv = jp.colorY / static_cast<float>(KinectCapture::kColorHeight);
                if (space == TileCoordSpace::Processed)
                {
                    u = (cu - 0.5f - ox) / sx + 0.5f;
                    v = (cv - 0.5f - oy) / sy + 0.5f;
                }
                else
                {
                    u = cu;
                    v = cv;
                }
            }
            outPt = ImVec2(imgMin.x + u * w, imgMin.y + v * h);
            return true;
        };

        dl->PushClipRect(imgMin, imgMax, true);

        for (int b = 0; b < 6; ++b)
        {
            const TrackedBodyData& body = snap.bodies[b];
            if (!body.tracked)
                continue;

            const ImU32 baseCol = kBodyColors[b % 6];
            const ImU32 inferredCol = (baseCol & 0x00FFFFFFu) | (115u << 24);

            ImVec2 pts[TrackedBodyData::kJointCount]{};
            bool valid[TrackedBodyData::kJointCount]{};
            for (int j = 0; j < TrackedBodyData::kJointCount; ++j)
                valid[j] = projectJoint(body.joints[j], pts[j]);

            // Bones
            for (const auto& pair : kBonePairs)
            {
                const int a = pair[0];
                const int c = pair[1];
                if (!valid[a] || !valid[c])
                    continue;
                const bool bothTracked = (body.joints[a].trackingState == 2 && body.joints[c].trackingState == 2);
                dl->AddLine(pts[a], pts[c], bothTracked ? baseCol : inferredCol, (bothTracked ? 2.5f : 1.2f) * dpiScale);
            }

            // Joints
            for (int j = 0; j < TrackedBodyData::kJointCount; ++j)
            {
                if (!valid[j])
                    continue;
                const bool tracked = (body.joints[j].trackingState == 2);
                const float r = (j == 3 ? 4.5f : (tracked ? 3.2f : 2.2f)) * dpiScale;
                dl->AddCircleFilled(pts[j], r, tracked ? baseCol : inferredCol);
                dl->AddCircle(pts[j], r, IM_COL32(10, 12, 16, 200), 12, 1.0f);
            }

            // Hand state rings (JointType_HandLeft=7, JointType_HandRight=11)
            auto drawHand = [&](int jointIdx, uint8_t state) {
                if (!valid[jointIdx]) return;
                ImU32 col = 0;
                if (state == 2) col = IM_COL32(60, 235, 110, 220);      // Open
                else if (state == 3) col = IM_COL32(245, 75, 75, 220);  // Closed
                else if (state == 4) col = IM_COL32(65, 185, 255, 220); // Lasso
                if (col != 0)
                    dl->AddCircle(pts[jointIdx], 9.0f * dpiScale, col, 16, 2.0f * dpiScale);
            };
            drawHand(7, body.leftHandState);
            drawHand(11, body.rightHandState);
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

void StudioUI::Initialize(ID3D11Device* device)
{
    Shutdown();
    if (!device)
        return;

    // 256x256 pre-tiled 16px-cell checkerboard texture: replaces thousands of per-frame ImGui quads with <= 6 quads
    constexpr uint32_t kSize = 256;
    constexpr uint32_t kCell = 16;
    std::vector<uint32_t> pixels(static_cast<size_t>(kSize) * kSize);
    constexpr uint32_t c0 = 0xFF2A2522u; // RGBA(34, 37, 42, 255)
    constexpr uint32_t c1 = 0xFF3E3632u; // RGBA(50, 54, 62, 255)
    for (uint32_t y = 0; y < kSize; ++y)
    {
        for (uint32_t x = 0; x < kSize; ++x)
        {
            const bool odd = (((x / kCell) ^ (y / kCell)) & 1u) != 0u;
            pixels[static_cast<size_t>(y) * kSize + x] = odd ? c1 : c0;
        }
    }

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = kSize;
    desc.Height = kSize;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA init{};
    init.pSysMem = pixels.data();
    init.SysMemPitch = kSize * 4;

    if (SUCCEEDED(device->CreateTexture2D(&desc, &init, &m_checkerTex)))
        device->CreateShaderResourceView(m_checkerTex.Get(), nullptr, &m_checkerSRV);
}

void StudioUI::Shutdown()
{
    m_checkerSRV.Reset();
    m_checkerTex.Reset();
}

void StudioUI::DrawCheckerboardFast(ImDrawList* dl, const ImVec2& pMin, const ImVec2& pMax, float cellSize) const
{
    if (!m_checkerSRV)
    {
        dl->AddRectFilled(pMin, pMax, IM_COL32(34, 37, 42, 255));
        return;
    }

    // Each 256x256 texture holds 16x16 cells; scale tile size so each square equals cellSize
    const float tilePx = std::max(32.0f, cellSize * 16.0f);
    const ImTextureID texId = reinterpret_cast<ImTextureID>(m_checkerSRV.Get());
    dl->PushClipRect(pMin, pMax, true);
    for (float y = pMin.y; y < pMax.y; y += tilePx)
    {
        for (float x = pMin.x; x < pMax.x; x += tilePx)
        {
            dl->AddImage(texId, ImVec2(x, y), ImVec2(x + tilePx, y + tilePx));
        }
    }
    dl->PopClipRect();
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
    TileCoordSpace coordSpace,
    const ImVec2& tileSize,
    bool drawCheckerboard,
    bool spoutLive,
    AppSettings& settings,
    GpuPipeline& gpu,
    const KinectCapture& kinect,
    const KinectFrameSnapshot& snapshot,
    bool& outDoubleClicked,
    bool& outPaintedStrokeFinished,
    float dpiScale)
{
    outDoubleClicked = false;
    outPaintedStrokeFinished = false;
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
        DrawCheckerboardFast(dl, imgMin, imgMax, 12.0f * dpiScale);
    else
        dl->AddRectFilled(imgMin, imgMax, IM_COL32(10, 12, 16, 255));

    if (srv)
    {
        dl->AddImage(
            reinterpret_cast<ImTextureID>(srv),
            imgMin, imgMax,
            ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f));
    }

    // Preview-only Visibility Mask overlay (green = Keep, red = Hide; never baked into Spout2/NDI)
    if (settings.showVisMaskOverlay && settings.visMaskEnabled && gpu.HasVisibilityMaskStrokes())
    {
        ID3D11ShaderResourceView* ovSrv = nullptr;
        if (coordSpace == TileCoordSpace::Processed)
            ovSrv = gpu.GetVisOverlayProcSRV();
        else if (coordSpace == TileCoordSpace::DepthNative)
            ovSrv = gpu.GetVisOverlayNativeSRV();

        if (ovSrv)
        {
            dl->AddImage(
                reinterpret_cast<ImTextureID>(ovSrv),
                imgMin, imgMax,
                ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f));
        }
    }

    if (settings.showSkeletonOverlay)
        DrawSkeletonOverlay(dl, imgMin, imgMax, coordSpace, settings, gpu.GetOutputWidth(), gpu.GetOutputHeight(), snapshot, dpiScale);

    ImGui::SetCursorScreenPos(imgMin);
    ImGui::InvisibleButton("##tilehit", fitted);
    const bool hovered = ImGui::IsItemHovered();
    const bool paintingActive = (settings.visBrushMode != VisibilityBrushMode::Off);

    if (hovered && !paintingActive && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        outDoubleClicked = true;

    if (hovered)
    {
        const ImVec2 mp = ImGui::GetIO().MousePos;
        const float u = std::clamp((mp.x - imgMin.x) / std::max(1.0f, fitted.x), 0.0f, 1.0f);
        const float v = std::clamp((mp.y - imgMin.y) / std::max(1.0f, fitted.y), 0.0f, 1.0f);

        float dx = 0.0f, dy = 0.0f;
        const bool mapped = MapTileUvToSensorPixel(coordSpace, u, v, settings, gpu.GetOutputWidth(), gpu.GetOutputHeight(), snapshot, dx, dy);

        // Visibility Mask painting
        if (paintingActive)
        {
            ImU32 brushCol = IM_COL32(230, 235, 240, 220);
            if (settings.visBrushMode == VisibilityBrushMode::Keep) brushCol = IM_COL32(60, 235, 130, 230);
            else if (settings.visBrushMode == VisibilityBrushMode::Hide) brushCol = IM_COL32(245, 75, 75, 230);

            const float visRadiusPx = std::max(4.0f, settings.visBrushRadius * (fitted.x / static_cast<float>(KinectCapture::kDepthWidth)));
            dl->PushClipRect(imgMin, imgMax, true);
            dl->AddCircle(mp, visRadiusPx, brushCol, 28, 1.8f * dpiScale);
            dl->PopClipRect();

            if (ImGui::IsMouseDown(ImGuiMouseButton_Left) && mapped)
            {
                gpu.PaintVisibilityMask(dx, dy, settings.visBrushRadius, settings.visBrushMode);
                m_wasPainting = true;
            }
        }

        // Live Pixel Probe HUD
        if (settings.showPixelProbe)
        {
            dl->PushClipRect(imgMin, imgMax, true);
            const float cr = 6.0f * dpiScale;
            dl->AddLine(ImVec2(mp.x - cr, mp.y), ImVec2(mp.x + cr, mp.y), IM_COL32(255, 230, 90, 200), 1.0f);
            dl->AddLine(ImVec2(mp.x, mp.y - cr), ImVec2(mp.x, mp.y + cr), IM_COL32(255, 230, 90, 200), 1.0f);
            dl->PopClipRect();

            char probeBuf[160];
            if (mapped)
            {
                const uint32_t ix = std::min(KinectCapture::kDepthWidth - 1, static_cast<uint32_t>(dx));
                const uint32_t iy = std::min(KinectCapture::kDepthHeight - 1, static_cast<uint32_t>(dy));
                const size_t idx = static_cast<size_t>(iy) * KinectCapture::kDepthWidth + ix;
                const uint16_t dMm = (idx < snapshot.depthMm.size()) ? snapshot.depthMm[idx] : 0;
                const uint16_t irVal = (idx < snapshot.irData.size()) ? snapshot.irData[idx] : 0;
                const uint8_t bi = (idx < snapshot.bodyIndex.size()) ? snapshot.bodyIndex[idx] : 255;

                float cx = 0.0f, cy = 0.0f, cz = 0.0f;
                const bool hasXyz = kinect.MapDepthPointToCamera(dx, dy, dMm, cx, cy, cz);

                char bodyStr[16];
                if (bi < 6) std::snprintf(bodyStr, sizeof(bodyStr), "Body %u", static_cast<unsigned>(bi));
                else std::snprintf(bodyStr, sizeof(bodyStr), "Body --");

                if (hasXyz)
                {
                    std::snprintf(probeBuf, sizeof(probeBuf),
                        "Depth %u mm | XYZ (%+.2f, %+.2f, %.2f) m | IR %u | %s",
                        static_cast<unsigned>(dMm), cx, cy, cz, static_cast<unsigned>(irVal), bodyStr);
                }
                else
                {
                    std::snprintf(probeBuf, sizeof(probeBuf),
                        "Depth -- | IR %u | %s", static_cast<unsigned>(irVal), bodyStr);
                }
            }
            else
            {
                std::snprintf(probeBuf, sizeof(probeBuf), "Probe: no depth mapping at cursor");
            }

            const ImVec2 pSz = ImGui::CalcTextSize(probeBuf);
            const ImVec2 pPad(6.0f * dpiScale, 2.5f * dpiScale);
            const ImVec2 pMin(cursorStart.x + 2.0f * dpiScale, cursorStart.y + avail.y - pSz.y - pPad.y * 2.0f - 2.0f * dpiScale);
            const ImVec2 pMax(pMin.x + pSz.x + pPad.x * 2.0f, pMin.y + pSz.y + pPad.y * 2.0f);
            dl->AddRectFilled(pMin, pMax, IM_COL32(10, 14, 20, 220), 4.0f * dpiScale);
            dl->AddRect(pMin, pMax, IM_COL32(245, 200, 80, 150), 4.0f * dpiScale);
            dl->AddText(ImVec2(pMin.x + pPad.x, pMin.y + pPad.y), IM_COL32(250, 240, 205, 255), probeBuf);
        }
    }

    if (m_wasPainting && !ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        m_wasPainting = false;
        outPaintedStrokeFinished = true;
    }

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
    GpuPipeline& gpu,
    Stage3D& stage3d,
    const HdFaceSnapshot& hdFace,
    const FusionSnapshot& fusion,
    ID3D11ShaderResourceView* fusionPreviewSrv,
    const KinectCapture& kinect,
    const KinectFrameSnapshot& snapshot,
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

    // Global Performance & Power Bar (always visible across every tab)
    {
        auto drawPowerState = [&](bool enabled, bool active) {
            ImGui::SameLine(0.0f, 3.0f * dpiScale);
            if (!enabled)
                ImGui::TextColored(ImVec4(0.88f, 0.42f, 0.32f, 0.90f), "[OFF]");
            else if (active)
                ImGui::TextColored(ImVec4(0.24f, 0.90f, 0.50f, 1.00f), "[RUN]");
            else
                ImGui::TextDisabled("[IDLE]");
        };

        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("Power:");
        ImGui::SameLine();
        ImGui::Checkbox("2D", &settings.tab2dEnabled);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Master toggle for 2D greenscreen GPU passes, 2D Spout2 feeds, and 2D NDI.\n[RUN]=active, [IDLE]=0%% GPU (tab/outputs inactive), [OFF]=force disabled.");
        drawPowerState(settings.tab2dEnabled, tel.active2d);

        ImGui::SameLine(0.0f, 10.0f * dpiScale);
        ImGui::Checkbox("3D", &settings.tab3dEnabled);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Master toggle for 3D Point Cloud GPU rendering and kinect_v2_3d.\n[RUN]=active, [IDLE]=0%% GPU (already sleeping), [OFF]=force disabled.");
        drawPowerState(settings.tab3dEnabled, tel.active3d);

        ImGui::SameLine(0.0f, 10.0f * dpiScale);
        ImGui::Checkbox("Audio", &settings.tabAudioEnabled);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("AudioBeam DSP capture (0%% GPU, CPU only).\n[RUN]=active on Audio tab / Mic gizmo, [IDLE]=sleeping, [OFF]=force disabled.");
        drawPowerState(settings.tabAudioEnabled, tel.activeAudio);

        ImGui::SameLine(0.0f, 12.0f * dpiScale);
        ImGui::Checkbox("Solo Tab", &settings.soloActiveTab);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Automatically pause inactive tabs' GPU, Spout2, and NDI work.\nTurn OFF during live shows if you need 2D and 3D simultaneously.");

        ImGui::SameLine(0.0f, 10.0f * dpiScale);
        if (settings.pausePreview)
        {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.45f, 0.08f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.54f, 0.12f, 1.0f));
            if (ImGui::Button("Show Mode: Preview PAUSED"))
                settings.pausePreview = false;
            ImGui::PopStyleColor(2);
        }
        else
        {
            if (ImGui::Button("Pause Preview (Show Mode)"))
                settings.pausePreview = true;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Hides UI preview tiles to save GPU for Resolume while active Spout2 / NDI 6 outputs keep running at 30 FPS.\nMinimizing the window also pauses UI rendering automatically.");

        int activeSpoutCount = 0;
        for (const auto& st : tel.spoutStatus)
            if (st.active) ++activeSpoutCount;

        char telBuf[280];
        if (tel.gpuTimings.valid)
        {
            std::snprintf(
                telBuf, sizeof(telBuf),
                "UI %.0f | GPU %.2f ms | C %.0f / D %.0f | Spout %d | NDI %s | RAM %.0f MB | Err %u",
                tel.renderFps, tel.gpuTimings.totalMs, tel.colorFps, tel.depthFps,
                activeSpoutCount, tel.ndiStatus.active ? "ON" : "OFF",
                tel.workingSetMb, tel.d3d11Errors);
        }
        else
        {
            std::snprintf(
                telBuf, sizeof(telBuf),
                "UI %.0f | C %.0f / D %.0f | Spout %d | NDI %s | RAM %.0f MB | Err %u",
                tel.renderFps, tel.colorFps, tel.depthFps,
                activeSpoutCount, tel.ndiStatus.active ? "ON" : "OFF",
                tel.workingSetMb, tel.d3d11Errors);
        }

        const float rightStart = ImGui::GetWindowWidth() - ImGui::CalcTextSize(telBuf).x - 18.0f * dpiScale;
        if (rightStart > ImGui::GetCursorPosX() + 12.0f * dpiScale)
        {
            ImGui::SameLine();
            ImGui::SetCursorPosX(rightStart);
            const ImVec4 telColor = (tel.d3d11Errors == 0)
                ? ImVec4(0.65f, 0.88f, 0.92f, 1.0f)
                : ImVec4(1.00f, 0.42f, 0.36f, 1.0f);
            ImGui::TextColored(telColor, "%s", telBuf);
            if (tel.gpuTimings.valid && ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::TextUnformatted("GPU Shader Time Breakdown (EMA):");
                ImGui::Separator();
                ImGui::Text("Depth/Body CS:  %.2f ms", tel.gpuTimings.depthCsMs);
                ImGui::Text("2D Greenscreen: %.2f ms", tel.gpuTimings.pass2dMs);
                ImGui::Text("3D Stage:       %.2f ms", tel.gpuTimings.stage3dMs);
                ImGui::Separator();
                ImGui::Text("Total Shaders:  %.2f ms", tel.gpuTimings.totalMs);
                ImGui::EndTooltip();
            }
        }
    }

    if (ImGui::BeginTabBar("##MainTabs"))
    {
        if (ImGui::BeginTabItem("Live Studio"))
        {
            m_activeTab = 0;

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

                    const char* depthStyles[] = { "Grayscale (Near=White)", "Colormap", "16-bit (kinect_v2_depth Raw)" };
                    int dStyle = static_cast<int>(settings.depthFeedStyle);
                    if (ImGui::Combo("Depth Style", &dStyle, depthStyles, IM_ARRAYSIZE(depthStyles)))
                        settings.depthFeedStyle = static_cast<DepthFeedStyle>(dStyle);
                    if (settings.depthFeedStyle == DepthFeedStyle::Raw16Bit)
                        ImGui::TextDisabled("16-bit applies to kinect_v2_depth; Depth+Alpha stays 8-bit");

                    ImGui::Spacing();
                    if (ImGui::TreeNode("Specialty / Advanced Feeds"))
                    {
                        ImGui::TextDisabled("Processed (%ux%u aligned):", gpu.GetOutputWidth(), gpu.GetOutputHeight());
                        DrawSpoutRow("kinect_v2_mask",  &settings.spoutMaskEnabled,  tel.spoutStatus[static_cast<int>(SpoutFeedId::Mask)]);

                        ImGui::Separator();
                        ImGui::TextDisabled("Raw Sensor (native hardware res):");
                        DrawSpoutRow("kinect_v2_color", &settings.spoutColorEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Color)]);
                        DrawSpoutRow("kinect_v2_ir",    &settings.spoutIrEnabled,    tel.spoutStatus[static_cast<int>(SpoutFeedId::Ir)]);
                        DrawSpoutRow("kinect_v2_depth", &settings.spoutDepthEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Depth)]);

                        ImGui::Separator();
                        ImGui::TextDisabled("3D Point Cloud Stage (%ux%u):", gpu.GetOutputWidth(), gpu.GetOutputHeight());
                        DrawSpoutRow("kinect_v2_3d",    &settings.spout3dEnabled,    tel.spoutStatus[static_cast<int>(SpoutFeedId::Stage3D)]);
                        ImGui::TreePop();
                    }
                }

                // NDI 6 Output
                if (ImGui::CollapsingHeader("NDI 6 Output (KinectV2-Studio)", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    if (!tel.ndiStatus.runtimeLoaded)
                    {
                        ImGui::TextColored(ImVec4(0.95f, 0.50f, 0.35f, 1.0f), "NDI 6 Runtime unavailable (%s)",
                            tel.ndiStatus.errorText.empty() ? "DLL not found" : tel.ndiStatus.errorText.c_str());
                    }
                    else
                    {
                        ImGui::Checkbox("Enable NDI 6", &settings.ndiEnabled);
                        ImGui::SameLine();
                        if (tel.ndiStatus.active)
                        {
                            ImGui::TextColored(ImVec4(0.24f, 0.90f, 0.50f, 1.0f), "LIVE %ux%u (%d rx)",
                                tel.ndiStatus.width, tel.ndiStatus.height, tel.ndiStatus.connections);
                        }
                        else
                        {
                            ImGui::TextDisabled("OFF");
                        }

                        const char* ndiFeeds[] = { "Output Layer", "Color (1080p)", "Depth (512x424)", "Active IR (512x424)", "3D Stage" };
                        int ndiIdx = static_cast<int>(settings.ndiFeedSource);
                        if (ImGui::Combo("NDI Feed", &ndiIdx, ndiFeeds, IM_ARRAYSIZE(ndiFeeds)))
                            settings.ndiFeedSource = static_cast<NdiFeedSource>(ndiIdx);

                        if (!tel.ndiStatus.version.empty())
                            ImGui::TextDisabled("%s", tel.ndiStatus.version.c_str());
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
                    ImGui::SliderInt("BodyIndex Hold", &settings.bodyIndexHoldFrames, 0, 8, "%d frames");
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
                    const char* bgEffects[] = { "Remove BG (RGBA)", "Blur Background", "Solid Color Backdrop" };
                    int bgIdx = static_cast<int>(settings.bgEffect);
                    if (ImGui::Combo("BG Effect", &bgIdx, bgEffects, IM_ARRAYSIZE(bgEffects)))
                        settings.bgEffect = static_cast<BackgroundEffect>(bgIdx);

                    if (settings.bgEffect == BackgroundEffect::BlurBackground)
                        ImGui::SliderInt("BG Blur Passes", &settings.bgBlurPasses, 1, 8, "%d passes");
                    else if (settings.bgEffect == BackgroundEffect::SolidColor)
                        ImGui::ColorEdit3("Backdrop Color", settings.bgSolidColor);

                    ImGui::Separator();
                    ImGui::SliderFloat("GPU Exposure (EV)", &settings.exposureEv, -3.0f, 3.0f, "%+.2f EV");
                    ImGui::SliderFloat("GPU Gain", &settings.gain, 0.2f, 3.0f, "%.2f");
                    ImGui::SliderFloat("IR Preview Gain", &settings.irPreviewGain, 0.5f, 16.0f, "%.1fx");
                }

                // Static Paintable Visibility Mask
                if (ImGui::CollapsingHeader("Visibility Mask (Paintable)"))
                {
                    ImGui::Checkbox("Enable Static Mask", &settings.visMaskEnabled);
                    ImGui::SameLine();
                    ImGui::Checkbox("Show Overlay", &settings.showVisMaskOverlay);
                    ImGui::TextUnformatted("Brush:");
                    ImGui::SameLine();
                    if (ImGui::RadioButton("Off##vm", settings.visBrushMode == VisibilityBrushMode::Off))
                        settings.visBrushMode = VisibilityBrushMode::Off;
                    ImGui::SameLine();
                    if (ImGui::RadioButton("Keep", settings.visBrushMode == VisibilityBrushMode::Keep))
                        settings.visBrushMode = VisibilityBrushMode::Keep;
                    ImGui::SameLine();
                    if (ImGui::RadioButton("Hide", settings.visBrushMode == VisibilityBrushMode::Hide))
                        settings.visBrushMode = VisibilityBrushMode::Hide;
                    ImGui::SameLine();
                    if (ImGui::RadioButton("Erase", settings.visBrushMode == VisibilityBrushMode::Erase))
                        settings.visBrushMode = VisibilityBrushMode::Erase;

                    ImGui::SliderFloat("Brush Radius", &settings.visBrushRadius, 2.0f, 60.0f, "%.0f px");
                    if (settings.visBrushMode != VisibilityBrushMode::Off)
                        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "Left-drag on any viewport tile to paint");

                    if (ImGui::Button("Clear Mask", ImVec2(120.0f * dpiScale, 0)))
                        actions.requestClearVisMask = true;
                    ImGui::SameLine();
                    if (ImGui::Button("Save Mask", ImVec2(120.0f * dpiScale, 0)))
                        actions.requestSaveVisMask = true;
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
                if (ImGui::RadioButton("All Feeds (7)", settings.viewMode == StudioViewMode::GridAllFeeds))
                    settings.viewMode = StudioViewMode::GridAllFeeds;
                ImGui::SameLine();
                if (ImGui::RadioButton("Single Hero", settings.viewMode == StudioViewMode::SingleHero))
                    settings.viewMode = StudioViewMode::SingleHero;

                if (settings.viewMode == StudioViewMode::SingleHero)
                {
                    ImGui::SameLine();
                    ImGui::SetNextItemWidth(175.0f * dpiScale);
                    const char* feedNames[] = {
                        "Output RGBA", "IR + Alpha", "Depth + Alpha",
                        "Color (Raw)", "Active IR (Raw)", "Depth (Raw)",
                        "Mask Matte"
                    };
                    settings.heroFeedIndex = std::clamp(settings.heroFeedIndex, 0, 6);
                    ImGui::Combo("##HeroFeed", &settings.heroFeedIndex, feedNames, IM_ARRAYSIZE(feedNames));
                }

                ImGui::SameLine();
                ImGui::Checkbox("Alpha Checkerboard", &settings.showCheckerboard);
                ImGui::SameLine();
                ImGui::Checkbox("2D Skeleton", &settings.showSkeletonOverlay);
                ImGui::SameLine();
                ImGui::Checkbox("Pixel Probe", &settings.showPixelProbe);

                const ImVec2 gridAvail = ImGui::GetContentRegionAvail();
                if (!settings.tab2dEnabled)
                {
                    ImGui::Dummy(ImVec2(0, std::max(10.0f, gridAvail.y * 0.38f)));
                    ImGui::SetCursorPosX(std::max(10.0f, (gridAvail.x - 320.0f * dpiScale) * 0.5f));
                    ImGui::BeginGroup();
                    ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.25f, 1.0f), "2D Bridge is OFF (0 GPU / 0 VRAM)");
                    ImGui::TextDisabled("All 2D greenscreen passes, Spout2 feeds, and 2D NDI are paused.");
                    ImGui::Spacing();
                    if (ImGui::Button("Turn On 2D Bridge", ImVec2(200.0f * dpiScale, 32.0f * dpiScale)))
                        settings.tab2dEnabled = true;
                    ImGui::EndGroup();
                }
                else if (settings.pausePreview)
                {
                    ImGui::Dummy(ImVec2(0, std::max(10.0f, gridAvail.y * 0.38f)));
                    ImGui::SetCursorPosX(std::max(10.0f, (gridAvail.x - 380.0f * dpiScale) * 0.5f));
                    ImGui::BeginGroup();
                    ImGui::TextColored(ImVec4(0.28f, 0.90f, 0.55f, 1.0f), "Live Show Mode — Preview Paused");
                    ImGui::TextDisabled("Active Spout2 & NDI 6 outputs keep running at 30 FPS with minimal GPU overhead.");
                    ImGui::Spacing();
                    if (ImGui::Button("Resume Preview", ImVec2(200.0f * dpiScale, 32.0f * dpiScale)))
                        settings.pausePreview = false;
                    ImGui::EndGroup();
                }
                else
                {
                struct FeedDesc { const char* id; const char* title; ID3D11ShaderResourceView* srv; uint32_t w; uint32_t h; TileCoordSpace space; bool checker; bool live; };
                auto isLive = [&](SpoutFeedId id) { return tel.spoutStatus[static_cast<int>(id)].active; };

                FeedDesc feeds[7] = {
                    { "##tile0", "Output RGBA",     gpu.GetOutputRgbaSRV(),   gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       TileCoordSpace::Processed,   settings.showCheckerboard && settings.bgEffect == BackgroundEffect::RemoveBg, isLive(SpoutFeedId::Rgba) },
                    { "##tile1", "IR + Alpha",      gpu.GetIrRgbaSRV(),       gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       TileCoordSpace::Processed,   settings.showCheckerboard,                         isLive(SpoutFeedId::IrRgba) },
                    { "##tile2", "Depth + Alpha",   gpu.GetDepthRgbaSRV(),    gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       TileCoordSpace::Processed,   settings.showCheckerboard,                         isLive(SpoutFeedId::DepthRgba) },
                    { "##tile3", "Color (Raw)",     gpu.GetColorSRV(),        KinectCapture::kColorWidth, KinectCapture::kColorHeight, TileCoordSpace::ColorRaw,    false,                                             isLive(SpoutFeedId::Color) },
                    { "##tile4", "Active IR (Raw)", gpu.GetIrRawSRV(),        KinectCapture::kDepthWidth, KinectCapture::kDepthHeight, TileCoordSpace::DepthNative, false,                                             isLive(SpoutFeedId::Ir) },
                    { "##tile5", "Depth (Raw)",     gpu.GetDepthPreviewSRV(), KinectCapture::kDepthWidth, KinectCapture::kDepthHeight, TileCoordSpace::DepthNative, false,                                             isLive(SpoutFeedId::Depth) },
                    { "##tile6", "Mask Matte",      gpu.GetMaskMatteSRV(),    gpu.GetOutputWidth(),       gpu.GetOutputHeight(),       TileCoordSpace::Processed,   false,                                             isLive(SpoutFeedId::Mask) },
                };

                if (settings.viewMode == StudioViewMode::SingleHero)
                {
                    int idx = std::clamp(settings.heroFeedIndex, 0, 6);
                    bool dbl = false, strokeDone = false;
                    DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, feeds[idx].space, gridAvail, feeds[idx].checker, feeds[idx].live, settings, gpu, kinect, snapshot, dbl, strokeDone, dpiScale);
                    if (strokeDone)
                        actions.requestSaveVisMask = true;
                    if (dbl)
                        settings.viewMode = StudioViewMode::Grid2x2;
                }
                else if (settings.viewMode == StudioViewMode::GridAllFeeds)
                {
                    // Clean 2-row layout: top row = 4 processed feeds, bottom row = 3 raw native sensor feeds
                    const float gapX = ImGui::GetStyle().ItemSpacing.x;
                    const float gapY = ImGui::GetStyle().ItemSpacing.y;
                    const float rowH = std::max(10.0f, (gridAvail.y - gapY) * 0.5f);
                    const ImVec2 topCell(std::max(10.0f, (gridAvail.x - gapX * 3.0f) * 0.25f), rowH);
                    const ImVec2 botCell(std::max(10.0f, (gridAvail.x - gapX * 2.0f) / 3.0f), rowH);

                    const int topOrder[4] = { 0, 1, 2, 6 };
                    for (int c = 0; c < 4; ++c)
                    {
                        const int idx = topOrder[c];
                        if (c > 0) ImGui::SameLine();
                        bool dbl = false, strokeDone = false;
                        DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, feeds[idx].space, topCell, feeds[idx].checker, feeds[idx].live, settings, gpu, kinect, snapshot, dbl, strokeDone, dpiScale);
                        if (strokeDone)
                            actions.requestSaveVisMask = true;
                        if (dbl)
                        {
                            settings.heroFeedIndex = idx;
                            settings.viewMode = StudioViewMode::SingleHero;
                        }
                    }

                    const int botOrder[3] = { 3, 4, 5 };
                    for (int c = 0; c < 3; ++c)
                    {
                        const int idx = botOrder[c];
                        if (c > 0) ImGui::SameLine();
                        bool dbl = false, strokeDone = false;
                        DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, feeds[idx].space, botCell, feeds[idx].checker, feeds[idx].live, settings, gpu, kinect, snapshot, dbl, strokeDone, dpiScale);
                        if (strokeDone)
                            actions.requestSaveVisMask = true;
                        if (dbl)
                        {
                            settings.heroFeedIndex = idx;
                            settings.viewMode = StudioViewMode::SingleHero;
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
                            bool dbl = false, strokeDone = false;
                            DrawFeedTile(feeds[idx].id, feeds[idx].title, feeds[idx].srv, feeds[idx].w, feeds[idx].h, feeds[idx].space, cellSize, feeds[idx].checker, feeds[idx].live, settings, gpu, kinect, snapshot, dbl, strokeDone, dpiScale);
                            if (strokeDone)
                                actions.requestSaveVisMask = true;
                            if (dbl)
                            {
                                settings.heroFeedIndex = idx;
                                settings.viewMode = StudioViewMode::SingleHero;
                            }
                        }
                    }
                }
                } // else (2D preview active)
            }
            ImGui::EndChild();

            ImGui::EndTabItem();
        }

        // ==================== TAB 2: 3D STUDIO ====================
        if (ImGui::BeginTabItem("3D Studio"))
        {
            m_activeTab = 1;
            const float sidebarW = 355.0f * dpiScale;
            const ImVec2 bodyAvail = ImGui::GetContentRegionAvail();

            ImGui::BeginChild("##Stage3DSidebar", ImVec2(sidebarW, bodyAvail.y), ImGuiChildFlags_Borders);
            {
                if (ImGui::CollapsingHeader("3D Output (kinect_v2_3d)", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    DrawSpoutRow("kinect_v2_3d", &settings.spout3dEnabled, tel.spoutStatus[static_cast<int>(SpoutFeedId::Stage3D)]);
                    ImGui::Checkbox("Transparent Background", &settings.stage3dTransparentBg);
                    ImGui::SameLine();
                    ImGui::TextDisabled("(alpha=0 on Spout/NDI)");
                    if (ImGui::SmallButton("Route NDI 6 to 3D Stage"))
                    {
                        settings.ndiFeedSource = NdiFeedSource::Stage3D;
                        settings.ndiEnabled = true;
                    }
                    ImGui::TextDisabled("Left-drag: Orbit | Right-drag: Pan | Wheel: Zoom");
                }

                if (ImGui::CollapsingHeader("Camera & Presets", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    const float bw = 60.0f * dpiScale;
                    if (ImGui::Button("Front", ImVec2(bw, 0))) { settings.cam3dYawDeg = 0.0f; settings.cam3dPitchDeg = 12.0f; settings.cam3dDistance = 3.2f; settings.cam3dTarget[0] = 0.0f; settings.cam3dTarget[1] = 0.9f; settings.cam3dTarget[2] = 2.0f; }
                    ImGui::SameLine();
                    if (ImGui::Button("Side", ImVec2(bw, 0)))  { settings.cam3dYawDeg = 90.0f; settings.cam3dPitchDeg = 10.0f; settings.cam3dDistance = 3.4f; settings.cam3dTarget[0] = 0.0f; settings.cam3dTarget[1] = 0.9f; settings.cam3dTarget[2] = 2.0f; }
                    ImGui::SameLine();
                    if (ImGui::Button("Top", ImVec2(bw, 0)))   { settings.cam3dYawDeg = 0.0f; settings.cam3dPitchDeg = 82.0f; settings.cam3dDistance = 4.6f; settings.cam3dTarget[0] = 0.0f; settings.cam3dTarget[1] = 0.5f; settings.cam3dTarget[2] = 2.2f; }
                    ImGui::SameLine();
                    if (ImGui::Button("POV", ImVec2(bw, 0)))   { settings.cam3dYawDeg = 0.0f; settings.cam3dPitchDeg = 0.0f; settings.cam3dDistance = 0.35f; settings.cam3dTarget[0] = 0.0f; settings.cam3dTarget[1] = 0.9f; settings.cam3dTarget[2] = 0.35f; }
                    ImGui::SameLine();
                    if (ImGui::Button("Reset", ImVec2(bw, 0))) { settings.cam3dYawDeg = 0.0f; settings.cam3dPitchDeg = 14.0f; settings.cam3dDistance = 3.2f; settings.cam3dTarget[0] = 0.0f; settings.cam3dTarget[1] = 0.9f; settings.cam3dTarget[2] = 2.0f; }

                    ImGui::SliderFloat("Yaw", &settings.cam3dYawDeg, -180.0f, 180.0f, "%.1f deg");
                    ImGui::SliderFloat("Pitch", &settings.cam3dPitchDeg, -89.0f, 89.0f, "%.1f deg");
                    ImGui::SliderFloat("Distance", &settings.cam3dDistance, 0.3f, 12.0f, "%.2f m");
                }

                if (ImGui::CollapsingHeader("Point Cloud", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    const char* strides[] = { "Full (217k pts)", "Fast (54k pts)", "Light (24k pts)" };
                    int sIdx = std::clamp(settings.stage3dStride - 1, 0, 2);
                    if (ImGui::Combo("Density", &sIdx, strides, IM_ARRAYSIZE(strides)))
                        settings.stage3dStride = sIdx + 1;

                    ImGui::SliderFloat("Point Size", &settings.stage3dPointSizeMm, 2.0f, 24.0f, "%.1f mm");
                    ImGui::Checkbox("Shaded Sphere Impostors", &settings.stage3dSphereImpostor);

                    const char* cModes[] = { "Live RGB", "Active IR", "Depth Gradient", "Body Color", "Solid Color", "Clay" };
                    int cIdx = static_cast<int>(settings.stage3dColorMode);
                    if (ImGui::Combo("Color Mode", &cIdx, cModes, IM_ARRAYSIZE(cModes)))
                        settings.stage3dColorMode = static_cast<PointColorMode>(cIdx);

                    if (settings.stage3dColorMode == PointColorMode::SolidColor)
                        ImGui::ColorEdit3("Point Color", settings.stage3dPointColor);
                    else if (settings.stage3dColorMode == PointColorMode::DepthGradient)
                    {
                        // Live gradient preview bar (Near -> Mid -> Far)
                        const ImVec2 barPos = ImGui::GetCursorScreenPos();
                        const float barW = ImGui::GetContentRegionAvail().x;
                        const float barH = 14.0f * dpiScale;
                        const ImU32 colNear = ImGui::ColorConvertFloat4ToU32(ImVec4(settings.stage3dGradNear[0], settings.stage3dGradNear[1], settings.stage3dGradNear[2], 1.0f));
                        const ImU32 colMid  = ImGui::ColorConvertFloat4ToU32(ImVec4(settings.stage3dGradMid[0],  settings.stage3dGradMid[1],  settings.stage3dGradMid[2],  1.0f));
                        const ImU32 colFar  = ImGui::ColorConvertFloat4ToU32(ImVec4(settings.stage3dGradFar[0],  settings.stage3dGradFar[1],  settings.stage3dGradFar[2],  1.0f));
                        ImDrawList* dl = ImGui::GetWindowDrawList();
                        dl->AddRectFilledMultiColor(barPos, ImVec2(barPos.x + barW * 0.5f, barPos.y + barH), colNear, colMid, colMid, colNear);
                        dl->AddRectFilledMultiColor(ImVec2(barPos.x + barW * 0.5f, barPos.y), ImVec2(barPos.x + barW, barPos.y + barH), colMid, colFar, colFar, colMid);
                        dl->AddRect(barPos, ImVec2(barPos.x + barW, barPos.y + barH), IM_COL32(90, 110, 125, 180));
                        ImGui::Dummy(ImVec2(barW, barH + 2.0f * dpiScale));

                        ImGui::ColorEdit3("Near", settings.stage3dGradNear);
                        ImGui::ColorEdit3("Mid",  settings.stage3dGradMid);
                        ImGui::ColorEdit3("Far",  settings.stage3dGradFar);

                        auto setGrad = [&](float n0, float n1, float n2, float m0, float m1, float m2, float f0, float f1, float f2) {
                            settings.stage3dGradNear[0] = n0; settings.stage3dGradNear[1] = n1; settings.stage3dGradNear[2] = n2;
                            settings.stage3dGradMid[0]  = m0; settings.stage3dGradMid[1]  = m1; settings.stage3dGradMid[2]  = m2;
                            settings.stage3dGradFar[0]  = f0; settings.stage3dGradFar[1]  = f1; settings.stage3dGradFar[2]  = f2;
                        };
                        if (ImGui::SmallButton("Default")) setGrad(0.92f, 0.98f, 1.00f, 0.16f, 0.72f, 0.68f, 0.95f, 0.48f, 0.14f);
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Thermal")) setGrad(1.00f, 0.96f, 0.75f, 0.95f, 0.35f, 0.12f, 0.16f, 0.06f, 0.28f);
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Mono"))    setGrad(1.00f, 1.00f, 1.00f, 0.50f, 0.50f, 0.50f, 0.08f, 0.08f, 0.08f);
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Neon"))    setGrad(0.20f, 0.96f, 1.00f, 0.65f, 0.25f, 0.98f, 1.00f, 0.20f, 0.55f);
                    }

                    ImGui::Checkbox("Foreground Bodies Only", &settings.stage3dForegroundOnly);
                }

                if (ImGui::CollapsingHeader("4-DOF Floor Leveling", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    ImGui::Checkbox("Enable Floor Leveling", &settings.stage3dFloorLevelEnabled);
                    ImGui::Checkbox("Prefer SDK FloorClipPlane", &settings.stage3dUseSdkFloor);
                    ImGui::TextDisabled("Active source: %s", stage3d.GetFloorSourceText().c_str());
                    if (ImGui::Button("Auto-Level (RANSAC)", ImVec2(170.0f * dpiScale, 0)))
                        actions.requestRansacFloor = true;
                    ImGui::SliderFloat("Height Trim", &settings.stage3dFloorHeightTrim, -1.0f, 1.0f, "%+.3f m");
                    ImGui::SliderFloat("Yaw Trim", &settings.stage3dFloorYawTrimDeg, -180.0f, 180.0f, "%+.1f deg");
                }

                if (ImGui::CollapsingHeader("3D Gizmos", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    ImGui::Checkbox("Floor Grid (6x6 m)", &settings.stage3dGizmoGrid);
                    ImGui::Checkbox("Sensor Frustum", &settings.stage3dGizmoFrustum);
                    ImGui::Checkbox("3D Skeletons (6-body)", &settings.stage3dGizmoSkeleton);
                    ImGui::Checkbox("Mic Beam Field", &settings.stage3dGizmoMicField);
                    ImGui::Checkbox("HD Face Mesh", &settings.stage3dGizmoHdFace);
                    ImGui::Separator();
                    ImGui::Checkbox("Include Gizmos in Spout / NDI", &settings.stage3dOutputGizmos);
                    ImGui::TextDisabled("Off = preview only (clean Spout/NDI output)");
                }

                if (ImGui::CollapsingHeader("HD Face (Lazy Kinect20.Face.dll)"))
                {
                    if (ImGui::Checkbox("Enable HD Face Tracking", &settings.hdFaceEnabled))
                        actions.hdFaceChanged = true;
                    ImGui::TextColored(
                        hdFace.faceTracked ? ImVec4(0.24f, 0.90f, 0.50f, 1.0f) : ImVec4(0.70f, 0.78f, 0.85f, 1.0f),
                        "%s", hdFace.statusText.c_str());
                    if (hdFace.faceTracked)
                    {
                        ImGui::Text("Head: Y %+.1f | P %+.1f | R %+.1f deg", hdFace.yawDeg, hdFace.pitchDeg, hdFace.rollDeg);
                        ImGui::ProgressBar(hdFace.jawOpen, ImVec2(-1, 0), "Jaw Open");
                        ImGui::ProgressBar(hdFace.mouthSmile, ImVec2(-1, 0), "Smile");
                        ImGui::ProgressBar(hdFace.leftEyeClosed, ImVec2(-1, 0), "L Eye Closed");
                        ImGui::ProgressBar(hdFace.rightEyeClosed, ImVec2(-1, 0), "R Eye Closed");
                    }
                }
            }
            ImGui::EndChild();

            ImGui::SameLine();

            ImGui::BeginChild("##Stage3DViewport", ImVec2(0, bodyAvail.y), false, ImGuiWindowFlags_NoScrollbar);
            {
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                if (!settings.tab3dEnabled)
                {
                    ImGui::Dummy(ImVec2(0, std::max(10.0f, avail.y * 0.40f)));
                    ImGui::SetCursorPosX(std::max(10.0f, (avail.x - 320.0f * dpiScale) * 0.5f));
                    ImGui::BeginGroup();
                    ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.25f, 1.0f), "3D Stage is OFF (0 GPU / 0 VRAM)");
                    ImGui::TextDisabled("3D Point Cloud rendering and kinect_v2_3d are paused.");
                    ImGui::Spacing();
                    if (ImGui::Button("Turn On 3D Stage", ImVec2(200.0f * dpiScale, 32.0f * dpiScale)))
                        settings.tab3dEnabled = true;
                    ImGui::EndGroup();
                }
                else if (settings.pausePreview)
                {
                    ImGui::Dummy(ImVec2(0, std::max(10.0f, avail.y * 0.40f)));
                    ImGui::SetCursorPosX(std::max(10.0f, (avail.x - 360.0f * dpiScale) * 0.5f));
                    ImGui::BeginGroup();
                    ImGui::TextColored(ImVec4(0.28f, 0.90f, 0.55f, 1.0f), "Live Show Mode — 3D Preview Paused");
                    ImGui::TextDisabled("kinect_v2_3d & NDI 3D keep running at 30 FPS if enabled.");
                    ImGui::Spacing();
                    if (ImGui::Button("Resume Preview", ImVec2(200.0f * dpiScale, 32.0f * dpiScale)))
                        settings.pausePreview = false;
                    ImGui::EndGroup();
                }
                else
                {
                const uint32_t w3d = std::max(1u, stage3d.GetWidth());
                const uint32_t h3d = std::max(1u, stage3d.GetHeight());
                const float aspect = static_cast<float>(w3d) / static_cast<float>(h3d);
                float drawW = avail.x;
                float drawH = drawW / aspect;
                if (drawH > avail.y)
                {
                    drawH = avail.y;
                    drawW = drawH * aspect;
                }
                const ImVec2 pos = ImGui::GetCursorScreenPos();
                const ImVec2 imgMin(pos.x + (avail.x - drawW) * 0.5f, pos.y + (avail.y - drawH) * 0.5f);
                const ImVec2 imgMax(imgMin.x + drawW, imgMin.y + drawH);

                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled(pos, ImVec2(pos.x + avail.x, pos.y + avail.y), IM_COL32(10, 12, 16, 255));
                if (auto* srv = stage3d.GetPreviewSRV())
                {
                    dl->AddImage(reinterpret_cast<ImTextureID>(srv), imgMin, imgMax);
                }
                dl->AddRect(imgMin, imgMax, IM_COL32(55, 85, 105, 160));

                // Interactive Orbit / Pan / Zoom
                ImGui::SetCursorScreenPos(imgMin);
                ImGui::InvisibleButton("##OrbitPad", ImVec2(std::max(1.0f, drawW), std::max(1.0f, drawH)),
                    ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
                if (ImGui::IsItemActive())
                {
                    const ImVec2 delta = ImGui::GetIO().MouseDelta;
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Left))
                    {
                        settings.cam3dYawDeg += delta.x * 0.35f;
                        settings.cam3dPitchDeg = std::clamp(settings.cam3dPitchDeg + delta.y * 0.35f, -89.0f, 89.0f);
                    }
                    else if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
                    {
                        const float panScale = settings.cam3dDistance * 0.0018f;
                        const float yawRad = settings.cam3dYawDeg * 0.0174532925f;
                        const float rx = std::cos(yawRad);
                        const float rz = std::sin(yawRad);
                        settings.cam3dTarget[0] -= delta.x * panScale * rx;
                        settings.cam3dTarget[2] -= delta.x * panScale * rz;
                        settings.cam3dTarget[1] += delta.y * panScale;
                    }
                }
                if (ImGui::IsItemHovered())
                {
                    const float wheel = ImGui::GetIO().MouseWheel;
                    if (std::fabs(wheel) > 0.01f)
                        settings.cam3dDistance = std::clamp(settings.cam3dDistance * std::pow(0.88f, wheel), 0.3f, 16.0f);
                }

                // Corner badge
                const bool live3d = tel.spoutStatus[static_cast<int>(SpoutFeedId::Stage3D)].active;
                char badge[96];
                std::snprintf(badge, sizeof(badge), "kinect_v2_3d  %ux%u  [%s]",
                    w3d, h3d, live3d ? "LIVE" : "PREVIEW");
                const ImVec2 tsz = ImGui::CalcTextSize(badge);
                const ImVec2 pMin(imgMin.x + 8.0f * dpiScale, imgMin.y + 8.0f * dpiScale);
                const ImVec2 pMax(pMin.x + tsz.x + 14.0f * dpiScale, pMin.y + tsz.y + 8.0f * dpiScale);
                dl->AddRectFilled(pMin, pMax, IM_COL32(10, 14, 20, 215), 4.0f * dpiScale);
                dl->AddRect(pMin, pMax, live3d ? IM_COL32(55, 215, 125, 185) : IM_COL32(60, 175, 205, 140), 4.0f * dpiScale);
                dl->AddText(ImVec2(pMin.x + 7.0f * dpiScale, pMin.y + 4.0f * dpiScale), IM_COL32(232, 244, 250, 255), badge);
                } // else (3D preview active)
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        // ==================== TAB 3: AUDIO & BEAM ====================
        if (ImGui::BeginTabItem("Audio & Beam"))
        {
            m_activeTab = 2;
            const auto& aud = snapshot.audio;
            const float beamDeg = aud.beamAngleRad * 57.2957795f;
            const float sidebarW = 355.0f * dpiScale;
            const ImVec2 bodyAvail = ImGui::GetContentRegionAvail();

            ImGui::BeginChild("##AudioSidebar", ImVec2(sidebarW, bodyAvail.y), ImGuiChildFlags_Borders);
            {
                if (ImGui::CollapsingHeader("Kinect v2 Beam Steering", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    if (ImGui::RadioButton("Automatic Steering", !settings.audioBeamManual))
                    {
                        settings.audioBeamManual = false;
                        actions.audioBeamChanged = true;
                    }
                    if (ImGui::RadioButton("Manual Steering", settings.audioBeamManual))
                    {
                        settings.audioBeamManual = true;
                        actions.audioBeamChanged = true;
                    }

                    ImGui::BeginDisabled(!settings.audioBeamManual);
                    if (ImGui::SliderFloat("Beam Angle", &settings.audioBeamManualAngleDeg, -50.0f, 50.0f, "%+.1f deg"))
                        actions.audioBeamChanged = true;

                    const float presets[] = { -40.0f, -20.0f, 0.0f, 20.0f, 40.0f };
                    for (int i = 0; i < 5; ++i)
                    {
                        if (i > 0) ImGui::SameLine();
                        char lbl[16];
                        std::snprintf(lbl, sizeof(lbl), "%+.0f", presets[i]);
                        if (ImGui::SmallButton(lbl))
                        {
                            settings.audioBeamManualAngleDeg = presets[i];
                            actions.audioBeamChanged = true;
                        }
                    }
                    ImGui::EndDisabled();
                }

                if (ImGui::CollapsingHeader("Live Meters & Telemetry", ImGuiTreeNodeFlags_DefaultOpen))
                {
                    ImGui::TextColored(
                        aud.active ? ImVec4(0.24f, 0.90f, 0.50f, 1.0f) : ImVec4(0.95f, 0.68f, 0.28f, 1.0f),
                        "Status: %s", aud.active ? "ACTIVE (16 kHz Float PCM)" : "Waiting for audio frames...");
                    ImGui::Text("Mode: %s", aud.manualMode ? "Manual" : "Automatic");
                    ImGui::Text("Beam Angle: %+.1f deg", beamDeg);
                    ImGui::ProgressBar(aud.beamConfidence, ImVec2(-1, 0), "Confidence");

                    const float rmsNorm = std::clamp((aud.rmsDb + 72.0f) / 72.0f, 0.0f, 1.0f);
                    const float pkNorm  = std::clamp((aud.peakDb + 72.0f) / 72.0f, 0.0f, 1.0f);
                    char rmsTxt[32], pkTxt[32];
                    std::snprintf(rmsTxt, sizeof(rmsTxt), "RMS  %.1f dBFS", aud.rmsDb);
                    std::snprintf(pkTxt, sizeof(pkTxt),   "Peak %.1f dBFS", aud.peakDb);
                    ImGui::ProgressBar(rmsNorm, ImVec2(-1, 0), rmsTxt);
                    ImGui::ProgressBar(pkNorm,  ImVec2(-1, 0), pkTxt);
                    ImGui::TextDisabled("Subframes received: %llu", static_cast<unsigned long long>(aud.frameCount));
                }
            }
            ImGui::EndChild();

            ImGui::SameLine();

            ImGui::BeginChild("##AudioPlots", ImVec2(0, bodyAvail.y), false, ImGuiWindowFlags_NoScrollbar);
            {
                const ImVec2 avail = ImGui::GetContentRegionAvail();
                if (!settings.tabAudioEnabled)
                {
                    ImGui::Dummy(ImVec2(0, std::max(10.0f, avail.y * 0.40f)));
                    ImGui::SetCursorPosX(std::max(10.0f, (avail.x - 320.0f * dpiScale) * 0.5f));
                    ImGui::BeginGroup();
                    ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.25f, 1.0f), "Audio Capture is OFF");
                    ImGui::TextDisabled("AudioBeam DSP and waveform capture are paused.");
                    ImGui::Spacing();
                    if (ImGui::Button("Turn On Audio", ImVec2(180.0f * dpiScale, 32.0f * dpiScale)))
                        settings.tabAudioEnabled = true;
                    ImGui::EndGroup();
                }
                else
                {
                const ImVec2 rMin = ImGui::GetCursorScreenPos();
                if (avail.x > 10.0f && avail.y > 10.0f)
                {
                const float radarH = avail.y * 0.58f;
                const float waveH  = std::max(80.0f, avail.y - radarH - 10.0f * dpiScale);
                ImDrawList* dl = ImGui::GetWindowDrawList();

                // Top: Polar Beam Radar
                const ImVec2 rMax(rMin.x + avail.x, rMin.y + radarH);
                dl->AddRectFilled(rMin, rMax, IM_COL32(12, 16, 22, 255), 6.0f * dpiScale);
                dl->AddRect(rMin, rMax, IM_COL32(55, 82, 98, 160), 6.0f * dpiScale);

                const ImVec2 origin(rMin.x + avail.x * 0.5f, rMax.y - 34.0f * dpiScale);
                const float radius = std::max(40.0f, std::min(avail.x * 0.42f, radarH - 58.0f * dpiScale));

                // Radial rings
                for (int ri = 1; ri <= 4; ++ri)
                {
                    const float rr = radius * (static_cast<float>(ri) / 4.0f);
                    dl->PathArcTo(origin, rr, -3.1415926f * 0.5f - 0.87266f, -3.1415926f * 0.5f + 0.87266f, 40);
                    dl->PathStroke(IM_COL32(45, 78, 96, 130), 0, 1.0f);
                }
                // Angle spokes every 10 deg
                for (int deg = -50; deg <= 50; deg += 10)
                {
                    const float a = -3.1415926f * 0.5f + static_cast<float>(deg) * 0.0174532925f;
                    const ImVec2 tip(origin.x + std::cos(a) * radius, origin.y + std::sin(a) * radius);
                    dl->AddLine(origin, tip, IM_COL32(48, 82, 102, (deg == 0) ? 185 : 95), (deg == 0) ? 1.5f : 1.0f);
                    if (deg % 20 == 0 || deg == -50 || deg == 50)
                    {
                        char dTxt[12];
                        std::snprintf(dTxt, sizeof(dTxt), "%+d\xC2\xB0", deg);
                        const ImVec2 lt(origin.x + std::cos(a) * (radius + 14.0f * dpiScale), origin.y + std::sin(a) * (radius + 14.0f * dpiScale));
                        const ImVec2 sz = ImGui::CalcTextSize(dTxt);
                        dl->AddText(ImVec2(lt.x - sz.x * 0.5f, lt.y - sz.y * 0.5f), IM_COL32(150, 185, 200, 210), dTxt);
                    }
                }

                // Fading angle history trail
                constexpr size_t H = AudioBeamSnapshot::kHistoryCount;
                for (size_t i = 0; i < H; ++i)
                {
                    const float t = static_cast<float>(i + 1) / static_cast<float>(H);
                    const float a = -3.1415926f * 0.5f + aud.angleHistory[i];
                    const float dist = radius * (0.25f + 0.72f * aud.confHistory[i]);
                    const ImVec2 pt(origin.x + std::cos(a) * dist, origin.y + std::sin(a) * dist);
                    dl->AddCircleFilled(pt, (2.0f + 2.5f * t) * dpiScale, IM_COL32(250, 195, 65, static_cast<int>(t * 130.0f)));
                }

                // Active beam cone
                if (aud.active)
                {
                    const float centerA = -3.1415926f * 0.5f + aud.beamAngleRad;
                    const float halfSpread = 0.085f;
                    const float coneLen = radius * (0.30f + 0.70f * aud.beamConfidence);
                    dl->PathLineTo(origin);
                    dl->PathArcTo(origin, coneLen, centerA - halfSpread, centerA + halfSpread, 14);
                    dl->PathFillConvex(IM_COL32(255, 198, 52, 72));
                    const ImVec2 needleTip(origin.x + std::cos(centerA) * coneLen, origin.y + std::sin(centerA) * coneLen);
                    dl->AddLine(origin, needleTip, IM_COL32(255, 224, 90, 245), 2.5f * dpiScale);
                    dl->AddCircleFilled(needleTip, 5.0f * dpiScale, IM_COL32(255, 232, 120, 255));
                }
                dl->AddCircleFilled(origin, 6.0f * dpiScale, IM_COL32(60, 210, 235, 255));
                dl->AddText(ImVec2(rMin.x + 12.0f * dpiScale, rMin.y + 8.0f * dpiScale), IM_COL32(205, 228, 240, 235), "Polar Beam Radar (-50 deg .. +50 deg)");

                // Bottom: 16 kHz PCM Waveform
                const ImVec2 wMin(rMin.x, rMax.y + 10.0f * dpiScale);
                const ImVec2 wMax(wMin.x + avail.x, wMin.y + waveH);
                dl->AddRectFilled(wMin, wMax, IM_COL32(10, 14, 18, 255), 6.0f * dpiScale);
                dl->AddRect(wMin, wMax, IM_COL32(55, 82, 98, 160), 6.0f * dpiScale);

                const float midY = (wMin.y + wMax.y) * 0.5f;
                const float amp = (waveH * 0.42f);
                dl->AddLine(ImVec2(wMin.x + 4, midY), ImVec2(wMax.x - 4, midY), IM_COL32(55, 82, 98, 140), 1.0f);

                constexpr size_t W = AudioBeamSnapshot::kWaveformSamples;
                const float plotW = wMax.x - wMin.x - 8.0f;
                ImVec2 prev(wMin.x + 4.0f, midY - std::clamp(aud.waveform[0], -1.0f, 1.0f) * amp);
                for (size_t i = 1; i < W; i += 2)
                {
                    const float fx = static_cast<float>(i) / static_cast<float>(W - 1);
                    const float s = std::clamp(aud.waveform[i] * 2.5f, -1.0f, 1.0f); // mild visual boost
                    const ImVec2 cur(wMin.x + 4.0f + fx * plotW, midY - s * amp);
                    dl->AddLine(prev, cur, IM_COL32(60, 215, 238, 230), 1.5f);
                    prev = cur;
                }
                dl->AddText(ImVec2(wMin.x + 12.0f * dpiScale, wMin.y + 8.0f * dpiScale), IM_COL32(205, 228, 240, 235), "16 kHz PCM Waveform (Last 1024 samples, 2.5x display gain)");
                }
                ImGui::Dummy(ImVec2(std::max(1.0f, avail.x), std::max(1.0f, avail.y)));
                } // else (audio enabled)
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Fusion Scanner"))
        {
            m_activeTab = 3;
            const float leftW = 310.0f * dpiScale;
            ImGui::BeginChild("##FusionControls", ImVec2(leftW, 0), true);

            if (ImGui::CollapsingHeader("Kinect Fusion (Lazy DLL)", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::TextWrapped("Loads Kinect20.Fusion.dll only when you start a scan.");
                ImGui::Spacing();

                ImGui::Text("Status:");
                ImGui::SameLine();
                ImGui::TextColored(
                    fusion.volumeActive
                        ? (fusion.trackingOk ? ImVec4(0.32f, 0.90f, 0.55f, 1.0f) : ImVec4(0.95f, 0.68f, 0.25f, 1.0f))
                        : ImVec4(0.65f, 0.72f, 0.80f, 1.0f),
                    "%s", fusion.statusText.c_str());

                if (fusion.dllLoaded)
                    ImGui::TextDisabled("Device: %s", fusion.deviceText.c_str());

                ImGui::Spacing();
                if (!fusion.volumeActive)
                {
                    if (ImGui::Button("Start / Load Scanner", ImVec2(-1, 34.0f * dpiScale)))
                        actions.requestFusionStart = true;
                }
                else
                {
                    const float halfW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
                    if (ImGui::Button(fusion.paused ? "Resume Scan" : "Pause Scan", ImVec2(halfW, 30.0f * dpiScale)))
                        actions.requestFusionTogglePause = true;
                    ImGui::SameLine();
                    if (ImGui::Button("Reset Volume", ImVec2(halfW, 30.0f * dpiScale)))
                        actions.requestFusionReset = true;

                    if (ImGui::Button("Stop Scanner", ImVec2(-1, 28.0f * dpiScale)))
                        actions.requestFusionStop = true;
                }
            }

            if (ImGui::CollapsingHeader("Volume Settings", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::BeginDisabled(fusion.volumeActive);
                ImGui::Checkbox("Use GPU (C++ AMP)", &settings.fusionUseGpuAmp);

                const char* vpmItems[] = { "64 vpm (Coarse / Large)", "128 vpm (Balanced)", "256 vpm (Fine / Small)" };
                int vpmIdx = (settings.fusionVoxelsPerMeter < 96.0f) ? 0 : (settings.fusionVoxelsPerMeter < 192.0f ? 1 : 2);
                if (ImGui::Combo("Density", &vpmIdx, vpmItems, 3))
                    settings.fusionVoxelsPerMeter = (vpmIdx == 0) ? 64.0f : (vpmIdx == 1 ? 128.0f : 256.0f);

                const char* resItems[] = { "256^3 voxels", "384^3 voxels", "512^3 voxels" };
                int resIdx = (settings.fusionVoxelCount <= 256) ? 0 : (settings.fusionVoxelCount <= 384 ? 1 : 2);
                if (ImGui::Combo("Grid Size", &resIdx, resItems, 3))
                    settings.fusionVoxelCount = (resIdx == 0) ? 256 : (resIdx == 1 ? 384 : 512);

                const float sizeM = static_cast<float>(settings.fusionVoxelCount) / settings.fusionVoxelsPerMeter;
                ImGui::TextDisabled("Physical volume: %.2f x %.2f x %.2f m", sizeM, sizeM, sizeM);
                ImGui::EndDisabled();

                ImGui::SliderFloat("Min Depth (m)", &settings.fusionMinDepthM, 0.35f, 2.5f, "%.2f m");
                ImGui::SliderFloat("Max Depth (m)", &settings.fusionMaxDepthM, settings.fusionMinDepthM + 0.25f, 8.0f, "%.2f m");
            }

            if (ImGui::CollapsingHeader("Telemetry & Export", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::Text("Frames Integrated: %u", fusion.framesIntegrated);
                ImGui::Text("Alignment Energy: %.5f", fusion.alignmentEnergy);
                if (fusion.consecutiveTrackFailures > 0)
                    ImGui::TextColored(ImVec4(0.95f, 0.45f, 0.35f, 1.0f), "Track Failures: %u", fusion.consecutiveTrackFailures);

                ImGui::Spacing();
                ImGui::BeginDisabled(!fusion.volumeActive || fusion.framesIntegrated == 0 || fusion.exportInProgress);
                const float halfW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
                if (ImGui::Button(fusion.exportInProgress ? "Exporting..." : "Export .PLY", ImVec2(halfW, 30.0f * dpiScale)))
                    actions.requestFusionExportPly = true;
                ImGui::SameLine();
                if (ImGui::Button(fusion.exportInProgress ? "Exporting..." : "Export .OBJ", ImVec2(halfW, 30.0f * dpiScale)))
                    actions.requestFusionExportObj = true;
                ImGui::EndDisabled();
                if (fusion.exportInProgress)
                    ImGui::TextColored(ImVec4(0.96f, 0.78f, 0.25f, 1.0f), "Writing mesh file in background...");

                if (ImGui::Button("Open Scans Folder", ImVec2(-1, 26.0f * dpiScale)))
                    actions.requestFusionOpenScans = true;

                if (!fusion.lastExportPath.empty())
                {
                    ImGui::Spacing();
                    ImGui::TextWrapped("Last Export: %s", fusion.lastExportPath.c_str());
                    ImGui::TextDisabled("%u verts | %u tris", fusion.lastExportVerts, fusion.lastExportTris);
                }
            }

            ImGui::EndChild();

            ImGui::SameLine();
            ImGui::BeginChild("##FusionViewport", ImVec2(0, 0), true, ImGuiWindowFlags_NoScrollbar);
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            if (fusion.volumeActive && fusionPreviewSrv)
            {
                const float aspect = static_cast<float>(fusion.previewWidth) / static_cast<float>(std::max(1u, fusion.previewHeight));
                float drawW = avail.x;
                float drawH = drawW / aspect;
                if (drawH > avail.y)
                {
                    drawH = avail.y;
                    drawW = drawH * aspect;
                }
                const float padX = (avail.x - drawW) * 0.5f;
                const float padY = (avail.y - drawH) * 0.5f;
                if (padX > 0.0f || padY > 0.0f)
                    ImGui::SetCursorPos(ImVec2(ImGui::GetCursorPosX() + std::max(0.0f, padX), ImGui::GetCursorPosY() + std::max(0.0f, padY)));
                ImGui::Image(reinterpret_cast<ImTextureID>(fusionPreviewSrv), ImVec2(drawW, drawH));
            }
            else
            {
                const char* msg = "Click 'Start / Load Scanner' to initialize Kinect Fusion (Kinect20.Fusion.dll)";
                const ImVec2 ts = ImGui::CalcTextSize(msg);
                ImGui::SetCursorPos(ImVec2(std::max(12.0f, (avail.x - ts.x) * 0.5f), std::max(12.0f, (avail.y - ts.y) * 0.5f)));
                ImGui::TextDisabled("%s", msg);
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
    return actions;
}
