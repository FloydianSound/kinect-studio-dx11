#include "settings.h"

#include <Windows.h>
#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

void AppSettings::GetOutputDimensions(uint32_t& outW, uint32_t& outH) const
{
    switch (outputResolution)
    {
    case OutputResolution::HD_1920x1080:
        outW = 1920; outH = 1080; return;
    case OutputResolution::HD_1280x720:
        outW = 1280; outH = 720; return;
    case OutputResolution::Native_512x424:
        outW = 512; outH = 424; return;
    case OutputResolution::Custom:
    default:
        outW = static_cast<uint32_t>(std::clamp(customWidth, 64, 3840));
        outH = static_cast<uint32_t>(std::clamp(customHeight, 64, 2160));
        return;
    }
}

void AppSettings::ClampDepthRangeToMode()
{
    const float lo = MinAllowedDepthMm();
    const float hi = MaxAllowedDepthMm();
    minDepthMm = std::clamp(minDepthMm, lo, hi - 50.0f);
    maxDepthMm = std::clamp(maxDepthMm, minDepthMm + 50.0f, hi);
}

std::filesystem::path GetExecutableDir()
{
    wchar_t buffer[MAX_PATH * 4]{};
    DWORD len = GetModuleFileNameW(nullptr, buffer, static_cast<DWORD>(std::size(buffer)));
    if (len == 0)
        return std::filesystem::current_path();
    return std::filesystem::path(buffer, buffer + len).parent_path();
}

std::filesystem::path GetSettingsPath()
{
    return GetExecutableDir() / L"settings.json";
}

std::filesystem::path GetVisibilityMaskPath()
{
    return GetExecutableDir() / L"visibility_mask.bin";
}

bool LoadSettings(AppSettings& s)
{
    const auto path = GetSettingsPath();
    std::ifstream in(path);
    if (!in.is_open())
        return false;

    try
    {
        json j;
        in >> j;

        s.autoConnect = j.value("autoConnect", s.autoConnect);
        int res = std::clamp(j.value("outputResolution", static_cast<int>(s.outputResolution)), 0, 3);
        s.outputResolution = static_cast<OutputResolution>(res);
        s.customWidth = std::clamp(j.value("customWidth", s.customWidth), 64, 3840);
        s.customHeight = std::clamp(j.value("customHeight", s.customHeight), 64, 2160);
        int cScale = std::clamp(j.value("customScaleMode", static_cast<int>(s.customScaleMode)), 0, 2);
        s.customScaleMode = static_cast<CustomScaleMode>(cScale);
        s.customCropOffsetX = std::clamp(j.value("customCropOffsetX", s.customCropOffsetX), -1.0f, 1.0f);
        s.customCropOffsetY = std::clamp(j.value("customCropOffsetY", s.customCropOffsetY), -1.0f, 1.0f);

        s.spoutRgbaEnabled      = j.value("spoutRgbaEnabled", s.spoutRgbaEnabled);
        s.spoutIrRgbaEnabled    = j.value("spoutIrRgbaEnabled", s.spoutIrRgbaEnabled);
        s.spoutDepthRgbaEnabled = j.value("spoutDepthRgbaEnabled", s.spoutDepthRgbaEnabled);
        s.spoutColorEnabled     = j.value("spoutColorEnabled", s.spoutColorEnabled);
        s.spoutIrEnabled        = j.value("spoutIrEnabled", s.spoutIrEnabled);
        s.spoutDepthEnabled     = j.value("spoutDepthEnabled", s.spoutDepthEnabled);
        s.spoutMaskEnabled      = j.value("spoutMaskEnabled", s.spoutMaskEnabled);
        s.spoutSensorsEnabled   = j.value("spoutSensorsEnabled", s.spoutSensorsEnabled);
        s.spoutHybridEnabled    = j.value("spoutHybridEnabled", s.spoutHybridEnabled);

        s.ndiEnabled = j.value("ndiEnabled", s.ndiEnabled);
        int ndiSrc = std::clamp(j.value("ndiFeedSource", static_cast<int>(s.ndiFeedSource)), 0, 3);
        s.ndiFeedSource = static_cast<NdiFeedSource>(ndiSrc);

        int depthStyle = std::clamp(j.value("depthFeedStyle", static_cast<int>(s.depthFeedStyle)), 0, 2);
        s.depthFeedStyle = static_cast<DepthFeedStyle>(depthStyle);
        int packMode = std::clamp(j.value("sensorsPackMode", static_cast<int>(s.sensorsPackMode)), 0, 1);
        s.sensorsPackMode = static_cast<SensorsPackMode>(packMode);
        s.hybridIrBlend = std::clamp(j.value("hybridIrBlend", s.hybridIrBlend), 0.0f, 1.0f);
        s.hybridChromaBoost = std::clamp(j.value("hybridChromaBoost", s.hybridChromaBoost), 0.0f, 2.0f);
        s.hybridApplyMask = j.value("hybridApplyMask", s.hybridApplyMask);

        int hwExp = std::clamp(j.value("hwExposureMode", static_cast<int>(s.hwExposureMode)), 0, 2);
        s.hwExposureMode = static_cast<HardwareExposureMode>(hwExp);
        s.hwExposureCompensation = std::clamp(j.value("hwExposureCompensation", s.hwExposureCompensation), -2.0f, 2.0f);
        s.hwSemiAutoExposure = std::clamp(j.value("hwSemiAutoExposure", s.hwSemiAutoExposure), 1.0f, 100.0f);
        s.hwManualIntegrationMs = std::clamp(j.value("hwManualIntegrationMs", s.hwManualIntegrationMs), 1.0f, 100.0f);
        s.hwManualAnalogGain = std::clamp(j.value("hwManualAnalogGain", s.hwManualAnalogGain), 1.0f, 8.0f);
        s.hwManualDigitalGain = std::clamp(j.value("hwManualDigitalGain", s.hwManualDigitalGain), 1.0f, 4.0f);
        int hwWb = std::clamp(j.value("hwWhiteBalanceMode", static_cast<int>(s.hwWhiteBalanceMode)), 0, 1);
        s.hwWhiteBalanceMode = static_cast<HardwareWhiteBalanceMode>(hwWb);
        s.hwRedGain = std::clamp(j.value("hwRedGain", s.hwRedGain), 1.0f, 4.0f);
        s.hwGreenGain = std::clamp(j.value("hwGreenGain", s.hwGreenGain), 1.0f, 4.0f);
        s.hwBlueGain = std::clamp(j.value("hwBlueGain", s.hwBlueGain), 1.0f, 4.0f);
        s.hwPowerlineHz = (j.value("hwPowerlineHz", s.hwPowerlineHz) == 50) ? 50 : 60;

        s.depthCleanupEnabled = j.value("depthCleanupEnabled", s.depthCleanupEnabled);
        s.temporalEma = std::clamp(j.value("temporalEma", s.temporalEma), 0.0f, 0.9f);
        s.temporalJumpMm = std::clamp(j.value("temporalJumpMm", s.temporalJumpMm), 20.0f, 500.0f);
        s.dirtyDepthHoldFrames = std::clamp(j.value("dirtyDepthHoldFrames", s.dirtyDepthHoldFrames), 0, 8);
        s.holeCloseEnabled = j.value("holeCloseEnabled", s.holeCloseEnabled);
        s.bilateralEnabled = j.value("bilateralEnabled", s.bilateralEnabled);
        s.bilateralSigmaRangeMm = std::clamp(j.value("bilateralSigmaRangeMm", s.bilateralSigmaRangeMm), 10.0f, 150.0f);
        s.bilateralStrength = std::clamp(j.value("bilateralStrength", s.bilateralStrength), 0.0f, 1.0f);

        int mode = std::clamp(j.value("greenscreenMode", static_cast<int>(s.greenscreenMode)), 0, 6);
        s.greenscreenMode = static_cast<GreenscreenMode>(mode);
        s.extendedDepthRange = j.value("extendedDepthRange", s.extendedDepthRange);
        s.minDepthMm = j.value("minDepthMm", s.minDepthMm);
        s.maxDepthMm = j.value("maxDepthMm", s.maxDepthMm);
        s.farFadeMm = std::clamp(j.value("farFadeMm", s.farFadeMm), 0.0f, 1000.0f);
        s.irThreshold = std::clamp(j.value("irThreshold", s.irThreshold), 0.0f, 1.0f);
        s.irSoftness = std::clamp(j.value("irSoftness", s.irSoftness), 0.001f, 0.5f);
        s.maskChoke = std::clamp(j.value("maskChoke", s.maskChoke), -8, 8);
        s.maskBlurPasses = std::clamp(j.value("maskBlurPasses", s.maskBlurPasses), 0, 8);
        s.rgbEdgeSnapEnabled = j.value("rgbEdgeSnapEnabled", s.rgbEdgeSnapEnabled);
        s.rgbEdgeSnapStrength = std::clamp(j.value("rgbEdgeSnapStrength", s.rgbEdgeSnapStrength), 0.0f, 1.0f);
        s.rgbEdgeSnapColorSigma = std::clamp(j.value("rgbEdgeSnapColorSigma", s.rgbEdgeSnapColorSigma), 0.02f, 0.4f);
        s.premultiplyAlpha = j.value("premultiplyAlpha", s.premultiplyAlpha);
        s.exposureEv = std::clamp(j.value("exposureEv", s.exposureEv), -3.0f, 3.0f);
        s.gain = std::clamp(j.value("gain", s.gain), 0.2f, 3.0f);
        s.irPreviewGain = std::clamp(j.value("irPreviewGain", s.irPreviewGain), 0.5f, 16.0f);

        int bgEff = std::clamp(j.value("bgEffect", static_cast<int>(s.bgEffect)), 0, 2);
        s.bgEffect = static_cast<BackgroundEffect>(bgEff);
        s.bgBlurPasses = std::clamp(j.value("bgBlurPasses", s.bgBlurPasses), 1, 8);
        if (j.contains("bgSolidColor") && j["bgSolidColor"].is_array() && j["bgSolidColor"].size() == 3)
        {
            for (int i = 0; i < 3; ++i)
                s.bgSolidColor[i] = std::clamp(j["bgSolidColor"][i].get<float>(), 0.0f, 1.0f);
        }

        s.visMaskEnabled = j.value("visMaskEnabled", s.visMaskEnabled);
        s.showVisMaskOverlay = j.value("showVisMaskOverlay", s.showVisMaskOverlay);
        s.visBrushRadius = std::clamp(j.value("visBrushRadius", s.visBrushRadius), 2.0f, 60.0f);

        if (j.contains("viewMode"))
        {
            int vm = std::clamp(j.value("viewMode", static_cast<int>(s.viewMode)), 0, 2);
            s.viewMode = static_cast<StudioViewMode>(vm);
        }
        else if (j.contains("singleHeroView"))
        {
            s.viewMode = j.value("singleHeroView", false) ? StudioViewMode::SingleHero : StudioViewMode::Grid2x2;
        }
        s.heroFeedIndex = std::clamp(j.value("heroFeedIndex", s.heroFeedIndex), 0, 8);
        s.showCheckerboard = j.value("showCheckerboard", s.showCheckerboard);
        s.showSkeletonOverlay = j.value("showSkeletonOverlay", s.showSkeletonOverlay);
        s.showPixelProbe = j.value("showPixelProbe", s.showPixelProbe);

        s.ClampDepthRangeToMode();
        return true;
    }
    catch (...)
    {
        return false;
    }
}

bool SaveSettings(const AppSettings& s)
{
    json j = {
        {"autoConnect", s.autoConnect},
        {"outputResolution", static_cast<int>(s.outputResolution)},
        {"customWidth", s.customWidth},
        {"customHeight", s.customHeight},
        {"customScaleMode", static_cast<int>(s.customScaleMode)},
        {"customCropOffsetX", s.customCropOffsetX},
        {"customCropOffsetY", s.customCropOffsetY},
        {"spoutRgbaEnabled", s.spoutRgbaEnabled},
        {"spoutIrRgbaEnabled", s.spoutIrRgbaEnabled},
        {"spoutDepthRgbaEnabled", s.spoutDepthRgbaEnabled},
        {"spoutColorEnabled", s.spoutColorEnabled},
        {"spoutIrEnabled", s.spoutIrEnabled},
        {"spoutDepthEnabled", s.spoutDepthEnabled},
        {"spoutMaskEnabled", s.spoutMaskEnabled},
        {"spoutSensorsEnabled", s.spoutSensorsEnabled},
        {"spoutHybridEnabled", s.spoutHybridEnabled},
        {"ndiEnabled", s.ndiEnabled},
        {"ndiFeedSource", static_cast<int>(s.ndiFeedSource)},
        {"depthFeedStyle", static_cast<int>(s.depthFeedStyle)},
        {"sensorsPackMode", static_cast<int>(s.sensorsPackMode)},
        {"hybridIrBlend", s.hybridIrBlend},
        {"hybridChromaBoost", s.hybridChromaBoost},
        {"hybridApplyMask", s.hybridApplyMask},
        {"hwExposureMode", static_cast<int>(s.hwExposureMode)},
        {"hwExposureCompensation", s.hwExposureCompensation},
        {"hwSemiAutoExposure", s.hwSemiAutoExposure},
        {"hwManualIntegrationMs", s.hwManualIntegrationMs},
        {"hwManualAnalogGain", s.hwManualAnalogGain},
        {"hwManualDigitalGain", s.hwManualDigitalGain},
        {"hwWhiteBalanceMode", static_cast<int>(s.hwWhiteBalanceMode)},
        {"hwRedGain", s.hwRedGain},
        {"hwGreenGain", s.hwGreenGain},
        {"hwBlueGain", s.hwBlueGain},
        {"hwPowerlineHz", s.hwPowerlineHz},
        {"depthCleanupEnabled", s.depthCleanupEnabled},
        {"temporalEma", s.temporalEma},
        {"temporalJumpMm", s.temporalJumpMm},
        {"dirtyDepthHoldFrames", s.dirtyDepthHoldFrames},
        {"holeCloseEnabled", s.holeCloseEnabled},
        {"bilateralEnabled", s.bilateralEnabled},
        {"bilateralSigmaRangeMm", s.bilateralSigmaRangeMm},
        {"bilateralStrength", s.bilateralStrength},
        {"greenscreenMode", static_cast<int>(s.greenscreenMode)},
        {"extendedDepthRange", s.extendedDepthRange},
        {"minDepthMm", s.minDepthMm},
        {"maxDepthMm", s.maxDepthMm},
        {"farFadeMm", s.farFadeMm},
        {"irThreshold", s.irThreshold},
        {"irSoftness", s.irSoftness},
        {"maskChoke", s.maskChoke},
        {"maskBlurPasses", s.maskBlurPasses},
        {"rgbEdgeSnapEnabled", s.rgbEdgeSnapEnabled},
        {"rgbEdgeSnapStrength", s.rgbEdgeSnapStrength},
        {"rgbEdgeSnapColorSigma", s.rgbEdgeSnapColorSigma},
        {"premultiplyAlpha", s.premultiplyAlpha},
        {"exposureEv", s.exposureEv},
        {"gain", s.gain},
        {"irPreviewGain", s.irPreviewGain},
        {"bgEffect", static_cast<int>(s.bgEffect)},
        {"bgBlurPasses", s.bgBlurPasses},
        {"bgSolidColor", {s.bgSolidColor[0], s.bgSolidColor[1], s.bgSolidColor[2]}},
        {"visMaskEnabled", s.visMaskEnabled},
        {"showVisMaskOverlay", s.showVisMaskOverlay},
        {"visBrushRadius", s.visBrushRadius},
        {"viewMode", static_cast<int>(s.viewMode)},
        {"heroFeedIndex", s.heroFeedIndex},
        {"showCheckerboard", s.showCheckerboard},
        {"showSkeletonOverlay", s.showSkeletonOverlay},
        {"showPixelProbe", s.showPixelProbe}
    };

    try
    {
        std::ofstream out(GetSettingsPath(), std::ios::trunc);
        if (!out.is_open())
            return false;
        out << j.dump(2) << std::endl;
        return true;
    }
    catch (...)
    {
        return false;
    }
}
