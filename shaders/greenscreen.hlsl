// obs-kinect HLSL Greenscreen pipeline + Multi-Feed Outputs (top-down v=0 top)

cbuffer GreenscreenCB : register(b0)
{
    float2 gInvOutputSize;
    float2 gInvDepthSize;

    float2 gInvColorSize;
    float  gMinDepthMm;
    float  gMaxDepthMm;

    float  gFarFadeMm;
    float  gIrThreshold;
    float  gIrSoftness;
    int    gMode;

    int    gUseDepthMapping;
    int    gChokeRadius;
    float2 gFilterDir;

    float  gEdgeSnapStrength;
    float  gEdgeSnapColorSigma;
    int    gPremultiply;
    float  gExposureMul;

    float  gGain;
    float  gIrPreviewGain;
    int    gDepthFeedStyle;
    int    gVisMaskEnabled;

    float2 gCustomUvScale;
    float2 gCustomUvOffset;

    int    gBgEffect;
    float  gPadBg;
    float2 gInvBgSize;

    float3 gBgSolidColor;
    float  gPad4;
};

SamplerState LinearClamp : register(s0);
SamplerState PointClamp  : register(s1);

// Common texture slots
Texture2D<float4> ColorImage        : register(t0);
Texture2D<float>  CleanDepthImage   : register(t1);
Texture2D<float>  IrImage           : register(t2); // 512x424 R16_UNORM SRV (bilinear-filterable)
Texture2D<float2> BodyIndexImage    : register(t3); // 512x424 R8G8_UNORM (R = held body index)
Texture2D<float2> DepthMappingImage : register(t4);
Texture2D<float2> ColorMappingImage : register(t5);
Texture2D<float>  MaskImage         : register(t6);
Texture2D<float2> VisMaskImage      : register(t7); // 512x424 R=keep(1)/hide(0), G=weight(0..1)
Texture2D<float4> BgImage           : register(t8); // Half-res blurred background for BG Effect

struct VSOut
{
    float4 pos : SV_Position;
    float2 uv  : TEXCOORD0;
};

VSOut VSFullscreen(uint vid : SV_VertexID)
{
    VSOut o;
    o.uv = float2((vid << 1) & 2, vid & 2);
    o.pos = float4(o.uv * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
    return o;
}

float ComputeBodyValue(float bodyIndex, bool validCoord)
{
    // Kinect BodyIndex: 0..5 = tracked body (normalized 0..5/255 < 0.1), 255 = no body (1.0)
    return (validCoord && bodyIndex < 0.1) ? 1.0 : 0.0;
}

float ComputeDepthValue(float depthMm, bool validCoord)
{
    if (!validCoord || depthMm <= gMinDepthMm || depthMm >= gMaxDepthMm)
        return 0.0;

    if (gFarFadeMm > 1.0)
        return saturate((gMaxDepthMm - depthMm) / gFarFadeMm);

    return 1.0;
}

float ComputeIrLuma(float2 depthUv)
{
    float irNorm = IrImage.Sample(LinearClamp, depthUv).r;
    float v = saturate(irNorm * gIrPreviewGain);
    return pow(max(v, 0.0), 0.75);
}

float2 MapColorUv(float2 uv, out bool inBounds)
{
    float2 cuv = (uv - 0.5) * gCustomUvScale + 0.5 + gCustomUvOffset;
    inBounds = (cuv.x >= 0.0 && cuv.x <= 1.0 && cuv.y >= 0.0 && cuv.y <= 1.0);
    return cuv;
}

float2 MapSensorUv(float2 uv, out bool valid)
{
    if (gUseDepthMapping != 0)
    {
        bool inBounds;
        float2 cuv = MapColorUv(uv, inBounds);
        if (!inBounds)
        {
            valid = false;
            return float2(-1.0, -1.0);
        }
        float2 depthPx = DepthMappingImage.Sample(PointClamp, cuv).xy;
        valid = isfinite(depthPx.x) && isfinite(depthPx.y) &&
                depthPx.x >= 0.0 && depthPx.y >= 0.0 &&
                depthPx.x < 512.0 && depthPx.y < 424.0;
        return (depthPx + 0.5) * gInvDepthSize;
    }
    valid = true;
    return uv;
}

// Recover nearest valid sensor UV around silhouette parallax holes so blurred/choked edges don't hard-clip
float2 MapSensorUvWithEdgeFallback(float2 uv, out bool valid)
{
    float2 suv = MapSensorUv(uv, valid);
    if (valid || gUseDepthMapping == 0)
        return suv;

    static const float2 kProbes[4] = {
        float2( 3.0,  0.0),
        float2(-3.0,  0.0),
        float2( 0.0,  3.0),
        float2( 0.0, -3.0)
    };
    [unroll]
    for (int k = 0; k < 4; ++k)
    {
        bool v = false;
        float2 puv = MapSensorUv(uv + kProbes[k] * gInvOutputSize, v);
        if (v)
        {
            valid = true;
            return puv;
        }
    }
    return suv;
}

float DepthToNormalized(float d)
{
    if (d <= 0.0 || d < gMinDepthMm || d > gMaxDepthMm)
        return 0.0;
    float span = max(gMaxDepthMm - gMinDepthMm, 1.0);
    return saturate(1.0 - (d - gMinDepthMm) / span); // Near = 1.0 (white), Far = 0.0 (black)
}

float3 DepthToColormap(float d)
{
    if (d <= 0.0)
        return float3(0.05, 0.05, 0.06);

    if (d >= gMinDepthMm && d <= gMaxDepthMm)
    {
        float span = max(gMaxDepthMm - gMinDepthMm, 1.0);
        float t = saturate((d - gMinDepthMm) / span);
        float3 nearCol = float3(0.95, 1.00, 1.00);
        float3 midCol  = float3(0.10, 0.85, 0.90);
        float3 farCol  = float3(0.95, 0.55, 0.12);
        return (t < 0.45) ? lerp(nearCol, midCol, t / 0.45)
                          : lerp(midCol, farCol, (t - 0.45) / 0.55);
    }

    float outNorm = saturate(d / 8000.0);
    return lerp(float3(0.24, 0.30, 0.42), float3(0.09, 0.11, 0.16), outNorm);
}

float4 PSBuildMask(VSOut i) : SV_Target
{
    if (gUseDepthMapping != 0)
    {
        bool inBounds;
        MapColorUv(i.uv, inBounds);
        if (!inBounds)
            return float4(0.0, 0.0, 0.0, 1.0);
    }

    // Fast path for Opaque when visibility mask is disabled
    if (gMode == 6 && gVisMaskEnabled == 0)
        return float4(1.0, 1.0, 1.0, 1.0);

    bool validCoord = true;
    float2 texCoords = MapSensorUv(i.uv, validCoord);

    float val = 1.0;
    if (gMode == 0) // Body or Depth
    {
        float bodyVal = validCoord ? ComputeBodyValue(BodyIndexImage.Sample(PointClamp, texCoords).r, true) : 0.0;
        float depthVal = validCoord ? ComputeDepthValue(CleanDepthImage.Sample(PointClamp, texCoords).r, true) : 0.0;
        val = max(bodyVal, depthVal);
    }
    else if (gMode == 1) // BodyIndex
    {
        val = validCoord ? ComputeBodyValue(BodyIndexImage.Sample(PointClamp, texCoords).r, true) : 0.0;
    }
    else if (gMode == 2) // BodyIndex + Depth Gate
    {
        float bodyVal = validCoord ? ComputeBodyValue(BodyIndexImage.Sample(PointClamp, texCoords).r, true) : 0.0;
        float depthVal = validCoord ? ComputeDepthValue(CleanDepthImage.Sample(PointClamp, texCoords).r, true) : 0.0;
        val = min(bodyVal, depthVal);
    }
    else if (gMode == 3) // Depth Key
    {
        val = validCoord ? ComputeDepthValue(CleanDepthImage.Sample(PointClamp, texCoords).r, true) : 0.0;
    }
    else if (gMode == 4) // Depth Key (Inverted)
    {
        float depthVal = validCoord ? ComputeDepthValue(CleanDepthImage.Sample(PointClamp, texCoords).r, true) : 0.0;
        val = 1.0 - depthVal;
    }
    else if (gMode == 5) // IR Intensity
    {
        if (validCoord)
        {
            float irNorm = IrImage.Sample(LinearClamp, texCoords).r;
            float irScaled = saturate(irNorm * gIrPreviewGain);
            float irSoft = max(gIrSoftness, 0.001);
            val = smoothstep(gIrThreshold - irSoft, gIrThreshold + irSoft, irScaled);
        }
        else
        {
            val = 0.0;
        }
    }
    else // Opaque
    {
        val = 1.0;
    }

    // Static paintable visibility mask (exact obs-kinect/visibility_mask.effect semantics)
    if (gVisMaskEnabled != 0 && validCoord)
    {
        float2 vm = VisMaskImage.Sample(LinearClamp, texCoords).rg;
        val = lerp(val, vm.r, vm.g);
    }

    return float4(val, val, val, 1.0);
}

float4 PSMaskChoke(VSOut i) : SV_Target
{
    int radius = abs(gChokeRadius);
    if (radius == 0)
    {
        float v = MaskImage.Sample(PointClamp, i.uv).r;
        return float4(v, v, v, 1.0);
    }

    radius = min(radius, 8);
    bool dilate = (gChokeRadius > 0);
    float best = MaskImage.Sample(PointClamp, i.uv).r;
    float2 stepUv = gFilterDir * gInvOutputSize;

    [loop]
    for (int k = 1; k <= radius; ++k)
    {
        float2 off = stepUv * (float)k;
        float s0 = MaskImage.Sample(PointClamp, i.uv + off).r;
        float s1 = MaskImage.Sample(PointClamp, i.uv - off).r;
        if (dilate)
            best = max(best, max(s0, s1));
        else
            best = min(best, min(s0, s1));
    }

    return float4(best, best, best, 1.0);
}

float4 PSGaussianBlur(VSOut i) : SV_Target
{
    // Exact port of obs-kinect gaussian_blur.effect
    static const float KernelOffsets[3] = { 0.0f, 1.3846153846f, 3.2307692308f };
    static const float BlurWeights[3]   = { 0.2270270270f, 0.3162162162f, 0.0702702703f };

    float acc = MaskImage.Sample(LinearClamp, i.uv).r * BlurWeights[0];

    [unroll]
    for (int k = 1; k < 3; ++k)
    {
        float2 offset = gInvOutputSize * gFilterDir * KernelOffsets[k];
        acc += BlurWeights[k] * (MaskImage.Sample(LinearClamp, i.uv + offset).r +
                                 MaskImage.Sample(LinearClamp, i.uv - offset).r);
    }

    return float4(acc, acc, acc, 1.0);
}

float4 PSRgbEdgeSnap(VSOut i) : SV_Target
{
    float centerMask = MaskImage.Sample(LinearClamp, i.uv).r;
    if (gEdgeSnapStrength <= 0.001 || centerMask <= 0.005 || centerMask >= 0.995)
        return float4(centerMask, centerMask, centerMask, 1.0);

    bool centerInBounds;
    float2 centerCuv = MapColorUv(i.uv, centerInBounds);
    if (!centerInBounds)
        return float4(0.0, 0.0, 0.0, 1.0);

    float3 centerRgb = ColorImage.Sample(LinearClamp, centerCuv).rgb;
    float sigmaC = max(gEdgeSnapColorSigma, 0.01);
    float invTwoSigmaC2 = 1.0 / (2.0 * sigmaC * sigmaC);
    float invTwoSigmaS2 = 1.0 / (2.0 * 4.0);

    float sumM = 0.0;
    float sumW = 0.0;

    [unroll]
    for (int dy = -2; dy <= 2; ++dy)
    {
        [unroll]
        for (int dx = -2; dx <= 2; ++dx)
        {
            float2 uv = i.uv + float2((float)dx, (float)dy) * gInvOutputSize;
            float m = MaskImage.Sample(LinearClamp, uv).r;
            bool nInBounds;
            float2 ncuv = MapColorUv(uv, nInBounds);
            float3 rgb = nInBounds ? ColorImage.Sample(LinearClamp, ncuv).rgb : centerRgb;
            float3 dc = rgb - centerRgb;
            float distSq = (float)(dx * dx + dy * dy);
            float colorDistSq = dot(dc, dc);
            float w = exp(-distSq * invTwoSigmaS2 - colorDistSq * invTwoSigmaC2);
            sumM += m * w;
            sumW += w;
        }
    }

    float refined = (sumW > 0.0) ? (sumM / sumW) : centerMask;
    float outM = lerp(centerMask, refined, saturate(gEdgeSnapStrength));
    return float4(outM, outM, outM, 1.0);
}

float4 PSBgDownsample(VSOut i) : SV_Target
{
    float3 rgb;
    if (gUseDepthMapping != 0)
    {
        bool inBounds;
        float2 cuv = MapColorUv(i.uv, inBounds);
        if (!inBounds)
            return float4(0.0, 0.0, 0.0, 1.0);
        rgb = ColorImage.Sample(LinearClamp, cuv).rgb;
    }
    else
    {
        float2 colorPx = ColorMappingImage.Sample(PointClamp, i.uv).xy;
        bool validC = isfinite(colorPx.x) && isfinite(colorPx.y) &&
                      colorPx.x >= 0.0 && colorPx.y >= 0.0 &&
                      colorPx.x < 1920.0 && colorPx.y < 1080.0;
        float2 cUv = (colorPx + 0.5) * gInvColorSize;
        rgb = validC ? ColorImage.Sample(LinearClamp, cUv).rgb : float3(0.0, 0.0, 0.0);
    }
    rgb = saturate(rgb * gExposureMul * gGain);
    return float4(rgb, 1.0);
}

float4 PSBgBlur(VSOut i) : SV_Target
{
    static const float KernelOffsets[3] = { 0.0f, 1.3846153846f, 3.2307692308f };
    static const float BlurWeights[3]   = { 0.2270270270f, 0.3162162162f, 0.0702702703f };

    float3 acc = BgImage.Sample(LinearClamp, i.uv).rgb * BlurWeights[0];

    [unroll]
    for (int k = 1; k < 3; ++k)
    {
        float2 offset = gInvBgSize * gFilterDir * KernelOffsets[k];
        acc += BlurWeights[k] * (BgImage.Sample(LinearClamp, i.uv + offset).rgb +
                                 BgImage.Sample(LinearClamp, i.uv - offset).rgb);
    }

    return float4(acc, 1.0);
}

float4 PSComposite(VSOut i) : SV_Target
{
    float3 rgb;
    if (gUseDepthMapping != 0)
    {
        bool inBounds;
        float2 cuv = MapColorUv(i.uv, inBounds);
        if (!inBounds)
        {
            if (gBgEffect == 2)
                return float4(gBgSolidColor, 1.0);
            if (gBgEffect == 1)
                return float4(0.0, 0.0, 0.0, 1.0);
            return float4(0.0, 0.0, 0.0, 0.0);
        }
        rgb = ColorImage.Sample(LinearClamp, cuv).rgb;
    }
    else
    {
        float2 colorPx = ColorMappingImage.Sample(PointClamp, i.uv).xy;
        bool validC = isfinite(colorPx.x) && isfinite(colorPx.y) &&
                      colorPx.x >= 0.0 && colorPx.y >= 0.0 &&
                      colorPx.x < 1920.0 && colorPx.y < 1080.0;
        float2 cUv = (colorPx + 0.5) * gInvColorSize;
        rgb = validC ? ColorImage.Sample(LinearClamp, cUv).rgb : float3(0.0, 0.0, 0.0);
    }

    rgb = saturate(rgb * gExposureMul * gGain);
    float a = saturate(MaskImage.Sample(LinearClamp, i.uv).r);

    if (gBgEffect == 1) // Blur Background
    {
        float3 bgRgb = BgImage.Sample(LinearClamp, i.uv).rgb;
        return float4(lerp(bgRgb, rgb, a), 1.0);
    }
    if (gBgEffect == 2) // Solid Color Backdrop
    {
        return float4(lerp(gBgSolidColor, rgb, a), 1.0);
    }

    if (gPremultiply != 0)
        rgb *= a;

    return float4(rgb, a);
}

// ---- Raw native 512x424 specialty shaders (never warped by depth mapping) ----
float4 PSIrRaw(VSOut i) : SV_Target
{
    float v = ComputeIrLuma(i.uv);
    return float4(v, v, v, 1.0);
}

float4 PSDepthRaw(VSOut i) : SV_Target
{
    float d = CleanDepthImage.Sample(PointClamp, i.uv).r;
    if (gDepthFeedStyle == 1)
        return float4(DepthToColormap(d), 1.0);
    if (gDepthFeedStyle == 2)
    {
        float rawNorm = saturate(d / 65535.0);
        return float4(rawNorm, rawNorm, rawNorm, 1.0);
    }
    float v = DepthToNormalized(d);
    return float4(v, v, v, 1.0);
}

// ---- Processed output-resolution shaders (unified aligned space with MaskImage) ----
float4 PSIrRgba(VSOut i) : SV_Target
{
    float a = saturate(MaskImage.Sample(LinearClamp, i.uv).r);
    if (a <= 0.001)
        return float4(0.0, 0.0, 0.0, 0.0);

    bool valid;
    float2 suv = MapSensorUvWithEdgeFallback(i.uv, valid);
    float v = valid ? ComputeIrLuma(suv) : 0.0;
    float3 rgb = float3(v, v, v);
    if (gPremultiply != 0)
        rgb *= a;
    return float4(rgb, a);
}

float4 PSDepthRgba(VSOut i) : SV_Target
{
    float a = saturate(MaskImage.Sample(LinearClamp, i.uv).r);
    if (a <= 0.001)
        return float4(0.0, 0.0, 0.0, 0.0);

    bool valid;
    float2 suv = MapSensorUvWithEdgeFallback(i.uv, valid);
    float d = valid ? CleanDepthImage.Sample(PointClamp, suv).r : 0.0;
    float3 rgb;
    if (gDepthFeedStyle == 1)
        rgb = DepthToColormap(d);
    else
    {
        float v = DepthToNormalized(d);
        rgb = float3(v, v, v);
    }

    if (gPremultiply != 0)
        rgb *= a;
    return float4(rgb, a);
}

float4 PSMaskMatte(VSOut i) : SV_Target
{
    if (gUseDepthMapping != 0)
    {
        bool inBounds;
        MapColorUv(i.uv, inBounds);
        if (!inBounds)
            return float4(0.0, 0.0, 0.0, 1.0);
    }
    float m = saturate(MaskImage.Sample(LinearClamp, i.uv).r);
    return float4(m, m, m, 1.0);
}

// ---- Preview-only Visibility Mask Overlays (never sent to Spout2/NDI) ----
float4 ColorizeVisMask(float2 vm)
{
    if (vm.g <= 0.005)
        return float4(0.0, 0.0, 0.0, 0.0);
    // Keep (R > 0.5) = emerald green, Hide (R <= 0.5) = crimson red
    float3 col = (vm.r > 0.5) ? float3(0.14, 0.92, 0.45) : float3(0.95, 0.22, 0.22);
    return float4(col, saturate(vm.g) * 0.42);
}

float4 PSVisMaskOverlayProc(VSOut i) : SV_Target
{
    bool valid;
    float2 suv = MapSensorUv(i.uv, valid);
    if (!valid)
        return float4(0.0, 0.0, 0.0, 0.0);
    return ColorizeVisMask(VisMaskImage.Sample(LinearClamp, suv).rg);
}

float4 PSVisMaskOverlayNative(VSOut i) : SV_Target
{
    return ColorizeVisMask(VisMaskImage.Sample(LinearClamp, i.uv).rg);
}
