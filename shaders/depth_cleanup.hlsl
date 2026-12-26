// Depth & BodyIndex cleanup compute pipeline (512x424, top-down v=0 top)
// Entry points: CSDepthTemporal, CSDepthHoleClose, CSDepthBilateral, CSBodyIndexHold

cbuffer DepthCleanupCB : register(b0)
{
    uint2 gDims;
    float gEmaStrength;
    float gJumpThresholdMm;
    float gDirtyHoldFrames;
    uint  gHoleCloseEnabled;
    uint  gBilateralEnabled;
    float gBilateralSigmaRangeMm;
    float gBilateralStrength;
    uint  gCleanupEnabled;
    float gBodyHoldFrames;
    float gPad;
};

Texture2D<uint>   RawDepthTex      : register(t0);
Texture2D<float2> PrevTemporalTex  : register(t1);
RWTexture2D<float2> CurrTemporalTex : register(u0);

[numthreads(16, 16, 1)]
void CSDepthTemporal(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= gDims.x || dtid.y >= gDims.y)
        return;

    int2 p = int2(dtid.xy);
    uint rawU = RawDepthTex.Load(int3(p, 0));
    float raw = (float)rawU;

    if (gCleanupEnabled == 0u)
    {
        CurrTemporalTex[p] = float2(raw, 0.0);
        return;
    }

    float2 prev = PrevTemporalTex.Load(int3(p, 0));
    float outDepth = 0.0;
    float age = gDirtyHoldFrames;

    if (raw > 0.0)
    {
        if (prev.x > 0.0 && abs(raw - prev.x) < gJumpThresholdMm)
        {
            outDepth = lerp(prev.x, raw, 1.0 - gEmaStrength);
        }
        else
        {
            outDepth = raw;
        }
        age = 0.0;
    }
    else
    {
        if (prev.x > 0.0 && prev.y < gDirtyHoldFrames)
        {
            outDepth = prev.x;
            age = prev.y + 1.0;
        }
        else
        {
            outDepth = 0.0;
            age = gDirtyHoldFrames;
        }
    }

    CurrTemporalTex[p] = float2(outDepth, age);
}

Texture2D<float2> TemporalInputTex : register(t0);
RWTexture2D<float> HoleClosedTex   : register(u0);

[numthreads(16, 16, 1)]
void CSDepthHoleClose(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= gDims.x || dtid.y >= gDims.y)
        return;

    int2 p = int2(dtid.xy);
    float center = TemporalInputTex.Load(int3(p, 0)).x;

    if (gCleanupEnabled == 0u || gHoleCloseEnabled == 0u || center > 0.0)
    {
        HoleClosedTex[p] = center;
        return;
    }

    // Sample the 8 neighbors into a fixed array (zero = invalid sentinel)
    float vals[8];
    int count = 0;
    int2 maxCoord = int2((int)gDims.x - 1, (int)gDims.y - 1);

    vals[0] = TemporalInputTex.Load(int3(clamp(p + int2(-1, -1), int2(0, 0), maxCoord), 0)).x;
    vals[1] = TemporalInputTex.Load(int3(clamp(p + int2( 0, -1), int2(0, 0), maxCoord), 0)).x;
    vals[2] = TemporalInputTex.Load(int3(clamp(p + int2( 1, -1), int2(0, 0), maxCoord), 0)).x;
    vals[3] = TemporalInputTex.Load(int3(clamp(p + int2(-1,  0), int2(0, 0), maxCoord), 0)).x;
    vals[4] = TemporalInputTex.Load(int3(clamp(p + int2( 1,  0), int2(0, 0), maxCoord), 0)).x;
    vals[5] = TemporalInputTex.Load(int3(clamp(p + int2(-1,  1), int2(0, 0), maxCoord), 0)).x;
    vals[6] = TemporalInputTex.Load(int3(clamp(p + int2( 0,  1), int2(0, 0), maxCoord), 0)).x;
    vals[7] = TemporalInputTex.Load(int3(clamp(p + int2( 1,  1), int2(0, 0), maxCoord), 0)).x;

    [unroll]
    for (int i = 0; i < 8; ++i)
    {
        if (vals[i] > 0.0)
            ++count;
        else
            vals[i] = 1e9; // push invalid samples to the end when sorted
    }

    // Require >= 5 valid neighbors so exterior silhouettes are preserved
    if (count < 5)
    {
        HoleClosedTex[p] = 0.0;
        return;
    }

    // Fixed-index compare-swap sorting network for 8 elements (ascending)
    #define SWAP(a, b) { float lo = min(vals[a], vals[b]); float hi = max(vals[a], vals[b]); vals[a] = lo; vals[b] = hi; }
    SWAP(0, 1); SWAP(2, 3); SWAP(4, 5); SWAP(6, 7);
    SWAP(0, 2); SWAP(1, 3); SWAP(4, 6); SWAP(5, 7);
    SWAP(1, 2); SWAP(5, 6);
    SWAP(0, 4); SWAP(1, 5); SWAP(2, 6); SWAP(3, 7);
    SWAP(2, 4); SWAP(3, 5);
    SWAP(1, 2); SWAP(3, 4); SWAP(5, 6);
    #undef SWAP

    // Select exact median among the `count` valid entries (5..8)
    float median = vals[2];
    if (count == 6) median = 0.5 * (vals[2] + vals[3]);
    else if (count == 7) median = vals[3];
    else if (count == 8) median = 0.5 * (vals[3] + vals[4]);

    HoleClosedTex[p] = median;
}

Texture2D<float> HoleClosedInputTex : register(t0);
RWTexture2D<float> CleanDepthTex    : register(u0);

[numthreads(16, 16, 1)]
void CSDepthBilateral(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= gDims.x || dtid.y >= gDims.y)
        return;

    int2 p = int2(dtid.xy);
    float center = HoleClosedInputTex.Load(int3(p, 0));

    if (gCleanupEnabled == 0u || gBilateralEnabled == 0u || gBilateralStrength <= 0.001 || center <= 0.0)
    {
        CleanDepthTex[p] = center;
        return;
    }

    int2 maxCoord = int2((int)gDims.x - 1, (int)gDims.y - 1);
    float invTwoSigmaS2 = 1.0 / (2.0 * 1.2 * 1.2);
    float sigmaR = max(gBilateralSigmaRangeMm, 1.0);
    float invTwoSigmaR2 = 1.0 / (2.0 * sigmaR * sigmaR);

    float sumVal = 0.0;
    float sumW = 0.0;

    [unroll]
    for (int dy = -1; dy <= 1; ++dy)
    {
        [unroll]
        for (int dx = -1; dx <= 1; ++dx)
        {
            int2 q = clamp(p + int2(dx, dy), int2(0, 0), maxCoord);
            float d = HoleClosedInputTex.Load(int3(q, 0));
            if (d <= 0.0)
                continue;

            float spatialSq = (float)(dx * dx + dy * dy);
            float diff = d - center;
            float w = exp(-spatialSq * invTwoSigmaS2 - (diff * diff) * invTwoSigmaR2);
            sumVal += d * w;
            sumW += w;
        }
    }

    float filtered = (sumW > 0.0) ? (sumVal / sumW) : center;
    CleanDepthTex[p] = lerp(center, filtered, saturate(gBilateralStrength));
}

Texture2D<float>    RawBodyTex  : register(t0);
Texture2D<float2>   PrevBodyTex : register(t1);
RWTexture2D<float2> CurrBodyTex : register(u0);

[numthreads(16, 16, 1)]
void CSBodyIndexHold(uint3 dtid : SV_DispatchThreadID)
{
    if (dtid.x >= gDims.x || dtid.y >= gDims.y)
        return;

    int2 p = int2(dtid.xy);
    float rawNorm = RawBodyTex.Load(int3(p, 0));
    uint rawBody = (uint)round(rawNorm * 255.0);

    uint maxHold = (uint)round(max(0.0, gBodyHoldFrames));
    if (gCleanupEnabled == 0u || maxHold == 0u || rawBody < 6u)
    {
        CurrBodyTex[p] = float2(rawNorm, 0.0);
        return;
    }

    float2 prev = PrevBodyTex.Load(int3(p, 0));
    uint prevBody = (uint)round(prev.x * 255.0);
    uint prevAge  = (uint)round(prev.y * 255.0);

    if (prevBody < 6u && prevAge < maxHold)
    {
        CurrBodyTex[p] = float2((float)prevBody / 255.0, (float)(prevAge + 1u) / 255.0);
    }
    else
    {
        CurrBodyTex[p] = float2(1.0, (float)maxHold / 255.0);
    }
}
