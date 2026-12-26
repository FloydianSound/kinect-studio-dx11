cbuffer Stage3DCB : register(b0)
{
    row_major float4x4 gFloorMat;
    row_major float4x4 gViewMat;
    row_major float4x4 gProjMat;
    uint  gStride;
    uint  gColorMode;
    uint  gSphereImpostor;
    uint  gForegroundOnly;
    float gPointRadiusM;
    float gMinDepthM;
    float gMaxDepthM;
    float gIrGain;
    float2 gDepthSize;
    float2 gColorSize;
    float4 gBgColor;
    float4 gPointColor;
    float4 gGradNear;
    float4 gGradMid;
    float4 gGradFar;
};

Texture2D<float>  CleanDepthTex  : register(t0); // 512x424 R32_FLOAT (millimeters)
Texture2D<float2> CameraTableTex : register(t1); // 512x424 R32G32_FLOAT (X/Z, Y/Z)
Texture2D<float2> ColorMapTex    : register(t2); // 512x424 R32G32_FLOAT (Depth -> Color px)
Texture2D<float4> ColorTex       : register(t3); // 1920x1080 BGRA8
Texture2D<uint>   IrTex          : register(t4); // 512x424 R16_UINT
Texture2D<float>  BodyIndexTex   : register(t5); // 512x424 R8_UNORM

SamplerState LinearClamp : register(s0);

static const float2 kQuadCorners[6] = {
    float2(-1.0, -1.0),
    float2( 1.0, -1.0),
    float2( 1.0,  1.0),
    float2(-1.0, -1.0),
    float2( 1.0,  1.0),
    float2(-1.0,  1.0)
};

static const float3 kBodyPalette[6] = {
    float3(0.20, 0.85, 0.98),
    float3(0.98, 0.62, 0.18),
    float3(0.35, 0.95, 0.48),
    float3(0.95, 0.35, 0.72),
    float3(0.98, 0.90, 0.25),
    float3(0.65, 0.48, 0.98)
};

float3 DepthColormap(float t)
{
    t = saturate(t);
    if (t < 0.5)
        return lerp(gGradNear.rgb, gGradMid.rgb, t * 2.0);
    return lerp(gGradMid.rgb, gGradFar.rgb, (t - 0.5) * 2.0);
}

struct PSPointIn
{
    float4 pos    : SV_POSITION;
    float2 quadUv : TEXCOORD0;
    float3 color  : COLOR0;
};

PSPointIn VSPointCloud(uint vertId : SV_VertexID, uint instId : SV_InstanceID)
{
    PSPointIn o;
    o.pos = float4(0.0, 0.0, -2.0, 1.0); // Clipped away if discarded
    o.quadUv = float2(0.0, 0.0);
    o.color = float3(0.0, 0.0, 0.0);

    uint stride = max(1u, gStride);
    uint depthW = (uint)gDepthSize.x;
    uint depthH = (uint)gDepthSize.y;
    uint cols = (depthW + stride - 1u) / stride;
    uint px = (instId % cols) * stride;
    uint py = (instId / cols) * stride;
    if (px >= depthW || py >= depthH)
        return o;

    float zM = CleanDepthTex.Load(int3(px, py, 0)) * 0.001;
    if (zM < gMinDepthM || zM > gMaxDepthM)
        return o;

    uint bodyIdx = (uint)round(BodyIndexTex.Load(int3(px, py, 0)) * 255.0);
    if (gForegroundOnly != 0u && bodyIdx >= 6u)
        return o;

    float2 lut = CameraTableTex.Load(int3(px, py, 0));
    if (!isfinite(lut.x) || !isfinite(lut.y))
        return o;

    float3 camPos = float3(lut.x * zM, lut.y * zM, zM);
    float3 worldPos = mul(gFloorMat, float4(camPos, 1.0)).xyz;
    float3 viewPos = mul(gViewMat, float4(worldPos, 1.0)).xyz;

    float2 corner = kQuadCorners[vertId];
    float radius = gPointRadiusM * (float)stride * 0.65;
    viewPos.xy += corner * radius;

    o.pos = mul(gProjMat, float4(viewPos, 1.0));
    o.quadUv = corner;

    float3 col = float3(0.8, 0.85, 0.9);
    if (gColorMode == 0u) // Live RGB
    {
        float2 cp = ColorMapTex.Load(int3(px, py, 0));
        if (isfinite(cp.x) && isfinite(cp.y) &&
            cp.x >= 0.0 && cp.x < gColorSize.x &&
            cp.y >= 0.0 && cp.y < gColorSize.y)
        {
            float2 cuv = (cp + 0.5) / gColorSize;
            col = ColorTex.SampleLevel(LinearClamp, cuv, 0).rgb;
        }
        else
        {
            // Fallback dim IR when outside color FOV
            float ir = saturate(((float)IrTex.Load(int3(px, py, 0)) / 65535.0) * gIrGain) * 0.35;
            col = float3(ir * 0.85, ir * 0.95, ir);
        }
    }
    else if (gColorMode == 1u) // Active IR
    {
        float ir = saturate(((float)IrTex.Load(int3(px, py, 0)) / 65535.0) * gIrGain);
        col = ir.xxx;
    }
    else if (gColorMode == 2u) // Depth Gradient
    {
        float t = saturate((zM - gMinDepthM) / max(0.05, gMaxDepthM - gMinDepthM));
        col = DepthColormap(t);
    }
    else if (gColorMode == 3u) // Body Color
    {
        if (bodyIdx < 6u)
            col = kBodyPalette[bodyIdx];
        else
        {
            float t = saturate((zM - gMinDepthM) / max(0.05, gMaxDepthM - gMinDepthM));
            float luma = lerp(0.45, 0.14, t);
            col = float3(luma * 0.85, luma * 0.92, luma);
        }
    }
    else if (gColorMode == 4u) // Solid Color
    {
        col = gPointColor.rgb;
    }
    else // Clay (matte sculpting shader)
    {
        col = float3(0.84, 0.78, 0.72);
    }

    o.color = col;
    return o;
}

float4 PSPointCloud(PSPointIn input) : SV_TARGET
{
    float r2 = dot(input.quadUv, input.quadUv);
    if (r2 > 1.0)
        discard;

    float3 col = input.color;
    if (gColorMode == 5u) // Clay: soft matte sculpting light (warm key + cool sky bounce + gentle AO)
    {
        float nz = sqrt(max(0.0, 1.0 - r2));
        float3 n = normalize(float3(input.quadUv.x, input.quadUv.y, nz));
        float3 keyDir = normalize(float3(0.40, 0.70, 0.58));
        float3 fillDir = normalize(float3(-0.55, 0.25, 0.50));
        float ndl = max(0.0, dot(n, keyDir));
        float wrap = saturate((dot(n, keyDir) + 0.35) / 1.35);
        float fill = max(0.0, dot(n, fillDir));
        float ao = lerp(0.72, 1.0, nz);
        float3 light = float3(1.00, 0.95, 0.90) * (0.28 + 0.72 * wrap)
                     + float3(0.68, 0.76, 0.90) * (0.20 * fill)
                     + float3(1.00, 0.96, 0.92) * (0.06 * pow(ndl, 6.0));
        col = col * light * ao;
    }
    else if (gSphereImpostor != 0u)
    {
        float nz = sqrt(max(0.0, 1.0 - r2));
        float3 n = normalize(float3(input.quadUv.x, input.quadUv.y, nz));
        float3 l = normalize(float3(0.35, 0.72, 0.60));
        float diff = max(0.0, dot(n, l));
        float rim = pow(saturate(1.0 - nz), 2.5) * 0.18;
        col = col * (0.44 + 0.62 * diff) + rim * float3(0.65, 0.82, 1.0);
    }

    return float4(col, 1.0);
}

struct VSGizmoIn
{
    float3 pos : POSITION;
    float4 col : COLOR;
};

struct PSGizmoIn
{
    float4 pos : SV_POSITION;
    float4 col : COLOR;
};

PSGizmoIn VSGizmo(VSGizmoIn input)
{
    PSGizmoIn o;
    float4 viewPos = mul(gViewMat, float4(input.pos, 1.0));
    o.pos = mul(gProjMat, viewPos);
    o.col = input.col;
    return o;
}

float4 PSGizmo(PSGizmoIn input) : SV_TARGET
{
    return input.col;
}
