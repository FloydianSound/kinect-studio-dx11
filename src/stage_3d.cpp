#include "stage_3d.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

namespace
{
    constexpr float kDegToRad = 0.017453292519943295f;

    struct Vec3 { float x, y, z; };
    struct Mat4 { float m[4][4]; }; // Row-major, column-vector (matches HLSL row_major mul(M, v))

    Vec3 Sub(Vec3 a, Vec3 b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    Vec3 Cross(Vec3 a, Vec3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
    float Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    Vec3 Normalize(Vec3 v)
    {
        float len = std::sqrt(Dot(v, v));
        if (len < 1e-6f) return { 0.0f, 1.0f, 0.0f };
        return { v.x / len, v.y / len, v.z / len };
    }

    Mat4 Identity()
    {
        Mat4 r{};
        r.m[0][0] = r.m[1][1] = r.m[2][2] = r.m[3][3] = 1.0f;
        return r;
    }

    Mat4 Mul(const Mat4& a, const Mat4& b)
    {
        Mat4 r{};
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                for (int k = 0; k < 4; ++k)
                    r.m[i][j] += a.m[i][k] * b.m[k][j];
        return r;
    }

    Vec3 TransformPoint(const Mat4& M, Vec3 p)
    {
        return {
            M.m[0][0] * p.x + M.m[0][1] * p.y + M.m[0][2] * p.z + M.m[0][3],
            M.m[1][0] * p.x + M.m[1][1] * p.y + M.m[1][2] * p.z + M.m[1][3],
            M.m[2][0] * p.x + M.m[2][1] * p.y + M.m[2][2] * p.z + M.m[2][3]
        };
    }

    Mat4 RotationY(float rad)
    {
        Mat4 r = Identity();
        float c = std::cos(rad), s = std::sin(rad);
        r.m[0][0] = c;  r.m[0][2] = s;
        r.m[2][0] = -s; r.m[2][2] = c;
        return r;
    }

    Mat4 Translation(float x, float y, float z)
    {
        Mat4 r = Identity();
        r.m[0][3] = x;
        r.m[1][3] = y;
        r.m[2][3] = z;
        return r;
    }

    // Build rotation taking unit vector `from` to unit vector `to`
    Mat4 RotationFromTo(Vec3 from, Vec3 to)
    {
        Vec3 v = Cross(from, to);
        float c = Dot(from, to);
        if (c > 0.9999f)
            return Identity();
        if (c < -0.9999f)
        {
            Mat4 r = Identity();
            r.m[1][1] = -1.0f;
            r.m[2][2] = -1.0f;
            return r;
        }
        float s2 = 1.0f / (1.0f + c);
        Mat4 vx{};
        vx.m[0][1] = -v.z; vx.m[0][2] = v.y;
        vx.m[1][0] = v.z;  vx.m[1][2] = -v.x;
        vx.m[2][0] = -v.y; vx.m[2][1] = v.x;
        Mat4 vx2 = Mul(vx, vx);
        Mat4 r = Identity();
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.m[i][j] += vx.m[i][j] + vx2.m[i][j] * s2;
        return r;
    }

    // Right-handed LookAt (column-vector, eye looks along -Z in view space)
    Mat4 LookAtRH(Vec3 eye, Vec3 target, Vec3 up)
    {
        Vec3 f = Normalize(Sub(target, eye));
        Vec3 s = Normalize(Cross(f, up));
        Vec3 u = Cross(s, f);
        Mat4 r = Identity();
        r.m[0][0] = s.x;  r.m[0][1] = s.y;  r.m[0][2] = s.z;  r.m[0][3] = -Dot(s, eye);
        r.m[1][0] = u.x;  r.m[1][1] = u.y;  r.m[1][2] = u.z;  r.m[1][3] = -Dot(u, eye);
        r.m[2][0] = -f.x; r.m[2][1] = -f.y; r.m[2][2] = -f.z; r.m[2][3] = Dot(f, eye);
        return r;
    }

    // Right-handed perspective mapping z in [nearZ, farZ] to D3D clip z in [0, 1]
    Mat4 PerspectiveRH_ZO(float fovYRad, float aspect, float nearZ, float farZ)
    {
        float f = 1.0f / std::tan(fovYRad * 0.5f);
        Mat4 r{};
        r.m[0][0] = f / aspect;
        r.m[1][1] = f;
        r.m[2][2] = farZ / (nearZ - farZ);
        r.m[2][3] = (nearZ * farZ) / (nearZ - farZ);
        r.m[3][2] = -1.0f;
        return r;
    }

    struct alignas(16) Stage3DCB
    {
        Mat4  floorMat;
        Mat4  viewMat;
        Mat4  projMat;
        uint32_t stride;
        uint32_t colorMode;
        uint32_t sphereImpostor;
        uint32_t foregroundOnly;
        float pointRadiusM;
        float minDepthM;
        float maxDepthM;
        float irGain;
        float depthSize[2];
        float colorSize[2];
        float bgColor[4];
        float pointColor[4];
        float gradNear[4];
        float gradMid[4];
        float gradFar[4];
    };

    constexpr int kBonePairs[][2] = {
        { 3, 2 }, { 2, 20 }, { 20, 1 }, { 1, 0 },
        { 20, 4 }, { 20, 8 }, { 0, 12 }, { 0, 16 },
        { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 21 }, { 6, 22 },
        { 8, 9 }, { 9, 10 }, { 10, 11 }, { 11, 23 }, { 10, 24 },
        { 12, 13 }, { 13, 14 }, { 14, 15 },
        { 16, 17 }, { 17, 18 }, { 18, 19 }
    };

    constexpr float kBodyColors[6][3] = {
        { 0.20f, 0.85f, 0.98f },
        { 0.98f, 0.62f, 0.18f },
        { 0.35f, 0.95f, 0.48f },
        { 0.95f, 0.35f, 0.72f },
        { 0.98f, 0.90f, 0.25f },
        { 0.65f, 0.48f, 0.98f }
    };

    bool CompileFromFile(
        const std::filesystem::path& filePath,
        const char* entry,
        const char* target,
        Microsoft::WRL::ComPtr<ID3DBlob>& outBlob,
        D3D11Context& d3d)
    {
        Microsoft::WRL::ComPtr<ID3DBlob> err;
        HRESULT hr = D3DCompileFromFile(
            filePath.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
            entry, target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
            outBlob.GetAddressOf(), err.GetAddressOf());
        if (FAILED(hr))
        {
            std::string msg = "Stage3D shader compile failed (" + std::string(entry) + "): ";
            if (err) msg.append(static_cast<const char*>(err->GetBufferPointer()), err->GetBufferSize());
            d3d.RecordError(msg);
            std::fprintf(stderr, "%s\n", msg.c_str());
            return false;
        }
        return true;
    }
}

bool Stage3D::Initialize(D3D11Context& d3d, const std::filesystem::path& shaderDir)
{
    if (!CompileShaders(d3d, shaderDir))
        return false;
    if (!CreateResources(d3d))
        return false;
    m_gizmoVerts.reserve(kMaxGizmoVertices);
    return true;
}

void Stage3D::ReleaseRenderTargets()
{
    m_dsDSV.Reset();
    m_dsTex.Reset();
    m_previewSRV.Reset();
    m_previewRTV.Reset();
    m_previewTex.Reset();
    m_rtSRV.Reset();
    m_rtRTV.Reset();
    m_rtTex.Reset();
    m_width = 0;
    m_height = 0;
    m_previewUsesOutput = false;
    m_hasRenderedOnce = false;
    m_lastRenderKey.clear();
}

void Stage3D::Shutdown()
{
    ReleaseRenderTargets();
    m_camTableSRV.Reset();
    m_camTableTex.Reset();
    m_depthReadWrite.Reset();
    m_blendAlpha.Reset();
    m_blendOpaque.Reset();
    m_rasterNoCull.Reset();
    m_linearClamp.Reset();
    m_gizmoVB.Reset();
    m_cbStage.Reset();
    m_ilGizmo.Reset();
    m_psGizmo.Reset();
    m_vsGizmo.Reset();
    m_psPoint.Reset();
    m_vsPoint.Reset();
}

bool Stage3D::CompileShaders(D3D11Context& d3d, const std::filesystem::path& shaderDir)
{
    auto* dev = d3d.GetDevice();
    const auto path = shaderDir / L"stage_3d.hlsl";
    if (!std::filesystem::exists(path))
    {
        d3d.RecordError("Missing shader: " + path.string());
        return false;
    }

    Microsoft::WRL::ComPtr<ID3DBlob> vsPt, psPt, vsGz, psGz;
    if (!CompileFromFile(path, "VSPointCloud", "vs_5_0", vsPt, d3d)) return false;
    if (!CompileFromFile(path, "PSPointCloud", "ps_5_0", psPt, d3d)) return false;
    if (!CompileFromFile(path, "VSGizmo", "vs_5_0", vsGz, d3d)) return false;
    if (!CompileFromFile(path, "PSGizmo", "ps_5_0", psGz, d3d)) return false;

    if (FAILED(dev->CreateVertexShader(vsPt->GetBufferPointer(), vsPt->GetBufferSize(), nullptr, &m_vsPoint))) return false;
    if (FAILED(dev->CreatePixelShader(psPt->GetBufferPointer(), psPt->GetBufferSize(), nullptr, &m_psPoint))) return false;
    if (FAILED(dev->CreateVertexShader(vsGz->GetBufferPointer(), vsGz->GetBufferSize(), nullptr, &m_vsGizmo))) return false;
    if (FAILED(dev->CreatePixelShader(psGz->GetBufferPointer(), psGz->GetBufferSize(), nullptr, &m_psGizmo))) return false;

    D3D11_INPUT_ELEMENT_DESC layout[] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 }
    };
    if (FAILED(dev->CreateInputLayout(layout, 2, vsGz->GetBufferPointer(), vsGz->GetBufferSize(), &m_ilGizmo)))
        return false;

    return true;
}

bool Stage3D::CreateResources(D3D11Context& d3d)
{
    auto* dev = d3d.GetDevice();

    // Constant buffer
    D3D11_BUFFER_DESC cbDesc{};
    cbDesc.ByteWidth = sizeof(Stage3DCB);
    cbDesc.Usage = D3D11_USAGE_DYNAMIC;
    cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(dev->CreateBuffer(&cbDesc, nullptr, &m_cbStage))) return false;

    // Dynamic gizmo line vertex buffer
    D3D11_BUFFER_DESC vbDesc{};
    vbDesc.ByteWidth = static_cast<UINT>(kMaxGizmoVertices * sizeof(GizmoVertex));
    vbDesc.Usage = D3D11_USAGE_DYNAMIC;
    vbDesc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(dev->CreateBuffer(&vbDesc, nullptr, &m_gizmoVB))) return false;

    // Sampler
    D3D11_SAMPLER_DESC samp{};
    samp.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    samp.AddressU = samp.AddressV = samp.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    samp.MaxLOD = D3D11_FLOAT32_MAX;
    if (FAILED(dev->CreateSamplerState(&samp, &m_linearClamp))) return false;

    // Rasterizer
    D3D11_RASTERIZER_DESC rs{};
    rs.FillMode = D3D11_FILL_SOLID;
    rs.CullMode = D3D11_CULL_NONE;
    rs.DepthClipEnable = TRUE;
    if (FAILED(dev->CreateRasterizerState(&rs, &m_rasterNoCull))) return false;

    // Blend states
    D3D11_BLEND_DESC bs{};
    bs.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(dev->CreateBlendState(&bs, &m_blendOpaque))) return false;

    bs.RenderTarget[0].BlendEnable = TRUE;
    bs.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bs.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bs.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bs.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bs.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    bs.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    if (FAILED(dev->CreateBlendState(&bs, &m_blendAlpha))) return false;

    // Depth stencil
    D3D11_DEPTH_STENCIL_DESC ds{};
    ds.DepthEnable = TRUE;
    ds.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    ds.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    if (FAILED(dev->CreateDepthStencilState(&ds, &m_depthReadWrite))) return false;

    // Camera-space table LUT (512x424 R32G32_FLOAT), pre-initialized with pinhole fallback
    constexpr uint32_t DW = KinectCapture::kDepthWidth;
    constexpr uint32_t DH = KinectCapture::kDepthHeight;
    std::vector<float> initLut(static_cast<size_t>(DW) * DH * 2);
    for (uint32_t y = 0; y < DH; ++y)
    {
        for (uint32_t x = 0; x < DW; ++x)
        {
            const size_t idx = (static_cast<size_t>(y) * DW + x) * 2;
            initLut[idx]     = (static_cast<float>(x) - 256.0f) / 365.456f;
            initLut[idx + 1] = (212.0f - static_cast<float>(y)) / 365.456f;
        }
    }
    D3D11_TEXTURE2D_DESC lutDesc{};
    lutDesc.Width = DW;
    lutDesc.Height = DH;
    lutDesc.MipLevels = 1;
    lutDesc.ArraySize = 1;
    lutDesc.Format = DXGI_FORMAT_R32G32_FLOAT;
    lutDesc.SampleDesc.Count = 1;
    lutDesc.Usage = D3D11_USAGE_DEFAULT;
    lutDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA lutInit{};
    lutInit.pSysMem = initLut.data();
    lutInit.SysMemPitch = DW * 2 * sizeof(float);
    if (FAILED(dev->CreateTexture2D(&lutDesc, &lutInit, &m_camTableTex))) return false;
    if (FAILED(dev->CreateShaderResourceView(m_camTableTex.Get(), nullptr, &m_camTableSRV))) return false;

    // Render targets are lazy-allocated on first Stage3D::Render() (0 MB VRAM if 3D is never used)
    return true;
}

bool Stage3D::EnsureRenderTargets(D3D11Context& d3d, uint32_t w, uint32_t h)
{
    if (w == m_width && h == m_height && m_rtTex && m_dsTex)
        return true;

    m_dsDSV.Reset();
    m_dsTex.Reset();
    m_previewSRV.Reset();
    m_previewRTV.Reset();
    m_previewTex.Reset();
    m_rtSRV.Reset();
    m_rtRTV.Reset();
    m_rtTex.Reset();

    auto* dev = d3d.GetDevice();
    if (!dev || w == 0 || h == 0)
        return false;

    // Color render target (BGRA8)
    D3D11_TEXTURE2D_DESC rtDesc{};
    rtDesc.Width = w;
    rtDesc.Height = h;
    rtDesc.MipLevels = 1;
    rtDesc.ArraySize = 1;
    rtDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    rtDesc.SampleDesc.Count = 1;
    rtDesc.Usage = D3D11_USAGE_DEFAULT;
    rtDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(dev->CreateTexture2D(&rtDesc, nullptr, &m_rtTex))) return false;
    if (FAILED(dev->CreateRenderTargetView(m_rtTex.Get(), nullptr, &m_rtRTV))) return false;
    if (FAILED(dev->CreateShaderResourceView(m_rtTex.Get(), nullptr, &m_rtSRV))) return false;

    // Depth stencil target (D24S8)
    D3D11_TEXTURE2D_DESC dtDesc{};
    dtDesc.Width = w;
    dtDesc.Height = h;
    dtDesc.MipLevels = 1;
    dtDesc.ArraySize = 1;
    dtDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    dtDesc.SampleDesc.Count = 1;
    dtDesc.Usage = D3D11_USAGE_DEFAULT;
    dtDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    if (FAILED(dev->CreateTexture2D(&dtDesc, nullptr, &m_dsTex))) return false;
    if (FAILED(dev->CreateDepthStencilView(m_dsTex.Get(), nullptr, &m_dsDSV))) return false;

    m_width = w;
    m_height = h;
    m_hasRenderedOnce = false;
    return true;
}

bool Stage3D::EnsurePreviewTarget(D3D11Context& d3d, uint32_t w, uint32_t h)
{
    if (m_previewTex && m_previewRTV && m_previewSRV)
        return true;

    auto* dev = d3d.GetDevice();
    if (!dev || w == 0 || h == 0)
        return false;

    D3D11_TEXTURE2D_DESC rtDesc{};
    rtDesc.Width = w;
    rtDesc.Height = h;
    rtDesc.MipLevels = 1;
    rtDesc.ArraySize = 1;
    rtDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    rtDesc.SampleDesc.Count = 1;
    rtDesc.Usage = D3D11_USAGE_DEFAULT;
    rtDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(dev->CreateTexture2D(&rtDesc, nullptr, &m_previewTex))) return false;
    if (FAILED(dev->CreateRenderTargetView(m_previewTex.Get(), nullptr, &m_previewRTV))) return false;
    if (FAILED(dev->CreateShaderResourceView(m_previewTex.Get(), nullptr, &m_previewSRV))) return false;
    return true;
}

void Stage3D::EstimateRansacFloor(const KinectFrameSnapshot& snap)
{
    constexpr uint32_t DW = KinectCapture::kDepthWidth;
    constexpr uint32_t DH = KinectCapture::kDepthHeight;
    if (snap.depthMm.size() != static_cast<size_t>(DW) * DH ||
        snap.cameraSpaceTableRG32.size() != static_cast<size_t>(DW) * DH * 2)
        return;

    std::vector<Vec3> pts;
    pts.reserve(4096);
    for (uint32_t y = DH / 2; y < DH; y += 4)
    {
        for (uint32_t x = 0; x < DW; x += 4)
        {
            const size_t i = static_cast<size_t>(y) * DW + x;
            const uint16_t dmm = snap.depthMm[i];
            if (dmm < 600 || dmm > 4500)
                continue;
            const float z = static_cast<float>(dmm) * 0.001f;
            const float lx = snap.cameraSpaceTableRG32[i * 2];
            const float ly = snap.cameraSpaceTableRG32[i * 2 + 1];
            if (!std::isfinite(lx) || !std::isfinite(ly))
                continue;
            pts.push_back({ lx * z, ly * z, z });
        }
    }
    if (pts.size() < 60)
        return;

    std::mt19937 rng(1337u);
    std::uniform_int_distribution<size_t> dist(0, pts.size() - 1);

    int bestInliers = 0;
    float bestPlane[4] = { 0.0f, 1.0f, 0.0f, 0.0f };
    for (int iter = 0; iter < 120; ++iter)
    {
        Vec3 p0 = pts[dist(rng)];
        Vec3 p1 = pts[dist(rng)];
        Vec3 p2 = pts[dist(rng)];
        Vec3 n = Cross(Sub(p1, p0), Sub(p2, p0));
        float len = std::sqrt(Dot(n, n));
        if (len < 1e-4f) continue;
        n = { n.x / len, n.y / len, n.z / len };
        if (n.y < 0.0f) { n.x = -n.x; n.y = -n.y; n.z = -n.z; }
        // Must be roughly horizontal (within ~40 deg of up)
        if (n.y < 0.76f) continue;
        float d = -Dot(n, p0);

        int inliers = 0;
        for (const auto& p : pts)
        {
            if (std::fabs(Dot(n, p) + d) < 0.035f)
                ++inliers;
        }
        if (inliers > bestInliers)
        {
            bestInliers = inliers;
            bestPlane[0] = n.x;
            bestPlane[1] = n.y;
            bestPlane[2] = n.z;
            bestPlane[3] = d;
        }
    }

    if (bestInliers >= 40)
    {
        std::memcpy(m_ransacFloor, bestPlane, sizeof(m_ransacFloor));
        m_hasRansacFloor = true;
    }
}

bool Stage3D::Render(
    D3D11Context& d3d,
    const GpuPipeline& gpu,
    const KinectFrameSnapshot& snap,
    const HdFaceSnapshot& hdFace,
    const AppSettings& settings,
    bool previewTabOpen,
    bool sensorUpdated,
    bool* outRendered)
{
    if (outRendered)
        *outRendered = false;

    auto* ctx = d3d.GetContext();
    if (!ctx)
        return false;

    uint32_t targetW = 1920, targetH = 1080;
    settings.GetOutputDimensions(targetW, targetH);
    if (!EnsureRenderTargets(d3d, targetW, targetH))
        return false;

    // Upload SDK camera-space table when updated
    if (snap.hasNewCameraTable && snap.cameraSpaceTableRG32.size() == static_cast<size_t>(KinectCapture::kDepthWidth) * KinectCapture::kDepthHeight * 2)
    {
        ctx->UpdateSubresource(
            m_camTableTex.Get(), 0, nullptr,
            snap.cameraSpaceTableRG32.data(),
            KinectCapture::kDepthWidth * 2 * sizeof(float), 0);
    }

    // Dirty-gate: skip full 3D draw & copy on idle 60 Hz UI ticks between 30 Hz sensor frames
    struct Stage3DRenderKey
    {
        uint32_t w, h;
        float yaw, pitch, dist, target[3];
        int stride, colorMode;
        float pointSizeMm, minDepthMm, maxDepthMm, irGain;
        float pointColor[3], gradNear[3], gradMid[3], gradFar[3];
        float floorHeightTrim, floorYawTrim;
        uint32_t flags;
        uint64_t audioFrame;
        float faceYaw, facePitch, faceRoll;
        int trackedBodies;
        float sdkFloor[4];
    };
    Stage3DRenderKey key;
    std::memset(&key, 0, sizeof(key));
    key.w = targetW;
    key.h = targetH;
    key.yaw = settings.cam3dYawDeg;
    key.pitch = settings.cam3dPitchDeg;
    key.dist = settings.cam3dDistance;
    std::memcpy(key.target, settings.cam3dTarget, sizeof(key.target));
    key.stride = settings.stage3dStride;
    key.colorMode = static_cast<int>(settings.stage3dColorMode);
    key.pointSizeMm = settings.stage3dPointSizeMm;
    key.minDepthMm = settings.minDepthMm;
    key.maxDepthMm = settings.maxDepthMm;
    key.irGain = settings.irPreviewGain;
    std::memcpy(key.pointColor, settings.stage3dPointColor, sizeof(key.pointColor));
    std::memcpy(key.gradNear, settings.stage3dGradNear, sizeof(key.gradNear));
    std::memcpy(key.gradMid, settings.stage3dGradMid, sizeof(key.gradMid));
    std::memcpy(key.gradFar, settings.stage3dGradFar, sizeof(key.gradFar));
    key.floorHeightTrim = settings.stage3dFloorHeightTrim;
    key.floorYawTrim = settings.stage3dFloorYawTrimDeg;
    key.flags = (settings.stage3dSphereImpostor ? 1u : 0u) |
                (settings.stage3dTransparentBg ? 2u : 0u) |
                (settings.stage3dForegroundOnly ? 4u : 0u) |
                (settings.stage3dFloorLevelEnabled ? 8u : 0u) |
                (settings.stage3dUseSdkFloor ? 16u : 0u) |
                (settings.stage3dGizmoGrid ? 32u : 0u) |
                (settings.stage3dGizmoFrustum ? 64u : 0u) |
                (settings.stage3dGizmoSkeleton ? 128u : 0u) |
                (settings.stage3dGizmoMicField ? 256u : 0u) |
                (settings.stage3dGizmoHdFace ? 512u : 0u) |
                (settings.stage3dOutputGizmos ? 1024u : 0u) |
                (previewTabOpen ? 2048u : 0u) |
                (hdFace.faceTracked ? 4096u : 0u) |
                (snap.hasFloorClipPlane ? 8192u : 0u);
    const bool drawGizmos = previewTabOpen || settings.stage3dOutputGizmos;
    key.audioFrame = (drawGizmos && settings.stage3dGizmoMicField) ? snap.audio.frameCount : 0u;
    key.faceYaw   = (drawGizmos && settings.stage3dGizmoHdFace && hdFace.faceTracked) ? hdFace.yawDeg : 0.0f;
    key.facePitch = (drawGizmos && settings.stage3dGizmoHdFace && hdFace.faceTracked) ? hdFace.pitchDeg : 0.0f;
    key.faceRoll  = (drawGizmos && settings.stage3dGizmoHdFace && hdFace.faceTracked) ? hdFace.rollDeg : 0.0f;
    key.trackedBodies = snap.trackedBodies;
    if (snap.hasFloorClipPlane)
        std::memcpy(key.sdkFloor, snap.floorClipPlane, sizeof(key.sdkFloor));

    const bool keyChanged = !m_hasRenderedOnce ||
        m_lastRenderKey.size() != sizeof(key) ||
        std::memcmp(m_lastRenderKey.data(), &key, sizeof(key)) != 0;

    if (!keyChanged && !sensorUpdated && !snap.hasNewCameraTable && !m_requestRansac)
        return true;

    m_lastRenderKey.resize(sizeof(key));
    std::memcpy(m_lastRenderKey.data(), &key, sizeof(key));
    m_hasRenderedOnce = true;

    // 4-DOF floor leveling
    if (m_requestRansac || (settings.stage3dFloorLevelEnabled && !settings.stage3dUseSdkFloor && !m_hasRansacFloor && snap.hasNewDepth))
    {
        EstimateRansacFloor(snap);
        m_requestRansac = false;
    }

    Mat4 floorMat = Identity();
    if (settings.stage3dFloorLevelEnabled)
    {
        const float* p = nullptr;
        if (settings.stage3dUseSdkFloor && snap.hasFloorClipPlane)
        {
            p = snap.floorClipPlane;
            m_floorSourceText = "SDK FloorClipPlane";
        }
        else if (m_hasRansacFloor)
        {
            p = m_ransacFloor;
            m_floorSourceText = "RANSAC Fallback";
        }
        else if (snap.hasFloorClipPlane)
        {
            p = snap.floorClipPlane;
            m_floorSourceText = "SDK FloorClipPlane";
        }
        else
        {
            m_floorSourceText = "Pending (no plane yet)";
        }

        if (p)
        {
            Vec3 n = Normalize({ p[0], p[1], p[2] });
            float d = p[3];
            if (n.y < 0.0f) { n.x = -n.x; n.y = -n.y; n.z = -n.z; d = -d; }
            Mat4 rotLevel = RotationFromTo(n, { 0.0f, 1.0f, 0.0f });
            Mat4 transY = Translation(0.0f, d + settings.stage3dFloorHeightTrim, 0.0f);
            Mat4 rotYaw = RotationY(settings.stage3dFloorYawTrimDeg * kDegToRad);
            floorMat = Mul(rotYaw, Mul(transY, rotLevel));
        }
    }
    else
    {
        m_floorSourceText = "Off (raw camera space)";
    }

    // Orbit camera (eye on -Z side for Front yaw=0 looking toward +Z)
    const float yaw = settings.cam3dYawDeg * kDegToRad;
    const float pitch = std::clamp(settings.cam3dPitchDeg, -89.0f, 89.0f) * kDegToRad;
    const float dist = std::clamp(settings.cam3dDistance, 0.3f, 20.0f);
    const Vec3 target = { settings.cam3dTarget[0], settings.cam3dTarget[1], settings.cam3dTarget[2] };
    const Vec3 eye = {
        target.x + dist * std::sin(yaw) * std::cos(pitch),
        target.y + dist * std::sin(pitch),
        target.z - dist * std::cos(yaw) * std::cos(pitch)
    };
    const Mat4 viewMat = LookAtRH(eye, target, { 0.0f, 1.0f, 0.0f });
    const Mat4 projMat = PerspectiveRH_ZO(50.0f * kDegToRad, static_cast<float>(m_width) / static_cast<float>(std::max(1u, m_height)), 0.05f, 30.0f);

    // Clear target & depth buffer (transparent alpha=0 by default for Spout2/NDI compositing)
    const float clearCol[4] = {
        settings.stage3dTransparentBg ? 0.0f : 0.045f,
        settings.stage3dTransparentBg ? 0.0f : 0.055f,
        settings.stage3dTransparentBg ? 0.0f : 0.072f,
        settings.stage3dTransparentBg ? 0.0f : 1.0f
    };
    ctx->ClearRenderTargetView(m_rtRTV.Get(), clearCol);
    ctx->ClearDepthStencilView(m_dsDSV.Get(), D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);

    // Update CB
    {
        D3D11_MAPPED_SUBRESOURCE mapped{};
        if (SUCCEEDED(ctx->Map(m_cbStage.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)))
        {
            auto* cb = static_cast<Stage3DCB*>(mapped.pData);
            cb->floorMat = floorMat;
            cb->viewMat = viewMat;
            cb->projMat = projMat;
            cb->stride = static_cast<uint32_t>(std::clamp(settings.stage3dStride, 1, 3));
            cb->colorMode = static_cast<uint32_t>(std::clamp(static_cast<int>(settings.stage3dColorMode), 0, 5));
            cb->sphereImpostor = settings.stage3dSphereImpostor ? 1u : 0u;
            cb->foregroundOnly = settings.stage3dForegroundOnly ? 1u : 0u;
            cb->pointRadiusM = std::clamp(settings.stage3dPointSizeMm, 2.0f, 24.0f) * 0.001f;
            cb->minDepthM = settings.minDepthMm * 0.001f;
            cb->maxDepthM = settings.maxDepthMm * 0.001f;
            cb->irGain = settings.irPreviewGain;
            cb->depthSize[0] = static_cast<float>(KinectCapture::kDepthWidth);
            cb->depthSize[1] = static_cast<float>(KinectCapture::kDepthHeight);
            cb->colorSize[0] = static_cast<float>(KinectCapture::kColorWidth);
            cb->colorSize[1] = static_cast<float>(KinectCapture::kColorHeight);
            cb->bgColor[0] = clearCol[0]; cb->bgColor[1] = clearCol[1]; cb->bgColor[2] = clearCol[2]; cb->bgColor[3] = clearCol[3];
            cb->pointColor[0] = std::clamp(settings.stage3dPointColor[0], 0.0f, 1.0f);
            cb->pointColor[1] = std::clamp(settings.stage3dPointColor[1], 0.0f, 1.0f);
            cb->pointColor[2] = std::clamp(settings.stage3dPointColor[2], 0.0f, 1.0f);
            cb->pointColor[3] = 1.0f;
            for (int i = 0; i < 3; ++i)
            {
                cb->gradNear[i] = std::clamp(settings.stage3dGradNear[i], 0.0f, 1.0f);
                cb->gradMid[i]  = std::clamp(settings.stage3dGradMid[i],  0.0f, 1.0f);
                cb->gradFar[i]  = std::clamp(settings.stage3dGradFar[i],  0.0f, 1.0f);
            }
            cb->gradNear[3] = cb->gradMid[3] = cb->gradFar[3] = 1.0f;
            ctx->Unmap(m_cbStage.Get(), 0);
        }
    }

    D3D11_VIEWPORT vp{};
    vp.Width = static_cast<float>(m_width);
    vp.Height = static_cast<float>(m_height);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    ctx->RSSetViewports(1, &vp);
    ctx->RSSetState(m_rasterNoCull.Get());
    ctx->OMSetRenderTargets(1, m_rtRTV.GetAddressOf(), m_dsDSV.Get());
    ctx->OMSetDepthStencilState(m_depthReadWrite.Get(), 0);
    const float blendFactor[4] = { 0, 0, 0, 0 };
    ctx->OMSetBlendState(m_blendOpaque.Get(), blendFactor, 0xFFFFFFFF);

    ID3D11Buffer* cbs[1] = { m_cbStage.Get() };
    ctx->VSSetConstantBuffers(0, 1, cbs);
    ctx->PSSetConstantBuffers(0, 1, cbs);
    ID3D11SamplerState* samps[1] = { m_linearClamp.Get() };
    ctx->VSSetSamplers(0, 1, samps);

    // 1. Draw Point Cloud (CleanDepthTex is always R32_FLOAT in millimeters)
    ID3D11ShaderResourceView* depthSrv = gpu.GetCleanDepthSRV();
    ID3D11ShaderResourceView* srvs[6] = {
        depthSrv,
        m_camTableSRV.Get(),
        gpu.GetColorMapSRV(),
        gpu.GetColorSRV(),
        gpu.GetIrSensorSRV(),
        gpu.GetBodyIndexSRV()
    };
    ctx->VSSetShaderResources(0, 6, srvs);
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(m_vsPoint.Get(), nullptr, 0);
    ctx->PSSetShader(m_psPoint.Get(), nullptr, 0);

    const uint32_t stride = static_cast<uint32_t>(std::clamp(settings.stage3dStride, 1, 3));
    const uint32_t cols = (KinectCapture::kDepthWidth + stride - 1u) / stride;
    const uint32_t rows = (KinectCapture::kDepthHeight + stride - 1u) / stride;
    ctx->DrawInstanced(6, cols * rows, 0, 0);

    ID3D11ShaderResourceView* nullSrvs[6]{};
    ctx->VSSetShaderResources(0, 6, nullSrvs);

    // 2. Build & Draw 3D Gizmos (skipped entirely if preview tab is closed and output gizmos are OFF)
    m_gizmoVerts.clear();
    if (drawGizmos)
    {
    auto pushLine = [&](Vec3 a, Vec3 b, float r, float g, float bl, float al) {
        if (m_gizmoVerts.size() + 2 > kMaxGizmoVertices) return;
        m_gizmoVerts.push_back({ a.x, a.y, a.z, r, g, bl, al });
        m_gizmoVerts.push_back({ b.x, b.y, b.z, r, g, bl, al });
    };

    if (settings.stage3dGizmoGrid)
    {
        for (int i = -6; i <= 6; ++i)
        {
            const float coord = static_cast<float>(i) * 0.5f;
            const bool major = (i % 2 == 0);
            const float c = major ? 0.30f : 0.16f;
            const float a = major ? 0.65f : 0.38f;
            pushLine({ coord, 0.0f, -1.0f }, { coord, 0.0f, 5.0f }, c, c + 0.04f, c + 0.08f, a);
        }
        for (int i = -2; i <= 10; ++i)
        {
            const float z = static_cast<float>(i) * 0.5f;
            const bool major = (i % 2 == 0);
            const float c = major ? 0.30f : 0.16f;
            const float a = major ? 0.65f : 0.38f;
            pushLine({ -3.0f, 0.0f, z }, { 3.0f, 0.0f, z }, c, c + 0.04f, c + 0.08f, a);
        }
        // Origin axes
        pushLine({ 0, 0.002f, 0 }, { 0.6f, 0.002f, 0 }, 0.95f, 0.30f, 0.30f, 0.9f);
        pushLine({ 0, 0.002f, 0 }, { 0, 0.6f, 0 }, 0.30f, 0.95f, 0.40f, 0.9f);
        pushLine({ 0, 0.002f, 0 }, { 0, 0.002f, 0.6f }, 0.30f, 0.60f, 0.98f, 0.9f);
    }

    if (settings.stage3dGizmoFrustum)
    {
        // Kinect v2 Depth FOV: 70.6 deg H x 60.0 deg V
        const float tx = std::tan(70.6f * 0.5f * kDegToRad);
        const float ty = std::tan(60.0f * 0.5f * kDegToRad);
        const float zNear = std::max(0.35f, settings.minDepthMm * 0.001f);
        const float zFar  = std::min(8.0f,  settings.maxDepthMm * 0.001f);
        Vec3 o = TransformPoint(floorMat, { 0, 0, 0 });
        Vec3 n[4] = {
            TransformPoint(floorMat, { -tx * zNear,  ty * zNear, zNear }),
            TransformPoint(floorMat, {  tx * zNear,  ty * zNear, zNear }),
            TransformPoint(floorMat, {  tx * zNear, -ty * zNear, zNear }),
            TransformPoint(floorMat, { -tx * zNear, -ty * zNear, zNear })
        };
        Vec3 f[4] = {
            TransformPoint(floorMat, { -tx * zFar,  ty * zFar, zFar }),
            TransformPoint(floorMat, {  tx * zFar,  ty * zFar, zFar }),
            TransformPoint(floorMat, {  tx * zFar, -ty * zFar, zFar }),
            TransformPoint(floorMat, { -tx * zFar, -ty * zFar, zFar })
        };
        for (int i = 0; i < 4; ++i)
        {
            pushLine(o, n[i], 0.25f, 0.72f, 0.90f, 0.35f);
            pushLine(n[i], f[i], 0.20f, 0.65f, 0.85f, 0.45f);
            pushLine(n[i], n[(i + 1) % 4], 0.28f, 0.85f, 0.98f, 0.55f);
            pushLine(f[i], f[(i + 1) % 4], 0.20f, 0.65f, 0.85f, 0.40f);
        }
    }

    if (settings.stage3dGizmoSkeleton)
    {
        for (int bi = 0; bi < 6; ++bi)
        {
            const auto& body = snap.bodies[bi];
            if (!body.tracked) continue;
            const auto& c = kBodyColors[bi];
            for (const auto& pair : kBonePairs)
            {
                const auto& j0 = body.joints[pair[0]];
                const auto& j1 = body.joints[pair[1]];
                if (j0.trackingState == 0 || j1.trackingState == 0) continue;
                Vec3 a = TransformPoint(floorMat, { j0.camX, j0.camY, j0.camZ });
                Vec3 b = TransformPoint(floorMat, { j1.camX, j1.camY, j1.camZ });
                const float alpha = (j0.trackingState == 2 && j1.trackingState == 2) ? 0.95f : 0.45f;
                pushLine(a, b, c[0], c[1], c[2], alpha);
            }
        }
    }

    if (settings.stage3dGizmoMicField)
    {
        const float maxAng = 50.0f * kDegToRad;
        const float arcR = 1.6f;
        Vec3 prev = TransformPoint(floorMat, { std::sin(-maxAng) * arcR, 0.0f, std::cos(-maxAng) * arcR });
        for (int s = 1; s <= 20; ++s)
        {
            float a = -maxAng + (2.0f * maxAng * s) / 20.0f;
            Vec3 cur = TransformPoint(floorMat, { std::sin(a) * arcR, 0.0f, std::cos(a) * arcR });
            pushLine(prev, cur, 0.98f, 0.72f, 0.22f, 0.35f);
            prev = cur;
        }
        if (snap.audio.active)
        {
            float ba = snap.audio.beamAngleRad;
            float spread = 0.09f;
            float len = 1.0f + 1.4f * snap.audio.beamConfidence;
            Vec3 o = TransformPoint(floorMat, { 0, 0, 0 });
            Vec3 lPt = TransformPoint(floorMat, { std::sin(ba - spread) * len, 0.0f, std::cos(ba - spread) * len });
            Vec3 rPt = TransformPoint(floorMat, { std::sin(ba + spread) * len, 0.0f, std::cos(ba + spread) * len });
            Vec3 cPt = TransformPoint(floorMat, { std::sin(ba) * (len + 0.25f), 0.0f, std::cos(ba) * (len + 0.25f) });
            pushLine(o, lPt, 1.0f, 0.78f, 0.20f, 0.65f);
            pushLine(o, rPt, 1.0f, 0.78f, 0.20f, 0.65f);
            pushLine(o, cPt, 1.0f, 0.90f, 0.35f, 0.95f);
        }
    }

    if (settings.stage3dGizmoHdFace && hdFace.faceTracked && !hdFace.verticesXYZ.empty() && !hdFace.triangleIndices.empty())
    {
        const size_t vc = hdFace.verticesXYZ.size() / 3;
        const size_t triCount = hdFace.triangleIndices.size() / 3;
        // Stride by 1 (up to ~4k edges fit comfortably inside kMaxGizmoVertices)
        for (size_t t = 0; t < triCount; ++t)
        {
            uint32_t i0 = hdFace.triangleIndices[t * 3 + 0];
            uint32_t i1 = hdFace.triangleIndices[t * 3 + 1];
            uint32_t i2 = hdFace.triangleIndices[t * 3 + 2];
            if (i0 >= vc || i1 >= vc || i2 >= vc) continue;
            Vec3 p0 = TransformPoint(floorMat, { hdFace.verticesXYZ[i0 * 3], hdFace.verticesXYZ[i0 * 3 + 1], hdFace.verticesXYZ[i0 * 3 + 2] });
            Vec3 p1 = TransformPoint(floorMat, { hdFace.verticesXYZ[i1 * 3], hdFace.verticesXYZ[i1 * 3 + 1], hdFace.verticesXYZ[i1 * 3 + 2] });
            Vec3 p2 = TransformPoint(floorMat, { hdFace.verticesXYZ[i2 * 3], hdFace.verticesXYZ[i2 * 3 + 1], hdFace.verticesXYZ[i2 * 3 + 2] });
            pushLine(p0, p1, 0.30f, 0.98f, 0.68f, 0.55f);
            pushLine(p1, p2, 0.30f, 0.98f, 0.68f, 0.55f);
            pushLine(p2, p0, 0.30f, 0.98f, 0.68f, 0.55f);
        }
    }
    } // if (drawGizmos)

    // Route gizmos either directly onto Spout/NDI output or onto preview-only copy.
    // Skip m_previewTex allocation & 1080p CopyResource when no gizmos are drawn or preview tab is closed!
    const bool needSeparatePreview = previewTabOpen && !settings.stage3dOutputGizmos && !m_gizmoVerts.empty();
    m_previewUsesOutput = !needSeparatePreview;
    if (needSeparatePreview && EnsurePreviewTarget(d3d, m_width, m_height))
    {
        ctx->OMSetRenderTargets(0, nullptr, nullptr);
        ctx->CopyResource(m_previewTex.Get(), m_rtTex.Get());
        ctx->OMSetRenderTargets(1, m_previewRTV.GetAddressOf(), m_dsDSV.Get());
    }

    if (!m_gizmoVerts.empty() && (settings.stage3dOutputGizmos || !m_previewUsesOutput))
    {
        D3D11_MAPPED_SUBRESOURCE mapped{};
        if (SUCCEEDED(ctx->Map(m_gizmoVB.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)))
        {
            std::memcpy(mapped.pData, m_gizmoVerts.data(), m_gizmoVerts.size() * sizeof(GizmoVertex));
            ctx->Unmap(m_gizmoVB.Get(), 0);
        }
        UINT vStride = sizeof(GizmoVertex);
        UINT vOffset = 0;
        ID3D11Buffer* vbs[1] = { m_gizmoVB.Get() };
        ctx->OMSetBlendState(m_blendAlpha.Get(), blendFactor, 0xFFFFFFFF);
        ctx->IASetInputLayout(m_ilGizmo.Get());
        ctx->IASetVertexBuffers(0, 1, vbs, &vStride, &vOffset);
        ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
        ctx->VSSetShader(m_vsGizmo.Get(), nullptr, 0);
        ctx->PSSetShader(m_psGizmo.Get(), nullptr, 0);
        ctx->Draw(static_cast<UINT>(m_gizmoVerts.size()), 0);
    }

    // Unbind RTV/DSV so SRV can be read safely by ImGui/Spout2/NDI
    ctx->OMSetRenderTargets(0, nullptr, nullptr);
    ctx->OMSetBlendState(m_blendOpaque.Get(), blendFactor, 0xFFFFFFFF);
    if (outRendered)
        *outRendered = true;
    return true;
}
