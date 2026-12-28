#include "renderer3d.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "../core/room.h"

using namespace phy;

static constexpr float kPi = 3.14159265f;

// ------------------------------------------------------------------ math
Mat34 Mat34::identity() {
    Mat34 r{};
    r.m[0][0] = r.m[1][1] = r.m[2][2] = 1;
    return r;
}
Mat34 Mat34::translate(float x, float y, float z) {
    Mat34 r = identity();
    r.m[0][3] = x; r.m[1][3] = y; r.m[2][3] = z;
    return r;
}
Mat34 Mat34::scale(float x, float y, float z) {
    Mat34 r{};
    r.m[0][0] = x; r.m[1][1] = y; r.m[2][2] = z;
    return r;
}
Mat34 Mat34::rotX(float a) {
    Mat34 r = identity();
    float c = std::cos(a), s = std::sin(a);
    r.m[1][1] = c; r.m[1][2] = -s;
    r.m[2][1] = s; r.m[2][2] = c;
    return r;
}
Mat34 Mat34::rotY(float a) {  // matches Placement::toWorld
    Mat34 r = identity();
    float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][2] = s;
    r.m[2][0] = -s; r.m[2][2] = c;
    return r;
}
Mat34 Mat34::rotZ(float a) {
    Mat34 r = identity();
    float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][1] = -s;
    r.m[1][0] = s; r.m[1][1] = c;
    return r;
}
Mat34 Mat34::operator*(const Mat34& b) const {
    Mat34 r{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            float v = 0;
            for (int k = 0; k < 3; ++k) v += m[i][k] * b.m[k][j];
            if (j == 3) v += m[i][3];
            r.m[i][j] = v;
        }
    }
    return r;
}
Vec3 Mat34::apply(const Vec3& p) const {
    return {m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3], m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]};
}

static std::vector<uint32_t> triangulate(const std::vector<Vec2>& poly);
std::vector<uint32_t> triangulatePoly(const std::vector<Vec2>& poly) { return triangulate(poly); }

static void mul44(const float a[4][4], const float b[4][4], float r[4][4]) {
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            float v = 0;
            for (int k = 0; k < 4; ++k) v += a[i][k] * b[k][j];
            r[i][j] = v;
        }
}

static bool invert44(const float m[4][4], float out[4][4]) {
    float a[4][8];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 8; ++j) a[i][j] = j < 4 ? m[i][j] : (j - 4 == i ? 1.0f : 0.0f);
    for (int c = 0; c < 4; ++c) {
        int piv = c;
        for (int r = c + 1; r < 4; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[piv][c])) piv = r;
        if (std::fabs(a[piv][c]) < 1e-12f) return false;
        for (int j = 0; j < 8; ++j) std::swap(a[c][j], a[piv][j]);
        float d = a[c][c];
        for (int j = 0; j < 8; ++j) a[c][j] /= d;
        for (int r = 0; r < 4; ++r)
            if (r != c) {
                float f = a[r][c];
                for (int j = 0; j < 8; ++j) a[r][j] -= f * a[c][j];
            }
    }
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) out[i][j] = a[i][j + 4];
    return true;
}

// ------------------------------------------------------------------ shaders
static const char* kMeshHLSL = R"(
cbuffer Cam : register(b0) { row_major float4x4 VP; float4 eye; float4 ldir; };
struct VI { float3 p:POSITION; float3 n:NORMAL; float4 r0:ROW0; float4 r1:ROW1; float4 r2:ROW2; float4 c:COLOR; };
struct PI { float4 p:SV_Position; float3 w:WPOS; float3 n:NRM; float4 c:COLOR; };
PI vs(VI i) {
    PI o; float4 q = float4(i.p, 1);
    float3 w = float3(dot(i.r0, q), dot(i.r1, q), dot(i.r2, q));
    o.w = w;
    o.n = float3(dot(i.r0.xyz, i.n), dot(i.r1.xyz, i.n), dot(i.r2.xyz, i.n));
    o.c = i.c;
    o.p = mul(float4(w, 1), VP);
    return o;
}
float4 ps(PI i) : SV_Target {
    float3 n = normalize(i.n);
    float3 v = normalize(eye.xyz - i.w);
    if (dot(n, v) < 0) n = -n;
    float3 L = normalize(-ldir.xyz);
    float d = saturate(dot(n, L));
    float3 L2 = normalize(float3(0.7, 0.45, -0.55));
    float d2 = saturate(dot(n, L2)) * 0.3;
    float g = i.c.a;
    float3 h = normalize(L + v);
    float s = pow(saturate(dot(n, h)), 12 + g * 220) * g * 1.4;
    float3 r = reflect(-v, n);
    float env = (0.35 + 0.65 * saturate(r.y)) * g * 0.22;
    float hemi = 0.55 + 0.45 * n.y;
    float3 col = i.c.rgb * (0.25 * hemi + 0.8 * d + d2) + s + env;
    float dist = length(eye.xyz - i.w);
    col = lerp(col, float3(0.06, 0.065, 0.08), saturate((dist - 18.0) / 40.0));
    return float4(pow(saturate(col), 1.0 / 2.2), 1);
}
struct LI { float3 p:POSITION; float4 c:COLOR; };
struct LO { float4 p:SV_Position; float4 c:COLOR; };
LO lvs(LI i) { LO o; o.p = mul(float4(i.p, 1), VP); o.c = i.c; return o; }
float4 lps(LO i) : SV_Target { return float4(pow(saturate(i.c.rgb), 1.0 / 2.2), i.c.a); }
)";

template <class T>
static bool compile(const char* src, const char* entry, const char* target, Microsoft::WRL::ComPtr<ID3DBlob>& blob) {
    Microsoft::WRL::ComPtr<ID3DBlob> err;
    HRESULT hr = D3DCompile(src, strlen(src), "scene.hlsl", nullptr, nullptr, entry, target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                            blob.GetAddressOf(), err.GetAddressOf());
    if (FAILED(hr) && err) OutputDebugStringA((const char*)err->GetBufferPointer());
    return SUCCEEDED(hr);
}

bool Renderer3D::init(ID3D11Device* dev, ID3D11DeviceContext* ctx) {
    dev_ = dev;
    ctx_ = ctx;
    Com<ID3DBlob> vsb, psb, lvsb, lpsb;
    if (!compile<int>(kMeshHLSL, "vs", "vs_5_0", vsb) || !compile<int>(kMeshHLSL, "ps", "ps_5_0", psb) ||
        !compile<int>(kMeshHLSL, "lvs", "vs_5_0", lvsb) || !compile<int>(kMeshHLSL, "lps", "ps_5_0", lpsb))
        return false;
    dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, vs_.GetAddressOf());
    dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, ps_.GetAddressOf());
    dev->CreateVertexShader(lvsb->GetBufferPointer(), lvsb->GetBufferSize(), nullptr, lvs_.GetAddressOf());
    dev->CreatePixelShader(lpsb->GetBufferPointer(), lpsb->GetBufferSize(), nullptr, lps_.GetAddressOf());
    D3D11_INPUT_ELEMENT_DESC il[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"ROW", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 0, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"ROW", 1, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 16, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"ROW", 2, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 32, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 48, D3D11_INPUT_PER_INSTANCE_DATA, 1},
    };
    if (FAILED(dev->CreateInputLayout(il, 6, vsb->GetBufferPointer(), vsb->GetBufferSize(), layout_.GetAddressOf()))) return false;
    D3D11_INPUT_ELEMENT_DESC ll[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    if (FAILED(dev->CreateInputLayout(ll, 2, lvsb->GetBufferPointer(), lvsb->GetBufferSize(), llayout_.GetAddressOf()))) return false;

    D3D11_BUFFER_DESC bd{};
    bd.Usage = D3D11_USAGE_DYNAMIC;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    bd.ByteWidth = 96;
    dev->CreateBuffer(&bd, nullptr, cb_.GetAddressOf());
    bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    bd.ByteWidth = sizeof(Inst) * kMaxInst;
    dev->CreateBuffer(&bd, nullptr, instBuf_.GetAddressOf());
    bd.ByteWidth = sizeof(LVtx) * kMaxLineVerts;
    dev->CreateBuffer(&bd, nullptr, lineBuf_.GetAddressOf());

    D3D11_DEPTH_STENCIL_DESC dd{};
    dd.DepthEnable = TRUE;
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dd.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    dev->CreateDepthStencilState(&dd, dss_.GetAddressOf());
    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    rd.MultisampleEnable = TRUE;
    rd.AntialiasedLineEnable = TRUE;
    dev->CreateRasterizerState(&rd, rs_.GetAddressOf());
    D3D11_BLEND_DESC bl{};
    bl.RenderTarget[0].BlendEnable = TRUE;
    bl.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bl.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bl.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bl.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
    bl.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    dev->CreateBlendState(&bl, bs_.GetAddressOf());

    // primitive meshes
    {
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        auto face = [&](Vec3 n, Vec3 u, Vec3 w) {
            uint32_t b = (uint32_t)v.size();
            for (int k = 0; k < 4; ++k) {
                float su = (k == 1 || k == 2) ? 0.5f : -0.5f, sw = (k >= 2) ? 0.5f : -0.5f;
                Vec3 p = n * 0.5f + u * su + w * sw;
                v.push_back({{p.x, p.y, p.z}, {n.x, n.y, n.z}});
            }
            uint32_t q[6] = {b, b + 1, b + 2, b, b + 2, b + 3};
            idx.insert(idx.end(), q, q + 6);
        };
        face({1, 0, 0}, {0, 1, 0}, {0, 0, 1});
        face({-1, 0, 0}, {0, 1, 0}, {0, 0, 1});
        face({0, 1, 0}, {1, 0, 0}, {0, 0, 1});
        face({0, -1, 0}, {1, 0, 0}, {0, 0, 1});
        face({0, 0, 1}, {1, 0, 0}, {0, 1, 0});
        face({0, 0, -1}, {1, 0, 0}, {0, 1, 0});
        buildMesh(cube_, v, idx);
    }
    {
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        const int S = 20;
        for (int i = 0; i <= S; ++i) {
            float a = 2 * kPi * i / S, c = std::cos(a), s = std::sin(a);
            v.push_back({{0.5f * c, -0.5f, 0.5f * s}, {c, 0, s}});
            v.push_back({{0.5f * c, 0.5f, 0.5f * s}, {c, 0, s}});
        }
        for (int i = 0; i < S; ++i) {
            uint32_t b = i * 2;
            uint32_t q[6] = {b, b + 1, b + 3, b, b + 3, b + 2};
            idx.insert(idx.end(), q, q + 6);
        }
        for (int cap = 0; cap < 2; ++cap) {
            float y = cap ? 0.5f : -0.5f;
            uint32_t c0 = (uint32_t)v.size();
            v.push_back({{0, y, 0}, {0, cap ? 1.f : -1.f, 0}});
            for (int i = 0; i <= S; ++i) {
                float a = 2 * kPi * i / S;
                v.push_back({{0.5f * std::cos(a), y, 0.5f * std::sin(a)}, {0, cap ? 1.f : -1.f, 0}});
            }
            for (int i = 0; i < S; ++i) {
                uint32_t q[3] = {c0, c0 + 1 + i, c0 + 2 + i};
                idx.insert(idx.end(), q, q + 3);
            }
        }
        buildMesh(cyl_, v, idx);
    }
    {
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        const int SU = 18, SV = 10;
        for (int j = 0; j <= SV; ++j) {
            float t = kPi * j / SV;
            for (int i = 0; i <= SU; ++i) {
                float a = 2 * kPi * i / SU;
                Vec3 n = {std::sin(t) * std::cos(a), std::cos(t), std::sin(t) * std::sin(a)};
                v.push_back({{n.x * 0.5f, n.y * 0.5f, n.z * 0.5f}, {n.x, n.y, n.z}});
            }
        }
        for (int j = 0; j < SV; ++j)
            for (int i = 0; i < SU; ++i) {
                uint32_t a = j * (SU + 1) + i, b = a + SU + 1;
                uint32_t q[6] = {a, b, b + 1, a, b + 1, a + 1};
                idx.insert(idx.end(), q, q + 6);
            }
        buildMesh(sphere_, v, idx);
    }
    buildHammerMeshes();
    return true;
}

// profile points are (z, y) stored in Vec2{x=z, z=y}; extruded along x in [-0.5, 0.5]
void Renderer3D::extrudeProfile(Mesh& m, const std::vector<Vec2>& prof) {
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    const int n = (int)prof.size();
    auto tri = triangulate(prof);
    for (int s = 0; s < 2; ++s) {
        uint32_t base = (uint32_t)v.size();
        float x = s ? 0.5f : -0.5f;
        for (auto& p : prof) v.push_back({{x, p.z, p.x}, {s ? 1.f : -1.f, 0, 0}});
        for (auto i : tri) idx.push_back(base + i);
    }
    double area = 0;
    for (int i = 0; i < n; ++i) area += (double)prof[i].x * prof[(i + 1) % n].z - (double)prof[(i + 1) % n].x * prof[i].z;
    float sg = area > 0 ? 1.0f : -1.0f;
    // smooth vertex normals around the perimeter (the felt crown is curved)
    std::vector<Vec2> en(n), vn(n);
    for (int i = 0; i < n; ++i) {
        Vec2 a = prof[i], b = prof[(i + 1) % n];
        float dz = b.x - a.x, dy = b.z - a.z, l = std::sqrt(dz * dz + dy * dy) + 1e-9f;
        en[i] = {sg * dy / l, -sg * dz / l};
    }
    for (int i = 0; i < n; ++i) {
        Vec2 a = en[(i + n - 1) % n], b = en[i];
        float dot = a.x * b.x + a.z * b.z;
        if (dot > 0.7f) {
            float l = std::sqrt((a.x + b.x) * (a.x + b.x) + (a.z + b.z) * (a.z + b.z)) + 1e-9f;
            vn[i] = {(a.x + b.x) / l, (a.z + b.z) / l};
        } else {
            vn[i] = {NAN, NAN};  // hard corner
        }
    }
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        Vec2 ni = std::isnan(vn[i].x) ? en[i] : vn[i];
        Vec2 nj = std::isnan(vn[j].x) ? en[i] : vn[j];
        uint32_t b = (uint32_t)v.size();
        v.push_back({{-0.5f, prof[i].z, prof[i].x}, {0, ni.z, ni.x}});
        v.push_back({{0.5f, prof[i].z, prof[i].x}, {0, ni.z, ni.x}});
        v.push_back({{0.5f, prof[j].z, prof[j].x}, {0, nj.z, nj.x}});
        v.push_back({{-0.5f, prof[j].z, prof[j].x}, {0, nj.z, nj.x}});
        uint32_t q[6] = {b, b + 1, b + 2, b, b + 2, b + 3};
        idx.insert(idx.end(), q, q + 6);
    }
    buildMesh(m, v, idx);
}

// Grand-piano hammer head, normalised: crown at y = 1, felt width along the string (z) = 1.
//  - top felt: pear-shaped, straight flanks that close into an elliptic crown (striking point)
//  - under felt: thinner inner layer (shown as a coloured stripe on the sides)
//  - molding: wooden core glued to the shank, with the tail that the backcheck catches (toward the player, -z)
void Renderer3D::buildHammerMeshes() {
    auto felt = [](float y0, float yShoulder, float yTop, float hw0, float hw1, int seg) {
        std::vector<Vec2> p;
        // right flank (z > 0) going up, crown, left flank down
        p.push_back({hw0, y0});
        p.push_back({hw1, yShoulder});
        for (int i = 1; i < seg; ++i) {
            float a = 0.5f * kPi * i / seg;  // 0 .. pi/2
            p.push_back({hw1 * std::cos(a), yShoulder + (yTop - yShoulder) * std::sin(a)});
        }
        p.push_back({0, yTop});
        for (int i = seg - 1; i >= 1; --i) {
            float a = 0.5f * kPi * i / seg;
            p.push_back({-hw1 * std::cos(a), yShoulder + (yTop - yShoulder) * std::sin(a)});
        }
        p.push_back({-hw1, yShoulder});
        p.push_back({-hw0, y0});
        return p;
    };
    extrudeProfile(hamFelt_, felt(0.16f, 0.50f, 1.00f, 0.50f, 0.47f, 14));
    extrudeProfile(hamUnder_, felt(0.13f, 0.47f, 0.86f, 0.40f, 0.36f, 12));
    std::vector<Vec2> mold = {
        {0.36f, 0.50f}, {0.42f, 0.12f}, {0.40f, -0.14f}, {-0.30f, -0.14f}, {-0.86f, -0.06f},
        {-0.98f, 0.02f}, {-0.92f, 0.10f}, {-0.42f, 0.14f}, {-0.36f, 0.50f}, {0.0f, 0.56f},
    };
    // keep counter-clockwise order for the triangulator
    std::reverse(mold.begin(), mold.end());
    extrudeProfile(hamMold_, mold);
}

void Renderer3D::buildMesh(Mesh& m, const std::vector<Vtx>& v, const std::vector<uint32_t>& idx) {
    D3D11_BUFFER_DESC bd{};
    bd.Usage = D3D11_USAGE_IMMUTABLE;
    bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    bd.ByteWidth = (UINT)(sizeof(Vtx) * v.size());
    D3D11_SUBRESOURCE_DATA sd{v.data(), 0, 0};
    dev_->CreateBuffer(&bd, &sd, m.vb.ReleaseAndGetAddressOf());
    bd.BindFlags = D3D11_BIND_INDEX_BUFFER;
    bd.ByteWidth = (UINT)(sizeof(uint32_t) * idx.size());
    sd.pSysMem = idx.data();
    dev_->CreateBuffer(&bd, &sd, m.ib.ReleaseAndGetAddressOf());
    m.count = (UINT)idx.size();
}

void Renderer3D::resize(int w, int h) {
    if (w == w_ && h == h_) return;
    w_ = std::max(1, w);
    h_ = std::max(1, h);
    D3D11_TEXTURE2D_DESC td{};
    td.Width = w_;
    td.Height = h_;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_D32_FLOAT;
    td.SampleDesc.Count = 1;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    dev_->CreateTexture2D(&td, nullptr, depthTex_.ReleaseAndGetAddressOf());
    dev_->CreateDepthStencilView(depthTex_.Get(), nullptr, dsv_.ReleaseAndGetAddressOf());
}

// ear clipping triangulation of a simple polygon (x,z)
static std::vector<uint32_t> triangulate(const std::vector<Vec2>& poly) {
    std::vector<uint32_t> out;
    int n = (int)poly.size();
    if (n < 3) return out;
    double area = 0;
    for (int i = 0; i < n; ++i) {
        const Vec2 &a = poly[i], &b = poly[(i + 1) % n];
        area += (double)a.x * b.z - (double)b.x * a.z;
    }
    std::vector<int> id(n);
    for (int i = 0; i < n; ++i) id[i] = area > 0 ? i : n - 1 - i;
    auto crossZ = [](Vec2 a, Vec2 b, Vec2 c) { return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x); };
    int guard = 0;
    while (id.size() > 3 && guard++ < 10000) {
        bool clipped = false;
        int m = (int)id.size();
        for (int i = 0; i < m; ++i) {
            int ia = id[(i + m - 1) % m], ib = id[i], ic = id[(i + 1) % m];
            Vec2 a = poly[ia], b = poly[ib], c = poly[ic];
            if (crossZ(a, b, c) <= 1e-9f) continue;
            bool inside = false;
            for (int j = 0; j < m && !inside; ++j) {
                int ij = id[j];
                if (ij == ia || ij == ib || ij == ic) continue;
                Vec2 p = poly[ij];
                if (crossZ(a, b, p) >= 0 && crossZ(b, c, p) >= 0 && crossZ(c, a, p) >= 0) inside = true;
            }
            if (inside) continue;
            out.push_back(ia); out.push_back(ib); out.push_back(ic);
            id.erase(id.begin() + i);
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (id.size() == 3) { out.push_back(id[0]); out.push_back(id[1]); out.push_back(id[2]); }
    return out;
}

void Renderer3D::buildPianoMeshes(const HammerParams& hp) {
    outline_ = caseOutline(hp);
    const auto& O = outline_;
    int n = (int)O.size();
    double area = 0;
    for (int i = 0; i < n; ++i) area += (double)O[i].x * O[(i + 1) % n].z - (double)O[(i + 1) % n].x * O[i].z;
    float sgn = area > 0 ? 1.0f : -1.0f;
    std::vector<Vec2> en(n);  // outward edge normals
    for (int i = 0; i < n; ++i) {
        Vec2 a = O[i], b = O[(i + 1) % n];
        float dx = b.x - a.x, dz = b.z - a.z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
        en[i] = {sgn * dz / l, -sgn * dx / l};
    }
    const float t = 0.035f;
    std::vector<Vec2> I(n);
    for (int i = 0; i < n; ++i) {
        Vec2 a = en[(i + n - 1) % n], b = en[i];
        Vec2 vn = {a.x + b.x, a.z + b.z};
        float l = std::sqrt(vn.x * vn.x + vn.z * vn.z) + 1e-9f;
        vn = {vn.x / l, vn.z / l};
        float c = std::max(0.4f, vn.x * b.x + vn.z * b.z);
        I[i] = {O[i].x - vn.x * t / c, O[i].z - vn.z * t / c};
    }
    if (hp.pianoType != PianoUpright) buildGrandMeshes();
    builtStrike_ = hp.strikePos;
    builtType_ = hp.pianoType;
}

void Renderer3D::add(Mesh& m, const Mat34& w, float r, float g, float b, float gloss) {
    Inst in;
    std::memcpy(in.r, w.m, sizeof(in.r));
    in.c[0] = r; in.c[1] = g; in.c[2] = b; in.c[3] = gloss;
    m.inst.push_back(in);
}

void Renderer3D::line(const Vec3& a, const Vec3& b, float r, float g, float bl, float al) {
    if (lines_.size() + 2 > (size_t)kMaxLineVerts) return;
    lines_.push_back({{a.x, a.y, a.z}, {r, g, bl, al}});
    lines_.push_back({{b.x, b.y, b.z}, {r, g, bl, al}});
}

void Renderer3D::computeViewProj(int w, int h, float out[4][4], Vec3& eye) const {
    eye = cam.target + Vec3{std::cos(cam.pitch) * std::sin(cam.yaw), std::sin(cam.pitch), std::cos(cam.pitch) * std::cos(cam.yaw)} * cam.dist;
    Vec3 z = normalize(cam.target - eye);
    Vec3 x = normalize(cross({0, 1, 0}, z));
    Vec3 y = cross(z, x);
    float V[4][4] = {{x.x, y.x, z.x, 0}, {x.y, y.y, z.y, 0}, {x.z, y.z, z.z, 0}, {-dot(x, eye), -dot(y, eye), -dot(z, eye), 1}};
    float zn = 0.02f, zf = 200.0f;
    float hh = 1.0f / std::tan(cam.fov * 0.5f), ww = hh / ((float)w / std::max(1, h));
    float P[4][4] = {{ww, 0, 0, 0}, {0, hh, 0, 0}, {0, 0, zf / (zf - zn), 1}, {0, 0, -zn * zf / (zf - zn), 0}};
    mul44(V, P, out);
}

static Mat34 between(const Vec3& a, const Vec3& b, float r) {
    // cylinder (unit, y axis) from a to b
    Vec3 d = b - a;
    float L = length(d);
    Vec3 y = L > 1e-6f ? d * (1.0f / L) : Vec3{0, 1, 0};
    Vec3 x = std::fabs(y.y) < 0.95f ? normalize(cross({0, 1, 0}, y)) : normalize(cross({1, 0, 0}, y));
    Vec3 z = cross(x, y);
    Mat34 m{};
    Vec3 c = (a + b) * 0.5f;
    m.m[0][0] = x.x * 2 * r; m.m[0][1] = y.x * L; m.m[0][2] = z.x * 2 * r; m.m[0][3] = c.x;
    m.m[1][0] = x.y * 2 * r; m.m[1][1] = y.y * L; m.m[1][2] = z.y * 2 * r; m.m[1][3] = c.y;
    m.m[2][0] = x.z * 2 * r; m.m[2][1] = y.z * L; m.m[2][2] = z.z * 2 * r; m.m[2][3] = c.z;
    return m;
}

void Renderer3D::focusPiano(const Params& p, int preset) {
    Placement pl = placementFrom(p.room);
    if (p.ham.pianoType == PianoUpright && preset >= 0 && preset <= 3) {
        switch (preset) {
            case 0: cam.target = pl.toWorld({0, 0.75f, 0.3f}); cam.dist = 3.6f; cam.pitch = 0.35f; cam.yaw = pl.yaw + kPi + 0.7f; break;
            case 1: cam.target = pl.toWorld({0, 0.85f, 0.1f}); cam.dist = 1.6f; cam.pitch = 0.45f; cam.yaw = pl.yaw + kPi; break;
            case 2:  // hammers from the side (front panel removed)
                cam.target = pl.toWorld({0.05f, geo::kUpHammerY - 0.03f, geo::kUpStringZ - 0.05f});
                cam.dist = 0.55f; cam.pitch = 0.15f; cam.yaw = pl.yaw + kPi * 1.5f - 0.5f; break;
            case 3:  // strings from the front
                cam.target = pl.toWorld({0, 0.7f, geo::kUpStringZ});
                cam.dist = 2.1f; cam.pitch = 0.12f; cam.yaw = pl.yaw + kPi; break;
        }
        return;
    }
    switch (preset) {
        case 0:  // overview
            cam.target = pl.toWorld({0, 0.8f, 0.9f});
            cam.dist = 4.3f; cam.pitch = 0.5f; cam.yaw = pl.yaw + 2.3f;
            break;
        case 1:  // keyboard / player
            cam.target = pl.toWorld({0, 0.78f, 0.1f});
            cam.dist = 1.5f; cam.pitch = 0.6f; cam.yaw = pl.yaw + kPi;
            break;
        case 2:  // hammers close-up
            cam.target = pl.toWorld({0.05f, geo::kStringY - 0.03f, geo::kHammerZ});
            cam.dist = 0.55f; cam.pitch = 0.35f; cam.yaw = pl.yaw + kPi * 0.5f + 0.35f;
            break;
        case 3:  // strings from above
            cam.target = pl.toWorld({0, geo::kStringY, 0.8f});
            cam.dist = 2.2f; cam.pitch = 0.85f; cam.yaw = pl.yaw + kPi * 0.5f;
            break;
        case 4:  // room
            cam.target = {p.room.W * 0.5f, 1.0f, p.room.D * 0.5f};
            cam.dist = std::max(p.room.W, p.room.D) * 1.1f; cam.pitch = 0.75f; cam.yaw = 0.6f;
            break;
    }
}

int Renderer3D::pickKey(float mx, float my, int vw, int vh, const Params& p) const {
    float VP[4][4], inv[4][4];
    Vec3 eye;
    computeViewProj(vw, vh, VP, eye);
    if (!invert44(VP, inv)) return -1;
    float nx = mx / vw * 2 - 1, ny = 1 - my / vh * 2;
    auto unproj = [&](float z) {
        float v[4] = {nx, ny, z, 1}, r[4] = {};
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k) r[j] += v[k] * inv[k][j];
        return Vec3{r[0] / r[3], r[1] / r[3], r[2] / r[3]};
    };
    Vec3 a = unproj(0.0f), b = unproj(1.0f);
    Placement pl = placementFrom(p.room);
    Vec3 la = pl.toLocal(a), lb = pl.toLocal(b);
    Vec3 d = lb - la;
    // black keys first (higher)
    for (int pass = 0; pass < 2; ++pass) {
        float y = pass == 0 ? geo::kKeyTopY + 0.012f : geo::kKeyTopY;
        if (std::fabs(d.y) < 1e-9f) return -1;
        float t = (y - la.y) / d.y;
        if (t < 0) continue;
        Vec3 h = la + d * t;
        for (int n = 0; n < kNumKeys; ++n) {
            bool blk = isBlackKey(n);
            if ((pass == 0) != blk) continue;
            float hw = blk ? 0.0065f : 0.0117f;
            float z0 = blk ? -0.095f : -0.15f;
            if (std::fabs(h.x - keyX(n)) <= hw && h.z >= z0 && h.z <= 0.0f) return n;
        }
    }
    return -1;
}

// Hammer assembly in its own frame: pivot (flange) at the origin, shank along +z (length kShankLen),
// head standing toward +y with its crown at y = kHeadH, z = kShankLen.
// t = key position 0..1 (bass..treble): heads get narrower and thinner toward the treble.
void Renderer3D::drawHammer(const Mat34& f, float t, float widthMM, float hot, float keyV) {
    const float L = geo::kShankLen, H = kHeadH;
    const float w = (0.024f - 0.011f * t) * std::sqrt(std::clamp(widthMM / 12.0f, 0.3f, 3.0f));  // felt width along string
    const float tx = 0.0145f - 0.004f * t;                                                     // thickness across keys
    Mat34 head = f * Mat34::translate(0, 0, L);
    // molding (hornbeam/mahogany), under felt (coloured) and top felt (wool, darkens where it is hot)
    add(hamMold_, head * Mat34::scale(tx * 0.86f, H, w), 0.50f, 0.30f, 0.16f, 0.35f);
    add(hamUnder_, head * Mat34::scale(tx * 1.03f, H, w), 0.45f, 0.10f, 0.10f, 0.08f);
    add(hamFelt_, head * Mat34::scale(tx, H, w), 0.90f, 0.88f - 0.3f * hot, 0.80f - 0.4f * hot, 0.04f);
    // shank (maple dowel), flange, knuckle (buckskin roller under the shank)
    add(cyl_, f * between({0, 0, 0.010f}, {0, 0, L - w * 0.3f}, 0.0042f), 0.82f, 0.68f, 0.48f, 0.25f);
    add(cube_, f * Mat34::translate(0, -0.006f, 0) * Mat34::scale(0.010f, 0.026f, 0.022f), 0.55f, 0.38f, 0.22f, 0.3f);
    add(cyl_, f * Mat34::translate(0, 0, 0) * between({-0.005f, 0, 0}, {0.005f, 0, 0}, 0.0018f), 0.85f, 0.85f, 0.87f, 0.9f);
    add(cyl_, f * between({-tx * 0.4f, -0.0075f, 0.017f}, {tx * 0.4f, -0.0075f, 0.017f}, 0.0058f), 0.85f, 0.80f, 0.68f, 0.05f);
    (void)keyV;
}

// Upright cabinet, plate, soundboard and bridges (piano local frame: strings vertical in the plane z = kUpStringZ)
void Renderer3D::drawUprightCase(const Mat34& PW, const Params& P, const VisualFrame* F, const SceneInput& in) {
    auto box = [&](Vec3 c, Vec3 s, float r, float g, float b, float gl) {
        add(cube_, PW * Mat34::translate(c.x, c.y, c.z) * Mat34::scale(s.x, s.y, s.z), r, g, b, gl);
    };
    const float ebony[3] = {0.015f, 0.015f, 0.018f};
    const float brass[3] = {0.85f, 0.65f, 0.30f};
    const float spruce[3] = {0.76f, 0.58f, 0.35f};
    auto blk = [&](Vec3 c, Vec3 s, float gl = 0.9f) { box(c, s, ebony[0], ebony[1], ebony[2], gl); };
    auto framedPanel = [&](float y0, float y1, float hw, float zFront, float depth, float fw) {
        const float h = y1 - y0, yc = (y0 + y1) * 0.5f;
        const float iw = 2.0f * (hw - fw), ih = h - 2.0f * fw;
        const float zc = zFront + depth * 0.5f;
        // outer rails and stiles
        blk({0, y1 - fw * 0.5f, zc}, {2.0f * hw, fw, depth}, 0.95f);
        blk({0, y0 + fw * 0.5f, zc}, {2.0f * hw, fw, depth}, 0.95f);
        blk({-(hw - fw * 0.5f), yc, zc}, {fw, ih, depth}, 0.95f);
        blk({+(hw - fw * 0.5f), yc, zc}, {fw, ih, depth}, 0.95f);
        // subtle step moulding inside the frame opening
        const float trim = 0.006f, zt = zFront + 0.011f;
        box({0, y1 - fw - trim * 0.5f, zt}, {iw, trim, 0.006f}, 0.032f, 0.032f, 0.038f, 0.85f);
        box({0, y0 + fw + trim * 0.5f, zt}, {iw, trim, 0.006f}, 0.032f, 0.032f, 0.038f, 0.85f);
        box({-(hw - fw - trim * 0.5f), yc, zt}, {trim, ih - 2.0f * trim, 0.006f}, 0.032f, 0.032f, 0.038f, 0.85f);
        box({+(hw - fw - trim * 0.5f), yc, zt}, {trim, ih - 2.0f * trim, 0.006f}, 0.032f, 0.032f, 0.038f, 0.85f);
        // recessed centre panel
        blk({0, yc, zFront + depth * 0.5f + 0.009f}, {iw, ih, depth * 0.8f}, 0.92f);
    };
    const float top = geo::kUpTopY, back = geo::kUpBackZ, halfW = geo::kUpHalfW;
    const float sideT = 0.035f;
    const float innerW = halfW - sideT;
    const float innerFullW = 2.0f * innerW;

    // side panels, rounded key arms, tapered front legs, capitals, brass casters and toe blocks
    for (float sgn : {-1.0f, 1.0f}) {
        const float sx = sgn * (halfW - sideT * 0.5f);
        // side panel: outer face at +-kUpHalfW, thickness 0.035, z = 0..0.48
        blk({sx, top * 0.5f, back * 0.5f}, {sideT, top, back}, 0.95f);
        // key arm: z = -0.20..0.03, y = 0.62..0.80, front upper corner rounded in 3 steps
        blk({sx, 0.68f, -0.085f}, {sideT, 0.12f, 0.23f}, 0.95f);       // y = 0.62..0.74, z = -0.20..0.03
        blk({sx, 0.750f, -0.0833f}, {sideT, 0.020f, 0.2266f}, 0.95f);  // y = 0.74..0.76, z = -0.1966..0.03
        blk({sx, 0.770f, -0.0774f}, {sideT, 0.020f, 0.2147f}, 0.95f);  // y = 0.76..0.78, z = -0.1847..0.03
        blk({sx, 0.790f, -0.0670f}, {sideT, 0.020f, 0.1940f}, 0.95f);  // y = 0.78..0.80, z = -0.1640..0.03

        // front leg at x = +-0.70, z = -0.165 (capital -> 3 tapered square tiers -> ferrule -> caster)
        const float lx = sgn * 0.70f, lz = -0.165f;
        blk({lx, 0.6075f, lz}, {0.075f, 0.025f, 0.070f}, 0.95f);  // capital, y = 0.595..0.620 (z in [-0.20, -0.13])
        blk({lx, 0.511f, lz}, {0.065f, 0.168f, 0.065f}, 0.93f);   // upper tier
        blk({lx, 0.342f, lz}, {0.055f, 0.170f, 0.055f}, 0.93f);   // middle tier
        blk({lx, 0.174f, lz}, {0.045f, 0.168f, 0.045f}, 0.93f);   // lower tier
        box({lx, 0.099f, lz}, {0.047f, 0.018f, 0.047f}, brass[0], brass[1], brass[2], 0.85f);  // lower brass collar
        // toe block connecting leg bottom to the cabinet: height 0.07, width 0.075, z = -0.19..0.48
        blk({lx, 0.055f, 0.145f}, {0.075f, 0.070f, 0.67f}, 0.92f);
        // small brass caster under the front of the toe block (wheel touching y = 0)
        box({lx, 0.017f, lz}, {0.026f, 0.010f, 0.026f}, brass[0], brass[1], brass[2], 0.85f);
        add(cyl_, PW * between({lx - 0.010f, 0.0125f, lz}, {lx + 0.010f, 0.0125f, lz}, 0.0125f),
            brass[0], brass[1], brass[2], 0.85f);
    }

    // back frame visible from the rear (5 spruce vertical posts + top/bottom rails behind the soundboard)
    {
        const float zPost = back - 0.025f;  // z = 0.43..0.48 (behind soundboard ribs at ~0.382)
        box({0, 1.26f, zPost}, {innerFullW, 0.08f, 0.05f}, spruce[0], spruce[1], spruce[2], 0.22f);  // top rail
        box({0, 0.04f, zPost}, {innerFullW, 0.08f, 0.05f}, spruce[0], spruce[1], spruce[2], 0.22f);  // bottom rail
        for (int i = 0; i < 5; ++i) {
            float px = -0.6925f + (1.385f * 0.25f) * i;
            box({px, 0.65f, zPost}, {0.07f, 1.14f, 0.05f}, spruce[0], spruce[1], spruce[2], 0.22f);
        }
    }
    // cabinet bottom board (behind plinth)
    blk({0, 0.03f, (0.09f + back) * 0.5f}, {innerFullW, 0.06f, back - 0.09f});

    // keybed, key slip and end cheek blocks
    blk({0, 0.655f, -0.005f}, {innerFullW, 0.070f, 0.35f}, 0.92f);     // keybed: y = 0.62..0.69, z = -0.18..0.17
    blk({0, 0.706f, -0.157f}, {innerFullW, 0.032f, 0.010f}, 0.94f);    // key slip: y = 0.69..0.722, z = -0.162..-0.152
    for (float sgn : {-1.0f, 1.0f}) {
        blk({sgn * 0.67025f, 0.7325f, -0.0625f}, {0.1145f, 0.085f, 0.185f}, 0.94f);  // key blocks flanking the keys
    }

    // soundboard and ribs
    PlateRect pr = plateRect(PianoUpright);
    float yb0 = geo::kUpHammerY - (pr.z0 + pr.Lz - geo::kHammerZ), yb1 = geo::kUpHammerY - (pr.z0 - geo::kHammerZ);
    box({0, (yb0 + yb1) * 0.5f, geo::kUpBoardZ}, {1.44f, yb1 - yb0, 0.009f}, 0.80f, 0.62f, 0.38f, 0.25f);
    // diagonal ribs on the back of the board, clipped to the board rectangle
    const float slope = -0.35f, xr0 = -0.71f, xr1 = 0.71f;
    for (int i = -3; i < 12; ++i) {
        float yc = yb0 + (yb1 - yb0) * (i + 0.5f) / 9;  // y at x = 0
        float xa = xr0, xb = xr1;
        auto yAt = [&](float x) { return yc + slope * x; };
        // clip against y range
        float lo = yb0 + 0.02f, hi = yb1 - 0.02f;
        float x_lo = (lo - yc) / slope, x_hi = (hi - yc) / slope;  // slope < 0: x_hi < x_lo
        xa = std::max(xa, x_hi);
        xb = std::min(xb, x_lo);
        if (xb - xa < 0.05f) continue;
        add(cube_, PW * between({xa, yAt(xa), geo::kUpBoardZ + 0.012f}, {xb, yAt(xb), geo::kUpBoardZ + 0.012f}, 0.01f),
            0.62f, 0.45f, 0.25f, 0.2f);
    }

    // cast-iron plate (gold): perimeter frame + struts aligned with string breaks (k=25|26, k=50|51)
    const float gold[3] = {0.72f, 0.58f, 0.28f};
    float zp = geo::kUpStringZ + 0.022f;
    box({0, 1.255f, zp}, {1.42f, 0.06f, 0.02f}, gold[0], gold[1], gold[2], 0.6f);
    box({0, 0.12f, zp}, {1.42f, 0.07f, 0.02f}, gold[0], gold[1], gold[2], 0.6f);
    for (float sx : {-0.70f, 0.70f}) box({sx, 0.69f, zp}, {0.04f, 1.18f, 0.02f}, gold[0], gold[1], gold[2], 0.6f);
    auto plateStrut = [&](int kL, int kR) {
        Vec3 aL = stringPointLocal(kL, 0, 0, P.ham), aR = stringPointLocal(kR, 0, 0, P.ham);
        Vec3 bL = stringPointLocal(kL, 1, 0, P.ham), bR = stringPointLocal(kR, 1, 0, P.ham);
        Vec3 a = (aL + aR) * 0.5f, b = (bL + bR) * 0.5f;
        float dy = b.y - a.y;
        if (std::fabs(dy) < 1e-4f) return;
        float dxdy = (b.x - a.x) / dy;
        float zNear = std::min({aL.z, aR.z, bL.z, bR.z});
        const float wStrut = 0.018f, tStrut = 0.012f;
        float zStrut = zNear - 0.022f;  // sits 0.016..0.028 m in front of the nearest string plane
        float yTop = 1.255f, yBot = 0.12f;
        Vec3 pTop = {a.x + dxdy * (yTop - a.y), yTop, zStrut};
        Vec3 pBot = {a.x + dxdy * (yBot - a.y), yBot, zStrut};
        Vec3 d = pTop - pBot;
        float L = length(d);
        if (L < 1e-4f) return;
        Vec3 u = d * (1.0f / L);
        Vec3 n = {u.y, -u.x, 0.0f};
        Vec3 c = (pTop + pBot) * 0.5f;
        Mat34 m{};
        m.m[0][0] = n.x * wStrut; m.m[0][1] = u.x * L; m.m[0][2] = 0.0f;   m.m[0][3] = c.x;
        m.m[1][0] = n.y * wStrut; m.m[1][1] = u.y * L; m.m[1][2] = 0.0f;   m.m[1][3] = c.y;
        m.m[2][0] = 0.0f;         m.m[2][1] = 0.0f;    m.m[2][2] = tStrut; m.m[2][3] = c.z;
        add(cube_, PW * m, gold[0], gold[1], gold[2], 0.6f);
        // top and bottom lugs joining the raised strut back to the frame rails
        box({pTop.x, yTop, (zStrut + zp) * 0.5f}, {wStrut, 0.030f, zp - zStrut}, gold[0], gold[1], gold[2], 0.6f);
        box({pBot.x, yBot, (zStrut + zp) * 0.5f}, {wStrut, 0.035f, zp - zStrut}, gold[0], gold[1], gold[2], 0.6f);
    };
    plateStrut(25, 26);
    plateStrut(50, 51);

    // tuning pins: all keys and all strings, staggered in 3 rows
    for (int n = 0; n < kNumKeys; ++n) {
        int ns = stringsForKey(n, P.str.stringsMode, P.ham.pianoType);
        Vec3 a = stringPointLocal(n, 0, 0, P.ham);
        float baseY = std::min(1.255f, a.y + 0.030f);
        for (int s = 0; s < ns; ++s) {
            float offX = (s - (ns - 1) * 0.5f) * 0.0045f;
            int row = (n + s) % 3;
            float px = std::clamp(a.x + offX, -0.68f, 0.68f);
            float py = baseY + 0.014f * row;
            add(cyl_, PW * between({px, py, zp - 0.005f}, {px, py, a.z - 0.014f}, 0.0028f), 0.75f, 0.75f, 0.78f, 0.9f);
        }
    }

    // bridges (bass bridge is separate, lower left)
    for (int n = 0; n < kNumKeys; n += 2) {
        Vec3 b = stringPointLocal(n, 1, 0, P.ham);
        box({b.x, b.y, (b.z + geo::kUpBoardZ) * 0.5f}, {0.024f, 0.028f, geo::kUpBoardZ - b.z}, 0.40f, 0.25f, 0.13f, 0.2f);
    }

    // plinth (height 0.09) with central cutout and 3 brass pedals
    {
        const float cutHW = 0.11f;
        const float wingW = innerW - cutHW;
        const float wingX = cutHW + wingW * 0.5f;
        blk({-wingX, 0.045f, 0.095f}, {wingW, 0.090f, 0.030f}, 0.92f);  // left plinth
        blk({+wingX, 0.045f, 0.095f}, {wingW, 0.090f, 0.030f}, 0.92f);  // right plinth
        blk({0, 0.086f, 0.095f}, {cutHW * 2.0f, 0.008f, 0.030f}, 0.92f);  // lintel above cutout
        blk({0, 0.0075f, 0.095f}, {cutHW * 2.0f, 0.015f, 0.030f}, 0.85f); // bottom sill
        blk({0, 0.045f, 0.125f}, {cutHW * 2.0f, 0.090f, 0.030f}, 0.10f);  // recessed dark backing
        box({0, 0.080f, 0.092f}, {cutHW * 2.0f - 0.004f, 0.004f, 0.016f}, 0.55f, 0.08f, 0.08f, 0.05f);  // cutout felt

        float pv[3] = {F ? F->soft : 0, F ? F->sost : 0, F ? F->sustain : 0};
        for (int i = 0; i < 3; ++i) {
            float ang = -0.12f * pv[i];
            Mat34 m = PW * Mat34::translate(-0.065f + 0.065f * i, 0.055f, 0.095f) * Mat34::rotX(ang) * Mat34::translate(0, 0, -0.075f);
            add(cube_, m * Mat34::scale(0.030f, 0.012f, 0.150f), brass[0], brass[1], brass[2], 0.85f);
        }
    }

    // bench
    blk({0, 0.5f, -0.62f}, {0.62f, 0.07f, 0.36f}, 0.6f);
    for (float sx : {-0.27f, 0.27f})
        for (float sz : {-0.77f, -0.47f}) add(cyl_, PW * between({sx, 0, sz}, {sx, 0.47f, sz}, 0.02f), ebony[0], ebony[1], ebony[2], 0.6f);

    // removable panels: bi-fold top lid, framed upper front panel + music desk, open fallboard, framed lower panel
    if (in.showLid) {
        // bi-fold lid: hinge line at 0.17 from front (z = 0.0..0.48), keeping lidAngleDeg opening
        const float lidW = 2.0f * halfW;
        const float frontLen = 0.17f, rearLen = back - frontLen;
        float a = std::clamp(P.room.lidAngleDeg, 0.0f, 50.0f) * kPi / 180.0f;
        float foldA = a > 0.001f ? kPi * std::min(1.0f, a / (20.0f * kPi / 180.0f)) : 0.0f;
        Mat34 lm = PW * Mat34::translate(0, top, back) * Mat34::rotX(a);
        // rear leaf (z_local = -rearLen..0)
        add(cube_, lm * Mat34::translate(0, 0.01f, -rearLen * 0.5f) * Mat34::scale(lidW, 0.02f, rearLen),
            ebony[0], ebony[1], ebony[2], 0.95f);
        // front leaf hinged along z_local = -rearLen; stays flush when closed, folds back onto the rear leaf when open
        float hingeY = 0.02f + 0.001f * (foldA / kPi);
        Mat34 fm = lm * Mat34::translate(0, hingeY, -rearLen) * Mat34::rotX(foldA);
        add(cube_, fm * Mat34::translate(0, -0.01f, -frontLen * 0.5f) * Mat34::scale(lidW, 0.02f, frontLen),
            ebony[0], ebony[1], ebony[2], 0.95f);
        add(cyl_, lm * between({-lidW * 0.5f + 0.01f, 0.021f, -rearLen}, {lidW * 0.5f - 0.01f, 0.021f, -rearLen}, 0.003f),
            brass[0], brass[1], brass[2], 0.85f);

        // upper front panel (recessed framed panel, frame width 0.06) + music desk (width 0.90)
        framedPanel(0.775f, top, innerW, 0.020f, 0.020f, 0.060f);
        blk({0, 0.908f, -0.0165f}, {0.90f, 0.016f, 0.077f}, 0.92f);  // music desk ledge: z = -0.055..0.022
        blk({0, 0.921f, -0.050f}, {0.90f, 0.010f, 0.010f}, 0.92f);   // front lip
        Mat34 mdm = PW * Mat34::translate(0, 0.916f, -0.022f) * Mat34::rotX(0.15f);
        add(cube_, mdm * Mat34::translate(0, 0.105f, 0.0f) * Mat34::scale(0.88f, 0.21f, 0.010f),
            ebony[0], ebony[1], ebony[2], 0.92f);

        // open fallboard: rounded band standing behind the keys (z = 0.002..0.021)
        blk({0, 0.798f, 0.012f}, {1.224f, 0.088f, 0.016f}, 0.95f);
        blk({0, 0.798f, 0.004f}, {1.224f, 0.070f, 0.004f}, 0.95f);
        add(cyl_, PW * between({-0.612f, 0.842f, 0.012f}, {0.612f, 0.842f, 0.012f}, 0.009f),
            ebony[0], ebony[1], ebony[2], 0.95f);
        add(cyl_, PW * between({-0.612f, 0.754f, 0.012f}, {0.612f, 0.754f, 0.012f}, 0.008f),
            ebony[0], ebony[1], ebony[2], 0.95f);

        // lower front panel (recessed framed panel, frame width 0.06)
        framedPanel(0.09f, 0.62f, innerW, 0.080f, 0.020f, 0.060f);
    } else {
        blk({0, top - 0.01f, back - 0.03f}, {2.0f * halfW, 0.02f, 0.06f}, 0.95f);  // only the lid's back strip
    }
}

void Renderer3D::render(ID3D11RenderTargetView* rtv, int vx, int vy, int vw, int vh, const SceneInput& in) {
    if (vw < 8 || vh < 8 || !in.p) return;
    const Params& P = *in.p;
    if (builtStrike_ != P.ham.strikePos || builtType_ != P.ham.pianoType) buildPianoMeshes(P.ham);
    for (Mesh* m : {&cube_, &cyl_, &sphere_, &rim_, &board_, &lid_, &hamFelt_, &hamUnder_, &hamMold_, &bottom_, &plate_, &lidFlap_, &leg_, &ferrule_, &lyrePost_, &prop_, &benchLeg_, &pedal_, &cheek_, &fallboard_, &bassBridge_, &longBridge_}) m->inst.clear();
    lines_.clear();
    const VisualFrame* F = in.f;
    Placement pl = placementFrom(P.room);
    Mat34 PW = Mat34::translate(pl.px, 0, pl.pz) * Mat34::rotY(pl.yaw);
    auto box = [&](const Mat34& base, Vec3 c, Vec3 s, float r, float g, float b, float gl) {
        add(cube_, base * Mat34::translate(c.x, c.y, c.z) * Mat34::scale(s.x, s.y, s.z), r, g, b, gl);
    };

    // ---------------- room
    const float W = P.room.W, H = P.room.H, D = P.room.D;
    if (in.showRoom) {
        box(Mat34::identity(), {W * 0.5f, -0.01f, D * 0.5f}, {W, 0.02f, D}, 0.30f, 0.21f, 0.14f, 0.12f);
        Vec3 c[8] = {{0, 0, 0}, {W, 0, 0}, {W, 0, D}, {0, 0, D}, {0, H, 0}, {W, H, 0}, {W, H, D}, {0, H, D}};
        int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (auto& ed : e) line(c[ed[0]], c[ed[1]], 0.55f, 0.6f, 0.7f, 0.8f);
        for (float x = 1; x < W; x += 1) line({x, 0.002f, 0}, {x, 0.002f, D}, 0.45f, 0.35f, 0.25f, 0.35f);
        for (float z = 1; z < D; z += 1) line({0, 0.002f, z}, {W, 0.002f, z}, 0.45f, 0.35f, 0.25f, 0.35f);
    }

    const bool upright = P.ham.pianoType == PianoUpright;
    // ---------------- case
    if (upright) {
        drawUprightCase(PW, P, F, in);
    } else {
    drawGrandCase(PW, P, F, in);
    }  // grand case

    // ---------------- keys, hammers, dampers, strings
    const float flight = P.ham.flightMM * 1e-3f;
    const float L = geo::kShankLen, hh = kHeadH;
    const float pivotY = geo::kStringY - flight - hh;
    const float upPivotY = geo::kUpHammerY - L;
    if (!upright) {
        box(PW, {0, pivotY - 0.012f, geo::kHammerZ - L}, {1.42f, 0.014f, 0.025f}, 0.45f, 0.3f, 0.18f, 0.2f);
    } else {
        // hammer rail (rest rail) and the action brackets
        box(PW, {0, upPivotY + 0.035f, geo::kUpStringZ - hh - flight - 0.02f}, {1.40f, 0.012f, 0.02f}, 0.30f, 0.62f, 0.32f, 0.2f);
        box(PW, {0, upPivotY - 0.02f, geo::kUpStringZ - hh - 0.01f}, {1.42f, 0.03f, 0.03f}, 0.45f, 0.3f, 0.18f, 0.2f);
        for (float bx : {-0.66f, -0.22f, 0.22f, 0.66f})
            box(PW, {bx, upPivotY - 0.06f, geo::kUpStringZ - hh - 0.01f}, {0.012f, 0.12f, 0.03f}, 0.6f, 0.6f, 0.62f, 0.7f);
    }
    for (int n = 0; n < kNumKeys; ++n) {
        float kv = F ? F->key[n] : 0, hp = F ? F->hammer[n] : -flight, dl = F ? F->damper[n] : 0, lv = F ? F->level[n] : 0;
        bool blk = isBlackKey(n);
        float x = keyX(n);
        float ang = kv * 0.026f;
        Mat34 km = PW * Mat34::translate(x, geo::kKeyTopY - 0.03f, 0.25f) * Mat34::rotX(-ang) * Mat34::translate(-x, -(geo::kKeyTopY - 0.03f), -0.25f);
        bool hl = n == in.highlightKey;
        float tint = std::min(1.0f, kv);
        if (blk) {
            box(km, {x, geo::kKeyTopY, -0.0475f}, {0.0125f, 0.024f, 0.095f}, 0.03f + 0.25f * tint, 0.03f + 0.12f * tint, 0.03f, 0.6f);
        } else {
            float r = 0.92f, g = 0.91f, b = 0.87f;
            if (tint > 0) { r = 0.92f - 0.1f * tint; g = 0.91f - 0.05f * tint; b = 0.87f + 0.08f * tint; }
            if (hl) { r = 1.0f; g = 0.85f; b = 0.5f; }
            box(km, {x, geo::kKeyTopY - 0.011f, -0.075f}, {0.0225f, 0.022f, 0.15f}, r, g, b, 0.35f);
        }
        // hammer: drawn in its own frame (shank along +z, head toward +y), then placed per piano type
        const float tk = (float)n / 87.0f;
        float sx = stringXAt(n, strikeFraction(n, P.ham), P.ham);
        float th = std::asin(std::clamp((hp + flight) / L, -0.3f, 0.9f));
        Mat34 hm;
        if (!upright) {
            hm = PW * Mat34::translate(sx, pivotY, geo::kHammerZ - L) * Mat34::rotX(-th);
        } else {
            // upright: shank stands vertical at the moment of contact; head swings toward the strings (+z)
            float thS = std::asin(std::clamp(flight / L, 0.0f, 0.9f));
            float zStr = geo::kUpStringZ - (n < geo::kUpBassKeys ? 0.014f : 0.0f);
            Mat34 swapYZ{};
            swapYZ.m[0][0] = 1; swapYZ.m[1][2] = 1; swapYZ.m[2][1] = 1;
            hm = PW * Mat34::translate(sx, upPivotY, zStr - hh) * swapYZ * Mat34::rotX(-(th - thS));
        }
        float hot = std::min(1.0f, lv * 0.3f);
        drawHammer(hm, tk, P.ham.widthMM, hot, kv);
        // damper
        if (n <= P.dmp.lastDampedKey) {
            if (!upright) {
                float yb = geo::kStringY + 0.002f + dl * 0.011f;
                float zd = geo::kHammerZ + 0.07f;
                box(PW, {sx, yb + 0.0125f, zd}, {0.010f, 0.025f, 0.03f}, 0.10f, 0.10f, 0.12f, 0.05f);
                box(PW, {sx, yb + 0.03f, zd}, {0.011f, 0.01f, 0.032f}, 0.5f, 0.34f, 0.2f, 0.3f);
                line(PW.apply({sx, yb + 0.035f, zd}), PW.apply({sx, yb + 0.09f, zd}), 0.7f, 0.7f, 0.72f, 0.9f);
            } else {
                // upright damper: felt pressed against the strings just above the strike line, lifts toward the player
                float zStr = geo::kUpStringZ - (n < geo::kUpBassKeys ? 0.014f : 0.0f);
                float zf = zStr - 0.002f - dl * 0.010f;
                float yd = geo::kUpHammerY + 0.045f;
                float dx = stringXAt(n, strikeFraction(n, P.ham) * 0.6f, P.ham);
                box(PW, {dx, yd, zf - 0.006f}, {0.010f, 0.028f, 0.012f}, 0.10f, 0.10f, 0.12f, 0.05f);
                box(PW, {dx, yd, zf - 0.018f}, {0.011f, 0.022f, 0.012f}, 0.5f, 0.34f, 0.2f, 0.3f);
                line(PW.apply({dx, yd - 0.01f, zf - 0.022f}), PW.apply({dx, upPivotY + 0.02f, zf - 0.05f}), 0.7f, 0.7f, 0.72f, 0.9f);
            }
        }
        // strings (the displacement is real physics x gain, softly limited so neighbours never cross)
        int ns = stringsForKey(n, P.str.stringsMode, P.ham.pianoType);
        bool wound = n < bassKeys(P.ham.pianoType);
        float cr = wound ? 0.75f : 0.78f, cg = wound ? 0.48f : 0.78f, cb = wound ? 0.26f : 0.8f;
        float glow = std::min(1.0f, lv * 0.15f);
        cr += (1 - cr) * glow * 0.6f; cg += (1 - cg) * glow * 0.5f; cb += (1 - cb) * glow * 0.2f;
        const float lim = in.stringMaxMM * 1e-3f;
        for (int s = 0; s < ns; ++s) {
            float off = (s - (ns - 1) * 0.5f) * 0.0019f;
            Vec3 prev{};
            for (int i = 0; i < kSnapPts; ++i) {
                float t = (float)i / (kSnapPts - 1);
                float raw = F ? F->str[n][i] * in.stringGain : 0.0f;
                float disp = lim > 0 ? lim * std::tanh(raw / lim) : raw;
                Vec3 lp = stringPointLocal(n, t, disp, P.ham);
                lp.x += off;
                Vec3 p = PW.apply(lp);
                if (i > 0) line(prev, p, cr, cg, cb, 1.0f);
                prev = p;
            }
        }
    }

    // ---------------- microphones & sources
    if (in.showMics) {
        const auto effM = effectiveMics(P);
        const bool singleMic = P.room.micMode != MicPair;
        for (int m = 0; m < kNumMics; ++m) {
            if (singleMic && m == 1 && P.room.micMode == MicSingleMono) continue;
            const MicParams& mp = effM[m];
            Vec3 pos = {mp.x, mp.y, mp.z};
            Vec3 aim = micAimDir(mp, P);
            float cr = m == 0 ? 1.0f : 0.3f, cg = 0.35f, cb = m == 0 ? 0.3f : 1.0f;
            if (P.room.micMode == MicSingleMono) { cr = 0.95f; cg = 0.8f; cb = 0.35f; }
            if (!(singleMic && m == 1)) {
                // one body; a stereo microphone points along the middle of its two capsules
                Vec3 bodyAim = singleMic ? micAimDir(P.mics[0], P) : aim;
                add(cyl_, between(pos - bodyAim * 0.16f, pos - bodyAim * 0.01f, 0.011f), 0.12f, 0.12f, 0.13f, 0.7f);
                add(sphere_, Mat34::translate(pos.x, pos.y, pos.z) * Mat34::scale(0.03f, 0.03f, 0.03f), 0.75f, 0.75f, 0.78f, 0.9f);
                line(pos - bodyAim * 0.16f, {pos.x, 0, pos.z}, 0.3f, 0.3f, 0.32f, 1.0f);
                add(cyl_, between({pos.x, 0, pos.z}, {pos.x, 0.02f, pos.z}, 0.12f), 0.1f, 0.1f, 0.1f, 0.5f);
            }
            // polar pattern in the horizontal plane and vertical plane
            float A = patternA(mp.pattern);
            Vec3 side = normalize(cross({0, 1, 0}, aim));
            Vec3 up = cross(aim, side);
            for (int plane = 0; plane < 2; ++plane) {
                Vec3 ax2 = plane == 0 ? side : up;
                Vec3 prev{};
                for (int i = 0; i <= 64; ++i) {
                    float ph = 2 * kPi * i / 64;
                    float r = std::fabs(A + (1 - A) * std::cos(ph)) * 0.35f;
                    Vec3 q = pos + (aim * std::cos(ph) + ax2 * std::sin(ph)) * r;
                    if (i > 0) line(prev, q, cr, cg, cb, 0.8f);
                    prev = q;
                }
            }
            line(pos, pos + aim * 0.6f, cr, cg, cb, 0.6f);
        }
    }
    if (in.showSources) {
        for (int z = 0; z < kNumZones; ++z) {
            Vec3 c = pl.toWorld(zoneCenterLocal(z, P.ham));
            add(sphere_, Mat34::translate(c.x, c.y + 0.05f, c.z) * Mat34::scale(0.06f, 0.06f, 0.06f), 1.0f, 0.75f, 0.2f, 0.5f);
            if (P.room.lidAngleDeg > 3 && !upright) {
                float a = P.room.lidAngleDeg * kPi / 180.0f;
                Vec3 sl = zoneCenterLocal(z, P.ham);
                Vec3 n = {-std::sin(a), std::cos(a), 0};
                Vec3 p0 = {geo::kLeftX, geo::kRimTopY, 0};
                Vec3 mir = sl - n * (2.0f * dot(sl - p0, n));
                Vec3 w = pl.toWorld(mir);
                add(sphere_, Mat34::translate(w.x, w.y, w.z) * Mat34::scale(0.045f, 0.045f, 0.045f), 0.6f, 0.5f, 1.0f, 0.5f);
            }
        }
    }

    // ---------------- draw
    float VP[4][4];
    Vec3 eye;
    computeViewProj(vw, vh, VP, eye);
    struct CB { float vp[4][4]; float eye[4]; float ldir[4]; } cb;
    std::memcpy(cb.vp, VP, sizeof(VP));
    cb.eye[0] = eye.x; cb.eye[1] = eye.y; cb.eye[2] = eye.z; cb.eye[3] = 1;
    Vec3 ld = normalize({-0.35f, -1.0f, 0.45f});
    cb.ldir[0] = ld.x; cb.ldir[1] = ld.y; cb.ldir[2] = ld.z; cb.ldir[3] = 0;
    D3D11_MAPPED_SUBRESOURCE ms;
    if (SUCCEEDED(ctx_->Map(cb_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) {
        std::memcpy(ms.pData, &cb, sizeof(cb));
        ctx_->Unmap(cb_.Get(), 0);
    }
    ctx_->ClearDepthStencilView(dsv_.Get(), D3D11_CLEAR_DEPTH, 1.0f, 0);
    ctx_->OMSetRenderTargets(1, &rtv, dsv_.Get());
    D3D11_VIEWPORT vp{(float)vx, (float)vy, (float)vw, (float)vh, 0, 1};
    ctx_->RSSetViewports(1, &vp);
    D3D11_RECT sc{vx, vy, vx + vw, vy + vh};
    ctx_->RSSetScissorRects(1, &sc);
    ctx_->RSSetState(rs_.Get());
    ctx_->OMSetDepthStencilState(dss_.Get(), 0);
    float bf[4] = {};
    ctx_->OMSetBlendState(bs_.Get(), bf, 0xffffffff);
    ctx_->VSSetConstantBuffers(0, 1, cb_.GetAddressOf());
    ctx_->PSSetConstantBuffers(0, 1, cb_.GetAddressOf());
    ctx_->IASetInputLayout(layout_.Get());
    ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx_->VSSetShader(vs_.Get(), nullptr, 0);
    ctx_->PSSetShader(ps_.Get(), nullptr, 0);
    for (Mesh* m : {&cube_, &cyl_, &sphere_, &rim_, &board_, &lid_, &hamFelt_, &hamUnder_, &hamMold_, &bottom_, &plate_, &lidFlap_, &leg_, &ferrule_, &lyrePost_, &prop_, &benchLeg_, &pedal_, &cheek_, &fallboard_, &bassBridge_, &longBridge_}) {
        size_t done = 0;
        while (done < m->inst.size()) {
            size_t cnt = std::min(m->inst.size() - done, (size_t)kMaxInst);
            if (FAILED(ctx_->Map(instBuf_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) break;
            std::memcpy(ms.pData, m->inst.data() + done, sizeof(Inst) * cnt);
            ctx_->Unmap(instBuf_.Get(), 0);
            ID3D11Buffer* vbs[2] = {m->vb.Get(), instBuf_.Get()};
            UINT strides[2] = {sizeof(Vtx), sizeof(Inst)}, offs[2] = {0, 0};
            ctx_->IASetVertexBuffers(0, 2, vbs, strides, offs);
            ctx_->IASetIndexBuffer(m->ib.Get(), DXGI_FORMAT_R32_UINT, 0);
            ctx_->DrawIndexedInstanced(m->count, (UINT)cnt, 0, 0, 0);
            done += cnt;
        }
    }
    if (!lines_.empty()) {
        if (SUCCEEDED(ctx_->Map(lineBuf_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) {
            std::memcpy(ms.pData, lines_.data(), sizeof(LVtx) * lines_.size());
            ctx_->Unmap(lineBuf_.Get(), 0);
            ctx_->IASetInputLayout(llayout_.Get());
            ctx_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
            UINT stride = sizeof(LVtx), off = 0;
            ctx_->IASetVertexBuffers(0, 1, lineBuf_.GetAddressOf(), &stride, &off);
            ctx_->VSSetShader(lvs_.Get(), nullptr, 0);
            ctx_->PSSetShader(lps_.Get(), nullptr, 0);
            ctx_->Draw((UINT)lines_.size(), 0);
        }
    }
    ctx_->OMSetBlendState(nullptr, bf, 0xffffffff);
}
