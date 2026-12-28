// Grand piano casework (Steinway D-274 proportions): rim with moldings and continuous S-curved arms,
// two-part lid with hinges and prop stick, square tapered legs with capitals and twin brass casters,
// lyre with square posts and dual braces, shaped pedals, cast-iron plate frame with pinblock web,
// agraffes, capo bar and 5 struts, continuous swept bridges with pins, cheek blocks, fallboard,
// music desk and bench.
#include <algorithm>
#include <cmath>

#include "renderer3d.h"

using namespace phy;

namespace {
constexpr float kPiG = 3.14159265f;
constexpr float kArmTh = 0.0825f;

Mat34 cylBetween(const Vec3& a, const Vec3& b, float r) {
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

// rectangular beam along a -> b keeping vertical y axis upright (width w horizontal, height h vertical)
Mat34 beamBetween(const Vec3& a, const Vec3& b, float w, float h) {
    Vec3 d = b - a;
    float L = length(d);
    Vec3 fwd = L > 1e-6f ? d * (1.0f / L) : Vec3{0, 0, 1};
    Vec3 up = std::fabs(fwd.y) < 0.95f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 side = normalize(cross(up, fwd));
    up = cross(fwd, side);
    Mat34 m{};
    Vec3 c = (a + b) * 0.5f;
    m.m[0][0] = side.x * w; m.m[0][1] = up.x * h; m.m[0][2] = fwd.x * L; m.m[0][3] = c.x;
    m.m[1][0] = side.y * w; m.m[1][1] = up.y * h; m.m[1][2] = fwd.y * L; m.m[1][3] = c.y;
    m.m[2][0] = side.z * w; m.m[2][1] = up.z * h; m.m[2][2] = fwd.z * L; m.m[2][3] = c.z;
    return m;
}

// frame whose local y axis runs from a to b (unit length scaled to |b-a|), x/z unscaled
Mat34 alongY(const Vec3& a, const Vec3& b) {
    Vec3 d = b - a;
    float L = length(d);
    Vec3 y = L > 1e-6f ? d * (1.0f / L) : Vec3{0, 1, 0};
    Vec3 x = std::fabs(y.y) < 0.95f ? normalize(cross({0, 1, 0}, y)) : normalize(cross({1, 0, 0}, y));
    Vec3 z = cross(x, y);
    Mat34 m{};
    m.m[0][0] = x.x; m.m[0][1] = y.x * L; m.m[0][2] = z.x; m.m[0][3] = a.x;
    m.m[1][0] = x.y; m.m[1][1] = y.y * L; m.m[1][2] = z.y; m.m[1][3] = a.y;
    m.m[2][0] = x.z; m.m[2][1] = y.z * L; m.m[2][2] = z.z; m.m[2][3] = a.z;
    return m;
}

// post frame keeping local z aligned with piano z (so rectangular cross-section never rotates on splay)
Mat34 postFrame(const Vec3& a, const Vec3& b) {
    Vec3 d = b - a;
    float L = length(d);
    Vec3 y = L > 1e-6f ? d * (1.0f / L) : Vec3{0, 1, 0};
    Vec3 z = {0, 0, 1};
    Vec3 x = normalize(cross(y, z));
    z = cross(x, y);
    Mat34 m{};
    m.m[0][0] = x.x; m.m[0][1] = y.x * L; m.m[0][2] = z.x; m.m[0][3] = a.x;
    m.m[1][0] = x.y; m.m[1][1] = y.y * L; m.m[1][2] = z.y; m.m[1][3] = a.y;
    m.m[2][0] = x.z; m.m[2][1] = y.z * L; m.m[2][2] = z.z; m.m[2][3] = a.z;
    return m;
}

float polyArea(const std::vector<Vec2>& P) {
    double a = 0;
    for (size_t i = 0; i < P.size(); ++i) {
        const Vec2& p = P[i];
        const Vec2& q = P[(i + 1) % P.size()];
        a += (double)p.x * q.z - (double)q.x * p.z;
    }
    return (float)(0.5 * a);
}

// keep the part of a polygon with z >= zc (above = true) or z <= zc
std::vector<Vec2> clipZ(const std::vector<Vec2>& P, float zc, bool above) {
    std::vector<Vec2> out;
    auto in = [&](const Vec2& p) { return above ? p.z >= zc : p.z <= zc; };
    for (size_t i = 0; i < P.size(); ++i) {
        const Vec2& a = P[i];
        const Vec2& b = P[(i + 1) % P.size()];
        bool ia = in(a), ib = in(b);
        if (ia) out.push_back(a);
        if (ia != ib) {
            float t = (zc - a.z) / (b.z - a.z);
            out.push_back({a.x + (b.x - a.x) * t, zc});
        }
    }
    return out;
}

// inset (d < 0) / outset (d > 0) of a closed polygon with mitred corners
std::vector<Vec2> offsetPoly(const std::vector<Vec2>& In, float d) {
    std::vector<Vec2> O;
    for (auto& p : In)
        if (O.empty() || std::hypot(p.x - O.back().x, p.z - O.back().z) > 2e-3f) O.push_back(p);
    while (O.size() > 3 && std::hypot(O.front().x - O.back().x, O.front().z - O.back().z) <= 2e-3f) O.pop_back();
    const int n = (int)O.size();
    float sgn = polyArea(O) > 0 ? 1.0f : -1.0f;
    std::vector<Vec2> en(n), R(n);
    for (int i = 0; i < n; ++i) {
        Vec2 a = O[i], b = O[(i + 1) % n];
        float dx = b.x - a.x, dz = b.z - a.z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
        en[i] = {sgn * dz / l, -sgn * dx / l};
    }
    for (int i = 0; i < n; ++i) {
        Vec2 a = en[(i + n - 1) % n], b = en[i];
        Vec2 vn = {a.x + b.x, a.z + b.z};
        float l = std::sqrt(vn.x * vn.x + vn.z * vn.z);
        if (l < 0.3f) vn = b;
        else vn = {vn.x / l, vn.z / l};
        float c = std::max(0.6f, vn.x * b.x + vn.z * b.z);
        R[i] = {O[i].x + vn.x * d / c, O[i].z + vn.z * d / c};
    }
    return R;
}

std::vector<Vec2> subdividePoly(const std::vector<Vec2>& P, float maxLen) {
    std::vector<Vec2> out;
    const size_t m = P.size();
    for (size_t i = 0; i < m; ++i) {
        Vec2 a = P[i], b = P[(i + 1) % m];
        float len = std::hypot(b.x - a.x, b.z - a.z);
        int steps = std::max(1, (int)std::ceil(len / maxLen));
        for (int s = 0; s < steps; ++s) {
            float t = (float)s / steps;
            out.push_back({a.x + (b.x - a.x) * t, a.z + (b.z - a.z) * t});
        }
    }
    return out;
}

// 2D ray (s + t*d, t > minT) intersection with closed polygon edges
float rayHitPoly(Vec2 s, Vec2 d, const std::vector<Vec2>& poly, float minT = 0.08f) {
    float best = -1.0f;
    const size_t m = poly.size();
    for (size_t i = 0; i < m; ++i) {
        Vec2 a = poly[i], b = poly[(i + 1) % m];
        Vec2 e = {b.x - a.x, b.z - a.z};
        float denom = d.x * e.z - d.z * e.x;
        if (std::fabs(denom) < 1e-6f) continue;
        Vec2 w = {a.x - s.x, a.z - s.z};
        float t = (w.x * e.z - w.z * e.x) / denom;
        float u = (w.x * d.z - w.z * d.x) / denom;
        if (t > minT && u >= -1e-4f && u <= 1.0001f)
            if (best < 0 || t < best) best = t;
    }
    return best;
}

float xMaxAtZ(const std::vector<Vec2>& poly, float z) {
    float xmax = -1e9f;
    const size_t m = poly.size();
    for (size_t i = 0; i < m; ++i) {
        Vec2 p = poly[i], q = poly[(i + 1) % m];
        if ((p.z <= z && q.z >= z) || (q.z <= z && p.z >= z)) {
            float dz = q.z - p.z;
            if (std::fabs(dz) < 1e-6f) continue;
            float t = (z - p.z) / dz;
            if (t >= 0.0f && t <= 1.0f) xmax = std::max(xmax, p.x + (q.x - p.x) * t);
        }
    }
    return xmax;
}
}  // namespace

// surface of revolution around y; prof: (x = radius, z = height), bottom to top
void Renderer3D::lathe(Mesh& m, const std::vector<Vec2>& prof, int segs) {
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    for (size_t j = 0; j + 1 < prof.size(); ++j) {
        Vec2 a = prof[j], b = prof[j + 1];
        float dr = b.x - a.x, dy = b.z - a.z, l = std::sqrt(dr * dr + dy * dy) + 1e-9f;
        float nr = dy / l, ny = -dr / l;  // outward
        uint32_t base = (uint32_t)v.size();
        for (int i = 0; i <= segs; ++i) {
            float t = 2 * kPiG * i / segs, c = std::cos(t), s = std::sin(t);
            v.push_back({{a.x * c, a.z, a.x * s}, {nr * c, ny, nr * s}});
            v.push_back({{b.x * c, b.z, b.x * s}, {nr * c, ny, nr * s}});
        }
        for (int i = 0; i < segs; ++i) {
            uint32_t q = base + 2 * i;
            uint32_t t6[6] = {q, q + 1, q + 3, q, q + 3, q + 2};
            idx.insert(idx.end(), t6, t6 + 6);
        }
    }
    buildMesh(m, v, idx);
}

// polygon (x, z) extruded between heights y0 and y1
void Renderer3D::slab(Mesh& m, const std::vector<Vec2>& poly, float y0, float y1) {
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    auto tri = triangulatePoly(poly);
    for (int s = 0; s < 2; ++s) {
        uint32_t base = (uint32_t)v.size();
        float y = s ? y1 : y0;
        for (auto& p : poly) v.push_back({{p.x, y, p.z}, {0, s ? 1.f : -1.f, 0}});
        for (auto i : tri) idx.push_back(base + i);
    }
    const int n = (int)poly.size();
    for (int i = 0; i < n; ++i) {
        Vec2 a = poly[i], b = poly[(i + 1) % n];
        float dx = b.x - a.x, dz = b.z - a.z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
        Vec3 nn = {dz / l, 0, -dx / l};
        uint32_t base = (uint32_t)v.size();
        v.push_back({{a.x, y0, a.z}, {nn.x, 0, nn.z}});
        v.push_back({{b.x, y0, b.z}, {nn.x, 0, nn.z}});
        v.push_back({{b.x, y1, b.z}, {nn.x, 0, nn.z}});
        v.push_back({{a.x, y1, a.z}, {nn.x, 0, nn.z}});
        uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
        idx.insert(idx.end(), q, q + 6);
    }
    buildMesh(m, v, idx);
}

// sweep a cross-section prof (x = outward offset, z = height) along an open path with outward normals
void Renderer3D::sweep(Mesh& m, const std::vector<Vec2>& path, const std::vector<Vec2>& nrm,
                       const std::vector<float>& miter, const std::vector<Vec2>& prof) {
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    const int np = (int)path.size(), nq = (int)prof.size();
    auto at = [&](int k, Vec2 q) {
        float d = q.x / miter[k];
        return Vec3{path[k].x + nrm[k].x * d, q.z, path[k].z + nrm[k].z * d};
    };
    for (int j = 0; j < nq; ++j) {
        Vec2 a = prof[j], b = prof[(j + 1) % nq];
        float dd = b.x - a.x, dy = b.z - a.z, l = std::sqrt(dd * dd + dy * dy) + 1e-9f;
        float nd = dy / l, ny = -dd / l;
        uint32_t base = (uint32_t)v.size();
        for (int k = 0; k < np; ++k) {
            Vec3 n3 = {nrm[k].x * nd, ny, nrm[k].z * nd};
            Vec3 pa = at(k, a), pb = at(k, b);
            v.push_back({{pa.x, pa.y, pa.z}, {n3.x, n3.y, n3.z}});
            v.push_back({{pb.x, pb.y, pb.z}, {n3.x, n3.y, n3.z}});
        }
        for (int k = 0; k + 1 < np; ++k) {
            uint32_t q = base + 2 * k;
            uint32_t t6[6] = {q, q + 1, q + 3, q, q + 3, q + 2};
            idx.insert(idx.end(), t6, t6 + 6);
        }
    }
    // end caps
    auto tri = triangulatePoly(prof);
    for (int e = 0; e < 2; ++e) {
        int k = e ? np - 1 : 0;
        Vec2 t = e ? Vec2{path[k].x - path[k - 1].x, path[k].z - path[k - 1].z}
                   : Vec2{path[1].x - path[0].x, path[1].z - path[0].z};
        float l = std::sqrt(t.x * t.x + t.z * t.z) + 1e-9f;
        Vec3 n3 = {t.x / l * (e ? 1.f : -1.f), 0, t.z / l * (e ? 1.f : -1.f)};
        uint32_t base = (uint32_t)v.size();
        for (auto& q : prof) {
            Vec3 p = at(k, q);
            v.push_back({{p.x, p.y, p.z}, {n3.x, n3.y, n3.z}});
        }
        for (auto i : tri) idx.push_back(base + i);
    }
    buildMesh(m, v, idx);
}

void Renderer3D::buildGrandMeshes() {
    const auto& O = outline_;
    const int n = (int)O.size();
    if (n < 4) return;
    float sgn = polyArea(O) > 0 ? 1.0f : -1.0f;
    std::vector<Vec2> en(n);
    for (int i = 0; i < n; ++i) {
        Vec2 a = O[i], b = O[(i + 1) % n];
        float dx = b.x - a.x, dz = b.z - a.z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
        en[i] = {sgn * dz / l, -sgn * dx / l};
    }
    // ---- rim: path = outline without the front edge (O[1] .. O[n-1], O[0])
    {
        std::vector<Vec2> path, nrm;
        std::vector<float> mit;
        for (int k = 0; k < n; ++k) {
            int i = (k + 1) % n;
            path.push_back(O[i]);
            Vec2 a = en[(i + n - 1) % n], b = en[i];
            if (k == 0) a = b;          // front corners: square to the open front
            if (k == n - 1) b = a;
            Vec2 vn = {a.x + b.x, a.z + b.z};
            float l = std::sqrt(vn.x * vn.x + vn.z * vn.z) + 1e-9f;
            vn = {vn.x / l, vn.z / l};
            nrm.push_back(vn);
            mit.push_back(std::max(0.4f, vn.x * b.x + vn.z * b.z));
        }
        const float y0 = geo::kRimBottomY, y1 = geo::kRimTopY, t = 0.05f;
        // cross-section: thick inner rim, rounded cap on top, bead molding at the bottom
        std::vector<Vec2> prof = {
            {-t, y0},          {0.0f, y0},         {0.010f, y0 + 0.006f}, {0.012f, y0 + 0.022f},
            {0.010f, y0 + 0.034f}, {0.0f, y0 + 0.040f}, {0.0f, y1 - 0.030f}, {0.005f, y1 - 0.027f},
            {0.009f, y1 - 0.019f}, {0.010f, y1 - 0.009f}, {0.007f, y1 - 0.002f}, {0.002f, y1},
            {-t - 0.004f, y1},  {-t - 0.006f, y1 - 0.006f}, {-t - 0.004f, y1 - 0.012f}, {-t, y1 - 0.014f}};
        sweep(rim_, path, nrm, mit, prof);
        // bottom panel
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        auto tri = triangulatePoly(O);
        for (auto& p : O) v.push_back({{p.x, y0 + 0.012f, p.z}, {0, -1, 0}});
        for (auto i : tri) idx.push_back(i);
        buildMesh(bottom_, v, idx);
    }
    inner_ = offsetPoly(O, -0.05f);
    // ---- soundboard
    {
        std::vector<Vtx> v;
        auto tri = triangulatePoly(inner_);
        for (auto& p : inner_) v.push_back({{p.x, geo::kSoundboardY, p.z}, {0, 1, 0}});
        buildMesh(board_, v, tri);
    }
    // ---- cast-iron plate frame: width 0.09..0.16 (wider around bass tail), rounded inner corners
    {
        std::vector<Vec2> a = subdividePoly(offsetPoly(O, -0.058f), 0.10f);
        const int m = (int)a.size();
        float sgnA = polyArea(a) > 0 ? 1.0f : -1.0f;
        float tailZ = 0.0f;
        for (auto& p : a) tailZ = std::max(tailZ, p.z);
        std::vector<Vec2> enA(m), b(m);
        for (int i = 0; i < m; ++i) {
            Vec2 p = a[i], q = a[(i + 1) % m];
            float dx = q.x - p.x, dz = q.z - p.z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
            enA[i] = {sgnA * dz / l, -sgnA * dx / l};
        }
        for (int i = 0; i < m; ++i) {
            Vec2 ea = enA[(i + m - 1) % m], eb = enA[i];
            Vec2 vn = {ea.x + eb.x, ea.z + eb.z};
            float l = std::sqrt(vn.x * vn.x + vn.z * vn.z);
            vn = l < 0.3f ? eb : Vec2{vn.x / l, vn.z / l};
            float c = std::max(0.6f, vn.x * eb.x + vn.z * eb.z);
            float tailRamp = std::clamp((a[i].z - 0.9f) / std::max(0.5f, tailZ - 0.9f), 0.0f, 1.0f);
            float bassBias = std::clamp((0.25f - a[i].x) / 0.90f, 0.0f, 1.0f);
            float w = 0.09f + 0.07f * tailRamp * (0.35f + 0.65f * bassBias);
            float d = std::min(w / c, 0.20f);
            b[i] = {a[i].x - vn.x * d, a[i].z - vn.z * d};
        }
        // smooth inner boundary to round interior corners
        for (int pass = 0; pass < 6; ++pass) {
            std::vector<Vec2> tmp(m);
            for (int i = 0; i < m; ++i) {
                const Vec2& p = b[(i + m - 1) % m];
                const Vec2& q = b[i];
                const Vec2& r = b[(i + 1) % m];
                tmp[i] = {0.25f * p.x + 0.5f * q.x + 0.25f * r.x,
                          0.25f * p.z + 0.5f * q.z + 0.25f * r.z};
            }
            b.swap(tmp);
        }
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        const float yb = geo::kStringY - 0.012f, yt = geo::kStringY - 0.002f;
        auto quad = [&](Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, Vec3 nn) {
            uint32_t base = (uint32_t)v.size();
            for (Vec3 p : {p0, p1, p2, p3}) v.push_back({{p.x, p.y, p.z}, {nn.x, nn.y, nn.z}});
            uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
            idx.insert(idx.end(), q, q + 6);
        };
        for (int i = 0; i < m; ++i) {
            int j = (i + 1) % m;
            // top and bottom faces
            quad({a[i].x, yt, a[i].z}, {a[j].x, yt, a[j].z}, {b[j].x, yt, b[j].z}, {b[i].x, yt, b[i].z}, {0, 1, 0});
            quad({a[j].x, yb, a[j].z}, {a[i].x, yb, a[i].z}, {b[i].x, yb, b[i].z}, {b[j].x, yb, b[j].z}, {0, -1, 0});
            // inner vertical wall
            float dx = b[j].x - b[i].x, dz = b[j].z - b[i].z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
            quad({b[i].x, yb, b[i].z}, {b[j].x, yb, b[j].z}, {b[j].x, yt, b[j].z}, {b[i].x, yt, b[i].z}, {-dz / l, 0, dx / l});
            // outer vertical wall
            float ox = a[j].x - a[i].x, oz = a[j].z - a[i].z, ol = std::sqrt(ox * ox + oz * oz) + 1e-9f;
            quad({a[j].x, yb, a[j].z}, {a[i].x, yb, a[i].z}, {a[i].x, yt, a[i].z}, {a[j].x, yt, a[j].z}, {oz / ol, 0, -ox / ol});
        }
        buildMesh(plate_, v, idx);
    }
    // ---- lid (relative to the hinge line x = kLeftX): main part and the front flap (hinged at kFlapZ)
    {
        auto lidMesh = [&](Mesh& mesh, const std::vector<Vec2>& poly) {
            std::vector<Vec2> rel;
            for (auto& p : poly) rel.push_back({p.x - geo::kLeftX, p.z});
            if (polyArea(rel) < 0) std::reverse(rel.begin(), rel.end());
            slab(mesh, rel, 0.0f, kLidTh);
        };
        lidMesh(lid_, clipZ(O, kFlapZ, true));
        lidMesh(lidFlap_, clipZ(O, kFlapZ, false));
    }
    // ---- square tapered leg (0.115 square at y=0.60 -> 0.075 square at y=0.13)
    {
        const float hb = 0.075f * 0.5f, ht = 0.115f * 0.5f;
        const float y0 = 0.130f, y1 = 0.600f;
        const float slope = (ht - hb) / (y1 - y0);
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        auto face = [&](Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, Vec3 nn) {
            nn = normalize(nn);
            uint32_t base = (uint32_t)v.size();
            for (Vec3 p : {p0, p1, p2, p3}) v.push_back({{p.x, p.y, p.z}, {nn.x, nn.y, nn.z}});
            uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
            idx.insert(idx.end(), q, q + 6);
        };
        face({hb, y0, -hb}, {hb, y0, hb}, {ht, y1, ht}, {ht, y1, -ht}, {1, -slope, 0});
        face({-hb, y0, hb}, {-hb, y0, -hb}, {-ht, y1, -ht}, {-ht, y1, ht}, {-1, -slope, 0});
        face({-hb, y0, hb}, {hb, y0, hb}, {ht, y1, ht}, {-ht, y1, ht}, {0, -slope, 1});
        face({hb, y0, -hb}, {-hb, y0, -hb}, {-ht, y1, -ht}, {ht, y1, -ht}, {0, -slope, -1});
        face({-ht, y1, -ht}, {ht, y1, -ht}, {ht, y1, ht}, {-ht, y1, ht}, {0, 1, 0});
        face({-hb, y0, hb}, {hb, y0, hb}, {hb, y0, -hb}, {-hb, y0, -hb}, {0, -1, 0});
        buildMesh(leg_, v, idx);
    }
    // ---- brass caster wheel (diameter 0.10, thickness 0.022, axle along local y)
    lathe(ferrule_, {{0.0f, -0.011f}, {0.048f, -0.011f}, {0.050f, -0.009f},
                     {0.050f, 0.009f}, {0.048f, 0.011f}, {0.0f, 0.011f}}, 24);
    // ---- square lyre post (0.035 x 0.030, unit height 0..1)
    slab(lyrePost_, {{-0.0175f, -0.015f}, {0.0175f, -0.015f}, {0.0175f, 0.015f}, {-0.0175f, 0.015f}}, 0.0f, 1.0f);
    // ---- lid prop stick (unit height): tapered, ferrule top
    lathe(prop_, {{0.0f, 0.0f}, {0.012f, 0.0f}, {0.011f, 0.10f}, {0.0085f, 0.92f}, {0.010f, 0.95f},
                  {0.010f, 1.0f}, {0.0f, 1.0f}}, 12);
    // ---- bench leg (unit height): tapered with a collar
    lathe(benchLeg_, {{0.0f, 0.0f}, {0.016f, 0.0f}, {0.019f, 0.55f}, {0.026f, 0.60f}, {0.022f, 0.66f},
                      {0.030f, 0.95f}, {0.030f, 1.0f}, {0.0f, 1.0f}}, 16);
    // ---- pedal (top view, toe toward -z, pivot at z = 0)
    slab(pedal_, {{-0.009f, 0.0f}, {-0.010f, -0.06f}, {-0.016f, -0.10f}, {-0.017f, -0.125f}, {-0.012f, -0.140f},
                  {0.0f, -0.145f}, {0.012f, -0.140f}, {0.017f, -0.125f}, {0.016f, -0.10f}, {0.010f, -0.06f},
                  {0.009f, 0.0f}},
         -0.005f, 0.005f);
    // ---- continuous rim arm (profile z-y, extruded along x): S-curve drop from kRimTopY at z=0.02 to y=0.80 at z=-0.165
    {
        std::vector<Vec2> armProf;
        armProf.push_back({-0.165f, 0.620f});
        armProf.push_back({0.020f, 0.620f});
        armProf.push_back({0.020f, geo::kRimTopY});
        const int segs = 20;
        for (int i = 1; i <= segs; ++i) {
            float t = (float)i / segs;
            float s = t * t * (3.0f - 2.0f * t);
            float z = 0.020f + (-0.165f - 0.020f) * t;
            float y = geo::kRimTopY + (0.800f - geo::kRimTopY) * s;
            armProf.push_back({z, y});
        }
        extrudeProfile(cheek_, armProf);
    }
    // ---- fallboard (open, folded back against the nameboard): curved front
    extrudeProfile(fallboard_, {{-0.004f, 0.742f}, {0.036f, 0.742f}, {0.040f, 0.812f}, {0.026f, 0.826f},
                                {0.006f, 0.826f}, {-0.008f, 0.805f}, {-0.012f, 0.775f}});
    // force bridge rebuild on next drawGrandCase()
    bridgeStrike_ = -1.0f;
    bridgeType_ = -1;
}

void Renderer3D::drawGrandCase(const Mat34& PW, const Params& P, const VisualFrame* F, const SceneInput& in) {
    auto box = [&](Vec3 c, Vec3 s, float r, float g, float b, float gl) {
        add(cube_, PW * Mat34::translate(c.x, c.y, c.z) * Mat34::scale(s.x, s.y, s.z), r, g, b, gl);
    };
    // finishes
    const float eb = 0.012f, ebG = 0.92f;                       // polished ebony
    const float brR = 0.80f, brG = 0.62f, brB = 0.30f;          // brass
    const float goR = 0.74f, goG = 0.60f, goB = 0.30f;          // gold lacquered cast iron
    const auto& O = outline_;
    const HammerParams& hp = P.ham;
    const int bk = bassKeys(hp.pianoType);

    add(rim_, PW, eb, eb, eb + 0.004f, ebG);
    add(bottom_, PW, 0.05f, 0.04f, 0.03f, 0.1f);
    add(board_, PW, 0.80f, 0.62f, 0.38f, 0.25f);

    // ---- continuous bass and long bridges (rebuilt when strikePos or pianoType changes)
    if (bridgeStrike_ != hp.strikePos || bridgeType_ != hp.pianoType) {
        auto buildBridge = [&](Mesh& mesh, int k0, int k1, float width, float topY, float ext) {
            std::vector<Vec2> pts;
            for (int k = k0; k <= k1; ++k) pts.push_back({stringXAt(k, 1.0f, hp), bridgeZ(k, hp)});
            if (pts.size() < 2) return;
            auto extendEnd = [](const Vec2& p, const Vec2& prev, float d) {
                float dx = p.x - prev.x, dz = p.z - prev.z;
                float l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
                return Vec2{p.x + dx / l * d, p.z + dz / l * d};
            };
            Vec2 pFront = extendEnd(pts.front(), pts[1], ext);
            Vec2 pBack = extendEnd(pts.back(), pts[pts.size() - 2], ext);
            pts.insert(pts.begin(), pFront);
            pts.push_back(pBack);
            std::vector<Vec2> path;
            for (auto& p : pts)
                if (path.empty() || std::hypot(p.x - path.back().x, p.z - path.back().z) > 1e-4f)
                    path.push_back(p);
            if (path.size() < 2) return;
            const int m = (int)path.size();
            std::vector<Vec2> en(m - 1), nrm(m);
            std::vector<float> mit(m, 1.0f);
            for (int i = 0; i + 1 < m; ++i) {
                float dx = path[i + 1].x - path[i].x, dz = path[i + 1].z - path[i].z;
                float l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
                en[i] = {dz / l, -dx / l};
            }
            for (int i = 0; i < m; ++i) {
                Vec2 a = (i == 0) ? en[0] : en[i - 1];
                Vec2 b = (i == m - 1) ? en[m - 2] : en[i];
                Vec2 vn = {a.x + b.x, a.z + b.z};
                float l = std::sqrt(vn.x * vn.x + vn.z * vn.z);
                vn = l > 1e-4f ? Vec2{vn.x / l, vn.z / l} : b;
                nrm[i] = vn;
                mit[i] = std::max(0.5f, vn.x * b.x + vn.z * b.z);
            }
            const float hw = width * 0.5f;
            std::vector<Vec2> prof = {{-hw, geo::kSoundboardY}, {hw, geo::kSoundboardY}, {hw, topY}, {-hw, topY}};
            sweep(mesh, path, nrm, mit, prof);
        };
        buildBridge(bassBridge_, 0, bk - 1, 0.034f, geo::kStringY + 0.022f, 0.030f);
        buildBridge(longBridge_, bk, kNumKeys - 1, 0.030f, geo::kStringY, 0.018f);
        bridgeStrike_ = hp.strikePos;
        bridgeType_ = hp.pianoType;
    }
    add(bassBridge_, PW, 0.42f, 0.27f, 0.14f, 0.25f);
    add(longBridge_, PW, 0.42f, 0.27f, 0.14f, 0.25f);
    // bridge pins (one per string on top of the bridge)
    for (int k = 0; k < kNumKeys; ++k) {
        int ns = stringsForKey(k, P.str.stringsMode, hp.pianoType);
        float topY = geo::kStringY + (k < bk ? 0.022f : 0.0f);
        float bx = stringXAt(k, 1.0f, hp), bz = bridgeZ(k, hp);
        for (int s = 0; s < ns; ++s) {
            float off = (s - (ns - 1) * 0.5f) * 0.0019f;
            add(cyl_, PW * cylBetween({bx + off, topY, bz}, {bx + off, topY + 0.004f, bz}, 0.001f),
                0.76f, 0.76f, 0.78f, 0.85f);
        }
    }

    // ---- cast-iron plate: frame, pinblock web, agraffes, capo bar, 5 struts, tuning pins + short strings
    add(plate_, PW, goR, goG, goB, 0.55f);
    // pinblock web: z = 0.04..0.20, thickness 0.012, top at kStringY + 0.030
    box({0.0f, geo::kStringY + 0.024f, 0.12f}, {1.432f, 0.012f, 0.16f}, goR, goG, goB, 0.55f);

    // agraffes (k = 0..50)
    for (int k = 0; k <= 50; ++k) {
        float ax = stringXAt(k, 0.0f, hp), az = agraffeZ(k, hp);
        add(cyl_, PW * cylBetween({ax, geo::kStringY - 0.010f, az}, {ax, geo::kStringY + 0.008f, az}, 0.004f),
            brR, brG, brB, 0.85f);
    }
    // capo d'astro bar (k = 51..87), resting on top of the strings, thickness 0.018
    {
        const float capoY = geo::kStringY + 0.009f;
        Vec3 prev{};
        for (int k = 51; k < kNumKeys; ++k) {
            Vec3 p = {stringXAt(k, 0.0f, hp), capoY, agraffeZ(k, hp)};
            if (k > 51) add(cyl_, PW * cylBetween(prev, p, 0.009f), goR, goG, goB, 0.65f);
            prev = p;
        }
        // anchor the treble end into the side rim of the plate
        add(cyl_, PW * cylBetween(prev, {0.712f, capoY, prev.z}, 0.009f), goR, goG, goB, 0.65f);
    }
    // 5 struts between key pairs 7|8, 19|20, 41|42, 57|58, 71|72
    {
        std::vector<Vec2> strutPoly = offsetPoly(O, -0.075f);
        struct StrutSpec { int kL, kR; bool followBass, clampSlope; float xBias, baseLift; };
        const StrutSpec specs[5] = {
            {7, 8, false, false, 0.0f, 0.022f},     // inside bass fan
            {19, 20, true, false, 0.018f, 0.022f},  // treble flank of overstrung bass fan
            {41, 42, false, false, 0.0f, 0.0f},     // tenor/mid-treble
            {57, 58, false, false, 0.0f, 0.0f},     // treble
            {71, 72, false, true, 0.0f, 0.0f},      // high treble
        };
        const float strutW = 0.022f, strutH = 0.035f;
        for (const auto& sp : specs) {
            Vec2 p0, p1;
            if (sp.followBass) {
                p0 = {stringXAt(sp.kL, 0.0f, hp) + sp.xBias, agraffeZ(sp.kL, hp)};
                p1 = {stringXAt(sp.kL, 1.0f, hp) + sp.xBias, bridgeZ(sp.kL, hp)};
            } else {
                p0 = {0.5f * (stringXAt(sp.kL, 0.0f, hp) + stringXAt(sp.kR, 0.0f, hp)) + sp.xBias,
                      0.5f * (agraffeZ(sp.kL, hp) + agraffeZ(sp.kR, hp))};
                p1 = {0.5f * (stringXAt(sp.kL, 1.0f, hp) + stringXAt(sp.kR, 1.0f, hp)) + sp.xBias,
                      0.5f * (bridgeZ(sp.kL, hp) + bridgeZ(sp.kR, hp))};
            }
            float dx = p1.x - p0.x, dz = p1.z - p0.z;
            if (sp.clampSlope && dz > 1e-4f) {
                float sl = std::clamp(dx / dz, -0.25f, 0.25f);
                dx = sl * dz;
            }
            float l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
            Vec2 dir = {dx / l, dz / l};
            const float zStart = 0.18f;
            float tStart = (zStart - p0.z) / std::max(1e-4f, dir.z);
            Vec2 s = {std::clamp(p0.x + dir.x * tStart, -0.70f, 0.70f), zStart};
            float tEnd = rayHitPoly(s, dir, strutPoly, 0.10f);
            if (tEnd < 0.0f) tEnd = 0.6f;
            Vec2 e = {s.x + dir.x * tEnd, s.z + dir.z * tEnd};
            float cy = geo::kStringY + sp.baseLift + 0.020f + strutH * 0.5f;
            add(cube_, PW * beamBetween({s.x, cy, s.z}, {e.x, cy, e.z}, strutW, strutH), goR, goG, goB, 0.55f);
            // tail anchor foot down onto the plate rim
            add(cube_, PW * Mat34::translate(e.x, (cy + geo::kStringY) * 0.5f, e.z) *
                Mat34::scale(strutW, cy - geo::kStringY, strutW), goR, goG, goB, 0.55f);
        }
    }
    // tuning pins (3 staggered rows in z = 0.06..0.16 along string extension) + short back-scale strings
    for (int k = 0; k < kNumKeys; ++k) {
        int ns = stringsForKey(k, P.str.stringsMode, hp.pianoType);
        Vec2 p0 = {stringXAt(k, 0.0f, hp), agraffeZ(k, hp)};
        Vec2 p1 = {stringXAt(k, 1.0f, hp), bridgeZ(k, hp)};
        float dz = p0.z - p1.z;
        float slope = std::fabs(dz) > 1e-4f ? std::clamp((p0.x - p1.x) / dz, -0.20f, 0.20f) : 0.0f;
        bool wound = k < bk;
        float sr = wound ? 0.75f : 0.78f, sg = wound ? 0.48f : 0.78f, sb = wound ? 0.26f : 0.80f;
        for (int s = 0; s < ns; ++s) {
            float off = (s - (ns - 1) * 0.5f) * 0.0019f;
            int row = (ns == 3) ? s : ((k + s) % 3);
            float zPin = 0.065f + row * 0.045f;
            float xStart = p0.x + off;
            float xPin = std::clamp(xStart + slope * (zPin - p0.z), -0.708f, 0.708f);
            float pinBaseY = geo::kStringY + 0.030f;
            add(cyl_, PW * cylBetween({xPin, pinBaseY, zPin}, {xPin, pinBaseY + 0.024f, zPin}, 0.0035f),
                0.70f, 0.70f, 0.74f, 0.85f);
            add(cyl_, PW * cylBetween({xStart, geo::kStringY, p0.z}, {xPin, pinBaseY + 0.010f, zPin}, 0.0006f),
                sr, sg, sb, 0.75f);
        }
    }

    // ---- lid: hinges on the straight bass side, front flap (kFlapZ = 0.52), prop stick
    const float a = P.room.lidAngleDeg * kPiG / 180.0f;
    float tailZ = 0.0f, bassStraightZ = kFlapZ + 1.0f;
    for (auto& p : O) {
        tailZ = std::max(tailZ, p.z);
        if (p.x < geo::kLeftX + 0.02f) bassStraightZ = std::max(bassStraightZ, p.z);
    }
    if (in.showLid) {
        const bool open = a > 0.05f;
        Mat34 L = PW * Mat34::translate(geo::kLeftX, geo::kRimTopY, 0) * Mat34::rotZ(a);
        add(lid_, L, eb, eb, eb + 0.004f, ebG);
        // when open the flap is folded back onto the lid (rotated 180 deg about its hinge)
        Mat34 fold = open ? Mat34::translate(0, kLidTh, kFlapZ) * Mat34::rotX(kPiG) * Mat34::translate(0, -kLidTh, -kFlapZ)
                          : Mat34::identity();
        add(lidFlap_, L * fold, eb, eb, eb + 0.004f, ebG);
        // flap piano hinge and the three lid hinges along the straight bass edge of the main lid
        add(cube_, L * Mat34::translate(0.768f, open ? kLidTh * 2 + 0.001f : kLidTh + 0.001f, kFlapZ) * Mat34::scale(1.48f, 0.002f, 0.012f),
            brR, brG, brB, 0.8f);
        const float hz0 = kFlapZ + 0.12f, hz1 = std::max(hz0 + 0.4f, bassStraightZ - 0.14f);
        for (float f : {0.0f, 0.5f, 1.0f}) {
            float z = hz0 + f * (hz1 - hz0);
            add(cube_, PW * Mat34::translate(geo::kLeftX - 0.004f, geo::kRimTopY + 0.004f, z) * Mat34::scale(0.012f, 0.02f, 0.07f),
                brR, brG, brB, 0.8f);
        }
        // prop stick: anchored inside the treble rim, stops cleanly beneath the lid underside
        if (open) {
            const float zProp = std::clamp(kFlapZ + 0.43f, kFlapZ + 0.25f, tailZ - 0.60f);
            float xRimInner = xMaxAtZ(inner_, zProp);
            float xLidMax = xMaxAtZ(O, zProp);
            if (xRimInner > geo::kLeftX + 0.3f && xLidMax > geo::kLeftX + 0.3f) {
                Vec3 base = {xRimInner - 0.022f, geo::kRimTopY, zProp};
                float xCup = std::min(xLidMax - 0.08f, base.x - 0.02f);
                float u = std::max(0.15f, xCup - geo::kLeftX);
                Vec3 top = {geo::kLeftX + u * std::cos(a), geo::kRimTopY + u * std::sin(a), zProp};
                Vec3 lidN = lidNormalLocal(a);
                Vec3 d = top - base;
                float len = length(d);
                Vec3 ax = len > 1e-5f ? d * (1.0f / len) : Vec3{0, 1, 0};
                Vec3 perp = {ax.y, -ax.x, 0.0f};
                // offset below the underside plane so even the ferrule rim never pokes through
                top = top + lidN * (0.002f + 0.010f * std::fabs(dot(perp, lidN)));
                if (top.y > base.y + 0.04f) {
                    add(prop_, PW * alongY(base, top), eb, eb, eb, 0.85f);
                    add(cube_, PW * Mat34::translate(base.x, base.y - 0.006f, base.z) * Mat34::scale(0.05f, 0.014f, 0.04f), eb, eb, eb, 0.85f);
                }
            }
        }
        // music desk on its rails (0.98 x 0.26, z=0.34, tilted back 20 deg, clears hammers at z=0.47 and flap at z=0.52)
        if (open) {
            const float deskTilt = 20.0f * kPiG / 180.0f;
            Mat34 D = PW * Mat34::translate(0, geo::kRimTopY + 0.012f, 0.34f) * Mat34::rotX(deskTilt);
            add(cube_, D * Mat34::translate(0, 0.130f, 0) * Mat34::scale(0.98f, 0.26f, 0.016f), eb, eb, eb, ebG);
            add(cube_, D * Mat34::translate(0, 0.008f, -0.032f) * Mat34::scale(0.98f, 0.012f, 0.06f), eb, eb, eb, ebG);
            for (float sx : {-0.40f, 0.40f})
                add(cube_, PW * Mat34::translate(sx, geo::kRimTopY + 0.006f, 0.34f) * Mat34::scale(0.02f, 0.012f, 0.16f), eb, eb, eb, 0.7f);
        }
    }

    // ---- legs: square tapered shaft (0.115 -> 0.075), square capital (0.135 x 0.05), large twin brass casters
    const Vec2 tailLeg = {-0.32f, tailZ - 0.42f};
    for (Vec2 lp : {Vec2{0.60f, 0.20f}, Vec2{-0.60f, 0.20f}, tailLeg}) {
        Mat34 T = PW * Mat34::translate(lp.x, 0, lp.z);
        add(leg_, T, eb, eb, eb + 0.004f, ebG);
        add(cube_, T * Mat34::translate(0, 0.575f, 0) * Mat34::scale(0.135f, 0.050f, 0.135f), eb, eb, eb + 0.004f, ebG);
        // brass caster socket, swivel neck, fork and twin wheels (d=0.10, t=0.022, gap=0.030)
        const float wheelZ = 0.012f;
        add(cube_, T * Mat34::translate(0, 0.122f, 0) * Mat34::scale(0.082f, 0.028f, 0.082f), brR * 0.9f, brG * 0.9f, brB * 0.9f, 0.8f);
        add(cyl_, T * cylBetween({0, 0.095f, 0}, {0, 0.115f, 0}, 0.024f), brR * 0.9f, brG * 0.9f, brB * 0.9f, 0.8f);
        add(cube_, T * Mat34::translate(0, 0.098f, wheelZ * 0.5f) * Mat34::scale(0.086f, 0.016f, 0.046f), brR * 0.85f, brG * 0.85f, brB * 0.85f, 0.8f);
        for (float ex : {-0.041f, 0.041f})
            add(cube_, T * Mat34::translate(ex, 0.072f, wheelZ) * Mat34::scale(0.008f, 0.056f, 0.028f), brR * 0.85f, brG * 0.85f, brB * 0.85f, 0.8f);
        add(cyl_, T * cylBetween({-0.042f, 0.050f, wheelZ}, {0.042f, 0.050f, wheelZ}, 0.009f), brR * 0.75f, brG * 0.75f, brB * 0.75f, 0.75f);
        for (float dx : {-0.026f, 0.026f})
            add(ferrule_, T * Mat34::translate(dx, 0.050f, wheelZ) * Mat34::rotZ(kPiG * 0.5f), brR, brG, brB, 0.85f);
    }

    // ---- lyre: pedal box (0.27 x 0.075 x 0.11), splayed square posts, mounting plate, 2 back braces, pedals
    const float lyreZ = 0.17f;
    box({0, 0.0695f, lyreZ}, {0.27f, 0.075f, 0.11f}, eb, eb, eb + 0.004f, ebG);
    box({0, geo::kRimBottomY - 0.012f, lyreZ}, {0.26f, 0.024f, 0.095f}, eb, eb, eb + 0.004f, ebG);
    for (float s : {-1.0f, 1.0f}) {
        add(lyrePost_, PW * postFrame({s * 0.105f, 0.107f, lyreZ}, {s * 0.080f, geo::kRimBottomY - 0.022f, lyreZ}),
            eb, eb, eb + 0.004f, ebG);
        add(cyl_, PW * cylBetween({s * 0.095f, 0.090f, lyreZ + 0.050f}, {s * 0.115f, geo::kRimBottomY, lyreZ + 0.62f}, 0.010f),
            eb, eb, eb, 0.8f);
    }
    for (int i = 0; i < 3; ++i) {
        float rx = -0.055f + 0.055f * i;
        add(cyl_, PW * cylBetween({rx, 0.107f, lyreZ}, {rx, geo::kRimBottomY - 0.022f, lyreZ}, 0.003f), brR, brG, brB, 0.85f);
    }
    {
        float pv[3] = {F ? F->soft : 0, F ? F->sost : 0, F ? F->sustain : 0};
        for (int i = 0; i < 3; ++i) {
            float ang = -0.10f * pv[i];
            Mat34 m = PW * Mat34::translate(-0.075f + 0.075f * i, 0.062f, lyreZ - 0.050f) * Mat34::rotX(ang);
            add(pedal_, m, brR, brG, brB, 0.9f);
        }
    }

    // ---- keybed, keyslip, continuous side arms (thickness 0.0825), key blocks, fallboard / nameboard
    const float innerW = (geo::kCaseHalfW - kArmTh) * 2.0f;  // 1.371 m between the arms
    box({0, 0.665f, -0.075f}, {innerW, 0.07f, 0.16f}, eb, eb, eb + 0.004f, ebG);
    box({0, 0.708f, -0.156f}, {innerW, 0.036f, 0.010f}, eb, eb, eb + 0.004f, ebG);
    for (float sx : {-1.0f, 1.0f}) {
        float armCx = sx * (geo::kCaseHalfW - kArmTh * 0.5f);
        add(cheek_, PW * Mat34::translate(armCx, 0, 0) * Mat34::scale(kArmTh, 1, 1), eb, eb, eb + 0.004f, ebG);
        // key block filling between keyboard edge (+-0.615) and inner face of the arm (+-0.6855), top y = 0.755
        float kbW = (geo::kCaseHalfW - kArmTh) - 0.615f;
        float kbCx = sx * (0.615f + kbW * 0.5f);
        box({kbCx, 0.7275f, -0.069f}, {kbW, 0.055f, 0.178f}, eb, eb, eb + 0.004f, ebG);
    }
    add(fallboard_, PW * Mat34::scale(innerW, 1, 1), eb, eb, eb + 0.004f, ebG);

    // ---- bench: padded top, apron, turned legs, height knobs
    {
        const float bz = -0.62f;
        box({0, 0.515f, bz}, {0.78f, 0.055f, 0.36f}, 0.03f, 0.03f, 0.03f, 0.35f);
        box({0, 0.475f, bz}, {0.72f, 0.04f, 0.30f}, eb, eb, eb + 0.004f, ebG);
        for (float sx : {-0.32f, 0.32f})
            for (float sz : {-0.13f, 0.13f}) add(benchLeg_, PW * alongY({sx, 0, bz + sz}, {sx, 0.455f, bz + sz}), eb, eb, eb, ebG);
        for (float sx : {-0.375f, 0.375f})
            add(cyl_, PW * cylBetween({sx, 0.475f, bz}, {sx + (sx > 0 ? 0.03f : -0.03f), 0.475f, bz}, 0.022f), eb, eb, eb, ebG);
    }
}
