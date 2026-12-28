// Grand piano casework: rim with moldings, two-part lid with hinges and prop stick, turned legs with brass
// ferrules and casters, lyre with turned posts and brace, shaped pedals, cast-iron plate ring with tuning
// pins, cheek blocks, fallboard, music desk and bench. Proportions follow published grand-piano specs:
// key top ~0.73 m, case body ~0.40 m (rim 0.60 .. 1.00 m), closed height ~1.0 m, width ~1.5 m.
#include <algorithm>
#include <cmath>

#include "renderer3d.h"

using namespace phy;

namespace {
constexpr float kPiG = 3.14159265f;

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
    // drop near-duplicate points (zero-length edges have no direction)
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
        if (l < 0.3f) vn = b;  // hairpin: no meaningful bisector
        else vn = {vn.x / l, vn.z / l};
        float c = std::max(0.6f, vn.x * b.x + vn.z * b.z);  // miter at most 1.67 d
        R[i] = {O[i].x + vn.x * d / c, O[i].z + vn.z * d / c};
    }
    return R;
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
    // end caps (the rim ends at the cheeks beside the keyboard)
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
    // ---- cast-iron plate: a frame following the inner rim (the soundboard shows through its opening)
    {
        std::vector<Vec2> a = offsetPoly(O, -0.058f), b = offsetPoly(O, -0.135f);
        if (a.size() != b.size()) b = offsetPoly(a, -0.077f);
        std::vector<Vtx> v;
        std::vector<uint32_t> idx;
        const float yb = geo::kStringY - 0.005f, yt = geo::kStringY + 0.012f;
        const int m = (int)a.size();
        for (int i = 0; i < m; ++i) {
            int j = (i + 1) % m;
            auto quad = [&](Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, Vec3 nn) {
                uint32_t base = (uint32_t)v.size();
                for (Vec3 p : {p0, p1, p2, p3}) v.push_back({{p.x, p.y, p.z}, {nn.x, nn.y, nn.z}});
                uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
                idx.insert(idx.end(), q, q + 6);
            };
            quad({a[i].x, yt, a[i].z}, {a[j].x, yt, a[j].z}, {b[j].x, yt, b[j].z}, {b[i].x, yt, b[i].z}, {0, 1, 0});
            float dx = b[j].x - b[i].x, dz = b[j].z - b[i].z, l = std::sqrt(dx * dx + dz * dz) + 1e-9f;
            quad({b[i].x, yb, b[i].z}, {b[j].x, yb, b[j].z}, {b[j].x, yt, b[j].z}, {b[i].x, yt, b[i].z}, {dz / l, 0, -dx / l});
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
    // ---- turned parts (built once, cheap)
    // leg: tapered, collar and capital under the case; brass ferrule and caster below
    lathe(leg_, {{0.0f, 0.120f}, {0.033f, 0.120f}, {0.036f, 0.140f}, {0.046f, 0.400f}, {0.050f, 0.440f},
                 {0.062f, 0.452f}, {0.062f, 0.472f}, {0.053f, 0.486f}, {0.057f, 0.525f}, {0.069f, 0.548f},
                 {0.073f, 0.580f}, {0.066f, 0.600f}, {0.0f, 0.600f}}, 24);
    lathe(ferrule_, {{0.0f, 0.068f}, {0.037f, 0.068f}, {0.040f, 0.080f}, {0.040f, 0.108f}, {0.034f, 0.124f},
                     {0.0f, 0.124f}}, 24);
    // lyre post (unit height): slim column with a bulb and rings
    lathe(lyrePost_, {{0.0f, 0.0f}, {0.022f, 0.0f}, {0.022f, 0.05f}, {0.015f, 0.08f}, {0.016f, 0.30f},
                      {0.024f, 0.42f}, {0.016f, 0.55f}, {0.014f, 0.86f}, {0.021f, 0.90f}, {0.021f, 0.96f},
                      {0.026f, 1.0f}, {0.0f, 1.0f}}, 16);
    // lid prop stick (unit height): tapered, ferrule top
    lathe(prop_, {{0.0f, 0.0f}, {0.012f, 0.0f}, {0.011f, 0.10f}, {0.0085f, 0.92f}, {0.010f, 0.95f},
                  {0.010f, 1.0f}, {0.0f, 1.0f}}, 12);
    // bench leg (unit height): tapered with a collar
    lathe(benchLeg_, {{0.0f, 0.0f}, {0.016f, 0.0f}, {0.019f, 0.55f}, {0.026f, 0.60f}, {0.022f, 0.66f},
                      {0.030f, 0.95f}, {0.030f, 1.0f}, {0.0f, 1.0f}}, 16);
    // pedal (top view, toe toward -z, pivot at z = 0)
    slab(pedal_, {{-0.009f, 0.0f}, {-0.010f, -0.06f}, {-0.016f, -0.10f}, {-0.017f, -0.125f}, {-0.012f, -0.140f},
                  {0.0f, -0.145f}, {0.012f, -0.140f}, {0.017f, -0.125f}, {0.016f, -0.10f}, {0.010f, -0.06f},
                  {0.009f, 0.0f}},
         -0.005f, 0.005f);
    // cheek block (profile z-y, extruded along x): rounded front
    extrudeProfile(cheek_, {{-0.175f, 0.630f}, {0.020f, 0.630f}, {0.020f, 0.805f}, {-0.075f, 0.805f},
                            {-0.120f, 0.797f}, {-0.152f, 0.778f}, {-0.170f, 0.752f}, {-0.176f, 0.720f}});
    // fallboard (open, folded back against the nameboard): curved front
    extrudeProfile(fallboard_, {{-0.004f, 0.742f}, {0.036f, 0.742f}, {0.040f, 0.812f}, {0.026f, 0.826f},
                                {0.006f, 0.826f}, {-0.008f, 0.805f}, {-0.012f, 0.775f}});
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

    add(rim_, PW, eb, eb, eb + 0.004f, ebG);
    add(bottom_, PW, 0.05f, 0.04f, 0.03f, 0.1f);
    add(board_, PW, 0.80f, 0.62f, 0.38f, 0.25f);
    // ribs under the soundboard are hidden; bridge on top
    for (int k = 0; k < kNumKeys; k += 2)
        box({stringX(k), (geo::kSoundboardY + geo::kStringY) * 0.5f, bridgeZ(k, P.ham)},
            {0.024f, geo::kStringY - geo::kSoundboardY, 0.028f}, 0.42f, 0.27f, 0.14f, 0.25f);

    // ---- plate: frame, struts, pin-block bar, tuning pins
    add(plate_, PW, goR, goG, goB, 0.55f);
    for (int i = 0; i < 4; ++i) {
        float x0 = -0.52f + i * 0.32f;
        Vec3 a = {x0, geo::kStringY + 0.03f, 0.08f};
        float zb = bridgeZ(std::clamp((int)((x0 + 0.68f) / 1.36f * 87), 0, 87), P.ham);
        Vec3 b = {x0 - 0.08f, geo::kStringY + 0.03f, std::max(0.4f, zb - 0.05f)};
        add(cube_, PW * cylBetween(a, b, 0.012f) , goR, goG, goB, 0.55f);
    }
    box({0, geo::kStringY + 0.015f, 0.055f}, {1.42f, 0.04f, 0.10f}, goR, goG, goB, 0.55f);
    for (int k = 0; k < kNumKeys; ++k) {
        int ns = stringsForKey(k, P.str.stringsMode, P.ham.pianoType);
        float za = agraffeZ(k, P.ham);
        for (int s = 0; s < ns; ++s) {
            float x = stringX(k) + (s - 0.5f * (ns - 1)) * 0.0045f;
            float z = std::min(za - 0.025f, 0.085f) - (s % 2) * 0.014f;
            add(cyl_, PW * cylBetween({x, geo::kStringY + 0.035f, z}, {x, geo::kStringY + 0.07f, z}, 0.0035f),
                0.70f, 0.70f, 0.72f, 0.8f);
        }
    }

    // ---- lid: hinges on the straight side, front flap, prop stick
    const float a = P.room.lidAngleDeg * kPiG / 180.0f;
    float tailZ = 0;
    for (auto& p : O) tailZ = std::max(tailZ, p.z);
    if (in.showLid) {
        const bool open = a > 0.05f;
        Mat34 L = PW * Mat34::translate(geo::kLeftX, geo::kRimTopY, 0) * Mat34::rotZ(a);
        add(lid_, L, eb, eb, eb + 0.004f, ebG);
        // when open the flap is folded back onto the lid (rotated 180 deg about its hinge)
        Mat34 fold = open ? Mat34::translate(0, kLidTh, kFlapZ) * Mat34::rotX(kPiG) * Mat34::translate(0, -kLidTh, -kFlapZ)
                          : Mat34::identity();
        add(lidFlap_, L * fold, eb, eb, eb + 0.004f, ebG);
        // flap piano hinge and the three lid hinges
        add(cube_, L * Mat34::translate(0.75f, open ? kLidTh * 2 + 0.001f : kLidTh + 0.001f, kFlapZ) * Mat34::scale(1.45f, 0.002f, 0.012f),
            brR, brG, brB, 0.8f);
        for (float f : {0.22f, 0.52f, 0.82f}) {
            float z = 0.1f + f * (tailZ - 0.25f);
            add(cube_, PW * Mat34::translate(geo::kLeftX - 0.004f, geo::kRimTopY + 0.004f, z) * Mat34::scale(0.012f, 0.02f, 0.07f),
                brR, brG, brB, 0.8f);
        }
        if (open && O.size() > 6) {
            Vec2 rp = O[2 + (O.size() - 2) / 5];
            Vec3 base = {rp.x - 0.07f, geo::kRimTopY, rp.z};
            float u = (base.x - geo::kLeftX) / std::cos(a);
            Vec3 top = {base.x, geo::kRimTopY + u * std::sin(a) - 0.002f, base.z};
            add(prop_, PW * alongY(base, top), eb, eb, eb, 0.85f);
            add(cube_, PW * Mat34::translate(base.x, base.y + 0.006f, base.z) * Mat34::scale(0.05f, 0.012f, 0.04f), eb, eb, eb, 0.85f);
        }
        // music desk on its rails (only shown with the lid, it would hide the action from the camera presets)
        if (open) {
            Mat34 D = PW * Mat34::translate(0, geo::kRimTopY + 0.012f, 0.33f) * Mat34::rotX(-0.28f);
            add(cube_, D * Mat34::translate(0, 0.16f, 0) * Mat34::scale(0.80f, 0.31f, 0.016f), eb, eb, eb, ebG);
            add(cube_, D * Mat34::translate(0, 0.012f, -0.028f) * Mat34::scale(0.80f, 0.012f, 0.06f), eb, eb, eb, ebG);
            for (float sx : {-0.33f, 0.33f})
                add(cube_, PW * Mat34::translate(sx, geo::kRimTopY + 0.006f, 0.34f) * Mat34::scale(0.02f, 0.012f, 0.16f), eb, eb, eb, 0.7f);
        }
    }

    // ---- legs (treble, bass, tail) with brass ferrules and twin casters
    Vec2 tailLeg = {geo::kLeftX + 0.30f, tailZ - 0.32f};
    for (Vec2 lp : {Vec2{geo::kRightX - 0.13f, 0.13f}, Vec2{geo::kLeftX + 0.13f, 0.13f}, tailLeg}) {
        Mat34 T = PW * Mat34::translate(lp.x, 0, lp.z);
        add(leg_, T, eb, eb, eb + 0.004f, ebG);
        add(ferrule_, T, brR, brG, brB, 0.85f);
        add(cube_, T * Mat34::translate(0, 0.060f, 0) * Mat34::scale(0.05f, 0.016f, 0.05f), brR * 0.8f, brG * 0.8f, brB * 0.8f, 0.7f);
        for (float dx : {-0.016f, 0.016f})
            add(cyl_, T * cylBetween({dx - 0.008f, 0.026f, 0.012f}, {dx + 0.008f, 0.026f, 0.012f}, 0.024f), brR, brG, brB, 0.8f);
    }

    // ---- lyre: pedal box, turned posts, back brace, pedals
    const float lyreZ = 0.17f;
    box({0, 0.090f, lyreZ}, {0.30f, 0.090f, 0.085f}, eb, eb, eb + 0.004f, ebG);
    box({0, 0.140f, lyreZ}, {0.32f, 0.012f, 0.095f}, eb, eb, eb + 0.004f, ebG);
    for (float sx : {-0.085f, 0.085f})
        add(lyrePost_, PW * alongY({sx, 0.146f, lyreZ}, {sx, geo::kRimBottomY, lyreZ}), eb, eb, eb + 0.004f, ebG);
    box({0, geo::kRimBottomY - 0.012f, lyreZ}, {0.26f, 0.024f, 0.06f}, eb, eb, eb + 0.004f, ebG);
    add(cyl_, PW * cylBetween({0, 0.11f, lyreZ + 0.04f}, {0, geo::kRimBottomY, lyreZ + 0.62f}, 0.011f), eb, eb, eb, 0.8f);
    {
        float pv[3] = {F ? F->soft : 0, F ? F->sost : 0, F ? F->sustain : 0};
        for (int i = 0; i < 3; ++i) {
            float ang = -0.10f * pv[i];
            Mat34 m = PW * Mat34::translate(-0.075f + 0.075f * i, 0.072f, lyreZ - 0.04f) * Mat34::rotX(ang);
            add(pedal_, m, brR, brG, brB, 0.9f);
        }
    }

    // ---- keybed, keyslip, cheek blocks, fallboard / nameboard
    box({0, 0.665f, -0.075f}, {1.30f, 0.07f, 0.16f}, eb, eb, eb + 0.004f, ebG);
    box({0, 0.708f, -0.156f}, {1.30f, 0.036f, 0.010f}, eb, eb, eb + 0.004f, ebG);
    for (float sx : {-0.685f, 0.685f}) add(cheek_, PW * Mat34::translate(sx, 0, 0) * Mat34::scale(0.07f, 1, 1), eb, eb, eb + 0.004f, ebG);
    add(fallboard_, PW * Mat34::scale(1.30f, 1, 1), eb, eb, eb + 0.004f, ebG);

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
