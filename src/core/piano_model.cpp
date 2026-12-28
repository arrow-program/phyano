#include "piano_model.h"

#include <algorithm>
#include <cmath>

namespace phy {

float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float length(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 normalize(const Vec3& a) {
    float l = length(a);
    return l > 1e-12f ? a * (1.0f / l) : Vec3{0, 0, 0};
}

static float lerp(float a, float b, float t) { return a + (b - a) * t; }
static float clamp01(float t) { return t < 0 ? 0 : (t > 1 ? 1 : t); }

// piecewise interpolation over key index
struct CP { float n, v; };
template <size_t N>
static float interpLog(const CP (&cp)[N], float n) {
    if (n <= cp[0].n) return cp[0].v;
    for (size_t i = 1; i < N; ++i) {
        if (n <= cp[i].n) {
            float t = (n - cp[i - 1].n) / (cp[i].n - cp[i - 1].n);
            return std::exp(lerp(std::log(cp[i - 1].v), std::log(cp[i].v), t));
        }
    }
    return cp[N - 1].v;
}
template <size_t N>
static float interpLin(const CP (&cp)[N], float n) {
    if (n <= cp[0].n) return cp[0].v;
    for (size_t i = 1; i < N; ++i) {
        if (n <= cp[i].n) {
            float t = (n - cp[i - 1].n) / (cp[i].n - cp[i - 1].n);
            return lerp(cp[i - 1].v, cp[i].v, t);
        }
    }
    return cp[N - 1].v;
}

bool isBlackKey(int n) {
    int pc = (n + 9) % 12;  // 0 = C
    return pc == 1 || pc == 3 || pc == 6 || pc == 8 || pc == 10;
}

float keyX(int n) {
    int whitesBefore = 0;
    for (int i = 0; i < n; ++i)
        if (!isBlackKey(i)) ++whitesBefore;
    const float W = geo::kWhiteW;
    if (!isBlackKey(n)) return (whitesBefore - 25.5f) * W;
    // black key sits on the boundary between white (whitesBefore-1) and (whitesBefore)
    float x = (whitesBefore - 26.0f) * W;
    int pc = (n + 9) % 12;
    float off = 0;
    switch (pc) {
        case 1: off = -0.12f; break;   // C#
        case 3: off = 0.12f; break;    // D#
        case 6: off = -0.15f; break;   // F#
        case 8: off = 0.0f; break;     // G#
        case 10: off = 0.15f; break;   // A#
    }
    return x + off * W;
}

float stringX(int n) {
    float x = keyX(n) * 1.12f;
    return std::clamp(x, geo::kLeftX + 0.05f, geo::kRightX - 0.05f);
}

float speakingLength(int n, int pianoType) {
    // concert grand (~2.7 m) vs. tall upright (~131 cm): they differ mostly below C3
    // grand F3 0.961 m: Steinway D (Chabassier, Chaigne & Joly, JASA 2013, Table III); without it the tenor
    // dipped ~10 % short and its plain wire came out too heavy for its gauge
    static const CP grand[] = {{0, 1.95f},   {15, 1.46f},  {27, 1.06f},  {32, 0.961f}, {39, 0.66f},
                               {51, 0.345f}, {63, 0.178f}, {75, 0.096f}, {87, 0.052f}};
    static const CP upright[] = {{0, 1.10f},   {15, 1.00f},  {27, 0.86f},  {39, 0.62f},
                                 {51, 0.335f}, {63, 0.175f}, {75, 0.094f}, {87, 0.051f}};
    return pianoType == PianoUpright ? interpLog(upright, (float)n) : interpLog(grand, (float)n);
}

float strikeFraction(int n, const HammerParams& h) {
    return h.strikePos * lerp(1.0f, 0.55f, n / 87.0f);
}

float agraffeZ(int n, const HammerParams& h) {
    return geo::kHammerZ - strikeFraction(n, h) * speakingLength(n, h.pianoType);
}
float bridgeZ(int n, const HammerParams& h) { return agraffeZ(n, h) + speakingLength(n, h.pianoType); }

static constexpr int kUpBassKeys = 20;  // cross-strung bass section of the upright

float stringXAt(int n, float t, const HammerParams& h) {
    float x = stringX(n);
    if (h.pianoType == PianoUpright && n < kUpBassKeys) x += t * 0.16f * (1.0f - 0.4f * n / (float)kUpBassKeys);
    return x;
}

Vec3 stringPointLocal(int n, float t, float disp, const HammerParams& h) {
    float s = agraffeZ(n, h) + t * speakingLength(n, h.pianoType);
    float x = stringXAt(n, t, h);
    if (h.pianoType == PianoUpright) {
        float z = geo::kUpStringZ - (n < kUpBassKeys ? 0.014f : 0.0f);  // bass strings cross in front
        return {x, geo::kUpHammerY - (s - geo::kHammerZ), z - disp};
    }
    return {x, geo::kStringY + disp, s};
}

int stringsForKey(int n, int mode) {
    int real = n < 8 ? 1 : (n < 28 ? 2 : 3);
    if (mode == 1) return 1;
    if (mode == 2) return std::min(real, 2);
    return real;
}

// first plain-steel (unwound) key of the grand: the trichords start here (C#3)
static constexpr int kGrandFirstPlain = 28;

// Per-string design tension of the grand [N]. Anchors from a Steinway D (Chabassier, Chaigne & Joly, JASA 2013,
// Table III): D#1 1781 (monochord), C2 865 (bichord), F3 774, C#5 684, G6 587. The tension per *key* stays near
// 1.7-2.3 kN, so the per-string value steps where the string count changes. A0-D1, the bichord ends, C#3 and the
// top octave are not in the source: monochords held at the D#1 value, C8 set so that its plain wire is 0.77 mm
// (the gauge the treble had before).
static float grandTension(int n) {
    static const CP mono[] = {{0, 1780.0f}, {7, 1780.0f}};
    static const CP bi[] = {{8, 890.0f}, {15, 865.0f}, {27, 850.0f}};
    static const CP tri[] = {{28, 790.0f}, {32, 774.0f}, {52, 684.0f}, {70, 587.0f}, {87, 720.0f}};
    const float fn = (float)n;
    switch (stringsForKey(n, 0)) {
        case 1: return interpLin(mono, fn);
        case 2: return interpLin(bi, fn);
        default: return interpLin(tri, fn);
    }
}

static uint32_t hash32(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; x ^= x >> 16;
    return x;
}

KeyPhysics computeKeyPhysics(int n, const Params& p) {
    KeyPhysics k{};
    const StringParams& sp = p.str;
    const HammerParams& hp = p.ham;
    float fn = (float)n;
    int midi = n + kFirstMidi;
    float base = sp.a4Hz * std::pow(2.0f, (midi - 69) / 12.0f);
    // stretch tuning (Railsback-like): flat bass, sharp treble
    float cents = 0;
    if (n < 48) cents = -22.0f * std::pow((48 - fn) / 48.0f, 2.2f);
    else cents = 28.0f * std::pow((fn - 48) / 39.0f, 2.2f);
    float fc = base * std::pow(2.0f, cents * sp.stretch / 1200.0f);

    k.nStrings = stringsForKey(n, sp.stringsMode);
    float d = sp.unisonDetuneCents * (0.6f + 0.8f * (hash32(n * 7919u + 13u) % 1000) / 1000.0f);
    // drift out of tune: every key wanders by itself and its unison strings drift apart (fixed pattern)
    auto gauss = [](uint32_t h) {  // ~N(0,1) from three uniforms
        float u = 0;
        for (int i = 0; i < 3; ++i) { h = hash32(h + 0x9e3779b9u); u += (h % 10000) / 10000.0f; }
        return (u - 1.5f) * 2.0f;
    };
    const float keyErr = sp.tuningErrorCents * gauss(n * 2654435761u + 7u);
    for (int s = 0; s < kMaxStrings; ++s) {
        float off = 0;
        if (k.nStrings == 2) off = (s == 0 ? -0.5f : 0.5f) * d;
        if (k.nStrings == 3) off = (s - 1) * d * (s == 2 ? 0.85f : 1.0f);
        if (k.nStrings > 1) off += 0.45f * sp.tuningErrorCents * gauss(n * 40503u + s * 977u + 101u);
        off += keyErr;
        k.f0[s] = fc * std::pow(2.0f, off / 1200.0f);
    }

    const bool up = hp.pianoType == PianoUpright;
    k.L = speakingLength(n, hp.pianoType);
    // the upright keeps its old straight-line tension (no sourced scale for it)
    const float Tdesign = up ? lerp(780.0f, 620.0f, fn / 87.0f) : grandTension(n);
    k.T = Tdesign * sp.tensionScale;
    k.mu = k.T / ((2 * k.L * fc) * (2 * k.L * fc));
    // core diameter: wound strings in the bass use a steel core
    // gauges matched to the inharmonicity measured on a Steinway B (B of C2..C6 within ~10 %)
    static const CP dcp[] = {{0, 1.43f}, {15, 1.16f}, {25, 0.99f}, {27, 0.92f}, {39, 0.945f},
                             {51, 0.925f}, {63, 0.83f}, {75, 0.805f}, {87, 0.78f}};
    const float E = 2.0e11f;
    const float pi = 3.14159265f;
    float dcore = interpLin(dcp, fn) * 1e-3f;
    if (!up && n >= kGrandFirstPlain) {
        // plain steel: the wire is the whole string, so its gauge follows from the design tension
        // (mu = rho pi d^2 / 4). Uses the untuned design pitch, so A4 / stretch / tensionScale do not re-gauge it.
        const float fDesign = 440.0f * std::pow(2.0f, (midi - 69) / 12.0f);
        const float muDesign = Tdesign / ((2 * k.L * fDesign) * (2 * k.L * fDesign));
        dcore = std::sqrt(4.0f * muDesign / (pi * 7850.0f));
    }
    k.coreD = dcore;
    k.B = pi * pi * pi * E * std::pow(dcore, 4.0f) / (64.0f * k.T * k.L * k.L) * sp.inharmScale;

    // single-string decay; with the unison bridge share below this splits into a prompt and an aftersound
    // (Iowa MIS Steinway, partial 1: C2 20 s / 28 s, C3 4.4 / 15, C4 2.5 / 13..29, C6 2.6 / 8.6)
    static const CP t60cp[] = {{0, 30.0f}, {15, 24.0f}, {27, 9.0f}, {39, 6.0f}, {51, 6.0f},
                               {63, 4.0f}, {75, 2.0f},  {87, 0.7f}};
    k.t60 = interpLog(t60cp, fn) * sp.t60Scale;
    // bass: the upper partials lose energy into the bridge much faster than the fundamental
    // (measured: C2 partial 3 decays ~6x faster than partial 1, the mid range is almost flat)
    static const CP linCp[] = {{0, 0.03f}, {15, 0.025f}, {27, 0.004f}, {39, 0.0f}, {87, 0.0f}};
    k.lossLin = interpLin(linCp, fn) * sp.bassLoss;
    // how much of the string loss goes through the shared bridge (x StringParams::unisonCoupling):
    // the bass decays almost single-stage, the middle has the strongest double decay
    static const CP ucp[] = {{0, 0.25f}, {15, 0.25f}, {27, 0.7f}, {39, 0.88f}, {51, 0.8f}, {63, 0.7f}, {87, 0.7f}};
    k.unisonShare = interpLin(ucp, fn);
    // upright: shorter bass strings and a smaller, more heavily loaded board -> shorter sustain
    if (up) k.t60 *= lerp(0.62f, 0.9f, fn / 87.0f);

    k.alpha = strikeFraction(n, hp);

    static const CP hM[] = {{0, 6.0f}, {15, 4.9f}, {39, 2.97f}, {63, 2.5f}, {75, 2.2f}, {87, 2.0f}};
    static const CP hP[] = {{0, 2.2f}, {15, 2.3f}, {39, 2.5f}, {63, 2.7f}, {75, 3.0f}, {87, 3.2f}};
    static const CP hK[] = {{0, 6e8f}, {15, 1.0e9f}, {39, 4.5e9f}, {63, 2.0e10f}, {75, 1.0e11f}, {87, 3.0e11f}};
    k.hammerM = interpLin(hM, fn) * 1e-3f * hp.massScale * (up ? lerp(0.82f, 0.95f, fn / 87.0f) : 1.0f);
    // hM is the per-string share of the hammer (Steinway D head / string count: C2 10.2 g / 2, F3 9.0 g / 3).
    // A grand monochord at full tension takes the whole head (D#1: 12.0 g, Chabassier et al. 2013).
    if (!up && stringsForKey(n, 0) == 1) k.hammerM *= 2.0f;
    float pexp = interpLin(hP, fn);
    float K = interpLog(hK, fn);
    float dp = hp.exponentOffset;
    // keep force at 0.5 mm compression comparable when the exponent changes
    K *= std::pow(5e-4f, -dp);
    k.hammerP = pexp + dp;
    // softer than the laboratory values above, so that the attack is not plucked (harpsichord-like)
    static const CP kCal[] = {{0, 1.0f}, {15, 0.9f}, {27, 0.4f}, {39, 0.3f}, {51, 0.3f}, {63, 0.42f}, {75, 0.38f}, {87, 0.4f}};
    k.hammerK = K * interpLin(kCal, fn) * hp.hardnessScale;
    k.hammerAlpha = 1.5e-5f * hp.hysteresis;
    k.hammerWidth = hp.widthMM * 1e-3f * lerp(1.3f, 0.6f, fn / 87.0f);

    float t = clamp01(fn / 68.0f);
    k.damperT60 = std::exp(lerp(std::log(p.dmp.t60Bass), std::log(p.dmp.t60Treble), t));
    k.hasDamper = n <= p.dmp.lastDampedKey;
    // felt position / length: C1 12-18 % of the string, 98 mm (Steinway C, Lehtonen 2009); F2 about 1/5; trichord
    // heads about 40 mm. The other keys are interpolated.
    static const CP dPos[] = {{0, 0.150f}, {3, 0.153f}, {20, 0.20f}, {39, 0.175f}, {68, 0.15f}, {87, 0.15f}};
    static const CP dLen[] = {{0, 100.0f}, {3, 98.0f}, {20, 75.0f}, {39, 42.0f}, {68, 28.0f}, {87, 25.0f}};
    k.damperPos = interpLin(dPos, fn);
    k.damperWidth = interpLin(dLen, fn) * 1e-3f;
    return k;
}

float hammerSpeed(int velocity, const HammerParams& h) {
    float v = std::clamp(velocity, 1, 127) / 127.0f;
    return h.vMin + (h.vMax - h.vMin) * std::pow(v, h.velCurve);
}

std::vector<Vec2> caseOutline(const HammerParams& h) {
    std::vector<Vec2> pts;
    if (h.pianoType == PianoUpright) {
        return {{geo::kLeftX, -0.02f}, {geo::kRightX, -0.02f}, {geo::kRightX, geo::kUpBackZ}, {geo::kLeftX, geo::kUpBackZ}};
    }
    pts.push_back({geo::kLeftX, geo::kFallboardZ});
    pts.push_back({geo::kRightX, geo::kFallboardZ});
    // bentside follows the bridge envelope
    std::vector<Vec2> bent;
    // the soundboard reaches well past the bass bridge: the margin grows toward the tail (broad, round tail)
    for (int n = 87; n >= 0; n -= 2) {
        float b = std::pow(1.0f - n / 87.0f, 1.5f);
        bent.push_back({stringX(n) + 0.06f + 0.10f * b, bridgeZ(n, h) + 0.10f + 0.12f * b});
    }
    // smooth
    std::vector<Vec2> sm = bent;
    for (size_t i = 0; i < bent.size(); ++i) {
        float sx = 0, sz = 0;
        int c = 0;
        for (int j = -3; j <= 3; ++j) {
            int idx = std::clamp((int)i + j, 0, (int)bent.size() - 1);
            sx += bent[idx].x; sz += bent[idx].z; ++c;
        }
        sm[i] = {sx / c, sz / c};
    }
    float zStart = std::max(0.30f, sm.front().z - 0.05f);
    // bentside chain: treble cheek -> bridge envelope -> rounded tail -> straight side
    std::vector<Vec2> chain;
    chain.push_back({geo::kRightX, zStart});
    for (auto& q : sm) chain.push_back({std::min(q.x, geo::kRightX), std::max(q.z, zStart)});
    Vec2 last = sm.back();
    float tailZ = last.z;
    Vec2 c = {(last.x + geo::kLeftX) * 0.5f, tailZ - 0.05f};
    float r = (last.x - geo::kLeftX) * 0.5f;
    for (int i = 1; i < 8; ++i) {
        float a = 3.14159265f * i / 8.0f;
        chain.push_back({c.x + r * std::cos(a), c.z + 0.05f + r * 0.6f * std::sin(a)});
    }
    chain.push_back({geo::kLeftX, tailZ - 0.05f});
    // Chaikin corner cutting: one continuous bentside curve (end points kept)
    for (int it = 0; it < 3; ++it) {
        std::vector<Vec2> nx;
        nx.push_back(chain.front());
        for (size_t i = 0; i + 1 < chain.size(); ++i) {
            Vec2 a = chain[i], b = chain[i + 1];
            nx.push_back({0.75f * a.x + 0.25f * b.x, 0.75f * a.z + 0.25f * b.z});
            nx.push_back({0.25f * a.x + 0.75f * b.x, 0.25f * a.z + 0.75f * b.z});
        }
        nx.push_back(chain.back());
        chain.swap(nx);
    }
    // thin out (the rim sweep and the acoustics do not need hundreds of points)
    for (size_t i = 0; i < chain.size(); i += (i + 1 < chain.size() ? 2 : 1)) pts.push_back(chain[i]);
    if (!(pts.back().x == chain.back().x && pts.back().z == chain.back().z)) pts.push_back(chain.back());
    return pts;
}

PlateRect plateRect(int pianoType) {
    if (pianoType == PianoUpright) return {-0.72f, 0.12f, 1.44f, 1.22f};
    return {-0.72f, 0.05f, 1.44f, 2.05f};
}

Vec2 bridgeSegPos(int s, const HammerParams& h) {
    int n = (int)std::lround(s * 87.0f / (kBridgeSegs - 1));
    return {stringXAt(n, 1.0f, h), bridgeZ(n, h)};
}

void keyBridgeSeg(int n, int& s0, float& w1) {
    float f = n * (kBridgeSegs - 1) / 87.0f;
    s0 = std::min((int)f, kBridgeSegs - 2);
    w1 = f - s0;
}

Vec2 zonePlatePos(int z, const HammerParams& h) {
    int per = kNumKeys / kNumZones;
    int nc = z * per + per / 2;
    return {stringXAt(nc, 0.5f, h), 0.5f * (agraffeZ(nc, h) + bridgeZ(nc, h))};
}

Vec3 zoneCenterLocal(int z, const HammerParams& h) {
    Vec2 q = zonePlatePos(z, h);
    if (h.pianoType == PianoUpright) return {q.x, geo::kUpHammerY - (q.z - geo::kHammerZ), geo::kUpBoardZ + 0.03f};
    return {q.x, geo::kSoundboardY + 0.05f, q.z};
}

Vec3 pianoCenterLocal(const HammerParams& h) {
    if (h.pianoType == PianoUpright) return {0.0f, 0.85f, 0.30f};
    return {0.0f, 0.9f, 0.9f};
}

Vec3 Placement::toWorld(const Vec3& l) const {
    float c = std::cos(yaw), s = std::sin(yaw);
    return {px + c * l.x + s * l.z, l.y, pz - s * l.x + c * l.z};
}
Vec3 Placement::dirToWorld(const Vec3& d) const {
    float c = std::cos(yaw), s = std::sin(yaw);
    return {c * d.x + s * d.z, d.y, -s * d.x + c * d.z};
}
Vec3 Placement::toLocal(const Vec3& w) const {
    float c = std::cos(yaw), s = std::sin(yaw);
    float dx = w.x - px, dz = w.z - pz;
    return {c * dx - s * dz, w.y, s * dx + c * dz};
}

Placement placementFrom(const RoomParams& r) {
    return {r.pianoX, r.pianoZ, r.pianoYawDeg * 3.14159265f / 180.0f};
}

Vec3 lidNormalLocal(float a) { return {std::sin(a), -std::cos(a), 0.0f}; }

static bool pointInPoly(float x, float z, const std::vector<Vec2>& poly) {
    bool in = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        if (((poly[i].z > z) != (poly[j].z > z)) &&
            (x < (poly[j].x - poly[i].x) * (z - poly[i].z) / (poly[j].z - poly[i].z) + poly[i].x))
            in = !in;
    }
    return in;
}

bool lidContainsLocal(const Vec3& p, float a, const std::vector<Vec2>& outline) {
    float u = (p.x - geo::kLeftX) * std::cos(a) + (p.y - geo::kRimTopY) * std::sin(a);
    return pointInPoly(geo::kLeftX + u, p.z, outline);
}

}  // namespace phy
