#include "piano_model.h"
#include "steinway_d.h"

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

// hammer (= string at the strike line) x: the hammers are spread slightly wider than the keys
float stringX(int n) { return keyX(n) * 1.06f; }

float speakingLength(int n, int pianoType) {
    // grand: Steinway D, measured per key. upright: Steinway K-132, only the longest string (118 cm) and the break
    // after 26 bass notes are published; the rest is interpolated
    static const CP upright[] = {{0, 1.18f},   {15, 1.04f},  {25, 0.90f},  {26, 0.96f}, {39, 0.63f},
                                 {51, 0.338f}, {63, 0.177f}, {75, 0.095f}, {87, 0.051f}};
    return pianoType == PianoUpright ? interpLog(upright, (float)n) : steinway_d::kLength[std::clamp(n, 0, kNumKeys - 1)];
}

float strikeFraction(int n, const HammerParams& h) {
    if (h.pianoType == PianoUpright) return h.strikePos * lerp(1.0f, 0.55f, n / 87.0f);
    // Steinway D: xH / L = 0.120 up to C6, 0.116 at C7 .. B7 (RT-0425); the slider scales it (0.12 = as built)
    static const CP d[] = {{0, 0.120f}, {63, 0.120f}, {75, 0.116f}, {87, 0.115f}};
    return interpLin(d, (float)n) * h.strikePos / 0.12f;
}

// Plan of one grand string. It ends on the bridge pin, crosses the strike line right above its hammer and has the
// measured speaking length; the agraffe follows from that.
struct GrandString { float ax, az, bx, bz; };
static GrandString grandString(int n, const HammerParams& h) {
    const float a = strikeFraction(n, h), L = speakingLength(n, PianoGrand);
    const float bx = steinway_d::kBridgeX[std::clamp(n, 0, kNumKeys - 1)];
    const float ax = (stringX(n) - a * bx) / (1.0f - a);
    const float dx = bx - ax, dz = std::sqrt(std::max(1e-6f, L * L - dx * dx));
    return {ax, geo::kHammerZ - a * dz, bx, geo::kHammerZ + (1.0f - a) * dz};
}

float agraffeZ(int n, const HammerParams& h) {
    if (h.pianoType != PianoUpright) return grandString(n, h).az;
    return geo::kHammerZ - strikeFraction(n, h) * speakingLength(n, h.pianoType);
}
float bridgeZ(int n, const HammerParams& h) {
    if (h.pianoType != PianoUpright) return grandString(n, h).bz;
    return agraffeZ(n, h) + speakingLength(n, h.pianoType);
}

int bassKeys(int pianoType) { return pianoType == PianoUpright ? geo::kUpBassKeys : steinway_d::kBassKeys; }

float stringXAt(int n, float t, const HammerParams& h) {
    if (h.pianoType != PianoUpright) {
        const GrandString g = grandString(n, h);
        return lerp(g.ax, g.bx, t);
    }
    float x = stringX(n);
    if (n < geo::kUpBassKeys) x += t * 0.22f * (1.0f - 0.4f * n / (float)geo::kUpBassKeys);
    else x -= t * 0.10f * std::max(0.0f, 1.0f - (n - geo::kUpBassKeys) / 30.0f);
    return x;
}

Vec3 stringPointLocal(int n, float t, float disp, const HammerParams& h) {
    const float az = agraffeZ(n, h);
    float s = az + t * (bridgeZ(n, h) - az);
    float x = stringXAt(n, t, h);
    if (h.pianoType == PianoUpright) {
        float z = geo::kUpStringZ - (n < geo::kUpBassKeys ? 0.014f : 0.0f);  // bass strings cross in front
        return {x, geo::kUpHammerY - (s - geo::kHammerZ), z - disp};
    }
    // overstrung: the bass strings cross above the tenor
    const float lift = n < steinway_d::kBassKeys ? 0.022f * std::min(1.0f, t * 6.0f) : 0.0f;
    return {x, geo::kStringY + lift + disp, s};
}

int stringsForKey(int n, int mode, int pianoType) {
    // D: 8 single, 5 double, then triple (243 strings). K-132: only the bass break (26) is published, the split is a guess
    int real = pianoType == PianoUpright ? (n < 10 ? 1 : (n < geo::kUpBassKeys ? 2 : 3))
                                         : (n < steinway_d::kSingles ? 1 : (n < steinway_d::kSingles + steinway_d::kDoubles ? 2 : 3));
    if (mode == 1) return 1;
    if (mode == 2) return std::min(real, 2);
    return real;
}

// Per-string design tension of the upright [N]: shape estimated, sum = 165 kN (Steinway K-132: 16 875 kg)
static float uprightTension(int n) {
    const float t = n / 87.0f;
    switch (stringsForKey(n, 0, PianoUpright)) {
        case 1: return 1050.0f;
        case 2: return 800.0f;
        default: return lerp(745.0f, 640.0f, t);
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

    k.nStrings = stringsForKey(n, sp.stringsMode, hp.pianoType);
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
    const float Tdesign = up ? uprightTension(n) : steinway_d::kTension[n];
    k.T = Tdesign * sp.tensionScale;
    k.mu = k.T / ((2 * k.L * fc) * (2 * k.L * fc));
    const float E = 2.0e11f;
    const float pi = 3.14159265f;
    float dcore = steinway_d::kWire[n] * 1e-3f;
    if (up) {
        // core of the wound strings; a plain string is all wire, so its gauge follows from the design tension
        static const CP dcp[] = {{0, 1.30f}, {9, 1.22f}, {10, 1.05f}, {25, 0.95f}};
        const float fDesign = 440.0f * std::pow(2.0f, (midi - 69) / 12.0f);
        const float muDesign = Tdesign / ((2 * k.L * fDesign) * (2 * k.L * fDesign));
        dcore = n < geo::kUpBassKeys ? interpLin(dcp, fn) * 1e-3f : std::sqrt(4.0f * muDesign / (pi * 7850.0f));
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
    // grand: whole hammer of the Steinway D (RT-0425: 11.2 g - 0.0623 g per key), shared by the strings of the key.
    // The felt stiffness below is per string, so it follows the mass: the contact time stays as voiced.
    float feltScale = 1.0f;
    if (!up) {
        const float share = (11.2f - 0.06235f * (fn + 1)) * 1e-3f / stringsForKey(n, 0, hp.pianoType) * hp.massScale;
        feltScale = share / k.hammerM;
        k.hammerM = share;
    }
    float pexp = interpLin(hP, fn);
    float K = interpLog(hK, fn) * feltScale;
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
        return {{-geo::kUpHalfW, -0.02f}, {geo::kUpHalfW, -0.02f}, {geo::kUpHalfW, geo::kUpBackZ}, {-geo::kUpHalfW, geo::kUpBackZ}};
    }
    // Steinway D: the measured inside of the rim, pushed out by the rim thickness (counter clockwise from the front)
    using namespace steinway_d;
    const float zf = geo::kFallboardZ;
    pts.push_back({-geo::kCaseHalfW, zf});
    pts.push_back({geo::kCaseHalfW, zf});
    for (int i = kRimPoints - 1; i >= 0; --i) {
        const float* a = kRim[std::min(i + 1, kRimPoints - 1)];
        const float* b = kRim[std::max(i - 1, 0)];
        float dx = b[0] - a[0], dz = b[1] - a[1], l = std::sqrt(dx * dx + dz * dz);
        float x = kRim[i][0] + dz / l * kRimThickness, z = kRim[i][1] - dx / l * kRimThickness;
        pts.push_back({std::clamp(x, -geo::kCaseHalfW, geo::kCaseHalfW), z + geo::kHammerZ});
    }
    return pts;
}

PlateRect plateRect(int pianoType) {
    if (pianoType == PianoUpright) return {-0.72f, geo::kHammerZ - 0.18f, 1.44f, 1.24f};
    return {-0.6855f, geo::kHammerZ - 0.03f, 1.371f, 2.05f};  // inside of the rim, belly rail to tail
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
