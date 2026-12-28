#include "preset_io.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

#include "piano_model.h"
#include "room.h"
#include "i18n.h"

namespace phy {

// ------------------------------------------------------------------ field table
namespace {

struct Visitor {
    virtual void f(const char* key, float& v) = 0;
    virtual void i(const char* key, int& v) = 0;
    virtual void b(const char* key, bool& v) = 0;
    virtual ~Visitor() = default;
};

void visit(Params& p, Visitor& v) {
    auto& s = p.str;
    v.f("str.a4Hz", s.a4Hz); v.f("str.stretch", s.stretch); v.f("str.tensionScale", s.tensionScale);
    v.f("str.inharmScale", s.inharmScale); v.f("str.unisonDetuneCents", s.unisonDetuneCents); v.f("str.tuningErrorCents", s.tuningErrorCents);
    v.f("str.t60Scale", s.t60Scale); v.f("str.hfDamp", s.hfDamp); v.f("str.bassLoss", s.bassLoss); v.i("str.maxPoints", s.maxPoints);
    v.i("str.stringsMode", s.stringsMode); v.f("str.bridgeCoupling", s.bridgeCoupling); v.b("str.sympathetic", s.sympathetic);
    v.f("str.unisonCoupling", s.unisonCoupling); v.f("str.longitudinal", s.longitudinal);
    v.b("str.twoPolarizations", s.twoPolarizations); v.f("str.polCoupling", s.polCoupling); v.f("str.polHammer", s.polHammer);
    auto& h = p.ham;
    v.i("ham.pianoType", h.pianoType);
    v.f("ham.massScale", h.massScale); v.f("ham.hardnessScale", h.hardnessScale); v.f("ham.exponentOffset", h.exponentOffset);
    v.f("ham.hysteresis", h.hysteresis); v.f("ham.strikePos", h.strikePos); v.f("ham.widthMM", h.widthMM);
    v.f("ham.vMin", h.vMin); v.f("ham.vMax", h.vMax); v.f("ham.velCurve", h.velCurve);
    v.f("ham.flightMM", h.flightMM); v.f("ham.checkMM", h.checkMM); v.f("ham.actionNoise", h.actionNoise); v.f("ham.releaseNoise", h.releaseNoise); v.f("ham.unisonShare", h.unisonShare);
    auto& d = p.dmp;
    v.f("dmp.t60Bass", d.t60Bass); v.f("dmp.t60Treble", d.t60Treble); v.f("dmp.rampMs", d.rampMs); v.i("dmp.lastDampedKey", d.lastDampedKey); v.f("dmp.pedalNoise", d.pedalNoise);
    auto& b = p.sb;
    v.f("sb.thicknessMM", b.thicknessMM); v.f("sb.density", b.density); v.f("sb.Ex", b.Ex); v.f("sb.Ey", b.Ey);
    v.f("sb.stiffnessScale", b.stiffnessScale); v.f("sb.lossFactor", b.lossFactor); v.f("sb.lossHF", b.lossHF);
    v.f("sb.maxFreqHz", b.maxFreqHz); v.i("sb.maxModes", b.maxModes); v.f("sb.radiation", b.radiation); v.f("sb.hfDirect", b.hfDirect); v.f("sb.ribRolloffHz", b.ribRolloffHz); v.f("sb.radSlope", b.radSlope); v.f("sb.dipoleHz", b.dipoleHz);
    auto& r = p.room;
    v.f("room.W", r.W); v.f("room.H", r.H); v.f("room.D", r.D);
    static const char* mk[6] = {"room.material.floor", "room.material.ceiling", "room.material.left",
                                "room.material.right", "room.material.front", "room.material.back"};
    for (int w = 0; w < 6; ++w) v.i(mk[w], r.material[w]);
    v.f("room.absorbScale", r.absorbScale); v.i("room.order", r.order); v.f("room.tempC", r.tempC); v.f("room.humidity", r.humidity);
    v.f("room.maxIRSec", r.maxIRSec); v.b("room.lateTail", r.lateTail); v.f("room.pianoX", r.pianoX); v.f("room.pianoZ", r.pianoZ);
    v.f("room.pianoYawDeg", r.pianoYawDeg); v.f("room.lidAngleDeg", r.lidAngleDeg); v.i("room.micMode", r.micMode); v.f("room.xyAngleDeg", r.xyAngleDeg);
    for (int m = 0; m < kNumMics; ++m) {
        auto& mp = p.mics[m];
        char k[64];
        auto key = [&](const char* f) { snprintf(k, sizeof(k), "mic%d.%s", m, f); return (const char*)k; };
        v.f(key("x"), mp.x); v.f(key("y"), mp.y); v.f(key("z"), mp.z);
        v.f(key("yawDeg"), mp.yawDeg); v.f(key("pitchDeg"), mp.pitchDeg); v.i(key("pattern"), mp.pattern);
        v.b(key("autoAim"), mp.autoAim); v.f(key("gainDb"), mp.gainDb);
    }
    v.b("voice.enabled", p.voice.enabled);
    v.b("voice.autoVoice", p.voice.autoVoice);
    v.b("voice.valid", p.voice.valid);
    v.i("voice.scaleRev", p.voice.scaleRev);
    v.f("voice.balanceDb", p.voice.balanceDb);
    for (int k = 0; k < kNumKeys; ++k) {
        char key[32];
        snprintf(key, sizeof(key), "voice.gainDb.%02d", k);
        v.f(key, p.voice.gainDb[k]);
    }
    auto& o = p.out;
    v.f("out.gainDb", o.gainDb); v.f("out.fullScalePa", o.fullScalePa); v.f("out.roomMix", o.roomMix); v.b("out.limiter", o.limiter);
}

}  // namespace

std::string paramsToText(const Params& pc) {
    struct W : Visitor {
        std::ostringstream os;
        void f(const char* k, float& v) override { char b[64]; snprintf(b, sizeof(b), "%.9g", v); os << k << " = " << b << "\n"; }
        void i(const char* k, int& v) override { os << k << " = " << v << "\n"; }
        void b(const char* k, bool& v) override { os << k << " = " << (v ? 1 : 0) << "\n"; }
    } w;
    Params p = pc;
    w.os << "# Phyano preset\n";
    visit(p, w);
    return w.os.str();
}

void paramsFromText(const std::string& text, Params& p) {
    std::map<std::string, std::string> kv;
    std::istringstream is(text);
    std::string line;
    while (std::getline(is, line)) {
        if (line.empty() || line[0] == '#') continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        auto trim = [](std::string s) {
            size_t a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
            return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
        };
        kv[trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
    }
    struct R : Visitor {
        std::map<std::string, std::string>* kv;
        const std::string* get(const char* k) {
            auto it = kv->find(k);
            return it == kv->end() ? nullptr : &it->second;
        }
        void f(const char* k, float& v) override { if (auto s = get(k)) { float x = std::strtof(s->c_str(), nullptr); if (std::isfinite(x)) v = x; } }
        void i(const char* k, int& v) override { if (auto s = get(k)) v = std::atoi(s->c_str()); }
        void b(const char* k, bool& v) override { if (auto s = get(k)) v = std::atoi(s->c_str()) != 0; }
    } r;
    r.kv = &kv;
    p.voice.scaleRev = 0;  // a file without the field predates scale revisions (the caller may pass live params)
    visit(p, r);
    // a voicing table measured on another string design would put the wrong keys too loud: recompute it
    if (p.voice.scaleRev != kScaleRev) p.voice.valid = false;
    // sanitise the values that index tables
    for (auto& m : p.room.material) m = std::clamp(m, 0, kNumMaterials - 1);
    for (auto& m : p.mics) m.pattern = std::clamp(m.pattern, 0, PatCount - 1);
    p.ham.pianoType = std::clamp(p.ham.pianoType, 0, 1);
    p.str.stringsMode = std::clamp(p.str.stringsMode, 0, 2);
    p.str.maxPoints = std::clamp(p.str.maxPoints, 16, 1024);
}

bool savePreset(const std::filesystem::path& file, const Params& p, std::string& err) {
    std::error_code ec;
    std::filesystem::create_directories(file.parent_path(), ec);
    std::ofstream f(file, std::ios::binary);
    if (!f) { err = tr("ファイルを書き込めません"); return false; }
    f << paramsToText(p);
    return (bool)f;
}

bool loadPreset(const std::filesystem::path& file, Params& p, std::string& err) {
    std::ifstream f(file, std::ios::binary);
    if (!f) { err = tr("ファイルを開けません"); return false; }
    std::stringstream ss;
    ss << f.rdbuf();
    paramsFromText(ss.str(), p);
    return true;
}

// ------------------------------------------------------------------ built-in presets
namespace {

void micsAt(Params& p, Vec3 l0, Vec3 l1, int pattern) {
    Placement pl = placementFrom(p.room);
    Vec3 a = pl.toWorld(l0), b = pl.toWorld(l1);
    p.mics[0].x = a.x; p.mics[0].y = l0.y; p.mics[0].z = a.z;
    p.mics[1].x = b.x; p.mics[1].y = l1.y; p.mics[1].z = b.z;
    for (auto& m : p.mics) {
        m.pattern = pattern;
        m.autoAim = true;
        m.x = std::clamp(m.x, 0.1f, p.room.W - 0.1f);
        m.z = std::clamp(m.z, 0.1f, p.room.D - 0.1f);
        m.y = std::clamp(m.y, 0.1f, p.room.H - 0.1f);
    }
}

void uprightAgainstWall(Params& p) {
    p.ham.pianoType = PianoUpright;
    p.dmp.lastDampedKey = 68;
    p.room.pianoYawDeg = 0;
    p.room.pianoX = p.room.W * 0.5f;
    p.room.pianoZ = p.room.D - geo::kUpBackZ - 0.12f;  // back of the cabinet ~12 cm from the wall
    p.room.lidAngleDeg = 0;
}

}  // namespace

const std::vector<BuiltinPreset>& builtinPresets() {
    static const std::vector<BuiltinPreset> v = {
        {"コンサートグランド / ホール", "標準。中規模ホール、客席の AB ペア", [](Params& p) { p = Params(); }},
        {"グランド / 録音スタジオ (近接)", "響きの少ないスタジオで蓋の近くから録る", [](Params& p) {
             p = Params();
             p.room.W = 9; p.room.H = 4; p.room.D = 7;
             p.room.material = {1, 4, 4, 3, 6, 4};
             p.room.pianoX = 4.5f; p.room.pianoZ = 2.5f;
             micsAt(p, {-0.25f, 1.45f, 1.5f}, {0.25f, 1.45f, 1.5f}, PatCardioid);
         }},
        {"グランド / 柔らかい音", "柔らかいハンマー、穏やかな高音", [](Params& p) {
             p = Params();
             p.ham.hardnessScale = 0.45f; p.ham.exponentOffset = -0.15f; p.str.hfDamp = 0.8f; p.sb.hfDirect = 0.15f;
         }},
        {"グランド / 明るい音", "硬めのハンマー、よく通る高音", [](Params& p) {
             p = Params();
             p.ham.hardnessScale = 2.6f; p.ham.exponentOffset = 0.2f; p.str.hfDamp = 0.4f; p.sb.hfDirect = 0.4f;
         }},
        {"グランド / 大聖堂", "石造りの長い残響", [](Params& p) {
             p = Params();
             p.room.W = 24; p.room.H = 20; p.room.D = 45;
             p.room.material = {9, 0, 9, 9, 9, 9};
             p.room.maxIRSec = 7.0f;
             p.room.pianoX = 12; p.room.pianoZ = 10;
             micsAt(p, {5.5f, 2.2f, -1.0f}, {5.5f, 2.2f, 2.0f}, PatOmni);
         }},
        {"グランド / 無響 (響板の音だけ)", "部屋なし。響板から 3 m の直接音", [](Params& p) {
             p = Params();
             p.out.roomMix = 0.0f;
         }},
        {"アップライト / 自宅の部屋", "6 畳ほどの洋室、壁際のアップライトを弾き手の位置で聴く", [](Params& p) {
             p = Params();
             p.room.W = 3.6f; p.room.H = 2.4f; p.room.D = 3.6f;
             p.room.material = {1, 3, 3, 6, 3, 3};
             p.room.maxIRSec = 1.2f;
             uprightAgainstWall(p);
             micsAt(p, {-0.09f, 1.20f, -0.45f}, {0.09f, 1.20f, -0.45f}, PatOmni);
         }},
        {"アップライト / 音楽教室", "響きの多い教室、少し離れて聴く", [](Params& p) {
             p = Params();
             p.room.W = 8; p.room.H = 3.2f; p.room.D = 10;
             p.room.material = {1, 3, 3, 5, 3, 3};
             uprightAgainstWall(p);
             p.room.lidAngleDeg = 30;
             micsAt(p, {-0.6f, 1.4f, -3.0f}, {0.6f, 1.4f, -3.0f}, PatOmni);
         }},
        {"アップライト / ホンキートンク", "ユニゾンが大きくずれた酒場のピアノ", [](Params& p) {
             p = Params();
             p.room.W = 7; p.room.H = 3.0f; p.room.D = 9;
             p.room.material = {1, 1, 7, 7, 5, 7};
             uprightAgainstWall(p);
             p.str.unisonDetuneCents = 9.0f; p.str.stretch = 1.4f; p.str.tuningErrorCents = 12.0f;
             p.ham.hardnessScale = 3.0f; p.ham.exponentOffset = 0.25f; p.str.hfDamp = 0.45f;
             micsAt(p, {-0.4f, 1.3f, -1.6f}, {0.4f, 1.3f, -1.6f}, PatCardioid);
         }},
    };
    return v;
}

// ------------------------------------------------------------------ simple mode macros
const MacroInfo& macroInfo(int m) {
    static const MacroInfo info[MacroCount] = {
        {"音の明るさ", "柔らかい", "明るい", "ハンマーのフェルトの硬さと、弦の高域の減衰をまとめて変えます"},
        {"強弱の幅", "狭い", "広い", "弱く弾いたときと強く弾いたときのハンマー速度の差"},
        {"音の伸び", "短い", "長い", "弦の減衰時間と響板の損失"},
        {"共鳴", "少ない", "多い", "駒を通じた弦どうしの共鳴 (多いと CPU 負荷が増えます)"},
        {"ユニゾンのうなり", "ぴったり", "ずれる", "同じ鍵の複数の弦のピッチ差。上げるとホンキートンク風"},
        {"部屋の広さ", "狭い", "広い", "部屋の寸法を拡大・縮小 (ピアノとマイクの相対位置は保つ)"},
        {"部屋の響き", "デッド", "ライブ", "壁の吸音の量"},
        {"マイクの距離", "近い", "遠い", "マイクをピアノに近づけたり遠ざけたりします"},
    };
    return info[std::clamp(m, 0, MacroCount - 1)];
}

Params applyMacros(const Params& base, const float mIn[MacroCount]) {
    Params p = base;
    float m[MacroCount];
    for (int i = 0; i < MacroCount; ++i) m[i] = std::clamp(mIn[i], -1.0f, 1.0f);

    p.ham.hardnessScale = base.ham.hardnessScale * std::pow(6.0f, m[MacroBrightness]);
    p.str.hfDamp = base.str.hfDamp * std::pow(3.0f, -m[MacroBrightness]);
    p.sb.hfDirect = base.sb.hfDirect * std::pow(2.5f, m[MacroBrightness]);
    p.sb.ribRolloffHz = base.sb.ribRolloffHz * std::pow(2.5f, m[MacroBrightness]);

    p.ham.vMin = base.ham.vMin * std::pow(2.0f, -m[MacroDynamics]);
    p.ham.vMax = base.ham.vMax * std::pow(1.35f, m[MacroDynamics]);

    p.str.t60Scale = base.str.t60Scale * std::pow(2.5f, m[MacroSustain]);
    p.sb.lossFactor = base.sb.lossFactor * std::pow(1.6f, -m[MacroSustain]);

    p.str.bridgeCoupling = std::clamp(base.str.bridgeCoupling + 0.6f * m[MacroResonance], 0.0f, 1.0f);
    if (m[MacroResonance] > 0.5f) p.str.sympathetic = true;
    if (m[MacroResonance] < -0.5f) p.str.sympathetic = false;

    p.str.unisonDetuneCents = std::max(0.0f, base.str.unisonDetuneCents + (m[MacroDetune] > 0 ? 8.0f : base.str.unisonDetuneCents) * m[MacroDetune]);

    // room size: scale the room around the floor origin, keep piano & mics at the same relative spots
    float k = std::pow(2.0f, 1.3f * m[MacroRoomSize]);
    if (k != 1.0f) {
        p.room.W = std::clamp(base.room.W * k, 2.5f, 60.0f);
        p.room.D = std::clamp(base.room.D * k, 2.5f, 80.0f);
        p.room.H = std::clamp(base.room.H * std::sqrt(k), 2.2f, 30.0f);
        float kx = p.room.W / base.room.W, kz = p.room.D / base.room.D;
        // anchor: the piano stays the same distance from the nearest wall it was close to (uprights stay at the wall)
        auto remap = [](float v, float L0, float L1) {
            float a = v, b = L0 - v;  // distance to the low / high wall
            if (a < b) return a < 1.5f ? a : a * (L1 / L0);
            return b < 1.5f ? L1 - b : L1 - b * (L1 / L0);
        };
        float npx = remap(base.room.pianoX, base.room.W, p.room.W), npz = remap(base.room.pianoZ, base.room.D, p.room.D);
        float dx = npx - base.room.pianoX, dz = npz - base.room.pianoZ;
        p.room.pianoX = npx; p.room.pianoZ = npz;
        for (int i = 0; i < kNumMics; ++i) {
            // mic offset from the piano scales with the room (but not below the original distance)
            float ox = base.mics[i].x - base.room.pianoX, oz = base.mics[i].z - base.room.pianoZ;
            float s = std::max(1.0f, std::sqrt(kx * kz));
            p.mics[i].x = std::clamp(npx + ox * s, 0.1f, p.room.W - 0.1f);
            p.mics[i].z = std::clamp(npz + oz * s, 0.1f, p.room.D - 0.1f);
            p.mics[i].y = std::clamp(base.mics[i].y, 0.1f, p.room.H - 0.1f);
            (void)dx; (void)dz;
        }
    }
    p.room.absorbScale = std::clamp(base.room.absorbScale * std::pow(3.0f, -m[MacroRoomLive]), 0.1f, 4.0f);

    // mic distance: move along the line from the instrument centre
    float md = std::pow(2.5f, m[MacroMicDistance]);
    if (md != 1.0f) {
        Vec3 c = placementFrom(p.room).toWorld(pianoCenterLocal(p.ham));
        for (auto& mc : p.mics) {
            Vec3 d = Vec3{mc.x, mc.y, mc.z} - c;
            float hy = mc.y;
            mc.x = std::clamp(c.x + d.x * md, 0.1f, p.room.W - 0.1f);
            mc.z = std::clamp(c.z + d.z * md, 0.1f, p.room.D - 0.1f);
            mc.y = std::clamp(md > 1 ? hy + (md - 1) * 0.3f : hy, 0.1f, p.room.H - 0.1f);
        }
    }
    return p;
}

}  // namespace phy
