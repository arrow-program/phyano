#include "voicing.h"

#include <algorithm>
#include <cmath>
#include <thread>
#include <vector>

#include "engine.h"

namespace phy {

float voicingTargetDb(int key, float balanceDb) {
    const float tilt = balanceDb * (0.5f - std::clamp(key, 0, kNumKeys - 1) / (float)(kNumKeys - 1));
    // flat through the middle; the A-weighting already favours the mid range, so the bass target sits a
    // little lower; the top octave of a real grand is naturally softer
    // shaped so that the unweighted level of single notes follows a concert grand (Iowa MIS Steinway, mf:
    // C2 +4, C3 +4, C5 +3, C6 -6, C7 -14 dB re C4) once the A-weighting of the measurement is taken into account
    static const float kx[] = {0, 15, 27, 39, 51, 63, 75, 87};
    static const float ky[] = {-2.0f, 1.0f, 4.0f, 0.0f, 2.0f, 3.0f, -6.0f, -10.0f};
    constexpr int nk = (int)(sizeof(kx) / sizeof(kx[0]));
    float k = (float)std::clamp(key, 0, kNumKeys - 1);
    for (int i = 1; i < nk; ++i)
        if (k <= kx[i]) return tilt + ky[i - 1] + (ky[i] - ky[i - 1]) * (k - kx[i - 1]) / (kx[i] - kx[i - 1]);
    return tilt + ky[nk - 1];
}

bool voicingInputsEqual(const Params& a, const Params& b) {
    HammerParams ha = a.ham, hb = b.ham;
    ha.actionNoise = hb.actionNoise = 0;  // does not change the steady radiation
    ha.releaseNoise = hb.releaseNoise = 0;
    return a.str == b.str && ha == hb && a.sb == b.sb && a.dmp.lastDampedKey == b.dmp.lastDampedKey &&
           a.voice.balanceDb == b.voice.balanceDb;
}

namespace {

// A-weighting at 48 kHz (IEC 61672 analogue prototype, bilinear transform)
struct AWeight {
    double b[7] = {0.2343017922995135, -0.468603584599027, -0.23430179229951376, 0.9372071691980537,
                   -0.23430179229951373, -0.468603584599027, 0.2343017922995135};
    double a[7] = {1.0, -4.113043408775872, 6.553121752655046, -4.990849294163378, 1.7857373029375716,
                   -0.24619059531948656, 0.011224250033231168};
    double x[7] = {}, y[7] = {};
    double step(double in) {
        for (int i = 6; i > 0; --i) { x[i] = x[i - 1]; y[i] = y[i - 1]; }
        x[0] = in;
        double o = 0;
        for (int i = 0; i < 7; ++i) o += b[i] * x[i];
        for (int i = 1; i < 7; ++i) o -= a[i] * y[i];
        y[0] = o;
        return o;
    }
};

double measureKeyAt(const Params& base, int key, int vel) {
    const int fs = 48000, B = 512;
    Params p = base;
    p.voice.enabled = false;
    p.out.roomMix = 0;
    p.out.limiter = false;
    p.ham.actionNoise = 0;
    p.ham.releaseNoise = 0;
    p.dmp.pedalNoise = 0;
    p.str.sympathetic = false;
    Engine eng(fs, B, 1, false);
    eng.setParams(p);
    std::vector<float> l(B), r(B);
    eng.processBlock(l.data(), r.data());  // apply params
    eng.liveNote(key, vel);
    // the zones add up coherently at low frequencies (dry sum) but arrive at a room mic with different delays:
    // use the mean of the coherent and the incoherent energy
    AWeight aw[kNumZones], awSum;
    double e = 0, eSum = 0;
    const int blocks = (int)(0.8 * fs / B);
    for (int b = 0; b < blocks; ++b) {
        if (b == blocks / 2) eng.liveNote(key, 0);
        eng.processBlock(l.data(), r.data());
        const float* z = eng.debugZones();
        for (int t = 0; t < B; ++t) {
            double sum = 0;
            for (int k = 0; k < kNumZones; ++k) {
                double v = aw[k].step(z[(size_t)k * B + t]);
                e += v * v;
                sum += z[(size_t)k * B + t];
            }
            double vs = awSum.step(sum);
            eSum += vs * vs;
        }
    }
    return 10.0 * std::log10(0.5 * (e + eSum) + 1e-30);
}

// a technician voices for an even response from mp to f, not at one dynamic: the treble's level rises much
// faster with velocity than the middle's, so voicing at a single velocity over-boosts it at forte
double measureKey(const Params& base, int key) {
    return 0.5 * (measureKeyAt(base, key, 56) + measureKeyAt(base, key, 100));
}

}  // namespace

bool computeVoicing(const Params& p, VoicingResult& out, const std::atomic<bool>* cancel, std::atomic<float>* progress) {
    // measure every other key (and the top one), interpolate the rest
    std::vector<int> keys;
    for (int k = 0; k < kNumKeys; ++k) keys.push_back(k);  // every key (fast enough: ~1 s)
    if (keys.back() != kNumKeys - 1) keys.push_back(kNumKeys - 1);
    std::vector<double> lev(keys.size(), 0.0);
    std::atomic<int> next{0}, done{0};
    unsigned nt = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (unsigned w = 0; w < nt; ++w)
        th.emplace_back([&] {
            for (;;) {
                int i = next++;
                if (i >= (int)keys.size()) break;
                if (cancel && cancel->load()) break;
                lev[i] = measureKey(p, keys[i]);
                int d = ++done;
                if (progress) *progress = (float)d / keys.size();
            }
        });
    for (auto& t : th) t.join();
    if (cancel && cancel->load()) return false;

    std::array<double, kNumKeys> L{};
    for (size_t i = 0; i + 1 < keys.size(); ++i)
        for (int k = keys[i]; k <= keys[i + 1]; ++k) {
            double f = (double)(k - keys[i]) / std::max(1, keys[i + 1] - keys[i]);
            L[k] = lev[i] + (lev[i + 1] - lev[i]) * f;
        }
    // reference: median of the middle of the keyboard
    std::vector<double> mid;
    for (int k = 27; k <= 63; ++k) mid.push_back(L[k] - voicingTargetDb(k, p.voice.balanceDb));
    std::nth_element(mid.begin(), mid.begin() + mid.size() / 2, mid.end());
    const double ref = mid[mid.size() / 2];
    std::array<double, kNumKeys> g{};
    for (int k = 0; k < kNumKeys; ++k) g[k] = voicingTargetDb(k, p.voice.balanceDb) - (L[k] - ref);
    // gentle smoothing (a technician voices note by note, but neighbours stay close)
    for (int k = 0; k < kNumKeys; ++k) {
        double s = 0, wsum = 0;
        for (int d = -1; d <= 1; ++d) {
            int j = std::clamp(k + d, 0, kNumKeys - 1);
            double w = 2 - std::abs(d);
            s += g[j] * w;
            wsum += w;
        }
        out.gainDb[k] = (float)std::clamp(s / wsum, -20.0, 28.0);
        out.measuredDb[k] = (float)(L[k] - ref);
    }
    return true;
}

}  // namespace phy
