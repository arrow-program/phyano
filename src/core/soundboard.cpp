#include "soundboard.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "piano_model.h"

namespace phy {

static constexpr double kPi = 3.14159265358979323846;
static constexpr int kChunk = 48;

void Soundboard::build(const SoundboardParams& p, const HammerParams& hp, float fs) {
    fs_ = fs;
    const PlateRect pr = plateRect(hp.pianoType);
    const double h = p.thicknessMM * 1e-3;
    const double rhoh = p.density * h;
    const double nu = 0.3;
    double D1 = p.Ex * h * h * h / (12.0 * (1 - nu * nu * p.Ey / p.Ex)) * p.stiffnessScale;
    double D2 = p.Ey * h * h * h / (12.0 * (1 - nu * nu * p.Ey / p.Ex)) * p.stiffnessScale;
    double D3 = std::sqrt(D1 * D2);
    double Lx = pr.Lx, Lz = pr.Lz;
    struct Mode { double f; int m, n; };
    std::vector<Mode> modes;
    for (int m = 1; m < 200; ++m) {
        bool any = false;
        for (int n = 1; n < 200; ++n) {
            double km = m / Lx, kn = n / Lz;
            double w = kPi * kPi * std::sqrt((D1 * std::pow(km, 4) + 2 * D3 * km * km * kn * kn + D2 * std::pow(kn, 4)) / rhoh);
            double f = w / (2 * kPi);
            if (f > p.maxFreqHz || f > 0.45 * fs) break;
            modes.push_back({f, m, n});
            any = true;
        }
        if (!any) break;
    }
    std::sort(modes.begin(), modes.end(), [](const Mode& a, const Mode& b) { return a.f < b.f; });
    if ((int)modes.size() > p.maxModes) modes.resize(p.maxModes);
    M_ = (int)modes.size();
    // pad to chunk multiple for simpler loops
    int Mp = ((M_ + kChunk - 1) / kChunk) * kChunk;
    freq_.assign(M_, 0);
    a1_.assign(Mp, 0); a2_.assign(Mp, 0); g_.assign(Mp, 0);
    y1_.assign(Mp, 0); y2_.assign(Mp, 0);
    yS1_.assign(Mp, 0); yS2_.assign(Mp, 0);
    phiIn_.assign((size_t)kBridgeSegs * Mp, 0);
    wOut_.assign((size_t)kNumZones * Mp, 0);

    const double c0 = 343.0;
    const double Davg = std::sqrt(D1 * D2);
    // coincidence: ribs mainly stiffen across the grain, use a moderate effective stiffness
    fc_ = (float)(c0 * c0 / (2 * kPi) * std::sqrt(rhoh / (Davg / std::sqrt(p.stiffnessScale))));
    const double Mmodal = rhoh * Lx * Lz / 4.0;
    const double T = 1.0 / fs;
    const double rho0 = 1.2;
    const double Azone = Lx * Lz / kNumZones;

    for (int i = 0; i < M_; ++i) {
        const Mode& md = modes[i];
        freq_[i] = (float)md.f;
        double w = 2 * kPi * md.f;
        double eta = p.lossFactor * (1.0 + p.lossHF * md.f / 1000.0);
        double zeta = eta * 0.5;
        double wd = w * std::sqrt(std::max(1e-6, 1 - zeta * zeta));
        double r = std::exp(-zeta * w * T);
        a1_[i] = (float)(2 * r * std::cos(wd * T));
        a2_[i] = (float)(r * r);
        g_[i] = (float)(T * r * std::sin(wd * T) / (wd * Mmodal));
        const double mobRoll = p.ribRolloffHz > 0 ? 1.0 / std::sqrt(1.0 + std::pow(md.f / p.ribRolloffHz, 2.0)) : 1.0;
        for (int s = 0; s < kBridgeSegs; ++s) {
            Vec2 bp = bridgeSegPos(s, hp);
            double u = std::clamp((bp.x - pr.x0) / Lx, 0.02, 0.98);
            double v = std::clamp((bp.z - pr.z0) / Lz, 0.02, 0.98);
            phiIn_[(size_t)s * Mp + i] = (float)(std::sin(md.m * kPi * u) * std::sin(md.n * kPi * v) * mobRoll);
        }
        // radiation: net volume acceleration of the zone (exact low-frequency monopole term)
        // plus an above-coincidence term (radiation efficiency -> 1)
        double fr = md.f / fc_;
        // a ribbed, irregular board radiates well below coincidence (edge / corner radiation and the ribs);
        // a gentle slope keeps the treble fundamentals (~1 kHz) audible, f^4 starved them by ~20 dB
        double sigmaHi = 1.0 / (1.0 + std::pow(1.0 / fr, (double)p.radSlope));
        for (int z = 0; z < kNumZones; ++z) {
            double u0 = (double)z / kNumZones, u1 = (double)(z + 1) / kNumZones;
            double ix = Lx * (std::cos(md.m * kPi * u0) - std::cos(md.m * kPi * u1)) / (md.m * kPi);
            double iz = Lz * (1.0 - std::cos(md.n * kPi)) / (md.n * kPi);
            double vol = ix * iz;
            Vec2 zc = zonePlatePos(z, hp);
            double u = std::clamp((zc.x - pr.x0) / Lx, 0.02, 0.98);
            double v = std::clamp((zc.z - pr.z0) / Lz, 0.02, 0.98);
            double phi = std::sin(md.m * kPi * u) * std::sin(md.n * kPi * v);
            // power-equivalent monopole of a large radiator: p r = rho0 c v sqrt(sigma S / 4 pi) * rms(phi)
            double hi = (phi >= 0 ? 1.0 : -1.0) * 0.5 * c0 * std::sqrt(4 * kPi * sigmaHi * Azone) / (2 * kPi * md.f);
            double w = vol + hi;
            wOut_[(size_t)z * Mp + i] = (float)(w * rho0 / (4 * kPi) * p.radiation);
        }
    }
    dipCoef_ = p.dipoleHz > 0 ? (float)std::exp(-2 * kPi * p.dipoleHz / fs) : 1.0f;
    // HF direct radiation path
    hpCoef_ = (float)std::exp(-2 * kPi * 4000.0 / fs);
    hfGain_ = 0.05f * p.hfDirect * p.radiation;
    std::memset(zoneSeg_, 0, sizeof(zoneSeg_));
    for (int s = 0; s < kBridgeSegs; ++s) {
        int n = (int)std::lround(s * 87.0f / (kBridgeSegs - 1));
        int z = std::min(kNumZones - 1, n / (kNumKeys / kNumZones));
        zoneSeg_[z][s] = 1.0f;
    }
    reset();
}

void Soundboard::reset() {
    std::fill(y1_.begin(), y1_.end(), 0.0f);
    std::fill(y2_.begin(), y2_.end(), 0.0f);
    std::fill(yS1_.begin(), yS1_.end(), 0.0f);
    std::fill(yS2_.begin(), yS2_.end(), 0.0f);
    std::memset(hpState_, 0, sizeof(hpState_));
    std::memset(hpPrev_, 0, sizeof(hpPrev_));
    std::memset(accState_, 0, sizeof(accState_));
}

void Soundboard::process(const float* seg, int n, int stride, float* zones, float* disp, const float* srcSeg,
                         ThreadPool* pool) {
    const int Mp = (int)a1_.size();
    const int nChunks = Mp / kChunk;
    const bool wantDisp = srcSeg != nullptr && disp != nullptr;
    if (!wantDisp) {
        std::fill(yS1_.begin(), yS1_.end(), 0.0f);
        std::fill(yS2_.begin(), yS2_.end(), 0.0f);
    }
    const int partSize = (kNumZones + kBridgeSegs) * n;
    scratch_.assign((size_t)std::max(1, nChunks) * partSize, 0.0f);

    auto runChunk = [&](int c) {
        float* zp = scratch_.data() + (size_t)c * partSize;
        float* dp = zp + kNumZones * n;
        const int m0 = c * kChunk;
        float* a1 = a1_.data() + m0;
        float* a2 = a2_.data() + m0;
        float* g = g_.data() + m0;
        float* y1 = y1_.data() + m0;
        float* y2 = y2_.data() + m0;
        alignas(32) float in[kChunk];
        alignas(32) float y[kChunk];
        for (int t = 0; t < n; ++t) {
            for (int i = 0; i < kChunk; ++i) in[i] = 0;
            for (int s = 0; s < kBridgeSegs; ++s) {
                float f = seg[(size_t)s * stride + t];
                if (f == 0.0f) continue;
                const float* ph = phiIn_.data() + (size_t)s * Mp + m0;
                for (int i = 0; i < kChunk; ++i) in[i] += f * ph[i];
            }
            for (int i = 0; i < kChunk; ++i) {
                float yn = a1[i] * y1[i] - a2[i] * y2[i] + g[i] * in[i];
                y2[i] = y1[i];
                y1[i] = yn;
                y[i] = yn;
            }
            for (int z = 0; z < kNumZones; ++z) {
                const float* w = wOut_.data() + (size_t)z * Mp + m0;
                float acc = 0;
                for (int i = 0; i < kChunk; ++i) acc += w[i] * y[i];
                zp[z * n + t] = acc;
            }
            if (wantDisp) {
                // bridge motion caused by the struck strings only. Feeding the full board motion back into
                // every string closes a loop that is one audio block late; through the low board modes two
                // bass strings then pump each other and the sound explodes. Struck -> board -> undamped
                // strings is one-way (the struck strings' own bridge reaction is the per-note dashpot).
                float* q1 = yS1_.data() + m0;
                float* q2 = yS2_.data() + m0;
                for (int i = 0; i < kChunk; ++i) in[i] = 0;
                for (int s = 0; s < kBridgeSegs; ++s) {
                    float f = srcSeg[(size_t)s * stride + t];
                    if (f == 0.0f) continue;
                    const float* ph = phiIn_.data() + (size_t)s * Mp + m0;
                    for (int i = 0; i < kChunk; ++i) in[i] += f * ph[i];
                }
                for (int i = 0; i < kChunk; ++i) {
                    float qn = a1[i] * q1[i] - a2[i] * q2[i] + g[i] * in[i];
                    q2[i] = q1[i];
                    q1[i] = qn;
                    y[i] = qn;
                }
                for (int s = 0; s < kBridgeSegs; ++s) {
                    const float* ph = phiIn_.data() + (size_t)s * Mp + m0;
                    float acc = 0;
                    for (int i = 0; i < kChunk; ++i) acc += ph[i] * y[i];
                    dp[s * n + t] = acc;
                }
            }
        }
    };
    if (pool && nChunks > 1) pool->parallelFor(nChunks, runChunk);
    else
        for (int c = 0; c < nChunks; ++c) runChunk(c);

    // reduce
    const float fs2 = fs_ * fs_;
    for (int z = 0; z < kNumZones; ++z) {
        float* zo = zones + (size_t)z * n;
        for (int t = 0; t < n; ++t) {
            float s = 0;
            for (int c = 0; c < nChunks; ++c) s += scratch_[(size_t)c * partSize + z * n + t];
            // acceleration of the weighted displacement (second difference)
            float acc = (s - 2 * accState_[z][0] + accState_[z][1]) * fs2;
            accState_[z][1] = accState_[z][0];
            accState_[z][0] = s;
            zo[t] = acc;
        }
        // The board radiates from both sides in opposite phase; at wavelengths longer than the way around the
        // edge the two cancel (dipole): the bass fundamentals of a real piano are weak, its bass is partials.
        if (dipCoef_ < 1.0f) {
            const float a = dipCoef_, g = 0.5f * (1.0f + a);
            float x1 = dipX_[z], y1 = dipY_[z];
            for (int t = 0; t < n; ++t) {
                const float y = g * (zo[t] - x1) + a * y1;
                x1 = zo[t];
                zo[t] = y1 = y;
            }
            dipX_[z] = x1;
            dipY_[z] = std::fabs(y1) < 1e-20f ? 0.0f : y1;
        }
    }
    if (wantDisp && disp) {
        for (int s = 0; s < kBridgeSegs; ++s) {
            for (int t = 0; t < n; ++t) {
                float v = 0;
                for (int c = 0; c < nChunks; ++c) v += scratch_[(size_t)c * partSize + (kNumZones + s) * n + t];
                disp[(size_t)s * n + t] = v;
            }
        }
    }
    // broadband direct radiation (bridge force high-passed)
    if (hfGain_ > 0) {
        for (int s = 0; s < kBridgeSegs; ++s) {
            const float* f = seg + (size_t)s * stride;
            float st = hpState_[s], pv = hpPrev_[s];
            for (int t = 0; t < n; ++t) {
                // one-pole high-pass
                st = hpCoef_ * (st + f[t] - pv);
                pv = f[t];
                float v = st * hfGain_;
                for (int z = 0; z < kNumZones; ++z)
                    if (zoneSeg_[z][s] != 0) zones[(size_t)z * n + t] += v * zoneSeg_[z][s];
            }
            hpState_[s] = st;
            hpPrev_[s] = pv;
        }
    }
}

}  // namespace phy
