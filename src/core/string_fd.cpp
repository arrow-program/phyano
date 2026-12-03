#include "string_fd.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace phy {

static constexpr double kPi = 3.14159265358979323846;

bool fitFDString(const FitInput& in, FDCoeffs& out) {
    const double f1 = in.f0;
    const double B = std::max(0.0f, in.B);
    const double F = f1 / std::sqrt(1.0 + B);  // c / 2L
    auto partial = [&](int m) { return m * F * std::sqrt(1.0 + B * m * m); };

    for (int os = 1; os <= 8; ++os) {
        const double k = 1.0 / (in.fs * os);
        const double Nup = 1.0 / (2.0 * f1 * k);
        int Nmax = std::min(in.maxN, (int)std::floor(Nup * 0.999));
        // short treble strings need time oversampling to get enough grid points: on a coarse grid (C7: 15 points)
        // the hammer contact is jagged and rings the upper partials 10-15 dB too strongly at forte (a "ping")
        constexpr int kMinN = 44;
        if (Nmax < kMinN && os < 8) continue;
        for (int N = Nmax; N >= 3; --N) {
            auto sN = [&](int m) {
                double s = std::sin(m * kPi / (2.0 * N));
                return s * s;
            };
            int m2 = std::max(2, std::min(N - 1, (int)(N * 0.6)));
            while (m2 > 2 && partial(m2) >= 0.45 * in.fs * os) --m2;
            if (m2 >= N) m2 = N - 1;
            if (m2 < 2) {
                m2 = 2;
                if (N < 3) continue;
            }
            double S1 = std::sin(kPi * f1 * k); S1 *= S1;
            double S2 = std::sin(kPi * partial(m2) * k); S2 *= S2;
            double s1 = sN(1), s2 = sN(m2);
            double det = 4.0 * s1 * s2 * (s2 - s1);
            double lam2, mu2;
            if (std::fabs(det) < 1e-18) {
                lam2 = S1 / s1; mu2 = 0;
            } else {
                lam2 = (S1 * 4.0 * s2 * s2 - S2 * 4.0 * s1 * s1) / det;
                // det carries a factor 4, so this is directly mu^2 (= (4 mu^2) / 4)
                mu2 = (s1 * S2 - s2 * S1) / det;
            }
            if (mu2 < 0) { mu2 = 0; lam2 = S1 / s1; }
            if (lam2 <= 0) continue;
            if (lam2 + 4.0 * mu2 > 0.97) continue;

            // losses: match decay rate of partial 1 and partial m2
            double a1 = 6.9078 / std::max(0.05f, in.t60);
            double f3 = partial(m2);
            double a3 = a1 + 4.3e-7 * in.hfDamp * (f3 * f3 - f1 * f1);
            double s1c = (a3 - a1) * k / (2.0 * (s2 - s1));
            if (in.lossLin > 0 && N > 4) {
                // frequency-proportional (bridge) loss: the scheme's loss grows ~ m^2, so anchor it at partial 3
                // where it matters most (bass: partials 3..5 die out long before the fundamental)
                const int mA = 3;
                double aA = a1 + 4.3e-7 * in.hfDamp * (partial(mA) * partial(mA) - f1 * f1) + in.lossLin * (partial(mA) - f1);
                s1c = std::max(s1c, (aA - a1) * k / (2.0 * (sN(mA) - s1)));
            }
            if (s1c < 0) s1c = 0;
            s1c = std::min(s1c, std::max(0.0, (0.985 - lam2 - 4.0 * mu2) / 2.0));
            double sigma0 = std::max(0.0, a1 - 2.0 * s1 * s1c / k);

            FDCoeffs c;
            c.N = N; c.os = os; c.k = (float)k;
            c.h = in.L / N;
            c.lam2 = (float)lam2; c.mu2 = (float)mu2;
            c.sigma0 = (float)sigma0; c.s1c = (float)s1c;
            c.muLin = in.mu;
            double cw = std::sqrt(lam2) * c.h / k;
            double Teff = in.mu * cw * cw;
            c.outCoef = (float)(Teff / c.h);
            c.forceCoef = (float)(k * k / (in.mu * c.h));
            double sr = std::sqrt(lam2 * s1 + 4.0 * mu2 * s1 * s1);
            c.fitF0 = (float)(std::asin(std::min(1.0, sr)) / (kPi * k));
            if (in.damperPos > 0) {
                // damper felt: raised-cosine window, at least two grid cells wide
                const double hw = 0.5 * std::min(std::max((double)in.damperWidth, 2.0 * c.h), 0.4 * in.L) / c.h;
                const double dc = in.damperPos * N;
                int a = std::max(1, (int)std::ceil(dc - hw)), b = std::min(N - 1, (int)std::floor(dc + hw));
                b = std::min(b, a + 31);
                double sum = 0;
                for (int l = a; l <= b; ++l) {
                    c.dW[l - a] = (float)(0.5 + 0.5 * std::cos(kPi * (l - dc) / (hw + 1e-9)) + 1e-3);
                    sum += c.dW[l - a];
                }
                if (b >= a) {
                    c.dStart = a;
                    c.dCount = b - a + 1;
                    for (int l = 0; l < c.dCount; ++l) c.dW[l] = (float)(c.dW[l] * N / sum);
                }
            }
            // hammer contact window: a raised-cosine over the felt contact length, centred on the exact strike
            // point. It must span >= ~2.5 grid spacings: a force on a single node kinks the string at grid scale
            // and radiates a sharp, plucked (harpsichord-like) burst of high partials that is purely numerical.
            const double wEff = std::min(std::max((double)in.hammerWidth, 2.5 * c.h), 0.3 * in.L);
            const double lc = in.alpha * N;                       // exact strike position in grid units
            const double half = 0.5 * wEff / c.h;                 // half width in grid units
            int l0 = std::max(1, (int)std::ceil(lc - half));
            int l1 = std::min(N - 1, (int)std::floor(lc + half));
            if (l1 - l0 + 1 > 16) { int ex = (l1 - l0 + 1) - 16; l0 += ex / 2; l1 = l0 + 15; }
            if (l1 < l0) l1 = l0;
            c.hStart = l0;
            c.hCount = l1 - l0 + 1;
            double sum = 0;
            for (int i = 0; i < c.hCount; ++i) {
                double x = (l0 + i - lc) / (2.0 * half);           // -0.5 .. 0.5
                double v = std::cos(kPi * x);
                c.hW[i] = (float)std::max(0.0, v * v);
                sum += c.hW[i];
            }
            if (sum <= 0) { c.hW[0] = 1; sum = 1; c.hCount = 1; }
            for (int i = 0; i < c.hCount; ++i) c.hW[i] = (float)(c.hW[i] / sum);
            c.hamM = in.hamM; c.hamK = in.hamK; c.hamP = in.hamP; c.hamAlpha = in.hamAlpha;
            out = c;
            return true;
        }
    }
    return false;
}

void FDString::init(const FDCoeffs& c) {
    c_ = c;
    for (auto& b : buf_) b.assign(c_.N + 6, 0.0f);
    u0_ = buf_[0].data() + 2;
    u1_ = buf_[1].data() + 2;
    u2_ = buf_[2].data() + 2;
    reset();
}

void FDString::retune(const FDCoeffs& c) {
    if (u1_ == nullptr || c_.N == 0) {
        init(c);
        return;
    }
    const int oN = c_.N, nN = c.N;
    const float velScale = c.k / std::max(1e-12f, c_.k);
    std::vector<float> a(nN + 1), v(nN + 1);
    for (int l = 0; l <= nN; ++l) {
        float x = (float)l * oN / nN;
        int i = std::min((int)x, oN - 1);
        float f = x - i;
        float p1 = u1_[i] * (1 - f) + u1_[i + 1] * f;
        float p0 = u0_[i] * (1 - f) + u0_[i + 1] * f;
        a[l] = p1;
        v[l] = (p1 - p0) * velScale;
    }
    bool hamOn = ham_;
    float eta = eta_, etaV = (eta_ - etaPrev_) * velScale, pxp = prevXp_, lf = lastF_, hm = hamMass_, hk = hamK_;
    int hs = hamSteps_;
    float damp = damp_;
    if (nN != oN) {
        for (auto& b : buf_) b.assign(nN + 6, 0.0f);
        u0_ = buf_[0].data() + 2;
        u1_ = buf_[1].data() + 2;
        u2_ = buf_[2].data() + 2;
    }
    c_ = c;
    for (int l = 0; l <= nN; ++l) {
        u1_[l] = a[l];
        u0_[l] = a[l] - v[l];
    }
    ham_ = hamOn;
    eta_ = eta;
    etaPrev_ = eta - etaV;
    prevXp_ = pxp;
    lastF_ = lf;
    hamMass_ = hm > 0 ? hm : c_.hamM;
    hamK_ = hk;
    hamSteps_ = hs;
    damp_ = damp;
    valid_ = true;
    updateCoeffs();
}

void FDString::reset() {
    for (auto& b : buf_) std::fill(b.begin(), b.end(), 0.0f);
    ham_ = false;
    dam_ = false;
    eta_ = etaPrev_ = prevXp_ = lastF_ = 0;
    damp_ = 0;
    dampCoeffFor_ = -1;
    valid_ = true;
    updateCoeffs();
}

void FDString::updateCoeffs() {
    float s0k = (c_.sigma0 + (c_.dCount > 0 ? 0.0f : damp_)) * c_.k;
    float den = 1.0f + s0k;
    float inv = 1.0f / den;
    cR_ = (1.0f - s0k) * inv;
    cA_ = (c_.lam2 + 4.0f * c_.mu2 + c_.s1c) * inv;
    cB_ = (-c_.mu2) * inv;
    cQ_ = (-c_.s1c) * inv;
    fC_ = c_.forceCoef * inv;
    dG_ = c_.dCount > 0 ? damp_ * c_.k * inv : 0.0f;
    dampCoeffFor_ = damp_;
}

void FDString::strike(float v, float massMul, float hardMul) {
    ham_ = true;
    hamMass_ = c_.hamM * massMul;
    hamK_ = c_.hamK * hardMul;
    // hammer at the current string position, moving upward with speed v
    float uh = 0;
    for (int i = 0; i < c_.hCount; ++i) uh += c_.hW[i] * u1_[c_.hStart + i];
    eta_ = uh;
    etaPrev_ = uh - v * c_.k;
    prevXp_ = 0;
    hamSteps_ = 0;
}

void FDString::damperDrop(float v, float m, float K, float p, float lambda) {
    if (v <= 0 || m <= 0 || K <= 0) return;
    float uh = 0;
    if (c_.dCount <= 0) return;
    for (int i = 0; i < c_.dCount; ++i) uh += c_.dW[i] / c_.N * u1_[c_.dStart + i];
    dam_ = true;
    dEta_ = uh + 2e-4f;              // felt just above the string, falling
    dEtaPrev_ = dEta_ + v * c_.k;
    dXiPrev_ = 0;
    dM_ = m; dK_ = K; dP_ = p; dLam_ = lambda;
    dSteps_ = 0;
}

void FDString::process(float* out, int n, const float* bridge, float dampTarget, float rampCoef) {
    const int N = c_.N;
    const int os = c_.os;
    const float invOs = 1.0f / os;
    const float k = c_.k;
    for (int s = 0; s < n; ++s) {
        const float b = bridge ? bridge[s] : 0.0f;
        if (damp_ != dampTarget) {
            float d = dampTarget - damp_;
            damp_ += d * rampCoef;
            if (std::fabs(d) < 1e-3f) damp_ = dampTarget;
        }
        if (damp_ != dampCoeffFor_) updateCoeffs();
        float acc = 0;
        for (int o = 0; o < os; ++o) {
            float* __restrict q = u2_;
            const float* __restrict p1 = u1_;
            const float* __restrict p0 = u0_;
            u1_[-1] = -u1_[1];
            u1_[N + 1] = 2.0f * u1_[N] - u1_[N - 1];
            float F = 0;
            float xi = 0;
            if (ham_) {
                float uh = 0;
                for (int i = 0; i < c_.hCount; ++i) uh += c_.hW[i] * p1[c_.hStart + i];
                xi = eta_ - uh;
                if (xi > 0) {
                    float xp = std::pow(xi, c_.hamP);
                    F = hamK_ * (xp + c_.hamAlpha * (xp - prevXp_) / k);
                    if (F < 0) F = 0;
                    prevXp_ = xp;
                } else {
                    prevXp_ = 0;
                }
                lastF_ = F;
            }
            float Fd = 0;
            if (dam_) {
                // damper felt above the string: compressed when the string rises into it
                float ud = 0;
                for (int i = 0; i < c_.dCount; ++i) ud += c_.dW[i] / c_.N * p1[c_.dStart + i];
                float xi = ud - dEta_;
                if (xi > 0) {
                    Fd = dK_ * std::pow(xi, dP_) * (1 + dLam_ * (xi - dXiPrev_) / k);
                    if (Fd < 0) Fd = 0;
                }
                dXiPrev_ = xi;
                float dn = 2.0f * dEta_ - dEtaPrev_ + k * k * Fd / dM_;
                dEtaPrev_ = dEta_;
                dEta_ = dn;
                ++dSteps_;
                // free flight after the bounce (the resting load is the damping model's job)
                if ((xi < -1e-3f && dEta_ > dEtaPrev_ && dSteps_ > 20) || dSteps_ > (int)(0.08f / k)) dam_ = false;
            }
            const float cR = cR_, cA = cA_, cB = cB_, cQ = cQ_;
            // written with differences: rounding of plain coefficients detunes the lowest strings by several cents
            for (int l = 1; l < N; ++l) {
                q[l] = p1[l] + (cR * (p1[l] - p0[l]) + cA * (p1[l + 1] + p1[l - 1] - 2.0f * p1[l]) +
                                cB * (p1[l + 2] + p1[l - 2] - 2.0f * p1[l]) + cQ * (p0[l + 1] + p0[l - 1] - 2.0f * p0[l]));
            }
            q[0] = 0.0f;
            q[N] = b;
            if (F > 0) {
                float g = fC_ * F;
                for (int i = 0; i < c_.hCount; ++i) q[c_.hStart + i] += g * c_.hW[i];
            }
            if (Fd > 0) {
                float g = fC_ * Fd / c_.N;
                for (int i = 0; i < c_.dCount; ++i) q[c_.dStart + i] -= g * c_.dW[i];
            }
            if (dG_ > 0) {
                // felt friction at the contact nodes only, implicit (stable for any strength)
                for (int i = 0; i < c_.dCount; ++i) {
                    const float g = dG_ * c_.dW[i];
                    const int l = c_.dStart + i;
                    q[l] = (q[l] + g * p0[l]) / (1.0f + g);
                }
            }
            if (ham_) {
                float etaN = 2.0f * eta_ - etaPrev_ - k * k * F / hamMass_;
                etaPrev_ = eta_;
                eta_ = etaN;
                ++hamSteps_;
                float vel = eta_ - etaPrev_;
                if ((xi < -1e-3f && vel < 0 && hamSteps_ > 20) || hamSteps_ > (int)(0.2f / k)) {
                    ham_ = false;
                    lastF_ = 0;
                }
            }
            acc += c_.outCoef * (q[N - 1] - b);
            float* t = u0_;
            u0_ = u1_;
            u1_ = u2_;
            u2_ = t;
        }
        out[s] += acc * invOs;
    }
    float probe = u1_[N / 2];
    if (!std::isfinite(probe) || std::fabs(probe) > 1.0f) {
        valid_ = false;
        reset();
        valid_ = false;
    }
}

void FDString::snapshot(float* dst, int npts) const {
    const int N = c_.N;
    for (int i = 0; i < npts; ++i) {
        float x = (float)i * N / (npts - 1);
        int l = std::min((int)x, N - 1);
        float f = x - l;
        dst[i] = u1_[l] * (1 - f) + u1_[l + 1] * f;
    }
}

}  // namespace phy
