#include "mech.h"

#include <algorithm>
#include <cmath>

namespace phy {

static constexpr double kPi = 3.14159265358979323846;

float MechNoise::Structure::phiAt(int i, float u, float v) const {
    if (kind == Beam) return (float)std::sin(mi[i] * kPi * u);
    return (float)(std::sin(mi[i] * kPi * u) * std::sin(ni[i] * kPi * v));
}

void MechNoise::build(const Params& p, float fs) {
    fs_ = fs;
    const double T = 1.0 / fs;
    auto addMode = [&](Structure& s, double f, double eta, double Mmod, double inert) {
        double w = 2 * kPi * f;
        double zeta = 0.5 * eta;
        double wd = w * std::sqrt(std::max(1e-6, 1 - zeta * zeta));
        double r = std::exp(-zeta * w * T);
        s.a1.push_back((float)(2 * r * std::cos(wd * T)));
        s.a2.push_back((float)(r * r));
        s.g.push_back((float)(T * r * std::sin(wd * T) / (wd * Mmod)));
        s.inert.push_back((float)inert);
        s.freq.push_back((float)f);
    };
    const double fMax = std::min(5000.0, 0.45 * fs);
    // keybed: plywood plate under the keys, simply supported on the case
    {
        Structure& s = st_[0];
        s = Structure();
        s.kind = Structure::Plate;
        const double Lx = p.ham.pianoType == PianoUpright ? 1.40 : 1.45, Lz = 0.55, h = 0.035;
        const double E = 1.2e10, rho = 650, nu = 0.3, eta = 0.03;
        const double D = E * h * h * h / (12 * (1 - nu * nu)), rh = rho * h;
        const double Mmod = rh * Lx * Lz / 4;
        struct Md { double f; int m, n; };
        std::vector<Md> md;
        for (int m = 1; m < 60; ++m)
            for (int n = 1; n < 30; ++n) {
                double f = 0.5 * kPi * std::sqrt(D / rh) * (m * m / (Lx * Lx) + n * n / (Lz * Lz));
                if (f < fMax) md.push_back({f, m, n});
            }
        std::sort(md.begin(), md.end(), [](const Md& a, const Md& b) { return a.f < b.f; });
        if (md.size() > 64) md.resize(64);
        for (auto& q : md) {
            double inert = rh * Lx * Lz * (1 - std::cos(q.m * kPi)) * (1 - std::cos(q.n * kPi)) / (q.m * q.n * kPi * kPi);
            addMode(s, q.f, eta * (1 + q.f / 2000.0), Mmod, inert);
            s.mi.push_back(q.m);
            s.ni.push_back(q.n);
        }
        s.Lx = (float)Lx; s.Lz = (float)Lz;
        s.M = (int)s.a1.size();
    }
    // pedal lyre: hardwood beam carrying the pedal rods, held at both ends
    {
        Structure& s = st_[1];
        s = Structure();
        s.kind = Structure::Beam;
        const double L = 0.75, b = 0.08, hh = 0.04, E = 1.2e10, rho = 650, eta = 0.04;
        const double A = b * hh, I = b * hh * hh * hh / 12;
        for (int n = 1; n < 40; ++n) {
            double f = std::pow(n * kPi / L, 2.0) * std::sqrt(E * I / (rho * A)) / (2 * kPi);
            if (f > fMax) break;
            double inert = rho * A * L * (1 - std::cos(n * kPi)) / (n * kPi);
            addMode(s, f, eta * (1 + f / 2000.0), rho * A * L / 2, inert);
            s.mi.push_back(n);
            s.ni.push_back(0);
        }
        s.Lx = (float)L;
        s.M = (int)s.a1.size();
    }
    for (auto& s : st_) {
        s.y1.assign(s.M, 0.0f);
        s.y2.assign(s.M, 0.0f);
    }
    bodies_.clear();
    activeSamples_ = 0;
}

void MechNoise::reset() {
    for (auto& s : st_) {
        std::fill(s.y1.begin(), s.y1.end(), 0.0f);
        std::fill(s.y2.begin(), s.y2.end(), 0.0f);
    }
    bodies_.clear();
    activeSamples_ = 0;
}

void MechNoise::impact(MechBody type, float x01, int offset, float v, float gain) {
    if (gain <= 0 || v <= 0 || bodies_.size() > 48) return;
    Body b;
    float u = 0.5f, w = 0.5f;
    x01 = std::clamp(x01, 0.0f, 1.0f);
    // felt data: K [N/m^p] and p of compressed felt, lambda (Hunt-Crossley loss, restitution ~0.3) [s/m]
    switch (type) {
        case MechKeyBottom:   // key + reflected action inertia at the key front, front-rail punching
            b.structure = 0; b.m = 0.06f; b.K = 3e10f; b.p = 2.5f; b.lambda = 1.5f;
            u = 0.04f + 0.92f * x01; w = 0.12f;
            break;
        case MechKeyRelease:  // key falling back onto the back-rail cloth
            b.structure = 0; b.m = 0.04f; b.K = 5e9f; b.p = 2.5f; b.lambda = 2.0f;
            u = 0.04f + 0.92f * x01; w = 0.75f;
            break;
        case MechPedalDown:   // pedal lever (foot + linkage) against the felt under the pedal
            b.structure = 1; b.m = 0.5f; b.K = 5e9f; b.p = 2.5f; b.lambda = 1.5f;
            u = 0.35f + 0.3f * x01;
            break;
        case MechPedalUp:     // lever thrown back by its spring against the upper stop
            b.structure = 1; b.m = 0.5f; b.K = 3e9f; b.p = 2.5f; b.lambda = 1.5f;
            u = 0.35f + 0.3f * x01;
            break;
        case MechKeyframe:    // the whole action (keys, wippens, hammers) sliding against its stop
            b.structure = 0; b.m = 5.0f; b.K = 2e9f; b.p = 2.5f; b.lambda = 1.5f;
            u = 0.98f; w = 0.5f;
            break;
    }
    const Structure& s = st_[b.structure];
    b.phi.resize(s.M);
    for (int i = 0; i < s.M; ++i) b.phi[i] = s.phiAt(i, u, w);
    // the case carries the reaction to the rim; it enters the board at the bridge region nearest the keys
    float sx = x01 * (kBridgeSegs - 1);
    b.seg0 = std::clamp((int)sx, 0, kBridgeSegs - 2);
    b.segW = std::clamp(sx - b.seg0, 0.0f, 1.0f);
    b.off = offset;
    b.x = 0;
    b.xPrev = -v / fs_;
    b.dPrev = 0;
    b.gain = gain;
    bodies_.push_back(std::move(b));
}

void MechNoise::process(int n, int stride, float* seg, float* src) {
    if (!active()) return;
    const float fs2 = fs_ * fs_;
    const float invFs2 = 1.0f / fs2;
    const int maxT = (int)(0.2f * fs_);
    int segOf[2] = {5, 5};
    float segW[2] = {0, 0};
    for (auto& b : bodies_) { segOf[b.structure] = b.seg0; segW[b.structure] = b.segW; }
    std::vector<float>& in = scratch_;
    for (int t = 0; t < n; ++t) {
        for (int si = 0; si < 2; ++si) {
            Structure& s = st_[si];
            if (s.M == 0) continue;
            in.assign(s.M, 0.0f);
            float Ftot = 0;
            bool any = false;
            for (auto& b : bodies_) {
                if (b.structure != si || b.done || t < b.off) continue;
                any = true;
                // structure displacement under the felt
                float wc = 0;
                for (int i = 0; i < s.M; ++i) wc += b.phi[i] * s.y1[i];
                float d = b.x - wc;
                float F = 0;
                if (d > 0) {
                    float dd = (d - b.dPrev) * fs_;
                    F = b.K * std::pow(d, b.p) * (1 + b.lambda * dd);
                    if (F < 0) F = 0;
                }
                float xn = 2 * b.x - b.xPrev - F / b.m * invFs2;
                b.xPrev = b.x;
                b.x = xn;
                b.dPrev = d;
                ++b.t;
                if ((b.t > (int)(0.004f * fs_) && d < 0 && b.x < b.xPrev) || b.t > maxT) b.done = true;
                F *= b.gain;
                Ftot += F;
                for (int i = 0; i < s.M; ++i) in[i] += b.phi[i] * F;
            }
            if (any) activeSamples_ = std::max(activeSamples_, (int)(0.8f * fs_));
            // modes; support reaction = contact force - inertial force of the structure
            float inertF = 0;
            for (int i = 0; i < s.M; ++i) {
                float yn = s.a1[i] * s.y1[i] - s.a2[i] * s.y2[i] + s.g[i] * in[i];
                float acc = (yn - 2 * s.y1[i] + s.y2[i]) * fs2;
                inertF += s.inert[i] * acc;
                s.y2[i] = s.y1[i];
                s.y1[i] = yn;
            }
            const float R = transmission_ * (Ftot - inertF);
            float* s0 = seg + (size_t)segOf[si] * stride;
            float* s1 = seg + (size_t)(segOf[si] + 1) * stride;
            s0[t] += R * (1 - segW[si]);
            s1[t] += R * segW[si];
            if (src) {
                src[(size_t)segOf[si] * stride + t] += R * (1 - segW[si]);
                src[(size_t)(segOf[si] + 1) * stride + t] += R * segW[si];
            }
        }
        if (activeSamples_ > 0) --activeSamples_;
    }
    for (auto& b : bodies_) b.off = 0;
    bodies_.erase(std::remove_if(bodies_.begin(), bodies_.end(), [](const Body& b) { return b.done; }), bodies_.end());
    if (activeSamples_ <= 0 && bodies_.empty()) reset();
}

}  // namespace phy
