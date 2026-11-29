#include "room.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

#include "fft.h"

namespace phy {

static constexpr double kPi = 3.14159265358979323846;

float speedOfSound(float tempC) { return 331.3f + 0.606f * tempC; }

Vec3 pianoCenterWorld(const Params& p) {
    Placement pl = placementFrom(p.room);
    return pl.toWorld(pianoCenterLocal(p.ham));
}

Vec3 micAimDir(const MicParams& m, const Params& p) {
    if (m.autoAim) {
        Vec3 c = pianoCenterWorld(p);
        return normalize(c - Vec3{m.x, m.y, m.z});
    }
    float yaw = m.yawDeg * (float)kPi / 180.0f, pitch = m.pitchDeg * (float)kPi / 180.0f;
    // yaw 0 = +z, yaw 90 = +x (left-handed, y up)
    return {std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch)};
}

std::array<MicParams, kNumMics> effectiveMics(const Params& p) {
    std::array<MicParams, kNumMics> m = p.mics;
    if (p.room.micMode == MicSingleMono) {
        m[1] = m[0];
    } else if (p.room.micMode == MicSingleStereo) {
        Vec3 a = micAimDir(p.mics[0], p);
        float yaw = std::atan2(a.x, a.z) * 180.0f / (float)kPi;
        float pitch = std::asin(std::clamp(a.y, -1.0f, 1.0f)) * 180.0f / (float)kPi;
        float half = 0.5f * std::clamp(p.room.xyAngleDeg, 0.0f, 180.0f);
        for (int i = 0; i < 2; ++i) {
            m[i] = p.mics[0];
            m[i].autoAim = false;
            m[i].pitchDeg = pitch;
            m[i].yawDeg = yaw + (i == 0 ? -half : half);  // L capsule looks left, R right
        }
    }
    return m;
}

namespace {

// air attenuation [dB/m] at 20C / 50% RH (ISO 9613-1, approx.)
const float kAirDb[kNumBands] = {0.00044f, 0.0013f, 0.0027f, 0.0047f, 0.0096f, 0.029f, 0.104f};
const float kLidShadow[kNumBands] = {0.85f, 0.7f, 0.5f, 0.35f, 0.25f, 0.18f, 0.12f};
const float kLidReflect[kNumBands] = {0.55f, 0.75f, 0.88f, 0.93f, 0.95f, 0.95f, 0.95f};
const float kLidClosed[kNumBands] = {0.9f, 0.8f, 0.6f, 0.4f, 0.25f, 0.15f, 0.1f};
const float kUpFront[kNumBands] = {0.95f, 0.85f, 0.65f, 0.5f, 0.4f, 0.32f, 0.25f};  // upright, through the cabinet

inline int imgReflFar(int n) { return n >= 0 ? (n + 1) / 2 : (-n) / 2; }
inline int imgReflNear(int n) { return n >= 0 ? n / 2 : (-n + 1) / 2; }
inline double imgCoord(int n, double s, double L) { return (n % 2 == 0) ? n * L + s : (n + 1) * L - s; }

struct LidGeo {
    bool open = false, closed = false;
    float angle = 0;
    Vec3 p0, n;   // plane point & upper normal (piano local)
    const std::vector<Vec2>* outline = nullptr;
    // does a ray from a (local) along dir d hit the lid within maxT?
    bool hit(const Vec3& a, const Vec3& d, float maxT) const {
        float dn = dot(d, n);
        if (std::fabs(dn) < 1e-6f) return false;
        float t = -dot(a - p0, n) / dn;
        if (t <= 1e-4f || t > maxT) return false;
        Vec3 x = a + d * t;
        return lidContainsLocal(x, angle, *outline);
    }
};

}  // namespace

std::shared_ptr<IRSet> computeRoomIR(const Params& p, int fs, const std::atomic<bool>* cancel) {
    auto t0 = std::chrono::steady_clock::now();
    auto out = std::make_shared<IRSet>();
    out->fs = fs;
    const RoomParams& rp = p.room;
    const double W = std::max(2.0f, rp.W), H = std::max(2.0f, rp.H), D = std::max(2.0f, rp.D);
    const double c = speedOfSound(rp.tempC);
    const int O = std::clamp(rp.order, 0, 40);

    // absorption
    double R[6][kNumBands], alpha[6][kNumBands];
    for (int w = 0; w < 6; ++w) {
        int mi = std::clamp(rp.material[w], 0, kNumMaterials - 1);
        for (int b = 0; b < kNumBands; ++b) {
            alpha[w][b] = std::clamp(kMaterials[mi].alpha[b] * rp.absorbScale, 0.001f, 0.99f);
            R[w][b] = std::sqrt(1.0 - alpha[w][b]);
        }
    }
    double area[6] = {W * D, W * D, H * D, H * D, W * H, W * H};
    double S = 0;
    for (double a : area) S += a;
    const double V = W * H * D;
    double humid = std::clamp(rp.humidity, 10.0f, 100.0f);
    double airDb[kNumBands];
    for (int b = 0; b < kNumBands; ++b) airDb[b] = kAirDb[b] * (b >= 4 ? std::sqrt(50.0 / humid) : 1.0);
    double rtMax = 0;
    for (int b = 0; b < kNumBands; ++b) {
        double am = 0;
        for (int w = 0; w < 6; ++w) am += alpha[w][b] * area[w];
        am /= S;
        double m = airDb[b] / 4.343;
        double rt = 0.161 * V / (-S * std::log(1 - am) + 4 * m * V);
        out->rt60[b] = (float)rt;
        rtMax = std::max(rtMax, rt);
    }
    const double rc = O / (1.0 / W + 1.0 / H + 1.0 / D);
    const double tC = std::max(0.01, rc / c);
    out->tMix = (float)tC;
    double lenSec = std::min((double)rp.maxIRSec, std::max(rtMax * 1.05, tC + 0.1));
    if (!rp.lateTail) lenSec = std::min((double)rp.maxIRSec, tC + 0.05);
    const int len = std::max(256, (int)(lenSec * fs));
    out->len = len;

    Placement pl = placementFrom(rp);
    auto outline = caseOutline(p.ham);
    LidGeo lid;
    lid.angle = rp.lidAngleDeg * (float)kPi / 180.0f;
    const bool upright = p.ham.pianoType == PianoUpright;
    lid.open = !upright && rp.lidAngleDeg > 3.0f;
    lid.closed = !upright && !lid.open;
    // upright: the soundboard faces the back; sound toward the player/front passes the cabinet
    // panels (front) or diffracts around the case. Top lid opening lets some HF out upward.
    const float upTopOpen = upright ? std::clamp(rp.lidAngleDeg / 40.0f, 0.0f, 1.0f) : 0.0f;
    lid.p0 = {geo::kLeftX, geo::kRimTopY, 0};
    lid.n = {-std::sin(lid.angle), std::cos(lid.angle), 0};
    lid.outline = &outline;

    const int Nf = nextPow2(len + 4096);
    RealFFT rfft(Nf);
    const int bins = Nf / 2 + 1;
    // band weights
    std::vector<float> bw[kNumBands];
    {
        double lc[kNumBands];
        for (int b = 0; b < kNumBands; ++b) lc[b] = std::log2((double)kBandHz[b]);
        for (int b = 0; b < kNumBands; ++b) bw[b].assign(bins, 0.0f);
        for (int k = 0; k < bins; ++k) {
            double f = std::max(1.0, (double)k * fs / Nf);
            double l = std::log2(f);
            if (l <= lc[0]) { bw[0][k] = 1; continue; }
            if (l >= lc[kNumBands - 1]) { bw[kNumBands - 1][k] = 1; continue; }
            for (int b = 0; b < kNumBands - 1; ++b) {
                if (l >= lc[b] && l < lc[b + 1]) {
                    double t = (l - lc[b]) / (lc[b + 1] - lc[b]);
                    double cw = std::cos(t * kPi * 0.5);
                    bw[b][k] = (float)(cw * cw);
                    bw[b + 1][k] = (float)(1 - cw * cw);
                }
            }
        }
    }

    std::vector<float> band[kNumBands];
    std::vector<float> xbuf(Nf), re(bins), im(bins), accRe(bins), accIm(bins);
    int imageCount = 0;

    for (int z = 0; z < kNumZones; ++z) {
        Vec3 sLocal = zoneCenterLocal(z, p.ham);
        Vec3 sW = pl.toWorld(sLocal);
        sW.x = (float)std::clamp((double)sW.x, 0.05, W - 0.05);
        sW.y = (float)std::clamp((double)sW.y, 0.05, H - 0.05);
        sW.z = (float)std::clamp((double)sW.z, 0.05, D - 0.05);
        // lid mirror source (piano local -> world)
        Vec3 sLid = sLocal - lid.n * (2.0f * dot(sLocal - lid.p0, lid.n));
        Vec3 sLidW = pl.toWorld(sLid);
        bool lidSrcInRoom = sLidW.x > 0 && sLidW.x < W && sLidW.y > 0 && sLidW.y < H && sLidW.z > 0 && sLidW.z < D;

        const auto effMics = effectiveMics(p);
        for (int mi = 0; mi < kNumMics; ++mi) {
            if (cancel && cancel->load()) return nullptr;
            if (mi == 1 && p.room.micMode == MicSingleMono) {  // the same signal on both channels
                out->ir[z][1] = out->ir[z][0];
                out->directDelayMs[1] = out->directDelayMs[0];
                continue;
            }
            const MicParams& mp = effMics[mi];
            Vec3 M = {std::clamp(mp.x, 0.05f, (float)W - 0.05f), std::clamp(mp.y, 0.05f, (float)H - 0.05f),
                      std::clamp(mp.z, 0.05f, (float)D - 0.05f)};
            Vec3 aim = micAimDir(mp, p);
            float A = patternA(mp.pattern);
            float micGain = std::pow(10.0f, mp.gainDb / 20.0f);
            for (int b = 0; b < kNumBands; ++b) band[b].assign(len + 2, 0.0f);
            double firstArrival = 1e9;

            for (int src = 0; src < 2; ++src) {
                if (src == 1 && (!lid.open || !lidSrcInRoom)) continue;
                Vec3 Sw = src == 0 ? sW : sLidW;
                for (int nx = -O; nx <= O; ++nx) {
                    for (int ny = -O; ny <= O; ++ny) {
                        int rem = O - std::abs(nx) - std::abs(ny);
                        if (rem < 0) continue;
                        for (int nz = -rem; nz <= rem; ++nz) {
                            Vec3 I = {(float)imgCoord(nx, Sw.x, W), (float)imgCoord(ny, Sw.y, H),
                                      (float)imgCoord(nz, Sw.z, D)};
                            Vec3 d = M - I;
                            double r = length(d);
                            double t = r / c;
                            if (t * fs >= len - 1) continue;
                            if (rp.lateTail && t > tC * 1.05) continue;
                            Vec3 arr = d * (float)(1.0 / std::max(r, 1e-6));  // direction of travel at mic
                            // direction leaving the (real or lid-image) source
                            Vec3 dInit = {arr.x * ((nx & 1) ? -1.f : 1.f), arr.y * ((ny & 1) ? -1.f : 1.f),
                                          arr.z * ((nz & 1) ? -1.f : 1.f)};
                            Vec3 dInitL = pl.toLocal(Vec3{dInit.x, dInit.y, dInit.z} + Vec3{pl.px, 0, pl.pz});
                            dInitL.y = dInit.y;
                            float lidF[kNumBands];
                            for (int b = 0; b < kNumBands; ++b) lidF[b] = 1.0f;
                            if (src == 0) {
                                if (lid.open && lid.hit(sLocal, dInitL, 3.0f))
                                    for (int b = 0; b < kNumBands; ++b) lidF[b] = kLidShadow[b];
                                if (lid.closed)
                                    for (int b = 0; b < kNumBands; ++b) lidF[b] = kLidClosed[b];
                                if (upright) {
                                    // dInitL.z < 0: leaving toward the front (through the cabinet)
                                    float front = std::clamp(-dInitL.z, 0.0f, 1.0f);
                                    float up = std::clamp(dInitL.y, 0.0f, 1.0f) * upTopOpen;
                                    for (int b = 0; b < kNumBands; ++b) {
                                        float sh = 1.0f - front * (1.0f - kUpFront[b]);
                                        lidF[b] = std::min(1.0f, sh + up * (1.0f - sh) * 0.6f);
                                    }
                                }
                            } else {
                                // a lid-image path is valid only if it passes through the lid
                                if (!lid.hit(sLid, dInitL, 4.0f)) continue;
                                for (int b = 0; b < kNumBands; ++b) lidF[b] = kLidReflect[b];
                            }
                            // mic polar pattern: sound arrives from direction -arr
                            float cosT = -dot(arr, aim);
                            float g = (A + (1 - A) * cosT) * micGain;
                            int cnt[6] = {imgReflNear(nx), imgReflFar(nx), imgReflNear(ny), imgReflFar(ny),
                                          imgReflNear(nz), imgReflFar(nz)};
                            // wall order: floor, ceiling, left, right, front, back
                            int wc[6] = {cnt[2], cnt[3], cnt[0], cnt[1], cnt[4], cnt[5]};
                            double pos = t * fs;
                            int i0 = (int)pos;
                            float fr = (float)(pos - i0);
                            for (int b = 0; b < kNumBands; ++b) {
                                double a = g * lidF[b] / std::max(r, 0.1) * std::pow(10.0, -airDb[b] * r / 20.0);
                                for (int w = 0; w < 6; ++w)
                                    if (wc[w]) a *= std::pow(R[w][b], wc[w]);
                                band[b][i0] += (float)(a * (1 - fr));
                                band[b][i0 + 1] += (float)(a * fr);
                            }
                            if (src == 0 && nx == 0 && ny == 0 && nz == 0) firstArrival = t;
                            ++imageCount;
                        }
                    }
                }
            }
            out->directDelayMs[mi] = (float)(std::min(firstArrival, 1.0) * 1000.0);

            // statistical late tail
            if (rp.lateTail) {
                int w0 = (int)(tC * 0.6 * fs), w1 = (int)(tC * fs);
                int fadeEnd = std::min(len, (int)(tC * 1.05 * fs));
                w1 = std::min(w1, len - 1);
                std::mt19937 rng(1234u + z * 31u + mi * 977u);
                std::normal_distribution<float> nd(0.0f, 1.0f);
                for (int b = 0; b < kNumBands; ++b) {
                    double e = 0;
                    for (int i = w0; i < w1; ++i) e += (double)band[b][i] * band[b][i];
                    double ms = e / std::max(1, w1 - w0);
                    double tref = 0.5 * (w0 + w1) / (double)fs;
                    double decay = 13.8155 / out->rt60[b];
                    for (int i = w0; i < len; ++i) {
                        double t = (double)i / fs;
                        double env = std::sqrt(ms * std::exp(-decay * (t - tref)));
                        float wN = i >= fadeEnd ? 1.0f : (float)(i - w0) / std::max(1, fadeEnd - w0);
                        float nz = nd(rng);
                        band[b][i] = band[b][i] * (1.0f - wN) + (float)(env * nz) * wN;
                    }
                }
            }

            // combine bands
            std::fill(accRe.begin(), accRe.end(), 0.0f);
            std::fill(accIm.begin(), accIm.end(), 0.0f);
            for (int b = 0; b < kNumBands; ++b) {
                std::fill(xbuf.begin(), xbuf.end(), 0.0f);
                std::copy(band[b].begin(), band[b].begin() + len, xbuf.begin());
                rfft.forward(xbuf.data(), re.data(), im.data());
                for (int k = 0; k < bins; ++k) {
                    accRe[k] += re[k] * bw[b][k];
                    accIm[k] += im[k] * bw[b][k];
                }
            }
            rfft.inverse(accRe.data(), accIm.data(), xbuf.data());
            auto& dst = out->ir[z][mi];
            dst.assign(xbuf.begin(), xbuf.begin() + len);
            int fadeN = len / 20;
            for (int i = 0; i < fadeN; ++i) dst[len - 1 - i] *= (float)i / fadeN;
        }
    }
    out->images = imageCount;
    // display envelopes
    for (int mi = 0; mi < kNumMics; ++mi) {
        out->envelopeDb[mi].assign(512, -120.0f);
        int per = std::max(1, len / 512);
        for (int k = 0; k < 512; ++k) {
            float m = 0;
            for (int i = k * per; i < std::min(len, (k + 1) * per); ++i) {
                float v = 0;
                for (int z = 0; z < kNumZones; ++z) v += out->ir[z][mi][i];
                m = std::max(m, std::fabs(v));
            }
            out->envelopeDb[mi][k] = 20.0f * std::log10(std::max(m, 1e-6f));
        }
    }
    out->computeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return out;
}

}  // namespace phy
