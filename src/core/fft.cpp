#include "fft.h"

#include <cmath>

namespace phy {

static constexpr double kPi = 3.14159265358979323846;

void FFT::init(int n) {
    n_ = n;
    if (n <= 0) return;
    int bits = 0;
    while ((1 << bits) < n) ++bits;
    rev_.resize(n);
    for (int i = 0; i < n; ++i) {
        int r = 0;
        for (int b = 0; b < bits; ++b)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev_[i] = r;
    }
    cos_.resize(n / 2 + 1);
    sin_.resize(n / 2 + 1);
    for (int i = 0; i <= n / 2; ++i) {
        cos_[i] = (float)std::cos(2 * kPi * i / n);
        sin_[i] = (float)std::sin(2 * kPi * i / n);
    }
}

void FFT::transform(float* re, float* im, bool inverse) const {
    const int n = n_;
    for (int i = 0; i < n; ++i) {
        int r = rev_[i];
        if (r > i) {
            float t = re[i]; re[i] = re[r]; re[r] = t;
            t = im[i]; im[i] = im[r]; im[r] = t;
        }
    }
    const float sg = inverse ? 1.0f : -1.0f;
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        int step = n / len;
        for (int j = 0; j < half; ++j) {
            float wr = cos_[j * step];
            float wi = sg * sin_[j * step];
            for (int i = j; i < n; i += len) {
                int b = i + half;
                float tr = re[b] * wr - im[b] * wi;
                float ti = re[b] * wi + im[b] * wr;
                re[b] = re[i] - tr;
                im[b] = im[i] - ti;
                re[i] += tr;
                im[i] += ti;
            }
        }
    }
}

void RealFFT::init(int n) {
    n_ = n;
    if (n < 2) return;
    half_.init(n / 2);
    wr_.resize(n / 2 + 1);
    wi_.resize(n / 2 + 1);
    for (int k = 0; k <= n / 2; ++k) {
        wr_[k] = (float)std::cos(2 * kPi * k / n);
        wi_[k] = (float)-std::sin(2 * kPi * k / n);
    }
    tr_.resize(n / 2);
    ti_.resize(n / 2);
}

void RealFFT::forward(const float* x, float* re, float* im) {
    const int M = n_ / 2;
    for (int k = 0; k < M; ++k) {
        tr_[k] = x[2 * k];
        ti_[k] = x[2 * k + 1];
    }
    half_.transform(tr_.data(), ti_.data(), false);
    for (int k = 0; k <= M; ++k) {
        int a = k % M;           // Z[k]
        int b = (M - k) % M;     // Z[M-k]
        float zr = tr_[a], zi = ti_[a];
        float cr = tr_[b], ci = -ti_[b];  // conj(Z[M-k])
        float er = 0.5f * (zr + cr), ei = 0.5f * (zi + ci);
        // O = (Z - conj) / (2i) = -i/2 (Z - conj)
        float dr = zr - cr, di = zi - ci;
        float orr = 0.5f * di, oi = -0.5f * dr;
        float wr = wr_[k], wi = wi_[k];
        re[k] = er + (orr * wr - oi * wi);
        im[k] = ei + (orr * wi + oi * wr);
    }
}

void RealFFT::inverse(const float* re, const float* im, float* x) {
    const int M = n_ / 2;
    for (int k = 0; k < M; ++k) {
        float xr = re[k], xi = im[k];
        float cr = re[M - k], ci = -im[M - k];  // conj(X[M-k])
        float er = 0.5f * (xr + cr), ei = 0.5f * (xi + ci);
        float dr = 0.5f * (xr - cr), di = 0.5f * (xi - ci);
        // O = D * W^{-k}, W^{-k} = conj(w)
        float wr = wr_[k], wi = -wi_[k];
        float orr = dr * wr - di * wi;
        float oi = dr * wi + di * wr;
        // Z = E + i O
        tr_[k] = er - oi;
        ti_[k] = ei + orr;
    }
    half_.transform(tr_.data(), ti_.data(), true);
    const float s = 1.0f / M;
    for (int k = 0; k < M; ++k) {
        x[2 * k] = tr_[k] * s;
        x[2 * k + 1] = ti_[k] * s;
    }
}

}  // namespace phy
