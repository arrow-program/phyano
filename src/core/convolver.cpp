#include "convolver.h"

#include <algorithm>
#include <cstring>

namespace phy {

static constexpr int kChunks = 4;
static constexpr int kMaxPartsCap = 4096;

void MatrixConvolver::init(int blockSize) {
    B_ = blockSize;
    maxParts_ = 0;
    cur_.reset();
    old_.reset();
    const int bins = B_ + 1;
    inHist_.assign((size_t)kNumZones * 2 * B_, 0.0f);
    int tasks = kNumMics * kChunks;
    partRe_.assign((size_t)tasks * bins, 0.0f);
    partIm_.assign((size_t)tasks * bins, 0.0f);
    ffts_.clear();
    for (int i = 0; i < tasks + 1; ++i) ffts_.emplace_back(2 * B_);
    tmp_.assign((size_t)(tasks + 1) * 2 * B_, 0.0f);
    oldOut_.assign((size_t)kNumMics * B_, 0.0f);
    fdlPos_ = 0;
}

std::shared_ptr<MatrixConvolver::Kernel> MatrixConvolver::makeKernel(const IRSet& ir, int B) {
    auto k = std::make_shared<Kernel>();
    k->B = B;
    k->parts = std::min(kMaxPartsCap, std::max(1, (ir.len + B - 1) / B));
    const int bins = B + 1;
    k->re.assign((size_t)kNumZones * kNumMics * k->parts * bins, 0.0f);
    k->im.assign(k->re.size(), 0.0f);
    RealFFT fft(2 * B);
    std::vector<float> buf(2 * B);
    for (int i = 0; i < kNumZones; ++i)
        for (int o = 0; o < kNumMics; ++o) {
            const auto& h = ir.ir[i][o];
            for (int p = 0; p < k->parts; ++p) {
                std::fill(buf.begin(), buf.end(), 0.0f);
                for (int t = 0; t < B; ++t) {
                    size_t idx = (size_t)p * B + t;
                    if (idx < h.size()) buf[t] = h[idx];
                }
                size_t off = k->idx(i, o, p);
                fft.forward(buf.data(), &k->re[off], &k->im[off]);
            }
        }
    return k;
}

void MatrixConvolver::setKernel(std::shared_ptr<Kernel> k) {
    if (!k || k->B != B_) return;
    if (k->parts > maxParts_) {
        // grow the frequency-domain delay line (history is lost on growth)
        maxParts_ = k->parts;
        xRe_.assign((size_t)kNumZones * maxParts_ * (B_ + 1), 0.0f);
        xIm_.assign(xRe_.size(), 0.0f);
        fdlPos_ = 0;
        old_.reset();
        cur_ = k;
        return;
    }
    old_ = cur_;
    cur_ = k;
}

void MatrixConvolver::reset() {
    std::fill(xRe_.begin(), xRe_.end(), 0.0f);
    std::fill(xIm_.begin(), xIm_.end(), 0.0f);
    std::fill(inHist_.begin(), inHist_.end(), 0.0f);
}

void MatrixConvolver::convolve(const Kernel& k, float* out, ThreadPool* pool) {
    const int bins = B_ + 1;
    const int parts = std::min(k.parts, maxParts_);
    const int tasks = kNumMics * kChunks;
    auto task = [&](int t) {
        int o = t / kChunks, ch = t % kChunks;
        int p0 = parts * ch / kChunks, p1 = parts * (ch + 1) / kChunks;
        float* yr = &partRe_[(size_t)t * bins];
        float* yi = &partIm_[(size_t)t * bins];
        std::fill(yr, yr + bins, 0.0f);
        std::fill(yi, yi + bins, 0.0f);
        for (int i = 0; i < kNumZones; ++i) {
            for (int p = p0; p < p1; ++p) {
                int slot = fdlPos_ - p;
                if (slot < 0) slot += maxParts_;
                const float* __restrict xr = &xRe_[((size_t)i * maxParts_ + slot) * bins];
                const float* __restrict xi = &xIm_[((size_t)i * maxParts_ + slot) * bins];
                size_t off = k.idx(i, o, p);
                const float* __restrict hr = &k.re[off];
                const float* __restrict hi = &k.im[off];
                for (int b = 0; b < bins; ++b) {
                    yr[b] += xr[b] * hr[b] - xi[b] * hi[b];
                    yi[b] += xr[b] * hi[b] + xi[b] * hr[b];
                }
            }
        }
    };
    if (pool) pool->parallelFor(tasks, task);
    else
        for (int t = 0; t < tasks; ++t) task(t);
    for (int o = 0; o < kNumMics; ++o) {
        float* yr = &partRe_[(size_t)(o * kChunks) * bins];
        float* yi = &partIm_[(size_t)(o * kChunks) * bins];
        for (int ch = 1; ch < kChunks; ++ch) {
            const float* ar = &partRe_[(size_t)(o * kChunks + ch) * bins];
            const float* ai = &partIm_[(size_t)(o * kChunks + ch) * bins];
            for (int b = 0; b < bins; ++b) { yr[b] += ar[b]; yi[b] += ai[b]; }
        }
        float* tb = &tmp_[0];
        ffts_[0].inverse(yr, yi, tb);
        std::memcpy(out + (size_t)o * B_, tb + B_, sizeof(float) * B_);
    }
}

void MatrixConvolver::process(const float* in, float* out, ThreadPool* pool) {
    if (!cur_ || maxParts_ == 0) {
        std::memset(out, 0, sizeof(float) * kNumMics * B_);
        return;
    }
    const int bins = B_ + 1;
    fdlPos_ = (fdlPos_ + 1) % maxParts_;
    for (int i = 0; i < kNumZones; ++i) {
        float* hist = &inHist_[(size_t)i * 2 * B_];
        std::memmove(hist, hist + B_, sizeof(float) * B_);
        std::memcpy(hist + B_, in + (size_t)i * B_, sizeof(float) * B_);
        ffts_[0].forward(hist, &xRe_[((size_t)i * maxParts_ + fdlPos_) * bins],
                         &xIm_[((size_t)i * maxParts_ + fdlPos_) * bins]);
    }
    convolve(*cur_, out, pool);
    if (old_) {
        convolve(*old_, oldOut_.data(), pool);
        for (int o = 0; o < kNumMics; ++o)
            for (int t = 0; t < B_; ++t) {
                float w = (float)(t + 1) / B_;
                size_t i = (size_t)o * B_ + t;
                out[i] = out[i] * w + oldOut_[i] * (1 - w);
            }
        old_.reset();
    }
}

}  // namespace phy
