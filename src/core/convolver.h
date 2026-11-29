// Uniformly partitioned overlap-save convolution (multi input -> multi output matrix)
// used to render the room impulse responses in real time.
#pragma once
#include <memory>
#include <vector>
#include "fft.h"
#include "params.h"
#include "room.h"
#include "thread_pool.h"

namespace phy {

class MatrixConvolver {
public:
    void init(int blockSize);
    // prepare partitions from an IR set (may be called from a worker thread)
    struct Kernel {
        int parts = 0;
        int B = 0;
        // [in][out][part] -> re/im (B+1 each)
        std::vector<float> re, im;
        size_t idx(int i, int o, int p) const { return (((size_t)i * kNumMics + o) * parts + p) * (B + 1); }
    };
    static std::shared_ptr<Kernel> makeKernel(const IRSet& ir, int blockSize);
    void setKernel(std::shared_ptr<Kernel> k);   // audio thread (crossfades)
    bool hasKernel() const { return (bool)cur_; }
    // in: kNumZones x B (stride B), out: kNumMics x B
    void process(const float* in, float* out, ThreadPool* pool);
    void reset();
    int blockSize() const { return B_; }

private:
    void convolve(const Kernel& k, float* out, ThreadPool* pool);
    int B_ = 0;
    int maxParts_ = 0;
    int fdlPos_ = 0;
    std::shared_ptr<Kernel> cur_, old_;
    std::vector<float> xRe_, xIm_;      // [in][maxParts][B+1]
    std::vector<float> inHist_;          // [in][2B]
    std::vector<float> partRe_, partIm_; // per task partial spectra
    std::vector<RealFFT> ffts_;          // one per task
    std::vector<float> tmp_;             // per task time buffer
    std::vector<float> oldOut_;
};

}  // namespace phy
