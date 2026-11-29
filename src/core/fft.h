// Radix-2 FFT (split complex) + real FFT wrapper.
#pragma once
#include <vector>

namespace phy {

class FFT {
public:
    explicit FFT(int n = 0) { init(n); }
    void init(int n);
    int size() const { return n_; }
    // in-place, unnormalised. inverse=true uses +i sign.
    void transform(float* re, float* im, bool inverse) const;

private:
    int n_ = 0;
    std::vector<int> rev_;
    std::vector<float> cos_, sin_;
};

// Real FFT of size n (power of two) through a complex FFT of size n/2.
class RealFFT {
public:
    explicit RealFFT(int n = 0) { init(n); }
    void init(int n);
    int size() const { return n_; }
    // x[n] -> re[n/2+1], im[n/2+1]  (unnormalised)
    void forward(const float* x, float* re, float* im);
    // re/im[n/2+1] -> x[n]  (normalised: inverse(forward(x)) == x)
    void inverse(const float* re, const float* im, float* x);

private:
    int n_ = 0;
    FFT half_;
    std::vector<float> wr_, wi_;      // e^{-2 pi i k / n}
    std::vector<float> tr_, ti_;      // scratch
};

inline int nextPow2(int v) {
    int p = 1;
    while (p < v) p <<= 1;
    return p;
}

}  // namespace phy
