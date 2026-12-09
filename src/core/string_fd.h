// Stiff, lossy string solved with an explicit finite-difference scheme
//   u_tt = c^2 u_xx - kappa^2 u_xxxx - 2 sigma0 u_t + 2 sigma1 u_txx + f_hammer(x,t)
// coupled to a nonlinear hysteretic felt hammer (Stulov model):
//   F = K ( xi^p + alpha d(xi^p)/dt ),  M eta'' = -F
// The FD coefficients are fitted so that the *discrete* scheme reproduces the
// target fundamental and inharmonicity exactly (no numerical detuning).
#pragma once
#include <vector>

namespace phy {

struct FDCoeffs {
    int N = 0;          // grid intervals
    int os = 1;         // time oversampling factor
    float k = 0;        // time step
    float h = 0;        // grid spacing
    float lam2 = 0;     // (c k / h)^2
    float mu2 = 0;      // (kappa k / h^2)^2
    float sigma0 = 0;   // frequency independent loss [1/s]
    float s1c = 0;      // 2 sigma1 k / h^2
    float forceCoef = 0;  // k^2 / (mu h)
    float outCoef = 0;    // T / h  (bridge force from slope)
    float muLin = 0;
    int hStart = 1, hCount = 1;
    float hW[16] = {};
    int dStart = 1, dCount = 0;   // damper felt: contact nodes and weights (mean over the string = 1)
    float dW[32] = {};
    float hamM = 0, hamK = 0, hamP = 2.5f, hamAlpha = 0;
    float fitF0 = 0;    // fundamental realised by the discrete scheme
};

struct FitInput {
    float f0, B, L, T, mu, t60, hfDamp;
    float alpha, hammerWidth, hamM, hamK, hamP, hamAlpha;
    float fs;
    int maxN;
    float lossLin = 0.0f;   // extra decay rate per Hz above f1 [1/(s Hz)] (bridge / soundboard loss, bass)
    float damperPos = 0.0f;  // centre of the damper felt (fraction of the length); 0 = spread over the whole string
    float damperWidth = 0.0f;  // [m]
};
bool fitFDString(const FitInput& in, FDCoeffs& out);

class FDString {
public:
    void init(const FDCoeffs& c);
    void reset();
    // swap in new coefficients while keeping the current vibration (resampled onto the new grid)
    void retune(const FDCoeffs& c);
    // start hammer contact with speed v [m/s] (hammer touching the string at rest position)
    void strike(float v, float massMul = 1.0f, float hardMul = 1.0f);
    // damper head (mass m, felt K d^p (1 + lambda d')) falling onto the string from above at speed v
    void damperLift() { dam_ = false; }
    void damperDrop(float v, float m, float K, float p, float lambda);
    // simulate n output samples, ADDING bridge force to out[]; bridge[] = bridge displacement or null
    void process(float* out, int n, const float* bridge, float dampTarget, float rampCoef);
    // downsample displacement to npts points (for visualisation)
    void snapshot(float* dst, int npts) const;

    const FDCoeffs& coeffs() const { return c_; }
    bool hammerActive() const { return ham_; }
    float hammerEta() const { return eta_; }
    float hammerVel() const { return (eta_ - etaPrev_) / c_.k; }
    float hammerForce() const { return lastF_; }
    float damping() const { return damp_; }
    bool valid() const { return valid_; }
    // bridge end, for an implicit bridge spring: the output force of the last sample is F = F0 - endCoef() * b;
    // moveEnd(db) shifts the end that was used by db and returns the force change
    float endCoef() const { return c_.outCoef; }
    float moveEnd(float db) { u1_[c_.N] += db; return -c_.outCoef * db; }

private:
    void updateCoeffs();
    FDCoeffs c_;
    std::vector<float> buf_[3];
    float* u0_ = nullptr;  // n-1
    float* u1_ = nullptr;  // n
    float* u2_ = nullptr;  // n+1
    float cR_ = 0, cA_ = 0, cB_ = 0, cQ_ = 0, fC_ = 0;
    float damp_ = 0, dampCoeffFor_ = -1;
    bool ham_ = false;
    float eta_ = 0, etaPrev_ = 0, prevXp_ = 0, lastF_ = 0;
    float hamMass_ = 0, hamK_ = 0;
    int hamSteps_ = 0;
    float dG_ = 0;
    bool dam_ = false;
    float dEta_ = 0, dEtaPrev_ = 0, dXiPrev_ = 0, dM_ = 0, dK_ = 0, dP_ = 2.5f, dLam_ = 0;
    int dSteps_ = 0;
    float bPrev_ = 0;
    bool valid_ = true;
};

}  // namespace phy
