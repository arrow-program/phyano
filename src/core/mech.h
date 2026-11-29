// Physical mechanism noises: rigid bodies of the action (keys, pedal levers, the keyframe) strike felt stops
// on wooden structures (keybed, pedal lyre). Each impact is a mass hitting a nonlinear, lossy felt
// (Hunt-Crossley: F = K d^p (1 + lambda d')) on a modal plate / beam; the force the structure passes to the
// case is its support reaction (contact force minus the structure's own inertial forces, Newton's 2nd law).
// That reaction reaches the soundboard through the case and rim (one empirical transmission factor).
#pragma once
#include <vector>

#include "params.h"

namespace phy {

enum MechBody {
    MechKeyBottom,   // key front lands on the front-rail punching (keybed)
    MechKeyRelease,  // key back end lands on the back-rail cloth (keybed)
    MechPedalDown,   // sustain / sostenuto pedal lever bottoms on its felt (pedal lyre)
    MechPedalUp,     // pedal lever returns against its upper stop (pedal lyre)
    MechKeyframe,    // una corda: the whole action slides against its stop (keybed)
};

class MechNoise {
public:
    void build(const Params& p, float fs);
    // x01: position along the keyboard (0 = A0 side, 1 = C8 side); v: body speed at contact [m/s]
    void impact(MechBody b, float x01, int offset, float v, float gain);
    // adds the force reaching the bridge segments (seg: [kBridgeSegs][stride]); src (optional) likewise
    void process(int n, int stride, float* seg, float* src);
    bool active() const { return activeSamples_ > 0 || !bodies_.empty(); }
    void reset();

private:
    struct Structure {
        int M = 0;
        std::vector<float> a1, a2, g, inert;  // modal filters (unit modal force -> displacement), rho*h*int(phi)
        std::vector<float> y1, y2;
        std::vector<float> freq;
        // mode shape evaluation
        enum { Plate, Beam } kind = Plate;
        std::vector<int> mi, ni;
        float Lx = 1, Lz = 1;
        float phiAt(int i, float u, float v) const;
    };
    struct Body {
        int structure = 0;
        int seg0 = 0;
        float segW = 0;
        int off = 0, t = 0;
        float m = 0, K = 0, p = 2.5f, lambda = 0;
        float x = 0, xPrev = 0, dPrev = 0;
        float gain = 1;
        std::vector<float> phi;  // mode shapes at the contact point
        bool done = false;
    };
    Structure st_[2];  // 0 keybed, 1 pedal lyre
    std::vector<Body> bodies_;
    float fs_ = 48000;
    int activeSamples_ = 0;
    float transmission_ = 0.08f;  // share of the case reaction reaching the bridge region (empirical)
    std::vector<float> scratch_;
};

}  // namespace phy
