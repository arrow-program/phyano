// Soundboard: orthotropic plate solved in its modal basis.
// Bridge forces (per bridge segment) excite modes; the radiated pressure of each zone is
// the modal acceleration weighted by mode shape and radiation efficiency.
#pragma once
#include <vector>
#include "params.h"
#include "thread_pool.h"

namespace phy {

class Soundboard {
public:
    void build(const SoundboardParams& p, const HammerParams& hp, float fs);
    void reset();
    // seg:   kBridgeSegs x n   bridge forces [N]
    // zones: kNumZones x n     output (pressure * metre, i.e. p at 1 m)
    // disp:  kBridgeSegs x n   bridge displacement (only if wantDisp)
    // seg: all bridge forces (radiation). srcSeg (optional): forces of the struck strings only; the bridge
    // motion they cause is written to disp (drives the sympathetic strings, never fed back -> always stable)
    void process(const float* seg, int n, int stride, float* zones, float* disp, const float* srcSeg, ThreadPool* pool);
    int numModes() const { return M_; }
    float lowestMode() const { return M_ ? freq_[0] : 0; }
    float coincidence() const { return fc_; }
    const std::vector<float>& modeFreqs() const { return freq_; }

private:
    int M_ = 0;
    float fs_ = 48000;
    float fc_ = 0;
    std::vector<float> freq_, a1_, a2_, g_;
    std::vector<float> y1_, y2_;                // modal displacement states
    std::vector<float> yS1_, yS2_;              // modal states driven by struck strings only (-> disp)
    std::vector<float> phiIn_;                  // [s][M]
    std::vector<float> wOut_;                   // [z][M]
    float hfGain_ = 0;
    float hpState_[kBridgeSegs] = {}, hpPrev_[kBridgeSegs] = {};
    float hpCoef_ = 0;
    float dipCoef_ = 1;                    // 1: off
    float dipX_[kNumZones] = {}, dipY_[kNumZones] = {};
    float zoneSeg_[kNumZones][kBridgeSegs] = {};
    float accState_[kNumZones][2] = {};
    std::vector<float> scratch_;                // per chunk zone partials
};

}  // namespace phy
