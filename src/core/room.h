// Room acoustics: shoebox image-source method in octave bands (with wall absorption,
// air absorption, microphone polar patterns and the reflecting/shadowing piano lid)
// plus a statistical late tail with Eyring decay. Produces impulse responses from each
// soundboard zone to each microphone.
#pragma once
#include <array>
#include <atomic>
#include <memory>
#include <vector>
#include "params.h"
#include "piano_model.h"

namespace phy {

struct IRSet {
    int fs = 48000;
    int len = 0;
    std::vector<float> ir[kNumZones][kNumMics];
    float rt60[kNumBands] = {};
    float tMix = 0;
    int images = 0;
    float directDelayMs[kNumMics] = {};
    std::vector<float> envelopeDb[kNumMics];   // 512 points over len, for display
    double computeMs = 0;
};

float speedOfSound(float tempC);
Vec3 micAimDir(const MicParams& m, const Params& p);
// the capsules actually used for L / R (single-mic modes derive both from mic L)
std::array<MicParams, kNumMics> effectiveMics(const Params& p);
Vec3 pianoCenterWorld(const Params& p);
std::shared_ptr<IRSet> computeRoomIR(const Params& p, int fs, const std::atomic<bool>* cancel = nullptr);

}  // namespace phy
