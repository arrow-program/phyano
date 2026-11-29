// Automatic voicing ("整音"): piano technicians even out the loudness of the keys by working the hammer
// felt. Here every (sampled) key is played once at mezzo-forte through the full physical model, the
// A-weighted energy radiated by the soundboard is measured, and a per-key correction of the
// string -> bridge transmission is derived so the keyboard follows a target loudness curve.
#pragma once
#include <array>
#include <atomic>

#include "params.h"

namespace phy {

float voicingTargetDb(int key, float balanceDb = 0.0f);  // target A-weighted level relative to the middle

struct VoicingResult {
    std::array<float, kNumKeys> gainDb{};      // correction to apply
    std::array<float, kNumKeys> measuredDb{};  // radiated level before correction (relative)
};

// runs on the calling thread (uses its own worker threads); a few seconds of CPU
bool computeVoicing(const Params& p, VoicingResult& out, const std::atomic<bool>* cancel = nullptr,
                    std::atomic<float>* progress = nullptr);

// the parameters that change how the instrument radiates (voicing must be redone when they change)
bool voicingInputsEqual(const Params& a, const Params& b);

}  // namespace phy
