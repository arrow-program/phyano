// Parameter presets: built-in instrument/room setups, user presets saved as text files
// (one "key = value" per line), and the "simple mode" macro controls.
#pragma once
#include <filesystem>
#include <string>
#include <vector>

#include "params.h"

namespace phy {

// ---- serialisation of every user-facing parameter (tempo / slow motion are excluded)
std::string paramsToText(const Params& p);
// unknown keys are ignored, missing keys keep the value already in p
void paramsFromText(const std::string& text, Params& p);
bool savePreset(const std::filesystem::path& file, const Params& p, std::string& err);
bool loadPreset(const std::filesystem::path& file, Params& p, std::string& err);

// ---- built-in presets
struct BuiltinPreset {
    const char* name;
    const char* desc;
    void (*apply)(Params& p);
};
const std::vector<BuiltinPreset>& builtinPresets();

// ---- simple mode: a few macro knobs mapped onto the physical parameters
enum Macro {
    MacroBrightness = 0,  // hammer felt hardness + string HF loss
    MacroDynamics,        // range of hammer speeds (pp..ff)
    MacroSustain,         // string decay + soundboard loss
    MacroResonance,       // bridge coupling / sympathetic strings
    MacroDetune,          // unison detune (chorus / honky-tonk)
    MacroRoomSize,        // scales the room (piano & mics keep their relative placement)
    MacroRoomLive,        // wall absorption
    MacroMicDistance,     // mics move along the line to the piano
    MacroCount
};
struct MacroInfo { const char* name; const char* lo; const char* hi; const char* tip; };
const MacroInfo& macroInfo(int m);
// m[i] in [-1, 1], 0 = base unchanged
Params applyMacros(const Params& base, const float m[MacroCount]);

}  // namespace phy
