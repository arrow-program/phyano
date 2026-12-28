// Phyano - physically modelled piano
// Global parameter definitions shared by engine, room simulator, renderer and UI.
#pragma once
#include <array>
#include <cstdint>

namespace phy {

constexpr int kNumKeys = 88;          // A0 (MIDI 21) .. C8 (MIDI 108)
constexpr int kFirstMidi = 21;
constexpr int kNumBands = 7;          // octave bands for room acoustics
constexpr float kBandHz[kNumBands] = {125, 250, 500, 1000, 2000, 4000, 8000};
constexpr int kNumZones = 4;          // radiating zones of the soundboard (bass -> treble)
constexpr int kNumMics = 2;           // stereo pair
constexpr int kBridgeSegs = 12;       // bridge discretisation used for soundboard coupling
constexpr int kMaxStrings = 3;        // unison strings per note
constexpr int kMaxBlock = 2048;
constexpr int kSnapPts = 40;          // string displacement points published for 3D view
constexpr int kGpuMaxPoints = 1024;   // max FD points per string in the GPU kernel

// ---------------------------------------------------------------- strings
struct StringParams {
    float a4Hz = 440.0f;
    float stretch = 1.0f;            // stretch tuning amount (Railsback-like curve multiplier)
    float tensionScale = 1.0f;       // design tension multiplier (changes linear density & inharmonicity)
    float inharmScale = 1.0f;        // stiffness multiplier
    float unisonDetuneCents = 0.4f;  // spread of unison strings
    float tuningErrorCents = 0.0f;   // how far the piano has drifted out of tune (random per key / string)
    float t60Scale = 1.0f;           // fundamental decay time multiplier
    float hfDamp = 0.35f;            // high-frequency loss multiplier (0.55: b3 of Chaigne & Askenfelt 1994, C4)
    float bassLoss = 0.0f;           // extra loss of the bass upper partials (0 = off; 1 makes the bass short and plucked, koto-like)
    int   maxPoints = 256;           // spatial grid cap (quality/CPU trade-off)
    int   stringsMode = 0;           // 0 = real (1/2/3 strings), 1 = 1 string, 2 = up to 2 strings
    float bridgeCoupling = 0.0f;     // feedback of bridge motion into strings (sympathetic resonance)
    bool  sympathetic = false;       // simulate all undamped strings while sustain pedal is down
    float unisonCoupling = 0.8f;     // share of the string loss that goes through the (shared) bridge:
                                     // unison strings couple there -> double decay & beating (Weinreich 1977)
    float longitudinal = 1.0f;       // longitudinal-wave / phantom-partial strength (Bank & Sujbert 2005)
    // second (horizontal) transverse polarisation (Weinreich 1977): the bridge yields easily vertically but
    // little horizontally, so the horizontal motion forms a slowly decaying aftersound; the bridge's oblique
    // motion (cross admittance) couples the two -> double decay & beating even on a single string
    bool  twoPolarizations = true;
    float polCoupling = 0.6f;        // cross admittance  Gc = polCoupling * sqrt(Gv Gh)  (0..0.95, passivity < 1)
    float polHammer = 0.12f;         // horizontal share of the hammer blow (hammer/string misalignment)
    bool operator==(const StringParams&) const = default;
};

// ---------------------------------------------------------------- hammers
enum PianoType { PianoGrand = 0, PianoUpright = 1 };

struct HammerParams {
    // Instrument type. Lives here because every scale-design / geometry function
    // (string lengths, strike line, bridge, case, radiating zones) receives HammerParams.
    int   pianoType = PianoGrand;
    float massScale = 1.0f;
    float hardnessScale = 1.0f;
    float exponentOffset = 0.0f;     // added to felt power-law exponent p
    float hysteresis = 1.0f;         // Stulov relaxation multiplier
    float strikePos = 0.12f;         // striking point as fraction of speaking length (bass)
    float widthMM = 12.0f;           // contact width
    float vMin = 0.3f;               // hammer speed [m/s] at velocity 1
    float vMax = 6.0f;               // hammer speed [m/s] at velocity 127
    float velCurve = 2.4f;           // velocity -> speed exponent (pp..ff spans ~25 dB, as in recordings of a grand)
    float flightMM = 47.0f;          // hammer blow distance (free flight)
    float checkMM = 15.0f;           // backcheck catch position below string
    float actionNoise = 1.0f;        // key-bottom knock transmitted to the soundboard (Askenfelt 1993)
    float releaseNoise = 1.0f;
    float unisonShare = 0.0f;        // 0: every unison string sees the (per-string calibrated) hammer, 1: hammer split by n       // key returning onto the front rail / key frame when released
    bool operator==(const HammerParams&) const = default;
};

// ---------------------------------------------------------------- dampers
struct DamperParams {
    float t60Bass = 0.15f;           // decay time with damper resting on string [s]
    float t60Treble = 0.12f;
    float rampMs = 25.0f;            // felt contact time
    int   lastDampedKey = 70;        // keys above this have no damper (G6: Steinway D, 71 dampers)
    float pedalNoise = 1.0f;         // pedal mechanism: damper rail lifting / felts landing, una-corda shift
    bool operator==(const DamperParams&) const = default;
};

// ---------------------------------------------------------------- soundboard
struct SoundboardParams {
    float thicknessMM = 9.0f;
    float density = 430.0f;          // spruce
    float Ex = 11.0e9f;              // along grain
    float Ey = 0.8e9f;               // across grain (incl. ribs)
    float stiffnessScale = 14.0f;    // boundary/crown/rib stiffening factor
    float lossFactor = 0.025f;       // modal loss factor eta
    float lossHF = 0.6f;             // eta(f) = eta0 * (1 + lossHF * f/1kHz)
    float maxFreqHz = 6000.0f;
    int   maxModes = 360;
    float radiation = 1.0f;
    float hfDirect = 0.25f;          // broadband direct radiation of the bridge (above modal range)
    // Above ~0.5-1 kHz the ribs localise the board's vibration between them and the bridge impedance rises
    // (Giordano 1998; Chaigne, Cotte & Viggiano 2013): the bridge mobility falls ~1/f. 0 = off.
    float ribRolloffHz = 2500.0f;
    float dipoleHz = 250.0f;         // below this the sound of the board's two sides cancels (first-order roll-off, 0 = off)
    float radSlope = 1.0f;           // radiation efficiency below coincidence: sigma = 1 / (1 + (fc/f)^radSlope)
    bool operator==(const SoundboardParams&) const = default;
};

// ---------------------------------------------------------------- room & placement
enum WallId { WallFloor = 0, WallCeiling, WallLeft, WallRight, WallFront, WallBack };

struct RoomParams {
    float W = 14.0f, H = 6.0f, D = 11.0f;     // x, y, z extents [m]
    std::array<int, 6> material = {1, 3, 7, 7, 7, 5};
    float absorbScale = 1.0f;
    int   order = 10;                          // image-source order
    float tempC = 20.0f;
    float humidity = 50.0f;
    float maxIRSec = 2.5f;
    bool  lateTail = true;
    float pianoX = 6.0f, pianoZ = 4.0f;        // piano origin (front centre of keyboard) on floor
    float pianoYawDeg = 0.0f;
    float lidAngleDeg = 35.0f;
    int   micMode = 0;                         // MicPair / MicSingleMono / MicSingleStereo
    float xyAngleDeg = 90.0f;                  // single stereo mic: angle between its two capsules
    bool operator==(const RoomParams&) const = default;
};

enum MicPattern { PatOmni = 0, PatSubcardioid, PatCardioid, PatSupercardioid, PatFigure8, PatCount };
// two separate microphones (L, R) / one microphone heard on both channels / one stereo microphone
// (two coincident capsules at the same point, angled left and right: XY)
enum MicMode { MicPair = 0, MicSingleMono, MicSingleStereo, MicModeCount };

struct MicParams {
    float x = 9.0f, y = 1.7f, z = 4.7f;
    float yawDeg = -90.0f, pitchDeg = -10.0f;
    int   pattern = PatOmni;
    bool  autoAim = true;
    float gainDb = 0.0f;
    bool operator==(const MicParams&) const = default;
};

struct OutputParams {
    float gainDb = 0.0f;
    float fullScalePa = 6.0f;        // pressure mapped to 0 dBFS (room path peaks ~ -2 dBFS on ff chords)
    float roomMix = 1.0f;            // 0 = dry (soundboard only), 1 = room
    bool  limiter = true;
    float tempo = 1.0f;              // MIDI playback speed
    float simSpeed = 1.0f;           // slow motion (simulation time / wall time)
    bool  muteSlowmo = false;
    bool operator==(const OutputParams&) const = default;
};

// ---------------------------------------------------------------- voicing (per-key loudness evening)
// Revision of the built-in string/hammer scale design. Bump it whenever computeKeyPhysics changes what a key
// radiates: a voicing table saved with another revision is recomputed instead of reused.
//   1: grand string tensions after Chabassier et al. 2013 (monochords ~1.8 kN), plain-wire gauges from tension
//   2: grand = Steinway D (per-key lengths, gauges, tensions, hammers), upright = Steinway K-132
constexpr int kScaleRev = 2;

struct VoicingParams {
    bool  enabled = true;
    bool  autoVoice = true;                    // redo automatically when the instrument changes
    bool  valid = false;                       // gainDb holds a computed table
    int   scaleRev = 0;                        // kScaleRev the table was computed with (0 = before revisions)
    std::array<float, kNumKeys> gainDb{};      // string -> bridge transmission correction per key [dB]
    float balanceDb = 0.0f;                    // target tilt: + = stronger bass / softer treble
    bool operator==(const VoicingParams&) const = default;
};

struct Params {
    StringParams str;
    HammerParams ham;
    DamperParams dmp;
    SoundboardParams sb;
    RoomParams room;
    std::array<MicParams, kNumMics> mics;
    OutputParams out;
    VoicingParams voice;
    Params() {
        mics[0].x = 9.2f; mics[0].z = 4.4f;
        mics[1].x = 9.2f; mics[1].z = 5.0f;
    }
};

// ---------------------------------------------------------------- materials
struct Material {
    const char* name;
    float alpha[kNumBands];
};

inline const Material kMaterials[] = {
    {"コンクリート",       {0.01f, 0.01f, 0.02f, 0.02f, 0.02f, 0.03f, 0.04f}},
    {"木の床",             {0.15f, 0.11f, 0.10f, 0.07f, 0.06f, 0.07f, 0.07f}},
    {"絨毯",               {0.02f, 0.06f, 0.14f, 0.37f, 0.60f, 0.65f, 0.65f}},
    {"石膏ボード",         {0.29f, 0.10f, 0.05f, 0.04f, 0.07f, 0.09f, 0.09f}},
    {"吸音パネル",         {0.25f, 0.55f, 0.85f, 0.95f, 0.95f, 0.90f, 0.85f}},
    {"ガラス窓",           {0.35f, 0.25f, 0.18f, 0.12f, 0.07f, 0.04f, 0.04f}},
    {"厚手カーテン",       {0.07f, 0.31f, 0.49f, 0.75f, 0.70f, 0.60f, 0.60f}},
    {"木製パネル(ホール)", {0.28f, 0.22f, 0.17f, 0.09f, 0.10f, 0.11f, 0.11f}},
    {"客席(満席)",         {0.39f, 0.57f, 0.80f, 0.94f, 0.92f, 0.87f, 0.80f}},
    {"レンガ",             {0.03f, 0.03f, 0.03f, 0.04f, 0.05f, 0.07f, 0.08f}},
};
constexpr int kNumMaterials = sizeof(kMaterials) / sizeof(kMaterials[0]);

inline const char* kPatternNames[PatCount] = {"無指向", "ワイドカーディオイド", "カーディオイド",
                                              "スーパーカーディオイド", "双指向(8の字)"};
inline float patternA(int p) {
    switch (p) {
        case PatOmni: return 1.0f;
        case PatSubcardioid: return 0.7f;
        case PatCardioid: return 0.5f;
        case PatSupercardioid: return 0.37f;
        default: return 0.0f;
    }
}

}  // namespace phy
