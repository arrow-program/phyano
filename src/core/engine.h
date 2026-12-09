// Real-time / offline piano engine: sequencer, key & pedal mechanics, hammer action,
// string FD simulation (CPU threads or GPU compute), soundboard, room convolution.
#pragma once
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

#include "convolver.h"
#include "midi_file.h"
#include "params.h"
#include "piano_model.h"
#include "mech.h"
#include "soundboard.h"
#include "string_fd.h"
#include "thread_pool.h"

namespace phy {

enum HammerState { HRest = 0, HFlight, HContact, HFree, HCaught };

struct NoteEvent {
    int off;
    int type;     // 0 = contact (strike), 1 = damper target
    float v;      // speed or damper factor
    int soft;     // una corda
};

struct NoteVoice {
    int key = 0;
    KeyPhysics kp{};
    FDString str[kMaxStrings];
    FDCoeffs coeffs[kMaxStrings];
    int nStr = 0;
    bool simActive = false;
    bool needsRebuild = false;
    // mechanics
    bool keyDown = false;
    int held = 0;
    bool sostHeld = false;
    int hState = HRest;
    float hPos = -0.047f, hVel = 0;
    float launchPos = -0.047f;
    int64_t launchSample = 0, contactSample = -1;
    float strikeV = 0;
    int strikeSoft = 0;
    bool struck[kMaxStrings] = {};
    float damperFactor = 1.0f;     // 1 = damper fully on the strings (latest, engine level)
    float curDamp = 1.0f;          // damper factor while processing the block (sample accurate)
    float damperVis = 0.0f;        // 0 = resting, 1 = lifted
    float keyVis = 0.0f;
    float level = 0.0f;
    // per block
    NoteEvent ev[48];
    int nev = 0;
    float out[kMaxBlock];
    float peak = 0;
    int quiet = 0;
    int seg0 = 0;
    float segW = 0;
    bool source = false;  // struck since it was last damped: drives the sympathetic strings, does not listen
    // bridge-local coupling of the unison strings: a dashpot (resistance R) shared by the strings of the key
    float bridgeX = 0;        // local bridge displacement [m] (vertical)
    float bridgeInvR = 0;     // vertical admittance Gv = 1/R [s/kg]; 0 = off
    // second transverse polarisation (horizontal)
    FDString strH[kMaxStrings];
    FDCoeffs coeffsH[kMaxStrings];
    bool pol2 = false;
    float bridgeC = 0;        // bridge compliance [m/N] (spring part of the bridge admittance)
    float bridgeY = 0;        // horizontal bridge displacement
    float gH = 0, gC = 0;     // horizontal and cross admittance [s/kg]
    float polOut = 0;         // horizontal force -> vertical bridge motion (Gc / Gv): what reaches the board
    // longitudinal waves: tension-modulation force (EA/2) u_x^2 at the bridge, filtered by the longitudinal modes
    static constexpr int kLongModes = 8;
    float longK = 0;          // EA / (2 T^2): F_L = longK * F_T^2
    int nLong = 0;
    float lA1[kLongModes] = {}, lA2[kLongModes] = {}, lG[kLongModes] = {}, lY1[kLongModes] = {}, lY2[kLongModes] = {};
    float lHp = 0, lHpX = 0;  // DC blocker state
    float voiceGain = 1.0f;   // voicing: string -> bridge transmission correction
    // GPU readback (hammer state per string)
    bool gHam[kMaxStrings] = {};
    float gEta[kMaxStrings] = {}, gVel[kMaxStrings] = {};
    int gpuSlot[kMaxStrings] = {-1, -1, -1};
};

struct VisualFrame {
    int64_t simSample = 0;
    double songTime = 0;
    bool playing = false;
    float sustain = 0, soft = 0, sost = 0;
    float key[kNumKeys];
    float hammer[kNumKeys];
    float damper[kNumKeys];
    float level[kNumKeys];
    float str[kNumKeys][kSnapPts];
};

struct EngineStats {
    float load = 0;           // block compute time / block duration
    int activeNotes = 0;
    int activeStrings = 0;
    long long gridPoints = 0; // per sample
    int modes = 0;
    float lowestMode = 0;
    float peakL = 0, peakR = 0;
    int underruns = 0;
};

class IStringBackend {
public:
    virtual ~IStringBackend() = default;
    virtual const char* name() const = 0;
    // notes whose strings were (re)built
    virtual void rebuild(std::vector<NoteVoice>& notes) = 0;
    // simulate the given notes for B samples, writing note->out and hammer readback
    virtual void process(std::vector<NoteVoice*>& act, int B, const float* bridgeDisp, float coupling,
                         float rampCoef) = 0;
    virtual void resetNote(NoteVoice& n) = 0;
};

class Engine {
public:
    Engine(int fs, int blockSize, int threads, bool realtime);
    ~Engine();

    // ----- control (any thread)
    void setParams(const Params& p);
    void setSong(std::shared_ptr<Song> s);
    void play();
    void pause();
    void stop();
    void seek(double t);
    void liveNote(int key, int vel);     // vel 0 = release
    void livePedal(int cc, int value);
    void setKernel(std::shared_ptr<MatrixConvolver::Kernel> k);
    // must be called before rendering starts (not thread safe)
    void setBackend(IStringBackend* b) { backend_ = b; applyParams(P_, true); }

    // ----- audio
    void renderRealtime(float* interleaved, int frames);
    // debug: soundboard zone pressures and bridge segment forces of the last block ([zone][B], [seg][B])
    const float* debugZones() const { return zones_.data(); }
    const float* debugSegs() const { return segDbg_.data(); }
    std::vector<float> segDbg_;
    void processBlock(float* outL, float* outR);   // one block (offline)

    // ----- state for UI
    bool isPlaying() const { return playing_.load(); }
    double songTime() const { return songTimeAt_.load(); }
    std::shared_ptr<Song> song() const;
    int64_t heardSample() const { return heard_.load(); }
    bool getFrame(int64_t sample, VisualFrame& f);
    EngineStats stats() const;
    int sampleRate() const { return fs_; }
    int blockSize() const { return B_; }
    std::vector<FDCoeffs> keyCoeffs(int key) const;
    KeyPhysics keyPhysics(int key) const;

private:
    struct Cmd {
        int type;   // 0 play,1 pause,2 stop,3 seek,4 song,5 note,6 pedal,7 params,8 kernel
        double t = 0;
        int a = 0, b = 0;
        std::shared_ptr<Song> song;
        std::shared_ptr<Params> params;
        std::shared_ptr<MatrixConvolver::Kernel> kernel;
    };
    void push(Cmd c);
    void handleCommands();
    void applyParams(const Params& p, bool force);
    void rebuildNote(NoteVoice& n, bool keepState = false);
    MechNoise mech_;  // key / pedal / keyframe impacts on keybed and pedal lyre
    int mechType_ = -1;
    // reactive (spring) part of the bridge: alone it lowers a string by kBridgeReact (relative); it locks slightly
    // mistuned unison strings into in-phase / out-of-phase modes, so upper partials keep their aftersound
    // (with a purely resistive bridge they decay at the full rate: plucked, guitar-like mid range)
    static constexpr float kBridgeReact = 6e-4f;
    static constexpr float kDampHoriz = 0.6f;      // the felt holds sideways motion less firmly than up-down motion
    // mechanism noise at slider 1.00 (the raw impacts drown soft treble notes; pedal level is an estimate)
    static constexpr float kActionLevel = 0.3f, kPedalLevel = 0.2f;
    static constexpr float kDamperDropV = 0.12f;   // [m/s] damper head speed when it meets the string (the returning key lowers it)
    static constexpr float kDamperMass = 0.025f;   // [kg] damper head + wire + share of the underlever
    static constexpr float kDamperFeltK = 2e7f;    // [N/m^2.5] soft damper felt
    static constexpr float kLongBridgeMix = 0.05f;  // share of the axial string force that drives the board
                                                    // (downbearing angle + bridge rocking)
    static constexpr float kPolHorizAdmit = 0.2f;    // Gh / Gv: the bridge yields ~5x less horizontally
    static constexpr float kPolDetuneCents = 0.25f;  // horizontal vs vertical effective tuning
    void resetAll();
    void doSeek(double t);
    double songTimeOfSample(int64_t s) const;
    int64_t sampleOfSongTime(double t) const;
    void keyDownAt(int key, int vel, int64_t contactSample, int64_t launchSample);
    void keyUp(int key);
    void updateDampers(int off);
    float pedalDamp() const;
    void processNoteCPU(NoteVoice& nv, int B, const float* bridgeDisp, float coupling, float rampCoef);
    void advanceMechanics(NoteVoice& nv, int from, int to);
    void captureSnap(NoteVoice& nv, int frameIdx);
    void publishFrames(int nFrames);

    const int fs_;
    const int B_;
    const bool realtime_;
    std::unique_ptr<ThreadPool> pool_;
    IStringBackend* backend_ = nullptr;

    Params P_;
    bool paramsInit_ = false;
    std::vector<NoteVoice> notes_;
    Soundboard sb_;
    MatrixConvolver conv_;
    bool hasKernel_ = false;

    // sequencer
    std::shared_ptr<Song> song_;
    std::vector<int> offOrder_;  // note indices sorted by t1
    size_t noteIdx_ = 0, offIdx_ = 0, ctrlIdx_ = 0;
    struct Pending { int key, vel; int64_t launch, contact; };
    std::vector<Pending> pending_;
    double songOffset_ = 0;
    int64_t songOrigin_ = 0;
    double tempo_ = 1.0;
    std::atomic<bool> playing_{false};
    std::atomic<double> songTimeAt_{0};

    // pedals
    int sustainVal_ = 0, sostVal_ = 0, softVal_ = 0;

    int64_t sim_ = 0;   // samples simulated
    // buffers
    std::vector<float> seg_, segSrc_, zones_, dispPrev_, dispNext_, mics_;
    std::vector<NoteVoice*> act_;
    std::vector<int> snapOffs_;
    int64_t nextSnap_ = 0;
    std::vector<VisualFrame> staging_;
    int curFrame_ = 0;

    // realtime output ring
    std::vector<float> ring_;
    int ringSize_ = 0;
    int64_t produced_ = 0;
    double readPos_ = 0;
    std::atomic<int64_t> heard_{0};
    float limGain_ = 1.0f;
    // look-ahead limiter: the gain starts falling ~1 ms before a peak arrives, so peaks are
    // never clipped (an instant gain jump acts like a clipper and sounds harsh/"keen")
    static constexpr int kLimLook = 48;
    float limL_[kLimLook] = {}, limR_[kLimLook] = {}, limAbs_[kLimLook] = {};
    int limPos_ = 0;

    // frames ring
    mutable std::mutex frameMtx_;
    std::vector<VisualFrame> frames_;
    int frameHead_ = 0, frameCount_ = 0;

    // commands
    mutable std::mutex cmdMtx_;
    std::vector<Cmd> cmds_, cmdsLocal_;
    std::shared_ptr<Song> songShadow_;

    mutable std::mutex statMtx_;
    EngineStats stats_;
    mutable std::mutex keyMtx_;
    std::vector<KeyPhysics> keyPhysShadow_;
    std::vector<std::vector<FDCoeffs>> keyCoeffShadow_;
};

}  // namespace phy
