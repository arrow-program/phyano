// Piano scale design & geometry: derives physical string/hammer data per key
// and the 3D layout used by both the acoustic model and the renderer.
#pragma once
#include <vector>
#include "params.h"

namespace phy {

struct Vec2 { float x, z; };
struct Vec3 {
    float x, y, z;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
};
float dot(const Vec3& a, const Vec3& b);
Vec3 cross(const Vec3& a, const Vec3& b);
float length(const Vec3& a);
Vec3 normalize(const Vec3& a);

// Geometry constants (piano local frame, left-handed: x = treble side, y = up, z = toward tail)
namespace geo {
constexpr float kWhiteW = 0.0235f;
constexpr float kKeyFrontZ = -0.15f;
constexpr float kFallboardZ = 0.0f;
constexpr float kHammerZ = 0.47f;       // hammer (strike) line: puts the tail of the Steinway D 2.74 m behind the keyslip
constexpr float kStringY = 0.84f;
constexpr float kSoundboardY = 0.70f;
constexpr float kRimTopY = 0.994f;      // + lid = 1.016 m, closed height of the Model D
constexpr float kRimBottomY = 0.60f;
constexpr float kKeyTopY = 0.735f;
constexpr float kCaseHalfW = 0.768f;    // Steinway D: 1.56 m wide over the mouldings
constexpr float kLeftX = -kCaseHalfW;   // straight (bass/hinge) side
constexpr float kRightX = kCaseHalfW;
constexpr float kShankLen = 0.13f;
// upright (vertical strings; "along-string" coordinate s maps to height y = kUpHammerY - (s - kHammerZ))
constexpr float kUpHammerY = 1.10f;     // strike line height
// Steinway K-132: 132 cm high, 152.5 cm wide, 68 cm deep (key slip to back)
constexpr int   kUpBassKeys = 26;       // cross-strung bass section
constexpr float kUpStringZ = 0.31f;     // string plane
constexpr float kUpBoardZ = 0.36f;      // soundboard plane (behind the strings)
constexpr float kUpTopY = 1.30f;        // cabinet height (+ 2 cm lid)
constexpr float kUpHalfW = 0.7625f;
constexpr float kUpBackZ = 0.48f;
constexpr float kUpFrontZ = 0.03f;      // upper front panel
}  // namespace geo

bool isBlackKey(int n);
float keyX(int n);                 // key centre x
float stringX(int n);              // string (and hammer) x
float speakingLength(int n, int pianoType = PianoGrand);  // [m]
// Point on string n at fraction t (0 = agraffe/pressure bar, 1 = bridge) with transverse displacement disp,
// in piano-local coordinates (grand: horizontal strings, upright: vertical strings).
Vec3 stringPointLocal(int n, float t, float disp, const HammerParams& h);
// x of string n at fraction t (upright bass strings are cross-strung, i.e. slanted)
float stringXAt(int n, float t, const HammerParams& h);
float strikeFraction(int n, const HammerParams& h);
float agraffeZ(int n, const HammerParams& h);
float bridgeZ(int n, const HammerParams& h);
int stringsForKey(int n, int mode, int pianoType);
int bassKeys(int pianoType);       // wound strings on the bass bridge

struct KeyPhysics {
    int nStrings;
    float f0[kMaxStrings];     // per string (incl. unison detune)
    float L;                   // speaking length
    float T;                   // tension [N]
    float mu;                  // linear density [kg/m]
    float B;                   // inharmonicity coefficient
    float t60;                 // fundamental decay [s]
    float lossLin = 0;         // frequency-proportional loss of the upper partials [1/(s Hz)]
    float unisonShare = 1;     // per-key weight of StringParams::unisonCoupling
    float alpha;               // striking point fraction
    float hammerM, hammerK, hammerP, hammerAlpha;  // felt model (per string effective)
    float hammerWidth;         // [m]
    float coreD;               // steel core diameter [m] (longitudinal stiffness EA)
    float damperPos = 0, damperWidth = 0.03f;  // felt centre (fraction of the string), length [m]
    float damperT60;
    bool hasDamper;
};
KeyPhysics computeKeyPhysics(int n, const Params& p);
float hammerSpeed(int velocity, const HammerParams& h);

// Case outline seen from above (piano local, counter clockwise); upright: cabinet rectangle
std::vector<Vec2> caseOutline(const HammerParams& h);

// Soundboard rectangle used by the modal plate model, in plate coordinates (x, s):
// x across the keyboard, s along the strings (same s as agraffeZ / bridgeZ)
struct PlateRect { float x0, z0, Lx, Lz; };
PlateRect plateRect(int pianoType = PianoGrand);
// Bridge segment centres (plate coordinates) and key -> segment interpolation
Vec2 bridgeSegPos(int s, const HammerParams& h);
void keyBridgeSeg(int n, int& s0, float& w1);
// Radiating zone centres: plate coordinates and 3D piano-local position
Vec2 zonePlatePos(int z, const HammerParams& h);
Vec3 zoneCenterLocal(int z, const HammerParams& h);
// centre of the instrument (mic auto-aim, camera)
Vec3 pianoCenterLocal(const HammerParams& h);

// Piano placement transform local -> world
struct Placement {
    float px, pz, yaw;  // yaw in radians
    Vec3 toWorld(const Vec3& l) const;
    Vec3 dirToWorld(const Vec3& d) const;
    Vec3 toLocal(const Vec3& w) const;
};
Placement placementFrom(const RoomParams& r);

// Lid geometry (piano local). Hinge along z at x = kLeftX, y = kRimTopY.
Vec3 lidNormalLocal(float angleRad);   // underside normal
bool lidContainsLocal(const Vec3& pLocal, float angleRad, const std::vector<Vec2>& outline);

}  // namespace phy
