// Measured design of a Steinway & Sons Model D (2.74 m concert grand), one value per key (A0 .. C8).
//
// Sources
//  [1] J. Chabassier, M. Durufle: Physical parameters for piano modeling, INRIA RT-0425 (2012), appendix A:
//      speaking length, steel wire diameter, tension per string, strike point, hammer mass, bridge point (C1 .. B7).
//      Not in the table and extrapolated here: gauge, tension and bridge point of A0-B0 and of C8 (their lengths are
//      quoted second-hand at forum.modartt.com id=12942).
//      String counts 8 / 5 / 75: forum.modartt.com id=1650; last damper G6: yunspianoservice.com (10-2022).
//      Checked: rho = 4 T / (pi d^2 (2 L f)^2) of the plain strings is 7.9e3 kg/m^3 (steel), and the 243 strings add
//      up to 190 kN (the maker states 20 418 kg = 200 kN).
//  [2] X. Boutillon, K. Ege, S. Paulello, arXiv:1210.3948 (2012), fig. 2: drawing of the soundboard with its rim, ribs
//      and bridges. The outline was digitised from it (+-1 cm; scale from the rib lengths).
//  [3] steinway.com, Model D: length 274 cm, width 156 cm, rim 3 1/4 in, soundboard 9 .. 6 mm.
// Bridge x is x0 of [1], smoothed (given in 1 cm steps); it agrees with the drawing within 2-4 cm.
// x is relative to the centre of the case.
#pragma once
#include "params.h"

namespace phy::steinway_d {

constexpr int kSingles = 8, kDoubles = 5;   // 8 single, 5 double strings, then trichords (243 strings)
constexpr int kBassKeys = 20;               // A0 .. E2: wound strings on the bass bridge, crossing over the tenor

// speaking length [m]
inline constexpr float kLength[kNumKeys] = {
    2.010f, 2.009f, 2.008f, 2.007f, 1.997f, 1.981f, 1.965f, 1.938f, 1.911f, 1.879f, 1.842f,
    1.805f, 1.762f, 1.709f, 1.655f, 1.602f, 1.548f, 1.495f, 1.442f, 1.378f, 1.837f, 1.757f,
    1.660f, 1.591f, 1.482f, 1.403f, 1.329f, 1.259f, 1.192f, 1.129f, 1.070f, 1.013f, 0.960f,
    0.909f, 0.861f, 0.816f, 0.773f, 0.732f, 0.694f, 0.657f, 0.622f, 0.590f, 0.559f, 0.529f,
    0.501f, 0.475f, 0.450f, 0.426f, 0.404f, 0.383f, 0.363f, 0.344f, 0.326f, 0.308f, 0.292f,
    0.277f, 0.262f, 0.249f, 0.236f, 0.223f, 0.211f, 0.200f, 0.190f, 0.180f, 0.171f, 0.162f,
    0.153f, 0.145f, 0.138f, 0.130f, 0.124f, 0.117f, 0.111f, 0.105f, 0.100f, 0.095f, 0.090f,
    0.085f, 0.081f, 0.076f, 0.072f, 0.069f, 0.065f, 0.062f, 0.058f, 0.055f, 0.052f, 0.049f,
};

// steel wire (core of the wound strings) [mm]
inline constexpr float kWire[kNumKeys] = {
    1.480f, 1.480f, 1.480f, 1.480f, 1.505f, 1.506f, 1.492f, 1.460f, 1.419f, 1.370f, 1.316f,
    1.262f, 1.207f, 1.148f, 1.096f, 1.051f, 1.012f, 0.982f, 0.960f, 0.937f, 1.117f, 1.108f,
    1.091f, 1.095f, 1.071f, 1.067f, 1.065f, 1.063f, 1.061f, 1.059f, 1.057f, 1.053f, 1.049f,
    1.045f, 1.039f, 1.033f, 1.027f, 1.020f, 1.013f, 1.006f, 0.999f, 0.991f, 0.984f, 0.977f,
    0.970f, 0.964f, 0.958f, 0.952f, 0.947f, 0.941f, 0.937f, 0.932f, 0.928f, 0.924f, 0.921f,
    0.917f, 0.914f, 0.910f, 0.907f, 0.904f, 0.901f, 0.898f, 0.894f, 0.891f, 0.887f, 0.883f,
    0.879f, 0.875f, 0.870f, 0.866f, 0.860f, 0.855f, 0.850f, 0.844f, 0.837f, 0.831f, 0.824f,
    0.817f, 0.810f, 0.802f, 0.795f, 0.787f, 0.778f, 0.770f, 0.761f, 0.752f, 0.743f, 0.735f,
};

// tension per string [N]
inline constexpr float kTension[kNumKeys] = {
    1722.f, 1722.f, 1722.f, 1722.f, 1788.f, 1798.f, 1773.f, 1703.f, 1618.f, 1515.f, 1404.f,
    1297.f, 1190.f, 1083.f, 991.f, 915.f, 853.f, 807.f, 774.f, 741.f, 799.f, 791.f,
    773.f, 783.f, 754.f, 754.f, 756.f, 759.f, 762.f, 764.f, 766.f, 767.f, 766.f,
    765.f, 763.f, 759.f, 755.f, 751.f, 746.f, 741.f, 735.f, 730.f, 725.f, 720.f,
    715.f, 711.f, 707.f, 704.f, 701.f, 699.f, 697.f, 696.f, 695.f, 694.f, 694.f,
    694.f, 694.f, 695.f, 695.f, 696.f, 697.f, 697.f, 697.f, 697.f, 697.f, 697.f,
    696.f, 695.f, 693.f, 691.f, 689.f, 686.f, 683.f, 679.f, 674.f, 670.f, 664.f,
    659.f, 652.f, 646.f, 639.f, 631.f, 623.f, 615.f, 606.f, 598.f, 588.f, 578.f,
};

// bridge pin, across the keyboard [m]
inline constexpr float kBridgeX[kNumKeys] = {
    -0.356f, -0.343f, -0.329f, -0.316f, -0.293f, -0.272f, -0.251f, -0.232f, -0.214f, -0.197f, -0.182f,
    -0.167f, -0.154f, -0.142f, -0.131f, -0.122f, -0.113f, -0.106f, -0.100f, -0.095f, -0.487f, -0.463f,
    -0.439f, -0.415f, -0.390f, -0.365f, -0.341f, -0.316f, -0.292f, -0.268f, -0.244f, -0.221f, -0.199f,
    -0.177f, -0.155f, -0.134f, -0.113f, -0.093f, -0.074f, -0.055f, -0.036f, -0.018f, 0.000f, 0.018f,
    0.035f, 0.052f, 0.069f, 0.085f, 0.101f, 0.117f, 0.134f, 0.149f, 0.165f, 0.181f, 0.197f,
    0.213f, 0.229f, 0.245f, 0.261f, 0.276f, 0.292f, 0.308f, 0.324f, 0.340f, 0.356f, 0.372f,
    0.388f, 0.404f, 0.419f, 0.435f, 0.450f, 0.465f, 0.481f, 0.495f, 0.510f, 0.524f, 0.538f,
    0.552f, 0.566f, 0.579f, 0.592f, 0.605f, 0.618f, 0.631f, 0.643f, 0.656f, 0.668f, 0.678f,
};

// inside of the rim from the bass side round the tail to the treble cheek: x [m], z behind the strike line [m]
constexpr int kRimPoints = 73;
inline constexpr float kRim[kRimPoints][2] = {
    {-0.685f, 1.700f}, {-0.685f, 1.869f}, {-0.679f, 1.904f}, {-0.665f, 1.937f}, {-0.642f, 1.964f}, {-0.613f, 1.985f},
    {-0.580f, 2.000f}, {-0.545f, 2.009f}, {-0.508f, 2.015f}, {-0.468f, 2.019f}, {-0.417f, 2.021f}, {-0.361f, 2.021f},
    {-0.310f, 2.020f}, {-0.269f, 2.018f}, {-0.231f, 2.015f}, {-0.193f, 2.011f}, {-0.155f, 2.005f}, {-0.119f, 1.997f},
    {-0.083f, 1.986f}, {-0.046f, 1.972f}, {-0.011f, 1.954f}, {0.020f, 1.930f}, {0.046f, 1.900f}, {0.065f, 1.866f},
    {0.077f, 1.830f}, {0.085f, 1.793f}, {0.091f, 1.755f}, {0.097f, 1.717f}, {0.102f, 1.677f}, {0.108f, 1.632f},
    {0.114f, 1.581f}, {0.120f, 1.532f}, {0.125f, 1.488f}, {0.130f, 1.450f}, {0.134f, 1.413f}, {0.138f, 1.375f},
    {0.143f, 1.335f}, {0.149f, 1.295f}, {0.154f, 1.255f}, {0.158f, 1.216f}, {0.163f, 1.178f}, {0.169f, 1.140f},
    {0.173f, 1.102f}, {0.178f, 1.065f}, {0.183f, 1.027f}, {0.187f, 0.990f}, {0.192f, 0.952f}, {0.197f, 0.915f},
    {0.202f, 0.877f}, {0.208f, 0.839f}, {0.216f, 0.800f}, {0.227f, 0.760f}, {0.239f, 0.720f}, {0.252f, 0.684f},
    {0.266f, 0.649f}, {0.281f, 0.615f}, {0.299f, 0.582f}, {0.320f, 0.550f}, {0.343f, 0.520f}, {0.368f, 0.490f},
    {0.395f, 0.462f}, {0.424f, 0.434f}, {0.454f, 0.407f}, {0.485f, 0.382f}, {0.516f, 0.360f}, {0.550f, 0.336f},
    {0.585f, 0.310f}, {0.620f, 0.282f}, {0.649f, 0.252f}, {0.671f, 0.219f}, {0.682f, 0.182f}, {0.686f, 0.144f},
    {0.685f, 0.050f},
};
constexpr float kRimThickness = 0.0825f;    // 3 1/4 in: inner and outer rim together

}  // namespace phy::steinway_d
