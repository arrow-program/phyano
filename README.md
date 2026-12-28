# Phyano — a physically modelled piano

Phyano is a desktop piano that uses no samples. Every sound comes from simulating the physics of the strings, hammers, dampers, soundboard, action and room in real time.
It is written in C++20 and uses Direct3D 11, Dear ImGui and WASAPI. Windows only.

The UI is available in **Japanese and English** (Settings > Language). The app can **update itself** from GitHub Releases (Help > Check for updates).

## Download
Get `phyano-x.y.z-win64.zip` from [Releases](https://github.com/arrow-program/phyano/releases), unzip it anywhere and run `phyano.exe`.
New releases are offered at start-up. You can turn this off under Settings > Check for updates at start-up. Updating replaces the program files and keeps your `presets` folder.

## Physical model
| Part | Model |
|---|---|
| Strings | The stiff, lossy string wave equation, solved with an explicit finite-difference scheme. The grid's dispersion is inverted so that the fundamental and inharmonicity come out exactly (within ±0.6 cent) |
| Hammer | Nonlinear hysteretic felt (Stulov `F = K(x^p + α·d(x^p)/dt)`), with mass, free flight, rebound and backcheck. Per-key mass, stiffness and exponent start from Chaigne & Askenfelt. The stiffness is then calibrated against recordings to behave like played-in felt |
| Hammer contact | A smooth weight across the felt's contact width (at least 2.5 grid cells). This avoids the numerical "plucked" treble that a single-node contact produces |
| String losses | Each string has a fundamental decay plus losses that rise with frequency (f²). An optional extra bass loss (`str.bassLoss`, off by default) shortens only the upper partials of the bass. Turning it up makes the bass short and plucked |
| Unison coupling | The strings of one key share the bridge, modelled as a dashpot and coupled every sample. This gives double decay and beating (Weinreich 1977). How much loss goes through the bridge varies by key: the bass decays in almost one stage, the mid range has a strong double decay |
| Two polarizations | Vertical and horizontal vibration for every string, coupled through a 2×2 bridge admittance [[Gv,Gc],[Gc,Gh]]. The horizontal motion rings longer |
| Longitudinal waves | The tension modulation (EA/2)u_x² drives the string's longitudinal modes f_k = k·c_L/2L. These are the phantom partials of loud bass notes (Bank & Sujbert 2005) |
| Dampers / pedals | The felt rubs on the string only where it touches (12–20 % of a bass string) and is solved implicitly, so partials with a node under the felt ring longer. Sideways motion is held less firmly. Half-pedalling works. Sostenuto and una corda are supported (una corda changes the number of strings struck and the felt hardness) |
| Front/back cancellation | Below about 250 Hz (`sb.dipoleHz`) the waves from the two sides of the soundboard cancel. A first-order high-pass per board zone models this and keeps the bass from sounding boomy and muffled |
| Soundboard | Modal analysis of an orthotropic plate (about 300–1500 modes) driven by the bridge forces. The sound pressure comes from each zone's volume acceleration and the radiation efficiency σ = 1/(1+(fc/f)^n). A ribbed board radiates well even below coincidence, so the slope is gentle (n = 1). Above about 2.5 kHz the bridge mobility falls off (vibration localised by the ribs) |
| Sympathetic resonance | Struck strings drive the bridge, and that motion is passed one way to undamped strings (pedal down, or keys held silently). There is no feedback loop, so it cannot blow up |
| Voicing | Every key is measured at mp and f (A-weighted, mean of coherent and incoherent zone sums). The bridge transfer is then corrected key by key to match a target curve. This is redone automatically when the instrument changes |
| Mechanical noise | Keys, pedal levers, the whole action and the dampers are rigid masses that collide with felt (Hunt–Crossley `F = K δ^p (1 + λ δ')`). The keybed (a plate) and the pedal lyre (a beam) are modal structures, and the force passed on is the contact force minus the structure's inertia. Dampers land on the strings and set them sounding. Only the case-to-soundboard transmission is empirical |
| Tuning error | A fixed random pitch offset for every key, plus spread between the strings of one key |
| Room | A shoebox room solved with image sources: 7 octave bands, absorption per wall material, air absorption, and a temperature-dependent speed of sound. The late reverb is a statistical Eyring tail. The lid's reflection and shadowing are included |
| Mics | Position, orientation and polar pattern (omni to figure-8) are adjustable. The impulse response is applied in real time by partitioned convolution. Three setups: separate L/R pair, single mono mic, or single XY stereo mic |

## Instruments
Both pianos follow real instruments. Phyano is an independent project: it is not affiliated with or endorsed by Steinway & Sons, and the names only say which published measurements were used.

| | Grand: Steinway D (2.74 m) | Upright: Steinway K-132 (1.32 m) |
|---|---|---|
| String length, steel gauge, tension, hammer mass, striking point, bridge position | Per key, from measurements ([INRIA RT-0425](https://inria.hal.science/hal-00688679), 2012; A0–B0 and C8 extrapolated) | Only the longest string (118 cm), the break after 26 bass notes and the total tension (165 kN) are published. The rest is **interpolated** |
| Strings | 243 (8 single, 5 double, then triple), 190 kN in total (the maker states 200 kN) | 228; the single / double split is a guess |
| Outline | Digitised from a drawing of the soundboard ([arXiv:1210.3948](https://arxiv.org/abs/1210.3948), fig. 2), about ±1 cm | Published height, width and depth |
| Not from the instrument | Felt stiffness (voiced by ear and against recordings), decay times, the rectangular soundboard plate, and the details of the case | The same |

## Comparison with recordings
The model was calibrated against single notes of a Steinway Model B from the University of Iowa MIS collection (C2–C7 at pp/mf/ff). They were recorded in stereo in a small teaching studio, so they include some room sound, and they should not be matched too closely. Phyano is rendered dry and not normalised. The table was measured before the grand took over the scale of the Model D.

| Quantity | Recording | Phyano |
|---|---|---|
| Inharmonicity B | — | 0.95–1.01× the measured value for C2–C4; string gauges matched to the recordings |
| Fundamental T60 (mf) | C2 20 s / C3 4.4 s / C4 2.5 s | 19 s / 5.5 s / 2.3 s |
| Attack energy above 4 kHz, first 30 ms (mf) | C3 −54 / C4 −57 / C5 −62 dB | −50 / −49 / −50 dB |
| Octave bands at 63 / 125 / 2000 Hz (C2 mf) | −23 / −13 / −15 dB | −19 / −13 / −26 dB |
| ff − mf level | +5 to +19 dB | +10 to +14 dB (C7 +24) |

Known differences:
- At mf the C3–C7 attack above 4 kHz is 4–17 dB brighter than these recordings.
- Very soft C6–C7 notes are too quiet (pp is 33 dB below mf at C6; 16 dB in the recording).
- C4's 2nd partial is too strong (−12 dB recorded vs +4 dB here). This depends strongly on mic position.
- C3's 2nd partial is too weak (+17 dB re the fundamental in the recording, +2 dB here).
- The lowest bass notes stop slowly after release: E1 is 12 dB down after 0.2 s and 34 dB down after 0.8 s.
- With the GPU string backend the damper is still the older, uniform damping.

## Using it
- **Grand / upright** (top left). The upright changes the string lengths, tension, decay and soundboard size. It also has crossed bass strings, radiates towards the back, and has vertical hammers and dampers.
- **Simple mode** has 8 knobs that move groups of physical parameters together: brightness, dynamic range, sustain, resonance, unison beating, room size, room liveness and mic distance. **Advanced mode** exposes every parameter.
- **Presets**: 9 built-in presets (hall, studio, cathedral, upright at home, honky-tonk…). Save your own to `presets\name.phyano`, a text file next to the exe.
- **MIDI**: use File > Open MIDI, drag & drop, or `phyano.exe song.mid --play`. External MIDI keyboards work too (Output tab).
- **Keys**:
  - Space: play / pause. ←/→: seek 5 s.
  - **Free camera**: F2 (or *View > Free camera*). WASD moves, E/Q goes up/down, Shift is faster, drag to look around, the wheel sets the speed. The note keys are off while it is on.
  - The PC keyboard plays notes (Z…, Q… rows). Left Shift is the damper pedal.
  - You can also click the 3D keys or the keys at the left of the piano roll.
- **Slow motion** runs physical time down to 1/500 so you can watch the hammer blow and the waves on the strings.
- **Export** renders WAV faster than real time, on the CPU (multithreaded) or the GPU (compute shader, one thread group per string).
- **Video export** (Export tab, *Video (MP4)*) writes the 3D view from the current camera and the simulated sound to an MP4 (H.264 + AAC) through Windows Media Foundation, so no extra tools are needed.
  - Set the **start** and **end** in song time with the sliders (Ctrl+click to type a value), the *Playhead* buttons, or *Whole song*.
  - **Pre-roll** simulates a few seconds before the start without recording them, so notes and pedal resonance already sounding carry on naturally. At the end the keys are released and the **tail** is recorded, fading out over its last 2 s.
  - 720p, 1080p, 1440p or 4K at 24/30/60 fps, with optional 2x supersampling for anti-aliasing.
  - Rendering is offline and frame by frame (its own engine and renderer on a worker thread), so heavy settings never drop frames and live playback keeps working. The camera and view settings are taken when the export starts.
  - From the command line: `phyano.exe song.mid --export-video out.mp4 --vstart 10 --vend 25 [--vres 0-3] [--vfps 30] [--cam N]` exports and exits (a one-line result goes to `out.mp4.log`).

## Building
You need Visual Studio 2022 (or its Build Tools, C++ workload) and CMake. Dear ImGui is fetched automatically.

```powershell
.\build.bat
```

This produces `build\phyano.exe` (GUI) and `build\phyano_cli.exe` (command line).

## CLI
```powershell
.\build\phyano_cli.exe render song.mid out.wav --gpu
```
```powershell
.\build\phyano_cli.exe test
```
- `test` checks tuning accuracy, the room impulse response and performance.
- Other test commands:
  - `presettest`: preset save/load and knobs
  - `retunetest`: parameter changes while notes sound
  - `convtest`: convolution accuracy
- Physics dumps:
  - `contact`: hammer contact times
  - `forcedump`: hammer and bridge force of one string
  - `sbdump`: soundboard impulse response
- `render` options: `--upright`, `--preset file`, `--dry`, `--set key=value`, and `--rt` (the same processing path as live playback).

## Releasing
Pushing a tag `vX.Y.Z` makes GitHub Actions build the app with that version and attach `phyano-X.Y.Z-win64.zip` to a new release. Installed copies then offer the update.

## Casework
Grand (Steinway D, 274 × 156 cm, 1.016 m closed):
- The rim is a moulded cross-section swept along the digitised outline and runs on into the arms beside the keys.
- The bass bridge and the long bridge follow the published bridge points. The bass strings cross above the tenor.
- Cast-iron plate with agraffes, a capo bar and struts, and one tuning pin per string.
- Two-part lid with prop stick, square tapered legs on twin brass casters, and a pedal lyre with two posts.

Upright (Steinway K-132, 132 × 152.5 × 68 cm): framed panels, folding lid, front legs on toe blocks, five back posts.

Leg positions, strut count, music desk and other small parts have no published dimensions and are estimates.

## License
GPL-3.0. See [LICENSE](LICENSE). Dear ImGui is MIT-licensed.
