# ディープリサーチ依頼文（ChatGPT 用）

I am building a real-time, fully physical-model piano synthesizer (C++/D3D11, desktop). Current model:
- Strings: explicit finite-difference stiff string (Chaigne–Askenfelt style), frequency-dependent loss σ0 + σ1, fitted to f0/inharmonicity B/T60 at two partials; 1–3 strings per key, unison detune.
- Hammer: Stulov hysteretic felt F = K(x^p + α d(x^p)/dt), mass/K/p tables vs key, single contact point (one grid node).
- Soundboard: orthotropic modal plate (~300–1500 modes), bridge driving point forces, radiation by zone volume velocity + above-coincidence term.
- Room: shoebox image source (7 octave bands) + Eyring late tail, lid reflection, mic polar patterns.
- Output currently sounds plausible but somewhat synthetic.

Please research (with citations to papers, theses, measurement data) and give CONCRETE numbers/formulas I can implement:

1. Sound realism priorities: which missing physical effects matter most perceptually for piano realism, ranked (e.g. longitudinal waves / phantom partials, double decay & beating from string coupling at bridge, two transverse polarizations, hammer width / distributed contact, hammer shank flexibility, key/action noise, damper noise, soundboard modal density & damping by frequency, bridge admittance, duplex scaling, una corda). For each: implementation approach suitable for real-time FD + modal, CPU/GPU cost.
2. Measured parameter tables across the keyboard for a concert grand (e.g. Steinway D or Yamaha CFX): string speaking length, diameter, tension, inharmonicity B, T60 vs partial, hammer mass, felt stiffness exponent p and K, hysteresis α, strike point ratio, hammer velocity range by MIDI velocity. Also realistic soundboard modal loss factor vs frequency, and bridge mobility magnitude.
3. Hammer geometry: real hammer head shape (felt layers, under-felt, molding, tail, shank length/diameter, flange, knuckle) with typical dimensions for bass/mid/treble, for accurate 3D modeling. How hammer width & contact distribution change the spectrum.
4. Accurate grand piano 3D geometry: case outline coordinates, key dimensions, action layout positions (keybed height, string plane height, damper positions, plate struts), lid prop angles.
5. Best-practice references for physical-model piano synthesis (Bank, Bensa, Chabassier, Bilbao, Pianoteq-related publications), with what each found most important for realism.
6. A short "simple mode" proposal: 5–8 high-level macro controls (e.g. brightness, hammer hardness, sustain, resonance, room size, mic distance) and how each maps onto underlying physical parameters.

Output: a structured report with tables of numbers and formulas, prioritized implementation list.
