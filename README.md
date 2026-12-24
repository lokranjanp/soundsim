# soundsim

[![CI](https://github.com/lokranjanp/soundsim/actions/workflows/ci.yml/badge.svg)](https://github.com/lokranjanp/soundsim/actions/workflows/ci.yml)
[![Release](https://github.com/lokranjanp/soundsim/actions/workflows/release.yml/badge.svg)](https://github.com/lokranjanp/soundsim/releases)

Physics-based internal combustion engine and exhaust/intake acoustic simulator written in C++20. Runs a 1-D digital-waveguide gas-dynamics network (with coupled compressible valve/orifice flow, turbulent pipe friction, nonlinear exhaust wave steepening, and thermal sound-speed modulation) coupled to a single-zone thermodynamic cylinder model (exact slider-crank kinematics, `cv(T)`/`gamma(T)`, Woschni combustion swirl heat transfer, RPM-dependent pent-roof knock model, Chen-Flynn `P_max`-coupled FMEP), forced induction (turbocharger with turbine backpressure + BOV/surge flutter & Roots supercharger), drivetrain dynamics, 3-D stereo mic propagation, and a Hadamard diffuse output stage — simulating at 96 kHz and decimating via windowed-sinc FIR to 48 kHz 24-bit WAV or live macOS AudioToolbox output.

## Built-in Presets (21)

- **Cars (16)**:
  - Naturally aspirated: `i3`, `i4`, `boxer4` (unequal-length headers), `flat6` (air-cooled 911-like flat-6), `v4` (90° shared-pin V4), `v6`, `v8` (cross-plane + H-pipe), `v8flat` (flat-plane 9000 rpm V8), `v10` (72° ITB V10 screamer), `v12` (65° V12), `rotary` (1.3 L twin-rotor 13B-like Wankel)
  - Forced induction: `i4turbo` (1.4 bar rally turbo + flutter), `i5turbo` (2.2 L 5-cyl Quattro-like turbo + surge flutter), `i6turbo` (3.0 L 2JZ-like single turbo + crisp BOV), `v6turbo` (3.0 L twin-turbo V6), `v8sc` (6.2 L Roots supercharged V8)
- **Motorcycles (5 — real-world factory engine & drivetrain specs)**:
  - `classic350` — **Royal Enfield Classic 350** (J-series 349 cc air/oil-cooled long-stroke single, 72 × 85.8 mm, 9.5:1, SOHC 2v, 32 mm EFI, 5-speed, 195 kg kerb)
  - `speed400` — **Triumph Speed 400 / Scrambler 400 X** (TR-series 398 cc liquid-cooled single, 89 × 64 mm, 12.0:1, DOHC 4v, 6-speed, 179 kg kerb)
  - `duke390` — **2024+ KTM 390 Duke** (LC4c 399 cc liquid-cooled single, 89 × 64 mm, 12.6:1, DOHC 4v, 46 mm RBW EFI, quickshifter, 6-speed, 165 kg kerb)
  - `gt650` — **Royal Enfield Continental GT 650** (648 cc air/oil-cooled 270° parallel twin, 78 × 67.8 mm, 9.5:1, SOHC 8v, dual 34 mm EFI, twin pipes, 6-speed, 212 kg kerb)
  - `street765` — **2023+ Triumph Street Triple 765 RS** (765 cc liquid-cooled 120° inline-3, 78 × 53.4 mm, 13.25:1, DOHC 12v, quickshifter, 76/41 primary whistle, 6-speed, 188 kg kerb)

See `examples/` for custom `.cfg` builds: [screamer_v10.cfg](examples/screamer_v10.cfg), [gt650_cafe_megaphones.cfg](examples/gt650_cafe_megaphones.cfg), and [turbo_boxer4.cfg](examples/turbo_boxer4.cfg).

## Easy One-Word Tuning Presets + Granular Overrides

Use `-t / --tune <profile>` (or `<preset>+<tune>` shorthand) for instant builds without memorizing dozens of parameters — and layer any granular `--set key=value` override on top whenever you want full control:

| Tune | Effect |
| --- | --- |
| `stock` | Factory preset configuration as designed |
| `sport` | Freer-flowing 1-chamber sport exhaust, sharper rasp & subtle overrun crackle |
| `straight` | Straight-piped (0 muffler chambers), maximum rasp & sharp pops |
| `track` | High-CR (+1.0), light flywheel (-25%), quickshifter, sport pipe & spark-cut limiter |
| `crackle` | Aggressive overrun pop-and-bang tune (DFCO off, late crackle ignition, spark-cut) |
| `quiet` | Refined 2-chamber high-absorption touring exhaust with smooth tone |
| `turbo` | Bolt-on 1.1 bar turbocharger with BOV surge flutter (auto-lowers CR for boost) |
| `supercharged` | Bolt-on 0.75 bar Roots supercharger with rotor whine |

## Build

```sh
cmake -S . -B cmake-build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-release
```

## Live Interactive Cockpit

```sh
soundsim play                       # open all 21 engines live (starts on v8)
soundsim play street765 -t sport    # start directly on a tuned Triumph 765 RS
```

Cockpit controls (supports Kitty key-release protocol for true hold-to-press pedals, with automatic repeat fallback on older terminals):

- **`W` / `↑`** hold gas · **`S` / `↓`** hold brake · **`Space`** crisp rev blip · **`0`–`9`** latch steady throttle
- **`X` / `Z`** gear up / down (with quickshifter / rev-match downshifts) · **`V`** clutch · **`G`** toggle automatic gearbox
- **`←` / `→`** switch between all 21 engines live (glitch-free crossfade) · **`T`** cycle tuning profiles live
- **`A`** toggle auto-drive demo (idle, blips, limiter, standing launch, cruise & downshifts)
- **`C`** cycle mic (`exhaust` / `engine` / `cabin` or `rider` / `passby` / `far`) · **`R`** record live 24-bit WAV · **`E`** ignition / starter · **`+`/`-`** volume · **`Q`** quit

## CLI Usage

```sh
soundsim presets                           # list all 21 presets & aliases
soundsim tunes                             # list all one-word tuning bundles
soundsim info street765                    # geometry, firing cycle diagram & exhaust layout
soundsim info gt650                        # 270° twin firing intervals & dual exhaust specs
soundsim params                            # list all granular --set overrides grouped by subsystem
soundsim mics                              # list mic positions (exhaust, engine, cabin, rider, passby, far)
soundsim scenarios                         # list scenarios (idle, rev, sweep, limiter, startup, drive, cruise, overrun)

# Render 24-bit stereo WAV + acoustic analysis + optional speaker playback (macOS)
soundsim render classic350 -s overrun -m engine --analyze --play
soundsim render gt650 -t straight -s rev --analyze --play
soundsim render duke390 -s drive -m rider --play
soundsim render street765 -s rev --analyze --play
soundsim render v8 -t crackle -s rev --analyze --play

# Custom keyframe script (step `T=V`, ramp `T~V`)
soundsim render i4 --script "rpm:0=2000,rpm:4~7500,thr:0=1" -m exhaust --analyze

# Export, customize & run config files
soundsim dump gt650 -t sport --set exhaust.muffler_absorption=0.18 -o my_gt650.cfg
soundsim render -c examples/gt650_cafe_megaphones.cfg -s rev --play

# Headless dyno sweep with terminal Torque/HP plot
soundsim dyno street765 --step 500 --csv street765_dyno.csv
soundsim dyno classic350 --step 250

# Side-by-side physics & acoustics comparison (supports preset+tune shorthand)
soundsim compare speed400 duke390
soundsim compare gt650 gt650+straight
soundsim compare v8 v8+straight

# Analyze any audio file (spectrum, bands, spectral centroid, engine orders)
soundsim analyze street765_rev.wav --rpm 6000 --cyl 3

# Hybrid audio-signature & probabilistic engine identification (only car/bike category required!)
# Supports WAV natively plus MP3/M4A/AAC/FLAC/AIFF/CAF on macOS via AudioToolbox
soundsim identify exhaust_clip.wav --bike
soundsim identify track_pull.m4a --car --top 5
soundsim identify engine_rev.wav --car --start 2.0 --duration 6.0 --json

# Verify network validity, idle stability, dyno/boost & acoustics across all 21 presets
soundsim selftest
```

Add `--color` or `--no-color` to force ANSI colors on or off (auto-detects TTY).

## Hybrid Engine Audio Identification (`soundsim identify`)

Give `soundsim identify` any engine audio recording plus only `--car` or `--bike` (no RPM, cylinder count, or preset hint required):

```sh
soundsim identify mystery_bike.wav --bike
soundsim identify highway_pull.m4a --car --top 5 --json
```

It runs a 3-stage hybrid DSP + probabilistic inference pipeline:

1. **Multi-resolution spectral & temporal breakdown**: Welch PSD (7-band energy, dominant peaks, centroid, 85% rolloff, spectral flatness), dual-window STFT (64 ms zero-padded full-band FFT for smear-free fast revs + 256 ms decimated low-band FFT for 1.46 Hz resolution down to 8 Hz), real power cepstrum, 200 Hz amplitude-envelope modulation FFT, and a banded physical-inertia Viterbi fundamental pitch tracker.
2. **Physical acoustic signature detectors**: solitary sweeping turbo spool whistle (3.8–9.2 kHz), post-lift blow-off valve hiss & 9.5–25.5 Hz compressor-surge flutter, non-integer 12.2×/24.4×/36.6× Roots supercharger harmonic ladder, high-Q stationary air-cooled fin ringing (1.85–8.8 kHz), straight-cut primary gear whine, and 950 Hz high-pass 3 ms overrun crackle/pop transients.
3. **Probabilistic Bayesian / Viterbi engine inference**: derives each candidate engine's analytical half-order spectrum (including dual-bank isolation, crossover coupling, and unequal-length header/interval modulation) directly from `EngineConfig`, solves the optimal per-candidate RPM trajectory `R_k(t)` via banded Viterbi DP, combines five orthogonal likelihoods (order comb alignment, adaptive-floor order symmetry, RPM operating envelope fit, physical signatures, and physics-derived timbre/dynamics), and outputs softmax posterior probabilities with a calibrated `HIGH` / `MEDIUM` / `LOW` confidence score.

## Architecture

- `src/cli/` — motorsport ANSI theme (sub-character tachometer & G-meter, 360°/720°/1080° firing timelines, dual-axis dyno plot) and full-screen live interactive cockpit (`cockpit.*`)
- `src/core/` — constants + denormal flushing (`flushDenormals`), deterministic xorshift64\* RNG, DSP (`DelayLine`, `OnePoleLP/HP`, `Biquad`, `Decimator`), engine/boost/tune schema, config exporter, and 21 presets
- `src/sim/network.*` — 1-D bidirectional digital-waveguide pipe network (mass-conserving AC wall attenuation with DC baseline tracker, turbulent pipe losses, nonlinear finite-amplitude exhaust wave steepening for rasp, thermal sound-speed modulation, biased radiating open ends, scattering junctions, 0-D plenum/airbox volumes, two-pass compressible choked orifices)
- `src/sim/engine.*` — single-zone cylinder thermodynamics (`cv(T)`/`gamma(T)`), exact analytical slider-crank kinematics, 4-stroke / 2-stroke crankcase-reed / twin-rotor Wankel cycles, Wiebe heat release (rich-peak flame speed), Woschni 1967 combustion swirl heat transfer (`p - p_motored`), RPM-dependent pent-roof knock model, Chen-Flynn `P_max`-coupled FMEP, turbocharger spool/backpressure/whistle/BOV surge flutter, 4-harmonic Roots supercharger whine, ECU (PI idle + proportional spark reserve, DFCO + exit dashpot, overrun crackle-tune, fuel/spark limiter), sharp crack-and-cool afterfires, rotational-inertia drivetrain, modal block/fin radiation, Nyquist-safe gear whine, and Mach-capped tailpipe jet noise
- `src/sim/mixer.*` — 3-D point-source propagation + `MasterStage` (4-line Hadamard diffuse outdoor space, cabin resonance, live recorder AGC & smooth soft limiter)
- `src/app/` — scenario/keyframe driver, WAV renderer, telemetry CSV logger, and dyno sweep runner
- `src/io/` — multi-format audio reader (8/16/24/32-bit PCM & IEEE float WAV + macOS `AudioToolbox` `ExtAudioFile` decoder for MP3/M4A/AAC/FLAC/AIFF/CAF), 24-bit WAV writer, and macOS AudioToolbox live output
- `src/analysis/` — Welch PSD spectrum, octave-like band energy, spectral centroid, engine-order extractor (`analysis.*`), and the hybrid dual-resolution STFT / cepstrum / signature / probabilistic Viterbi engine identifier (`identifier.*`)

## Acknowledgements

Several live-cockpit and acoustic concepts — including Kitty keyboard protocol hold-to-press pedals, nonlinear exhaust wave steepening, compressor-surge BOV flutter, Hadamard diffuse output staging, recorder-style live AGC, and the auto-drive showcase pattern — were adapted from [Meenic/firing-order](https://github.com/Meenic/firing-order) (MIT License).
