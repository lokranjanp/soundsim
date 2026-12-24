# soundsim

Physics-based internal combustion engine and exhaust/intake acoustic simulator written in C++20. Runs a 1-D digital-waveguide gas-dynamics network (with nonlinear exhaust wave steepening and thermal sound-speed modulation) coupled to a single-zone thermodynamic cylinder model, forced induction (turbocharger with BOV / surge flutter & Roots supercharger), crank/drivetrain dynamics, ECU controls, 3-D stereo mic propagation, and a natural Hadamard diffuse output stage — simulating at 96 kHz and decimating via windowed-sinc FIR to 48 kHz 24-bit WAV or live macOS AudioToolbox output.

## Built-in Presets (28)

- **Cars (16)**:
  - Naturally aspirated: `i3`, `i4`, `boxer4` (unequal-length headers), `flat6` (air-cooled 911-like flat-6), `v4` (90° shared-pin V4), `v6`, `v8` (cross-plane + H-pipe), `v8flat` (flat-plane 9000 rpm V8), `v10` (72° ITB V10 screamer), `v12` (65° V12), `rotary` (1.3 L twin-rotor 13B-like Wankel)
  - Forced induction: `i4turbo` (1.4 bar rally turbo + flutter), `i5turbo` (2.2 L 5-cyl Quattro-like turbo + surge flutter), `i6turbo` (3.0 L 2JZ-like single turbo + crisp BOV), `v6turbo` (3.0 L twin-turbo V6), `v8sc` (6.2 L Roots supercharged V8)
- **Motorcycles (12)**:
  - Singles & 2-strokes: `thumper500` (air-cooled long-stroke OHV carb single), `thumper650` (air-cooled high-CR single), `single690` (liquid-cooled 12.6:1 single), `2t250` (249 cc 2-stroke dirt bike with crankcase reed pumping & tuned expansion chamber)
  - Twins, triples & fours: `twin270` (270° parallel twin), `v3` (90° uneven V3), `vtwin45` (45° air-cooled single-pin V-twin), `ltwin` (90° single-pin L-twin), `i3bike`, `i4bike` (flat-plane 13k rpm), `i4cp` (cross-plane R1-like I4), `v4bike` (90° twin-pulse V4)

See `examples/` for custom `.cfg` builds: [screamer_v10.cfg](examples/screamer_v10.cfg), [bullet_535_straightpipe.cfg](examples/bullet_535_straightpipe.cfg), and [turbo_boxer4.cfg](examples/turbo_boxer4.cfg).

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
soundsim play                      # open all 28 engines live (starts on v8)
soundsim play i5turbo -t straight  # start directly on a tuned build
```

Cockpit controls (supports Kitty key-release protocol for true hold-to-press pedals, with automatic repeat fallback on older terminals):

- **`W` / `↑`** hold gas · **`S` / `↓`** hold brake · **`Space`** crisp rev blip · **`0`–`9`** latch steady throttle
- **`X` / `Z`** gear up / down (with quickshifter / rev-match downshifts) · **`V`** clutch · **`G`** toggle automatic gearbox
- **`←` / `→`** switch between all 28 engines live (glitch-free crossfade) · **`T`** cycle tuning profiles live
- **`A`** toggle auto-drive demo (idle, blips, limiter, standing launch, cruise & downshifts)
- **`C`** cycle mic (`exhaust` / `engine` / `cabin` or `rider` / `passby` / `far`) · **`R`** record live 24-bit WAV · **`E`** ignition / starter · **`+`/`-`** volume · **`Q`** quit

## CLI Usage

```sh
soundsim presets                           # list all 28 presets & aliases
soundsim tunes                             # list all one-word tuning bundles
soundsim info rotary                       # geometry, 1080° firing cycle diagram & exhaust layout
soundsim info 2t250                        # 360° two-stroke port & expansion-chamber specs
soundsim params                            # list all granular --set overrides grouped by subsystem
soundsim mics                              # list mic positions (exhaust, engine, cabin, rider, passby, far)
soundsim scenarios                         # list scenarios (idle, rev, sweep, limiter, startup, drive, cruise, overrun)

# Render 24-bit stereo WAV + acoustic analysis + optional speaker playback (macOS)
soundsim render v8 -t crackle -s rev --analyze --play
soundsim render i5turbo -s rev --analyze --play
soundsim render thumper500 -t straight -s overrun -m engine --play
soundsim render 2t250 -s rev --analyze --play
soundsim render v4bike -s drive -m rider -o panigale.wav --telemetry panigale.csv

# Custom keyframe script (step `T=V`, ramp `T~V`)
soundsim render i4 --script "rpm:0=2000,rpm:4~7500,thr:0=1" -m exhaust --analyze

# Export, customize & run config files
soundsim dump v8 -t track --set exhaust.muffler_chambers=0 -o my_track_v8.cfg
soundsim render -c examples/screamer_v10.cfg -s rev --play

# Headless dyno sweep with terminal Torque/HP plot
soundsim dyno i6turbo --step 500 --csv i6turbo_dyno.csv

# Side-by-side physics & acoustics comparison (supports preset+tune shorthand)
soundsim compare v8 v8+straight
soundsim compare i4 i4+turbo
soundsim compare thumper500 single690 -m engine

# Analyze any WAV file (spectrum, bands, spectral centroid, engine orders)
soundsim analyze v8_rev.wav --rpm 2400 --cyl 8

# Verify network validity, idle stability, dyno/boost & acoustics across all 28 presets
soundsim selftest
```

Add `--color` or `--no-color` to force ANSI colors on or off (auto-detects TTY).

## Architecture

- `src/cli/` — motorsport ANSI theme (sub-character tachometer & G-meter, 360°/720°/1080° firing timelines, dual-axis dyno plot) and full-screen live interactive cockpit (`cockpit.*`)
- `src/core/` — constants + denormal flushing (`flushDenormals`), deterministic xorshift64\* RNG, DSP (`DelayLine`, `OnePoleLP/HP`, `Biquad`, `Decimator`), engine/boost/tune schema, config exporter, and 28 presets
- `src/sim/network.*` — 1-D bidirectional digital-waveguide pipe network (mass-conserving AC wall attenuation with DC baseline tracker, nonlinear finite-amplitude exhaust wave steepening for rasp, thermal sound-speed modulation, biased radiating open ends, scattering junctions, 0-D plenum/airbox volumes, implicit choked orifices)
- `src/sim/engine.*` — single-zone cylinder thermodynamics (`cv(T)`/`gamma(T)`), 4-stroke / 2-stroke crankcase-reed / twin-rotor Wankel cycles, Wiebe heat release, Woschni heat transfer, Chen-Flynn friction, turbocharger spool/whistle/BOV surge flutter, 4-harmonic Roots supercharger whine, ECU (PI idle + proportional spark reserve, DFCO + exit dashpot, overrun crackle-tune, fuel/spark limiter), sharp crack-and-cool afterfires, drivetrain, modal block/fin radiation, and Mach-capped tailpipe jet noise
- `src/sim/mixer.*` — 3-D point-source propagation + `MasterStage` (4-line Hadamard diffuse outdoor space, cabin resonance, live recorder AGC & smooth soft limiter)
- `src/app/` — scenario/keyframe driver, WAV renderer, telemetry CSV logger, and dyno sweep runner
- `src/io/` — 24-bit PCM WAV reader/writer and macOS AudioToolbox live output
- `src/analysis/` — Welch PSD spectrum, octave-like band energy, spectral centroid, top peaks, and engine-order extractor

## Acknowledgements

Several live-cockpit and acoustic concepts — including Kitty keyboard protocol hold-to-press pedals, nonlinear exhaust wave steepening, compressor-surge BOV flutter, Hadamard diffuse output staging, recorder-style live AGC, and the auto-drive showcase pattern — were adapted from [Meenic/firing-order](https://github.com/Meenic/firing-order) (MIT License).
