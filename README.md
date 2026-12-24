# soundsim

Physics-based internal combustion engine and exhaust/intake acoustic simulator written in C++20. Runs a 1-D digital-waveguide gas-dynamics network coupled to a single-zone thermodynamic cylinder model, forced induction (turbocharger & supercharger), crank/drivetrain dynamics, ECU controls, 3-D stereo mic propagation, and acoustic spaces (`open`, `garage`, `tunnel`) — simulating at 96 kHz and decimating via windowed-sinc FIR to 48 kHz 24-bit WAV or live macOS AudioToolbox output.

## Built-in Presets (22)

- **Cars (11)**: `i3`, `i4`, `i4turbo` (1.4 bar turbo + BOV flutter), `boxer4` (unequal-length headers), `v4` (90° shared-pin V4), `v6`, `v6turbo` (1.2 bar twin-turbo), `v8` (cross-plane + H-pipe), `v8sc` (0.85 bar Roots supercharged V8), `v8flat` (flat-plane V8), `v12`
- **Motorcycles (11)**: `thumper500` (air-cooled long-stroke OHV carb single), `thumper650` (air-cooled high-CR single), `single690` (liquid-cooled 12.6:1 single), `twin270` (270° parallel twin), `v3` (90° uneven V3), `vtwin45` (45° air-cooled single-pin V-twin), `ltwin` (90° single-pin L-twin), `i3bike`, `i4bike`, `i4cp` (cross-plane I4), `v4bike` (90° twin-pulse V4)

See `examples/` for custom configs including a **5.0 L 72° V10** ([screamer_v10.cfg](examples/screamer_v10.cfg)), a **535 cc straight-pipe thumper** ([bullet_535_straightpipe.cfg](examples/bullet_535_straightpipe.cfg)), and a **turbo unequal-length-header flat-4** ([turbo_boxer4.cfg](examples/turbo_boxer4.cfg)).

## Build

```sh
cmake -S . -B cmake-build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-release
```

## CLI Usage

```sh
soundsim presets                           # list all 22 presets & aliases
soundsim info v4                           # geometry, 720° firing cycle diagram & exhaust layout
soundsim params                            # list all --set overrides grouped by subsystem
soundsim mics                              # list mic positions (exhaust, engine, cabin, rider, passby, far)
soundsim scenarios                         # list scenarios (idle, rev, sweep, limiter, startup, drive, cruise, overrun)

# Render WAV + acoustic analysis + optional speaker playback (macOS)
soundsim render v8 -s rev --env tunnel --analyze --play
soundsim render i4turbo -s rev --analyze --play
soundsim render v8sc -s rev -m engine --analyze --play
soundsim render thumper500 -s overrun -m engine --env garage --play
soundsim render v4bike -s drive -m rider -o panigale.wav --telemetry panigale.csv

# Custom keyframe script (step `T=V`, ramp `T~V`)
soundsim render i4 --script "rpm:0=2000,rpm:4~7500,thr:0=1" -m exhaust --analyze

# Export, customize & run config files
soundsim dump thumper500 --set compression=10.5 --set exhaust.muffler_chambers=0 -o my_bullet.cfg
soundsim render -c examples/screamer_v10.cfg -s rev --env tunnel --play

# Headless dyno sweep with terminal Torque/HP plot
soundsim dyno i4turbo --step 500 --csv i4turbo_dyno.csv

# Side-by-side physics & acoustics comparison
soundsim compare v8 v8sc
soundsim compare thumper500 single690 -m engine

# Real-time interactive cockpit (macOS AudioToolbox: arrows/w/s, r=blip, e/d=gear, m=mic, v=env)
soundsim play v8sc

# Analyze any WAV file (spectrum, bands, spectral centroid, engine orders)
soundsim analyze v8_rev.wav --rpm 2400 --cyl 8

# Verify network validity, idle stability, dyno/boost & acoustics across all 22 presets
soundsim selftest
```

Add `--color` or `--no-color` to override automatic TTY / `NO_COLOR` color detection.

## Architecture

- `src/cli/` — motorsport ANSI theme, 720° firing timeline diagram, dual-axis terminal dyno curve plot, shift-light tachometer
- `src/core/` — constants, deterministic xorshift64\* RNG, DSP (`DelayLine`, `OnePoleLP/HP`, `Biquad`, `Decimator`), engine/boost config schema, config exporter, and 22 presets
- `src/sim/network.*` — 1-D bidirectional digital-waveguide pipe network (mass-conserving AC wall attenuation with DC baseline tracker, biased radiating open ends, scattering junctions, 0-D plenum/airbox volumes, implicit choked orifices)
- `src/sim/engine.*` — single-zone cylinder thermodynamics (`cv(T)`/`gamma(T)`), Wiebe heat release, Woschni heat transfer, Chen-Flynn friction, turbocharger spool/whistle/BOV flutter, supercharger boost/drag/rotor whine, ECU (PI idle + proportional spark reserve, DFCO, decel bypass, fuel/spark limiter), afterfires, drivetrain, modal block/fin radiation, hiss, and Mach-capped tailpipe jet noise
- `src/sim/mixer.*` & `src/sim/environment.*` — 3-D point-source propagation + `open` / `garage` / `tunnel` acoustic spaces
- `src/app/` — scenario/keyframe driver, WAV renderer, telemetry CSV logger, and dyno sweep runner
- `src/io/` — 24-bit PCM WAV reader/writer and macOS AudioToolbox live output
- `src/analysis/` — Welch PSD spectrum, octave-like band energy, spectral centroid, top peaks, and engine-order extractor
