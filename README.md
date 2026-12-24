# soundsim

Physics-based internal combustion engine and exhaust/intake acoustic simulator written in C++20. Runs a 1-D digital-waveguide gas-dynamics network coupled to a single-zone thermodynamic cylinder model, crank/drivetrain dynamics, ECU controls, and free-field stereo mic propagation (default 96 kHz physics rate, windowed-sinc decimated to 48 kHz 24-bit WAV or live macOS AudioToolbox output).

## Built-in Presets

- **Cars**: `i3`, `i4`, `boxer4` (unequal-length headers), `v4` (90° shared-pin V4), `v6`, `v8` (cross-plane LS-like + H-pipe), `v8flat` (flat-plane V8), `v12`
- **Bikes**: `thumper500` (air-cooled long-stroke OHV carb single), `thumper650` (air-cooled high-CR single), `single690` (liquid-cooled 12.6:1 single), `twin270` (270° parallel twin), `v3` (90° uneven V3), `vtwin45` (45° air-cooled single-pin V-twin), `ltwin` (90° single-pin L-twin), `i3bike`, `i4bike`, `i4cp` (cross-plane I4), `v4bike` (90° twin-pulse V4)

## Build

```sh
cmake -S . -B cmake-build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-release
```

(If using CLion's bundled CMake/Ninja without system `cmake`, use `/Applications/CLion.app/Contents/plugins/cmake/bin/cmake/mac/aarch64/bin/cmake`.)

## CLI Usage

```sh
soundsim presets                           # list all presets & aliases
soundsim info v8                           # inspect geometry, firing angles, crankpins, exhaust
soundsim params                            # list all --set overrides
soundsim mics                              # list mic positions (exhaust, engine, cabin, rider, passby, far)
soundsim scenarios                         # list built-in scenarios (idle, rev, sweep, limiter, startup, drive, cruise, overrun)

# Render WAV + acoustic analysis + optional speaker playback (macOS)
soundsim render v8 -s rev --analyze --play
soundsim render thumper500 -s idle -m engine --set compression=10.5 --analyze
soundsim render v4bike -s drive -m rider -o panigale.wav --telemetry panigale.csv
soundsim render boxer4 -s sweep --set exhaust.muffler_chambers=0 --analyze

# Custom keyframe script (step `T=V`, ramp `T~V`)
soundsim render i4 --script "rpm:0=2000,rpm:4~7500,thr:0=1" -m exhaust --analyze

# Custom engine config file (`base = <preset>`, then key = value overrides)
soundsim render -c my_engine.cfg -s rev

# Headless dyno sweep (torque, kW/hp, BMEP, IMEP, peak pressure, VE, spark, lambda)
soundsim dyno v6 --step 500 --csv v6_dyno.csv

# Real-time interactive cockpit (macOS AudioToolbox)
soundsim play thumper500

# Analyze any WAV file (spectrum, bands, spectral centroid, engine orders)
soundsim analyze v8_rev.wav --rpm 2400 --cyl 8

# Verify network validity, idle stability, dyno output & acoustics across all 19 presets
soundsim selftest
```

## Architecture

- `src/core/` — constants, deterministic xorshift64\* RNG, DSP (`DelayLine`, `OnePoleLP/HP`, `Biquad`, `Decimator`), engine config schema, parameter overrides, and 19 presets
- `src/sim/network.*` — 1-D bidirectional digital-waveguide pipe network (mass-conserving AC wall attenuation with slow DC baseline tracker, radiating open ends, scattering junctions, 0-D plenum/airbox volumes, implicit choked orifices)
- `src/sim/engine.*` — single-zone cylinder thermodynamics with temperature-dependent `cv(T)`/`gamma(T)`, Wiebe heat release, Woschni heat transfer, Chen-Flynn friction, valve curtain/throat flow, ECU (PI idle air + proportional spark reserve, DFCO, dashpot, fuel/spark rev limiter), afterfires, drivetrain, combustion/mechanical/cooling-fin modal radiation, throttle hiss, and Mach-capped tailpipe jet noise
- `src/sim/mixer.*` — 3-D point-source propagation (1/r attenuation, delay, asphalt ground reflection, cabin/helmet/air filtering)
- `src/app/` — scenario/keyframe driver, WAV renderer, telemetry CSV logger, and dyno sweep runner
- `src/io/` — 24-bit PCM WAV reader/writer and macOS AudioToolbox live output
- `src/analysis/` — Welch PSD spectrum, octave-like band energy, spectral centroid, top peaks, and engine-order extractor
