# soundsim

[![CI](https://github.com/lokranjanp/soundsim/actions/workflows/ci.yml/badge.svg)](https://github.com/lokranjanp/soundsim/actions/workflows/ci.yml)
[![Release](https://github.com/lokranjanp/soundsim/actions/workflows/release.yml/badge.svg)](https://github.com/lokranjanp/soundsim/releases)

soundsim is a C++20 engine sound simulator for cars and motorcycles. It models
each cylinder firing and follows the pressure waves through the intake and
exhaust. Change the firing order, pipe lengths, or gearing, then listen to the
result in a stereo WAV file. On macOS you can also drive live.

## Listen to a drive

Start with the [inline-four](examples/audio/i4.m4a?raw=true). At about **3.9 seconds**
it shifts into second. The engine drops from roughly 8,000 to 5,300 rpm while
the car keeps accelerating. Compare that with the [V8](examples/audio/v8.m4a?raw=true)
or the [GT 650](examples/audio/gt650.m4a?raw=true).

Each link below opens a **12-second M4A** from the simulator's `drive` scenario.
Every run starts in first gear, opens the throttle and shifts automatically.
All use the stock tune and the exhaust microphone. We matched the playback
levels so you can compare tone and rhythm.

### Cars

| Audio | Engine | Redline | What shapes the sound |
| --- | --- | ---: | --- |
| [`i4`](examples/audio/i4.m4a?raw=true) | 2.0 L inline-four | 7,800 rpm | Four equal-length pipes merge into two, then one |
| [`i4turbo`](examples/audio/i4turbo.m4a?raw=true) | 2.0 L turbo four | 7,200 rpm | 1.4 bar of boost and turbo flutter when you lift off |
| [`boxer4`](examples/audio/boxer4.m4a?raw=true) | 2.5 L flat-four | 6,500 rpm | Unequal pipe lengths give the exhaust its rumble |
| [`i5turbo`](examples/audio/i5turbo.m4a?raw=true) | 2.2 L turbo five | 7,800 rpm | Five unequal pipes carry the pulses from the 1-4-2-5-3 firing order |
| [`flat6`](examples/audio/flat6.m4a?raw=true) | 3.6 L flat-six | 7,600 rpm | Twin exhausts and the ringing of air-cooled fins |
| [`i6turbo`](examples/audio/i6turbo.m4a?raw=true) | 3.0 L turbo inline-six | 7,600 rpm | Six cylinders feed one turbo and one tailpipe |
| [`v6`](examples/audio/v6.m4a?raw=true) | 3.5 L 60° V6 | 6,800 rpm | A Y-pipe joins the two banks before the muffler |
| [`v8`](examples/audio/v8.m4a?raw=true) | 5.7 L cross-plane V8 | 6,000 rpm | Uneven pulses on each bank, with an H-pipe linking the two sides |
| [`v8sc`](examples/audio/v8sc.m4a?raw=true) | 6.2 L supercharged V8 | 6,400 rpm | A belt-driven blower adds a whine that rises with rpm |
| [`v10`](examples/audio/v10.m4a?raw=true) | 5.2 L 72° V10 | 8,800 rpm | One firing every 72° and five pipes per bank |

### Motorcycles

| Audio | Model | Engine | Redline |
| --- | --- | --- | ---: |
| [`classic350`](examples/audio/classic350.m4a?raw=true) | Royal Enfield Classic 350 | Long-stroke single | 6,500 rpm |
| [`speed400`](examples/audio/speed400.m4a?raw=true) | Triumph Speed 400 | Liquid-cooled single | 9,500 rpm |
| [`duke390`](examples/audio/duke390.m4a?raw=true) | KTM 390 Duke | Single with a quickshifter | 10,000 rpm |
| [`gt650`](examples/audio/gt650.m4a?raw=true) | Royal Enfield Continental GT 650 | Parallel twin with a 270° crank | 7,400 rpm |
| [`street765`](examples/audio/street765.m4a?raw=true) | Triumph Street Triple 765 RS | Inline triple | 12,400 rpm |

## Build and record

On Linux or macOS, use CMake 3.20 or newer and a C++20 compiler. From the
project directory, build soundsim and reproduce the inline-four drive as a WAV.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/soundsim render i4 -s drive -d 12 -m exhaust -o drive.wav --telemetry drive.csv
```

Open `drive.wav` in an audio player. The simulator logs 50 readings per second
to `drive.csv`, including rpm, throttle, gear, speed, torque and boost. To find
the shifts, run this Python snippet in the same directory.

```python
import csv

with open("drive.csv", newline="") as log:
    rows = csv.DictReader(log)
    gear = next(rows)["gear"]
    for row in rows:
        if row["gear"] != gear:
            print(f"{float(row['time']):.2f} s   {gear} → {row['gear']}   {row['speed_kmh']} km/h")
            gear = row["gear"]
```

The first shift comes at 3.90 seconds. First gear has a ratio of 3.27 and
second has a ratio of 2.13. At a fixed road speed, that gives
`8,000 × 2.13 / 3.27 ≈ 5,210 rpm`. The car picks up a little speed as the
clutch engages, so the logged rpm settles slightly higher.

## Try two experiments

**Rev in neutral.** The `rev` scenario opens the throttle three times, then
holds it partway open. Watch the orange throttle line and the green rpm line.
The engine keeps spinning after the throttle closes because the crankshaft
and flywheel store energy.

```sh
./build/soundsim render i4 -s rev -o rev.wav --telemetry rev.csv
```

![Loop of the inline-four rev showing throttle position, engine speed and exhaust waveform over 12 seconds](examples/i4-rev.svg)

**Hold the rpm steady.** The loop below puts each engine on a simulated dyno,
which holds the crankshaft at 3,000 rpm with the throttle half open. Use
`--script` to set a value at a given time with `=` or ramp to it with `~`.

```sh
for engine in i4 boxer4 v8; do
  ./build/soundsim render "$engine" --script 'rpm:0=3000,thr:0=0.5' -d 4 -o "$engine.wav"
done
./build/soundsim analyze i4.wav --rpm 3000 --cyl 4
```

Each cylinder in a four-stroke engine fires once every two crank revolutions.
The average firing rate in hertz is `rpm × cylinders / 120`. At 3,000 rpm, both
fours fire **100 times a second** and the V8 fires **200 times a second**.

Listen to the two fours. The inline-four fires in the order **1-3-4-2**.
Each cylinder feeds a 450 mm exhaust pipe, called a header. The boxer's
headers range from 300 to 950 mm. The pulses travel different distances
before the pipes join at the collector. That changes which frequencies get
louder, so the strongest peak in the recording can be well above or below 100 Hz.

## Drive live on macOS

Run `./build/soundsim play v8`. Press **A** to loop a drive from idle through
acceleration, cruising, downshifts and braking. Press **A** again to return to
neutral, then **X** to select first gear.

| Keys | Action |
| --- | --- |
| **W** / **S** / **Space** | Accelerate, brake or blip the throttle |
| **X** / **Z** / **G** | Shift up, shift down or toggle automatic shifting |
| **←** / **→** | Switch engines |
| **T** / **C** | Cycle tunes or move the microphone |
| **R** / **Q** | Toggle recording or quit |

## Tune and compare

Start with a preset, apply a tune with `-t`, then use `--set` to change individual
parameters. A `.cfg` file saves the same settings for another run.

```sh
./build/soundsim info boxer4                    # Firing order and pipe lengths
./build/soundsim compare gt650 gt650+straight   # Stock mufflers vs open pipes
./build/soundsim dyno i6turbo --step 500        # Torque and power every 500 rpm
./build/soundsim render v8 -t sport --set exhaust.tail_dia=70 -m cabin -s drive
./build/soundsim render -c examples/turbo_boxer4.cfg -s rev -o turbo.wav
```

Use `./build/soundsim params` for names and units, or `./build/soundsim --help`
for the command list. The [example configs](examples/) include a custom V10 and
a GT 650 with different exhausts.

## Inside the simulation loop

By default, soundsim takes 96,000 simulation steps per second. Two steps
produce one stereo frame in the 48 kHz, 24-bit WAV.

1. **Driver and drivetrain.** `src/app/scenario.cpp` sets the throttle, clutch
   and gear. In a drive, engine torque, gearing and road resistance determine
   how quickly rpm changes.
2. **Cylinders.** `src/sim/engine.cpp` uses the crank angle to work out piston
   position and valve opening. It tracks pressure and temperature in each
   cylinder as the mixture burns and pushes the piston down.
3. **Pipes.** `src/sim/network.cpp` follows pressure waves along the intake
   and exhaust. Waves reflect at pipe ends and meet at junctions. Pipe length
   and gas temperature affect when they arrive.
4. **Microphone.** `src/sim/mixer.cpp` combines intake, exhaust and mechanical
   sounds. Distance, ground reflections and the cabin or helmet change what
   reaches the left and right channels.

Run `./build/soundsim selftest` to check the presets. For cars, it checks
average idle speed within 5% of target and looks for a peak within 1.5 Hz of
the expected firing rate at 3,000 rpm. The `FIRE Hz(dB)` column shows that
rate and how loud it is relative to the strongest engine harmonic.

The presets approximate real engines. They haven't been calibrated against
recordings of individual vehicles.

To compare a recording with the built-in engines, try
`./build/soundsim identify drive.wav --car` or use `--bike` for motorcycles.
Treat the ranking as a shortlist, especially for steady speeds and similar
engine layouts.

## Credits

The live controls and parts of the sound simulation draw on
[Meenic/firing-order](https://github.com/Meenic/firing-order) (MIT license).
