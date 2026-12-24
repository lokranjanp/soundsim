#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <termios.h>
#include <unistd.h>

#include "analysis/analysis.hpp"
#include "app/scenario.hpp"
#include "app/simulator.hpp"
#include "core/config.hpp"
#include "core/constants.hpp"
#include "io/audio_out.hpp"
#include "io/wav.hpp"
#include "sim/engine.hpp"
#include "sim/mixer.hpp"

using namespace ss;

namespace {

std::atomic<bool> gStop{false};
void onSigInt(int) { gStop.store(true); }

struct TermRaw {
    termios old{};
    bool active = false;
    TermRaw() {
        if (isatty(STDIN_FILENO)) {
            tcgetattr(STDIN_FILENO, &old);
            termios raw = old;
            raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
            active = true;
        }
    }
    ~TermRaw() {
        if (active) tcsetattr(STDIN_FILENO, TCSANOW, &old);
    }
};

void printUsage() {
    std::cout <<
R"(soundsim — physics-based internal combustion engine & acoustic simulator

Usage:
  soundsim presets                           List built-in car & bike engine presets
  soundsim info <preset> [config opts]       Inspect geometry, timing, firing & exhaust layout
  soundsim params                            List all tunable --set parameters
  soundsim mics                              List microphone positions
  soundsim scenarios                         List built-in scenarios
  soundsim render <preset> [options]         Simulate and render stereo 24-bit WAV
  soundsim dyno <preset> [options]           Run a headless dyno torque/power/VE sweep
  soundsim play <preset> [options]           Real-time interactive engine cockpit (macOS audio)
  soundsim analyze <file.wav> [options]      Analyze spectrum, bands, and engine orders of a WAV
  soundsim selftest                          Verify physics & acoustics across all presets

Config options (info, render, dyno, play):
  -c, --config <file>      Load key=value engine config file (supports `base = <preset>`)
  --set <key=value>        Override any parameter (repeatable; see `soundsim params`)

Render options:
  -o, --out <file.wav>     Output WAV path (default: <preset>_<scenario>.wav)
  -s, --scenario <name>    Scenario name (default: rev)
  --script <expr>          Custom keyframes, e.g. "0=0,1=1,3.5=0" or "rpm:0=1000,rpm:5~6500,thr:0=1"
  -d, --duration <sec>     Override scenario duration
  --preroll <sec>          Override preroll settle time
  -m, --mic <name>         Mic position: exhaust, engine, cabin, rider, passby, far (default: exhaust)
  --sr <hz>                Output sample rate (default: 48000)
  --os <factor>            Oversampling factor for physics rate (default: 2 -> 96 kHz)
  --seed <n>               RNG seed for reproducible cyclic variation / pops (default: 1)
  --exhaust-gain <x>       Exhaust mic mix trim (default: 1)
  --intake-gain <x>        Intake mic mix trim (default: 1)
  --body-gain <x>          Block/head/fin radiation trim (default: 1)
  --mech-gain <x>          Valvetrain/slap/injector trim (default: 1)
  --no-norm                Disable peak normalization (100 Pa peak ≈ 0 dBFS + --gain-db)
  --gain-db <db>           Gain adjustment when --no-norm is used (default: 0)
  --telemetry <file.csv>   Log 50 Hz engine telemetry to CSV
  --analyze                Print full acoustic report (SPL, source shares, bands, orders)
  --analyze-rpm <rpm>      Extract engine orders at this RPM in --analyze
  --play                   Play rendered audio via speakers when done (macOS)

Dyno options:
  --from <rpm> --to <rpm> --step <rpm> --throttle <0..1> --csv <file.csv>

Examples:
  soundsim render v8 -s rev --analyze --play
  soundsim render thumper500 -s idle -m engine --set compression=10.5 --analyze
  soundsim render v4bike -s drive -m rider -o panigale.wav --telemetry panigale.csv
  soundsim render boxer4 -s sweep --set exhaust.muffler_chambers=0 --analyze
  soundsim dyno i4bike --from 2000 --to 13000 --step 500
  soundsim play thumper500
)";
}

bool loadEngine(const std::string& presetOrEmpty, const std::string& cfgPath,
                const std::vector<std::string>& sets, EngineConfig& cfg, std::string& err) {
    bool loaded = false;
    if (!presetOrEmpty.empty()) {
        if (!getPreset(presetOrEmpty, cfg)) {
            err = "unknown preset '" + presetOrEmpty + "' (see `soundsim presets`)";
            return false;
        }
        loaded = true;
    }
    if (!cfgPath.empty()) {
        if (!loadConfigFile(cfgPath, cfg, err)) return false;
        loaded = true;
    }
    if (!loaded) {
        err = "specify an engine preset or --config <file>";
        return false;
    }
    for (auto& kv : sets) {
        auto eq = kv.find('=');
        if (eq == std::string::npos) { err = "--set expects key=value, got: " + kv; return false; }
        if (!setParam(cfg, kv.substr(0, eq), kv.substr(eq + 1), err)) return false;
    }
    err = finalizeConfig(cfg);
    return err.empty();
}

int cmdPresets() {
    std::cout << "Built-in engine presets (cars & bikes):\n\n";
    std::cout << std::left << std::setw(13) << "Name" << std::setw(8) << "Cat"
              << std::setw(16) << "Layout" << std::setw(8) << "cc"
              << std::setw(6) << "CR" << std::setw(14) << "Idle-Redline"
              << "Description\n";
    std::cout << std::string(108, '-') << "\n";
    for (auto& c : presets()) {
        std::ostringstream rpmRange;
        rpmRange << (int)c.idleRpm << "-" << (int)c.redlineRpm;
        std::cout << std::left << std::setw(13) << c.name
                  << std::setw(8) << c.category
                  << std::setw(16) << c.layoutName()
                  << std::setw(8) << std::fixed << std::setprecision(0) << c.displacement() * 1e6
                  << std::setw(6) << std::setprecision(1) << c.compression
                  << std::setw(14) << rpmRange.str()
                  << c.description << "\n";
    }
    std::cout << "\nAliases: inline3->i3, inline4->i4, crossplane->v8, flatplane->v8flat, thumper/single->thumper500,\n"
              << "         harley->vtwin45, ducati->ltwin, boxer->boxer4, triple->i3bike, superbike->i4bike,\n"
              << "         r1->i4cp, panigale->v4bike\n";
    return 0;
}

int cmdParams() {
    std::cout << "Tunable parameters (--set key=value or config file):\n\n";
    for (auto& p : paramList()) {
        std::cout << "  " << std::left << std::setw(28) << p.key
                  << std::setw(12) << p.unit << p.help << "\n";
    }
    return 0;
}

int cmdMics() {
    std::cout << "Microphone positions:\n";
    std::cout << "  exhaust   1 m behind the tailpipe(s)\n";
    std::cout << "  engine    beside bike engine (0.9 m) or in front of car with hood open (3.2 m)\n";
    std::cout << "  cabin     driver's seat (interior firewall/body transmission filtering)\n";
    std::cout << "  rider     rider's head (helmet filtering)\n";
    std::cout << "  passby    roadside at 7.5 m (ISO 362 position)\n";
    std::cout << "  far       25 m away, rear quarter (with air absorption)\n";
    return 0;
}

int cmdScenarios() {
    std::cout << "Built-in scenarios:\n";
    for (auto& s : scenarioList()) {
        std::cout << "  " << std::left << std::setw(10) << s.first << s.second << "\n";
    }
    return 0;
}

int playBufferBlocking(const std::vector<float>& interleaved, int sampleRate) {
    std::atomic<size_t> cursor{0};
    const size_t totalFrames = interleaved.size() / 2;
    LiveAudioOut out;
    std::string err;
    if (!out.start(sampleRate, 1024, [&](float* dst, int frames) {
        size_t pos = cursor.load(std::memory_order_relaxed);
        for (int i = 0; i < frames; ++i) {
            if (pos + (size_t)i < totalFrames) {
                dst[i * 2] = interleaved[(pos + (size_t)i) * 2];
                dst[i * 2 + 1] = interleaved[(pos + (size_t)i) * 2 + 1];
            } else {
                dst[i * 2] = 0;
                dst[i * 2 + 1] = 0;
            }
        }
        cursor.store(pos + (size_t)frames, std::memory_order_relaxed);
    }, err)) {
        std::cerr << "Audio playback error: " << err << "\n";
        return 1;
    }
    gStop.store(false);
    while (!gStop.load() && cursor.load() < totalFrames + (size_t)(sampleRate / 4)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    out.stop();
    return 0;
}

int cmdInfo(int argc, char** argv) {
    std::string preset, cfgPath;
    std::vector<std::string> sets;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if ((a == "-c" || a == "--config") && i + 1 < argc) cfgPath = argv[++i];
        else if (a == "--set" && i + 1 < argc) sets.push_back(argv[++i]);
        else if (preset.empty() && a[0] != '-') preset = a;
        else { std::cerr << "unknown arg: " << a << "\n"; return 1; }
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { std::cerr << "Error: " << err << "\n"; return 1; }
    std::cout << describeConfig(cfg);
    EngineSim eng(cfg, 96000.0, 1, false);
    if (!eng.networkError().empty()) std::cout << "  [NETWORK ERROR] " << eng.networkError() << "\n";
    else std::cout << "  acoustic net  : OK\n";
    return 0;
}

int cmdRender(int argc, char** argv) {
    std::string preset, cfgPath, outPath, scenarioName = "rev", script;
    std::vector<std::string> sets;
    RenderOptions opt;
    double durOverride = -1, prerollOverride = -1, analyzeRpm = 0;
    bool doAnalyze = false, doPlay = false;

    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(1); }
            return argv[++i];
        };
        if (a == "-o" || a == "--out") outPath = next();
        else if (a == "-s" || a == "--scenario") scenarioName = next();
        else if (a == "--script") script = next();
        else if (a == "-d" || a == "--duration") durOverride = std::stod(next());
        else if (a == "--preroll") prerollOverride = std::stod(next());
        else if (a == "-m" || a == "--mic") opt.micName = next();
        else if (a == "--sr") opt.outSampleRate = std::stoi(next());
        else if (a == "--os") opt.oversample = std::stoi(next());
        else if (a == "--seed") opt.seed = std::stoull(next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (a == "--exhaust-gain") opt.exhaustGain = std::stod(next());
        else if (a == "--intake-gain") opt.intakeGain = std::stod(next());
        else if (a == "--body-gain") opt.bodyGain = std::stod(next());
        else if (a == "--mech-gain") opt.mechGain = std::stod(next());
        else if (a == "--no-norm") opt.normalize = false;
        else if (a == "--gain-db") { opt.normalize = false; opt.gainDb = std::stod(next()); }
        else if (a == "--telemetry") opt.telemetryCsv = next();
        else if (a == "--analyze") doAnalyze = true;
        else if (a == "--analyze-rpm") { doAnalyze = true; analyzeRpm = std::stod(next()); }
        else if (a == "--play") doPlay = true;
        else if (a == "--quiet") opt.progress = false;
        else if (preset.empty() && a[0] != '-') preset = a;
        else { std::cerr << "unknown option: " << a << "\n"; return 1; }
    }

    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { std::cerr << "Error: " << err << "\n"; return 1; }

    Scenario sc;
    if (!script.empty()) {
        sc.name = "script"; sc.duration = 8.0; sc.preroll = 1.0;
        if (!parseScript(script, sc, err)) { std::cerr << "Error: " << err << "\n"; return 1; }
    } else {
        if (!buildScenario(scenarioName, cfg, sc, err)) { std::cerr << "Error: " << err << "\n"; return 1; }
    }
    if (durOverride > 0) sc.duration = durOverride;
    if (prerollOverride >= 0) sc.preroll = prerollOverride;
    if (outPath.empty()) outPath = cfg.name + "_" + sc.name + ".wav";

    std::cout << "Rendering " << cfg.name << " (" << cfg.layoutName() << ", "
              << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6 << " cc) "
              << "| scenario=" << sc.name << " (" << std::setprecision(1) << sc.duration << " s) "
              << "| mic=" << opt.micName << " | sim=" << opt.outSampleRate * opt.oversample << " Hz -> "
              << opt.outSampleRate << " Hz\n";

    RenderResult res = renderScenario(cfg, sc, opt);
    if (!res.error.empty()) { std::cerr << "Error: " << res.error << "\n"; return 1; }

    if (!writeWav24(outPath, res.audio, res.sampleRate, 2, err)) {
        std::cerr << "Error: " << err << "\n";
        return 1;
    }

    double rt = sc.duration / std::max(res.wallSec, 1e-6);
    std::cout << "Wrote " << outPath << " (" << std::setprecision(2) << res.wallSec << " s wall, "
              << std::setprecision(2) << rt << "x realtime)\n";
    std::cout << "  RPM range     : " << std::setprecision(0) << res.minRpm << " .. " << res.maxRpm
              << " (avg " << res.avgRpm << ")   afterfires=" << res.afterfires << " misfires=" << res.misfires << "\n";
    std::cout << "  Physical SPL  : RMS " << std::setprecision(1) << toDb(res.rmsPa)
              << " dB, Peak " << toDb(res.peakPa) << " dB (re 20 uPa at mic '" << opt.micName << "')\n";
    std::cout << "  Source shares : exhaust " << res.exhaustShareDb << " dB, intake "
              << res.intakeShareDb << " dB, engine/mech " << res.bodyShareDb << " dB\n";

    if (doAnalyze) {
        double orderRpm = analyzeRpm > 0 ? analyzeRpm : (sc.name == "idle" ? res.avgRpm : 0.0);
        double paScale = res.paToNormalized > 0 ? 1.0 / res.paToNormalized : 1.0;
        AcousticReport rep = analyzeSignal(res.audio, res.sampleRate, 2, paScale, orderRpm);
        std::cout << "\n" << formatReport(rep, cfg.numCylinders(), true);
    }
    if (doPlay) {
        std::cout << "Playing " << outPath << " (Ctrl+C to stop)...\n";
        return playBufferBlocking(res.audio, res.sampleRate);
    }
    return 0;
}

int cmdDyno(int argc, char** argv) {
    std::string preset, cfgPath, csvPath;
    std::vector<std::string> sets;
    double fromRpm = 0, toRpm = 0, stepRpm = 250, throttle = 1.0;
    uint64_t seed = 1;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(1); }
            return argv[++i];
        };
        if (a == "--from") fromRpm = std::stod(next());
        else if (a == "--to") toRpm = std::stod(next());
        else if (a == "--step") stepRpm = std::stod(next());
        else if (a == "--throttle") throttle = std::stod(next());
        else if (a == "--csv") csvPath = next();
        else if (a == "--seed") seed = std::stoull(next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else { std::cerr << "unknown option: " << a << "\n"; return 1; }
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { std::cerr << "Error: " << err << "\n"; return 1; }

    auto pts = runDynoSweep(cfg, fromRpm, toRpm, stepRpm, throttle, seed);
    std::cout << cfg.name << " (" << cfg.layoutName() << ", " << std::fixed << std::setprecision(0)
              << cfg.displacement() * 1e6 << " cc, " << std::setprecision(1) << cfg.compression
              << ":1) — Dyno sweep @ " << std::setprecision(0) << throttle * 100 << "% throttle\n\n";
    std::cout << "    RPM   Torque(Nm)  Power(kW)  Power(hp)  BMEP(bar)  IMEP(bar)  PeakP(bar)   VE(%)  Spark  Lambda\n";
    std::cout << std::string(100, '-') << "\n";

    DynoPoint maxT, maxP;
    std::ofstream csv;
    if (!csvPath.empty()) {
        csv.open(csvPath);
        csv << "rpm,torque_nm,power_kw,power_hp,bmep_bar,imep_bar,peak_p_bar,ve_pct,spark_deg,lambda\n";
    }
    for (auto& p : pts) {
        double hp = p.powerKw * 1.34102209;
        std::cout << std::setw(7) << std::setprecision(0) << p.rpm
                  << std::setw(12) << std::setprecision(1) << p.torqueNm
                  << std::setw(11) << p.powerKw
                  << std::setw(11) << hp
                  << std::setw(11) << std::setprecision(2) << p.bmepBar
                  << std::setw(11) << p.imepBar
                  << std::setw(12) << p.peakPBar
                  << std::setw(8) << std::setprecision(1) << p.vePct
                  << std::setw(7) << p.sparkDeg
                  << std::setw(8) << std::setprecision(2) << p.lambda << "\n";
        if (csv.is_open()) {
            csv << p.rpm << "," << p.torqueNm << "," << p.powerKw << "," << hp << ","
                << p.bmepBar << "," << p.imepBar << "," << p.peakPBar << ","
                << p.vePct << "," << p.sparkDeg << "," << p.lambda << "\n";
        }
        if (p.torqueNm > maxT.torqueNm) maxT = p;
        if (p.powerKw > maxP.powerKw) maxP = p;
    }
    std::cout << std::setprecision(1) << "\nPeak torque : " << maxT.torqueNm << " Nm @ " << std::setprecision(0) << maxT.rpm << " rpm\n";
    std::cout << std::setprecision(1) << "Peak power  : " << maxP.powerKw << " kW (" << maxP.powerKw * 1.34102209 << " hp) @ " << std::setprecision(0) << maxP.rpm << " rpm\n";
    return 0;
}

int cmdAnalyze(int argc, char** argv) {
    std::string path;
    double rpm = 0, start = 0, dur = 0;
    int cyl = 0;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(1); }
            return argv[++i];
        };
        if (a == "--rpm") rpm = std::stod(next());
        else if (a == "--cyl") cyl = std::stoi(next());
        else if (a == "--start") start = std::stod(next());
        else if (a == "--duration") dur = std::stod(next());
        else if (path.empty() && a[0] != '-') path = a;
        else { std::cerr << "unknown option: " << a << "\n"; return 1; }
    }
    if (path.empty()) { std::cerr << "usage: soundsim analyze <file.wav> [--rpm R] [--cyl N]\n"; return 1; }
    WavData w; std::string err;
    if (!readWav(path, w, err)) { std::cerr << "Error: " << err << "\n"; return 1; }
    auto rep = analyzeSignal(w.samples, w.sampleRate, w.channels, 1.0, rpm, start, dur);
    std::cout << formatReport(rep, cyl, false);
    return 0;
}

int cmdPlay(int argc, char** argv) {
    std::string preset, cfgPath, micName = "exhaust";
    std::vector<std::string> sets;
    int outSr = 48000, os = 2;
    double gainDb = 0.0;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(1); }
            return argv[++i];
        };
        if (a == "-m" || a == "--mic") micName = next();
        else if (a == "--sr") outSr = std::stoi(next());
        else if (a == "--os") os = std::stoi(next());
        else if (a == "--gain-db") gainDb = std::stod(next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else { std::cerr << "unknown option: " << a << "\n"; return 1; }
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { std::cerr << "Error: " << err << "\n"; return 1; }

    const double simRate = (double)(outSr * os);
    EngineSim eng(cfg, simRate, 1, true);
    eng.startRunning(cfg.idleRpm);
    eng.setLoadMode(LoadMode::Free);
    eng.setGear(0);

    auto mics = micNames();
    size_t micIdx = 0;
    for (size_t k = 0; k < mics.size(); ++k) if (mics[k] == micName) micIdx = k;
    MicSpec mic;
    makeMic(mics[micIdx], eng, mic);
    Mixer mix;
    mix.configure(eng.sources(), mic, simRate);
    Decimator dec; dec.init(os);
    OnePoleHP dcL, dcR; dcL.setCutoff(12.0, (double)outSr); dcR.setCutoff(12.0, (double)outSr);

    // Pre-settle 0.3 s
    for (int i = 0; i < (int)(0.3 * simRate); ++i) {
        eng.step();
        double L, R; mix.process(eng.sourceSignals(), L, R);
    }

    std::mutex mtx;
    double thrCmd = 0.0;
    bool ign = true, starter = false, clutchIn = false;
    int gear = 0;
    bool micDirty = false;
    double gain = (1.0 / 90.0) * std::pow(10.0, gainDb / 20.0);
    Telemetry snap = eng.telemetry();

    LiveAudioOut out;
    if (!out.start(outSr, 512, [&](float* dst, int frames) {
        std::lock_guard<std::mutex> lk(mtx);
        if (micDirty) {
            makeMic(mics[micIdx], eng, mic);
            mix.configure(eng.sources(), mic, simRate);
            micDirty = false;
        }
        eng.setThrottle(thrCmd);
        eng.setIgnition(ign);
        eng.setStarter(starter);
        eng.setGear(gear);
        eng.setLoadMode(gear == 0 ? LoadMode::Free : LoadMode::Vehicle);
        eng.setClutch(clutchIn ? 0.0 : 1.0);
        int written = 0;
        while (written < frames) {
            eng.step();
            double L, R, oL, oR;
            mix.process(eng.sourceSignals(), L, R);
            if (dec.push(L, R, oL, oR)) {
                oL = dcL.process(oL) * gain;
                oR = dcR.process(oR) * gain;
                oL = std::tanh(oL);
                oR = std::tanh(oR);
                dst[written * 2] = (float)oL;
                dst[written * 2 + 1] = (float)oR;
                ++written;
            }
        }
        snap = eng.telemetry();
    }, err)) {
        std::cerr << "Error: " << err << "\n";
        return 1;
    }

    TermRaw raw;
    gStop.store(false);
    std::cout << "Live cockpit: " << cfg.name << " (" << cfg.layoutName() << ")\n"
              << "Controls: [w/s] throttle +/-  [0..9] throttle %  [e/d] shift up/down  [c] clutch  "
              << "[i] ignition  [k] starter toggle  [m] mic  [+/-] volume  [q] quit\n";
    while (!gStop.load()) {
        char ch = 0;
        while (read(STDIN_FILENO, &ch, 1) == 1) {
            std::lock_guard<std::mutex> lk(mtx);
            if (ch == 'q' || ch == 3) { gStop.store(true); break; }
            else if (ch == 'w' || ch == 'W') thrCmd = clampd(thrCmd + 0.05, 0, 1);
            else if (ch == 's' || ch == 'S') thrCmd = clampd(thrCmd - 0.05, 0, 1);
            else if (ch == ' ') thrCmd = 0.0;
            else if (ch >= '0' && ch <= '9') thrCmd = (double)(ch - '0') / 9.0;
            else if (ch == 'e' || ch == 'E') gear = std::min(gear + 1, eng.numGears());
            else if (ch == 'd' || ch == 'D') gear = std::max(gear - 1, 0);
            else if (ch == 'c' || ch == 'C') clutchIn = !clutchIn;
            else if (ch == 'i' || ch == 'I') ign = !ign;
            else if (ch == 'k' || ch == 'K') starter = !starter;
            else if (ch == 'm' || ch == 'M') { micIdx = (micIdx + 1) % mics.size(); micDirty = true; }
            else if (ch == '+' || ch == '=') gain *= 1.25;
            else if (ch == '-' || ch == '_') gain *= 0.8;
        }
        Telemetry t;
        std::string curMic;
        double curThr;
        bool curIgn, curCl;
        {
            std::lock_guard<std::mutex> lk(mtx);
            t = snap; curMic = mics[micIdx]; curThr = thrCmd; curIgn = ign; curCl = clutchIn;
        }
        std::cout << "\r  RPM " << std::setw(5) << std::fixed << std::setprecision(0) << t.rpm
                  << " | THR " << std::setw(3) << curThr * 100 << "%"
                  << " | G" << (t.gear == 0 ? 'N' : (char)('0' + t.gear))
                  << (curCl ? " (cl)" : "     ")
                  << " | " << std::setw(5) << std::setprecision(1) << t.speedKmh << " km/h"
                  << " | " << std::setw(5) << t.torque << " Nm"
                  << " | mic:" << std::setw(7) << std::left << curMic << std::right
                  << (curIgn ? " ON " : " OFF")
                  << (t.limiter ? " LIM" : "    ")
                  << "   " << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    out.stop();
    std::cout << "\n";
    return 0;
}

int cmdSelftest() {
    std::cout << "Running acoustic & physics selftest across all presets...\n\n";
    std::cout << std::left << std::setw(12) << "Preset" << std::setw(14) << "Layout"
              << std::setw(6) << "Net" << std::setw(9) << "PeakNm" << std::setw(8) << "PeakHP"
              << std::setw(12) << "Idle(tgt)" << std::setw(9) << "HoldSPL" << std::setw(9) << "Exh/Int"
              << std::setw(11) << "FireOrd" << "Status\n";
    std::cout << std::string(98, '-') << "\n";

    int failures = 0;
    for (auto& c : presets()) {
        EngineSim check(c, 96000.0, 1, false);
        bool netOk = check.networkError().empty();

        // Dyno spot-check (mid-high RPM)
        auto dynoPts = runDynoSweep(c, c.redlineRpm * 0.55, c.redlineRpm * 0.90,
                                    std::max(500.0, c.redlineRpm * 0.17), 1.0, 1);
        double maxNm = 0, maxHp = 0;
        for (auto& p : dynoPts) { maxNm = std::max(maxNm, p.torqueNm); maxHp = std::max(maxHp, p.powerKw * 1.34102209); }

        // Idle stability check (1.5 s recorded after 2.0 s preroll)
        Scenario scIdle;
        scIdle.name = "idle"; scIdle.duration = 1.5; scIdle.preroll = 2.0;
        scIdle.tracks["thr"] = {{0, 0.0, false}};
        RenderOptions ro;
        ro.micName = "exhaust"; ro.outSampleRate = 48000; ro.oversample = 2; ro.progress = false;
        RenderResult ri = renderScenario(c, scIdle, ro);
        bool idleOk = ri.error.empty() && ri.minRpm > 250.0 && std::fabs(ri.avgRpm - c.idleRpm) <= 0.25 * c.idleRpm;

        // Short steady dyno sound check at ~45% redline to verify acoustic order peak
        Scenario sc;
        sc.name = "ordercheck"; sc.duration = 2.0; sc.preroll = 0.8; sc.mode = LoadMode::Dyno;
        double holdRpm = std::max(1800.0, c.redlineRpm * 0.45);
        sc.prerollDynoRpm = holdRpm;
        sc.tracks["rpm"] = {{0, holdRpm, false}};
        sc.tracks["thr"] = {{0, 0.5, false}};

        RenderResult rr = renderScenario(c, sc, ro);
        double paScale = rr.paToNormalized > 0 ? 1.0 / rr.paToNormalized : 1.0;
        AcousticReport rep = analyzeSignal(rr.audio, rr.sampleRate, 2, paScale, holdRpm);

        double firingOrd = c.numCylinders() / 2.0;
        double fireDb = -120, topOrd = 0, topOrdDb = -120;
        for (auto& op : rep.orders) {
            if (std::fabs(op.order - firingOrd) < 0.01) fireDb = op.ampDb;
            if (op.ampDb > topOrdDb) { topOrdDb = op.ampDb; topOrd = op.order; }
        }
        bool ok = netOk && idleOk && rr.error.empty() && rep.nanCount == 0 && maxNm > 5.0 && rr.rmsPa > 0.05 && std::isfinite(rr.rmsPa);
        if (!ok) failures++;

        std::ostringstream fireInfo, shareInfo, idleInfo;
        fireInfo << std::fixed << std::setprecision(1) << topOrd << "(" << fireDb << ")";
        shareInfo << std::fixed << std::setprecision(0) << rr.exhaustShareDb << "/" << rr.intakeShareDb;
        idleInfo << std::fixed << std::setprecision(0) << ri.avgRpm << "(" << c.idleRpm << ")";

        std::cout << std::left << std::setw(12) << c.name
                  << std::setw(14) << c.layoutName()
                  << std::setw(6) << (netOk ? "OK" : "ERR")
                  << std::setw(9) << std::fixed << std::setprecision(1) << maxNm
                  << std::setw(8) << maxHp
                  << std::setw(12) << idleInfo.str()
                  << std::setw(9) << toDb(rr.rmsPa)
                  << std::setw(9) << shareInfo.str()
                  << std::setw(11) << fireInfo.str()
                  << (ok ? "PASS" : "FAIL") << "\n";
        if (!netOk) std::cout << "   network error: " << check.networkError() << "\n";
        if (!idleOk) std::cout << "   idle error   : min=" << ri.minRpm << " avg=" << ri.avgRpm << " max=" << ri.maxRpm << " target=" << c.idleRpm << "\n";
        if (!rr.error.empty()) std::cout << "   render error : " << rr.error << "\n";
    }
    std::cout << "\nResult: " << (failures == 0 ? "ALL PASSED" : std::to_string(failures) + " FAILED") << "\n";
    return failures == 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSigInt);
    if (argc < 2) { printUsage(); return 0; }
    std::string cmd = argv[1];
    if (cmd == "-h" || cmd == "--help" || cmd == "help") { printUsage(); return 0; }
    if (cmd == "presets" || cmd == "list") return cmdPresets();
    if (cmd == "params") return cmdParams();
    if (cmd == "mics") return cmdMics();
    if (cmd == "scenarios") return cmdScenarios();
    if (cmd == "info") return cmdInfo(argc, argv);
    if (cmd == "render") return cmdRender(argc, argv);
    if (cmd == "dyno") return cmdDyno(argc, argv);
    if (cmd == "analyze") return cmdAnalyze(argc, argv);
    if (cmd == "play") return cmdPlay(argc, argv);
    if (cmd == "selftest") return cmdSelftest();
    std::cerr << "Unknown command '" << cmd << "'. Run `soundsim --help`.\n";
    return 1;
}
