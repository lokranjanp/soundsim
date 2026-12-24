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
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <termios.h>
#include <unistd.h>

#include "analysis/analysis.hpp"
#include "app/scenario.hpp"
#include "app/simulator.hpp"
#include "cli/theme.hpp"
#include "core/config.hpp"
#include "core/constants.hpp"
#include "io/audio_out.hpp"
#include "io/wav.hpp"
#include "sim/engine.hpp"
#include "sim/mixer.hpp"

using namespace ss;
namespace th = ss::theme;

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

struct CursorGuard {
    bool tty = false;
    CursorGuard() : tty(isatty(STDOUT_FILENO) != 0) {
        if (tty) std::cout << "\x1b[?25l" << std::flush;
    }
    ~CursorGuard() {
        if (tty) std::cout << "\x1b[?25h" << th::reset() << std::flush;
    }
};

double parseDoubleArg(const std::string& flag, const std::string& val) {
    try {
        size_t idx = 0;
        double d = std::stod(val, &idx);
        if (idx != val.size()) throw std::invalid_argument("trailing chars");
        return d;
    } catch (...) {
        throw std::runtime_error("invalid numeric value for " + flag + ": '" + val + "'");
    }
}

int parseIntArg(const std::string& flag, const std::string& val) {
    try {
        size_t idx = 0;
        int n = std::stoi(val, &idx);
        if (idx != val.size()) throw std::invalid_argument("trailing chars");
        return n;
    } catch (...) {
        throw std::runtime_error("invalid integer value for " + flag + ": '" + val + "'");
    }
}

uint64_t parseU64Arg(const std::string& flag, const std::string& val) {
    try {
        size_t idx = 0;
        uint64_t n = std::stoull(val, &idx);
        if (idx != val.size()) throw std::invalid_argument("trailing chars");
        return n;
    } catch (...) {
        throw std::runtime_error("invalid unsigned integer for " + flag + ": '" + val + "'");
    }
}

void printUsage() {
    std::cout << th::banner("soundsim", "1-D waveguide internal combustion engine & acoustic simulator") << "\n";

    auto cmdRow = [](const char* cmd, const char* desc) {
        std::cout << "  " << th::bold() << th::cyan() << std::left << std::setw(34) << cmd << th::reset()
                  << desc << "\n";
    };
    auto optRow = [](const char* flag, const char* desc) {
        std::cout << "  " << th::yellow() << std::left << std::setw(28) << flag << th::reset()
                  << desc << "\n";
    };

    std::cout << th::section("Commands", 78) << "\n";
    cmdRow("presets",                      "List all built-in car & bike engine presets");
    cmdRow("info <preset> [cfg opts]",     "Inspect geometry, 720° firing timeline & exhaust layout");
    cmdRow("params",                       "List all tunable --set parameters grouped by subsystem");
    cmdRow("mics",                         "List stereo microphone positions");
    cmdRow("scenarios",                    "List built-in driving & test scenarios");
    cmdRow("render <preset> [options]",    "Simulate & render stereo 24-bit WAV (+ --analyze / --play)");
    cmdRow("dyno <preset> [options]",      "Run headless dyno sweep with terminal Torque/HP plot");
    cmdRow("play <preset> [options]",      "Real-time interactive engine cockpit (macOS audio)");
    cmdRow("analyze <file.wav> [options]", "Analyze spectrum, bands, and engine orders of a WAV");
    cmdRow("selftest",                     "Verify physics, idle stability & acoustics across presets");

    std::cout << "\n" << th::section("Global & Config Options", 78) << "\n";
    optRow("--color / --no-color",     "Force ANSI colors on or off (auto-detects TTY & NO_COLOR)");
    optRow("-c, --config <file>",      "Load key=value engine config file (supports `base = <preset>`)");
    optRow("--set <key=value>",        "Override any parameter (repeatable; see `soundsim params`)");

    std::cout << "\n" << th::section("Render Options", 78) << "\n";
    optRow("-o, --out <file.wav>",     "Output WAV path (default: <preset>_<scenario>.wav)");
    optRow("-s, --scenario <name>",    "Scenario name: idle, rev, sweep, limiter, startup, drive, cruise, overrun");
    optRow("--script <expr>",          "Custom keyframes, e.g. \"0=0,1=1,3.5=0\" or \"rpm:0=1000,rpm:5~6500,thr:0=1\"");
    optRow("-d, --duration <sec>",     "Override scenario duration");
    optRow("--preroll <sec>",          "Override preroll settle time");
    optRow("-m, --mic <name>",         "Mic position: exhaust, engine, cabin, rider, passby, far (default: exhaust)");
    optRow("--sr <hz> / --os <n>",     "Output sample rate (48000) & physics oversampling factor (2 -> 96 kHz)");
    optRow("--seed <n>",               "RNG seed for reproducible cyclic variation & pops (default: 1)");
    optRow("--<src>-gain <x>",         "Mix trim: --exhaust-gain, --intake-gain, --body-gain, --mech-gain");
    optRow("--no-norm / --gain-db",    "Disable peak normalization (100 Pa peak ≈ 0 dBFS + gain)");
    optRow("--telemetry <file.csv>",   "Log 50 Hz engine telemetry to CSV");
    optRow("--analyze [--analyze-rpm]", "Print acoustic report (SPL, bands, engine orders)");
    optRow("--play / --quiet",         "Play audio via speakers after render / hide progress bar");

    std::cout << "\n" << th::section("Dyno Options", 78) << "\n";
    optRow("--from / --to / --step",   "Sweep RPM bounds and step (default: auto, step 250)");
    optRow("--throttle <0..1>",        "Throttle opening during sweep (default: 1.0)");
    optRow("--csv <file.csv>",         "Export dyno curve to CSV");
    optRow("--no-chart",               "Hide terminal Torque/HP curve chart");

    std::cout << "\n" << th::section("Examples", 78) << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render v8 -s rev --analyze --play\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render thumper500 -s overrun -m engine --set compression=10.5 --analyze\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render v4bike -s drive -m rider -o panigale.wav --telemetry panigale.csv\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim dyno i4bike --from 2000 --to 13000 --step 500\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim play thumper500\n";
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
    std::cout << th::banner("Engine Presets", std::to_string(presets().size()) + " car & motorcycle configurations") << "\n";

    auto printGroup = [](const char* title, const std::string& cat) {
        std::cout << th::section(title, 96) << "\n";
        std::cout << th::dim()
                  << "  " << std::left << std::setw(13) << "NAME"
                  << std::setw(16) << "LAYOUT"
                  << std::right << std::setw(7) << "CC"
                  << std::setw(7) << "CR"
                  << "  " << std::left << std::setw(12) << "IDLE-RED"
                  << "DESCRIPTION" << th::reset() << "\n";
        std::cout << "  " << th::hrule(94) << "\n";
        for (auto& c : presets()) {
            if (c.category != cat) continue;
            std::ostringstream rpmRange;
            rpmRange << (int)c.idleRpm << "-" << (int)c.redlineRpm;
            std::cout << "  " << th::bold() << (cat == "bike" ? th::yellow() : th::cyan())
                      << std::left << std::setw(13) << c.name << th::reset()
                      << std::setw(16) << c.layoutName()
                      << std::right << std::setw(7) << std::fixed << std::setprecision(0) << c.displacement() * 1e6
                      << std::setw(7) << std::setprecision(1) << c.compression
                      << "  " << th::dim() << std::left << std::setw(12) << rpmRange.str() << th::reset()
                      << c.description << "\n";
        }
        std::cout << "\n";
    };

    printGroup("Automobiles", "car");
    printGroup("Motorcycles", "bike");

    std::cout << th::dim() << "  Aliases: " << th::reset()
              << "inline3→i3 · inline4→i4 · crossplane→v8 · flatplane→v8flat · thumper/single→thumper500\n"
              << "           harley→vtwin45 · ducati→ltwin · boxer→boxer4 · triple→i3bike · superbike→i4bike\n"
              << "           r1→i4cp · panigale→v4bike\n";
    return 0;
}

int cmdParams() {
    std::cout << th::banner("Tunable Parameters", "pass via --set key=value or config files") << "\n";
    std::string curGroup;
    auto groupOf = [](const std::string& k) -> std::string {
        auto dot = k.find('.');
        if (dot == std::string::npos) return "Core Engine & Combustion";
        std::string p = k.substr(0, dot);
        if (p == "valve") return "Valvetrain";
        if (p == "intake") return "Intake System";
        if (p == "exhaust") return "Exhaust System";
        if (p == "vehicle") return "Vehicle & Drivetrain";
        if (p == "sound") return "Acoustics & Mechanical Trim";
        return p;
    };
    for (auto& p : paramList()) {
        std::string g = groupOf(p.key);
        if (g != curGroup) {
            if (!curGroup.empty()) std::cout << "\n";
            curGroup = g;
            std::cout << th::section(g, 82) << "\n";
        }
        std::cout << "  " << th::cyan() << std::left << std::setw(28) << p.key << th::reset()
                  << th::yellow() << std::setw(12) << p.unit << th::reset()
                  << p.help << "\n";
    }
    return 0;
}

int cmdMics() {
    std::cout << th::banner("Microphone Positions", "3-D free-field stereo A-B with ground reflection") << "\n";
    const std::pair<const char*, const char*> rows[] = {
        {"exhaust", "1 m behind the tailpipe(s)"},
        {"engine",  "Beside bike engine (0.9 m) or open-hood car front (3.2 m)"},
        {"cabin",   "Driver's seat with firewall & body transmission filtering"},
        {"rider",   "Rider's head position with helmet acoustic filtering"},
        {"passby",  "Roadside at 7.5 m (ISO 362 pass-by reference)"},
        {"far",     "25 m away, rear quarter with high-frequency air absorption"},
    };
    for (auto& r : rows) {
        std::cout << "  " << th::bold() << th::cyan() << std::left << std::setw(11) << r.first << th::reset()
                  << r.second << "\n";
    }
    return 0;
}

int cmdScenarios() {
    std::cout << th::banner("Built-in Scenarios", "select via -s <name> or write custom --script keyframes") << "\n";
    for (auto& s : scenarioList()) {
        std::cout << "  " << th::bold() << th::accent() << std::left << std::setw(11) << s.first << th::reset()
                  << s.second << "\n";
    }
    std::cout << "\n  " << th::dim() << "Custom script syntax: " << th::reset()
              << th::cyan() << "[channel:]T=V" << th::reset() << " (step) or "
              << th::cyan() << "[channel:]T~V" << th::reset() << " (linear ramp)\n"
              << "  " << th::dim() << "Channels: " << th::reset()
              << "thr (default), rpm, clutch, gear, starter, ign\n";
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
        th::printError("audio playback failed: " + err);
        return 1;
    }
    gStop.store(false);
    while (!gStop.load() && cursor.load() < totalFrames + (size_t)(sampleRate / 4)) {
        double frac = std::min(1.0, (double)cursor.load() / (double)std::max<size_t>(1, totalFrames));
        std::cerr << "\r  " << th::errAccent() << "▶ " << th::errReset()
                  << th::bar(frac, 26, th::errCyan(), true) << " "
                  << std::setw(3) << (int)std::lround(frac * 100.0) << "% "
                  << th::errDim() << "(Ctrl+C to stop)" << th::errReset() << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    std::cerr << "\r  " << th::errGreen() << "■ " << th::errReset()
              << th::bar(1.0, 26, th::errGreen(), true) << " done                \n";
    out.stop();
    return 0;
}

int cmdInfo(const std::vector<std::string>& args) {
    std::string preset, cfgPath;
    std::vector<std::string> sets;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { th::printError(err); return 1; }

    std::ostringstream sub;
    sub << cfg.layoutName() << " · " << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6
        << " cc · " << std::setprecision(1) << cfg.compression << ":1";
    std::cout << th::banner(cfg.name, sub.str()) << "\n";
    std::cout << "  " << cfg.description << "\n\n";

    // Print spec card with styled labels
    std::istringstream iss(describeConfig(cfg));
    std::string line;
    bool first = true;
    std::cout << th::section("Specifications", 78) << "\n";
    while (std::getline(iss, line)) {
        if (first) { first = false; continue; } // skip title line already in banner
        auto col = line.find(':');
        if (col != std::string::npos) {
            std::cout << th::dim() << line.substr(0, col + 1) << th::reset()
                      << line.substr(col + 1) << "\n";
        } else {
            std::cout << line << "\n";
        }
    }

    EngineSim eng(cfg, 96000.0, 1, false);
    std::cout << "  " << th::dim() << "acoustic net  : " << th::reset()
              << (eng.networkError().empty() ? th::badgeOk("OK") : th::badgeErr(eng.networkError())) << "\n";

    std::cout << "\n" << th::section("720° Firing Cycle", 78) << "\n";
    std::cout << th::firingTimeline(cfg, 64);
    return 0;
}

int cmdRender(const std::vector<std::string>& args) {
    std::string preset, cfgPath, outPath, scenarioName = "rev", script;
    std::vector<std::string> sets;
    RenderOptions opt;
    double durOverride = -1, prerollOverride = -1, analyzeRpm = 0;
    bool doAnalyze = false, doPlay = false;

    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-o" || a == "--out") outPath = next();
        else if (a == "-s" || a == "--scenario") scenarioName = next();
        else if (a == "--script") script = next();
        else if (a == "-d" || a == "--duration") durOverride = parseDoubleArg(a, next());
        else if (a == "--preroll") prerollOverride = parseDoubleArg(a, next());
        else if (a == "-m" || a == "--mic") opt.micName = next();
        else if (a == "--sr") opt.outSampleRate = parseIntArg(a, next());
        else if (a == "--os") opt.oversample = parseIntArg(a, next());
        else if (a == "--seed") opt.seed = parseU64Arg(a, next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (a == "--exhaust-gain") opt.exhaustGain = parseDoubleArg(a, next());
        else if (a == "--intake-gain") opt.intakeGain = parseDoubleArg(a, next());
        else if (a == "--body-gain") opt.bodyGain = parseDoubleArg(a, next());
        else if (a == "--mech-gain") opt.mechGain = parseDoubleArg(a, next());
        else if (a == "--no-norm") opt.normalize = false;
        else if (a == "--gain-db") { opt.normalize = false; opt.gainDb = parseDoubleArg(a, next()); }
        else if (a == "--telemetry") opt.telemetryCsv = next();
        else if (a == "--analyze") doAnalyze = true;
        else if (a == "--analyze-rpm") { doAnalyze = true; analyzeRpm = parseDoubleArg(a, next()); }
        else if (a == "--play") doPlay = true;
        else if (a == "--quiet") opt.progress = false;
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }

    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { th::printError(err); return 1; }

    Scenario sc;
    if (!script.empty()) {
        sc.name = "script"; sc.duration = 8.0; sc.preroll = 1.0;
        if (!parseScript(script, sc, err)) { th::printError(err); return 1; }
    } else {
        if (!buildScenario(scenarioName, cfg, sc, err)) { th::printError(err); return 1; }
    }
    if (durOverride > 0) sc.duration = durOverride;
    if (prerollOverride >= 0) sc.preroll = prerollOverride;
    if (outPath.empty()) outPath = cfg.name + "_" + sc.name + ".wav";

    std::cout << th::bold() << th::accent() << "◈ " << th::bright() << cfg.name << th::reset()
              << th::dim() << " (" << cfg.layoutName() << ", "
              << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6 << " cc)  "
              << "scenario=" << th::reset() << th::cyan() << sc.name << th::reset()
              << th::dim() << " (" << std::setprecision(1) << sc.duration << " s)  mic=" << th::reset()
              << th::yellow() << opt.micName << th::reset()
              << th::dim() << "  " << opt.outSampleRate * opt.oversample / 1000 << "→"
              << opt.outSampleRate / 1000 << " kHz" << th::reset() << "\n";

    RenderResult res = renderScenario(cfg, sc, opt);
    if (!res.error.empty()) { th::printError(res.error); return 1; }

    if (!writeWav24(outPath, res.audio, res.sampleRate, 2, err)) {
        th::printError(err);
        return 1;
    }

    double rt = sc.duration / std::max(res.wallSec, 1e-6);
    std::cout << "  " << th::badgeOk("Wrote " + outPath)
              << th::dim() << "  (" << std::fixed << std::setprecision(2) << res.wallSec
              << " s wall, " << rt << "x realtime)" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "RPM range     :" << th::reset() << " "
              << th::bright() << std::setprecision(0) << res.minRpm << " .. " << res.maxRpm << th::reset()
              << th::dim() << " (avg " << res.avgRpm << ")" << th::reset()
              << "   afterfires=" << (res.afterfires > 0 ? th::accent() : th::dim()) << res.afterfires << th::reset()
              << "  misfires=" << (res.misfires > 0 ? th::yellow() : th::dim()) << res.misfires << th::reset() << "\n";
    std::cout << "  " << th::dim() << "Physical SPL  :" << th::reset()
              << " RMS " << th::bold() << std::setprecision(1) << toDb(res.rmsPa) << " dB" << th::reset()
              << ", Peak " << th::accent() << toDb(res.peakPa) << " dB" << th::reset()
              << "  " << th::splMeter(toDb(res.rmsPa), 14)
              << th::dim() << " @ " << opt.micName << th::reset() << "\n";
    std::cout << "  " << th::dim() << "Source shares :" << th::reset()
              << " exhaust " << th::accent() << res.exhaustShareDb << " dB" << th::reset()
              << " · intake " << th::cyan() << res.intakeShareDb << " dB" << th::reset()
              << " · engine/mech " << th::magenta() << res.bodyShareDb << " dB" << th::reset() << "\n";

    if (doAnalyze) {
        double orderRpm = analyzeRpm > 0 ? analyzeRpm : (sc.name == "idle" ? res.avgRpm : 0.0);
        double paScale = res.paToNormalized > 0 ? 1.0 / res.paToNormalized : 1.0;
        AcousticReport rep = analyzeSignal(res.audio, res.sampleRate, 2, paScale, orderRpm);
        std::cout << "\n" << formatReport(rep, cfg.numCylinders(), true);
    }
    if (doPlay) {
        return playBufferBlocking(res.audio, res.sampleRate);
    }
    return 0;
}

int cmdDyno(const std::vector<std::string>& args) {
    std::string preset, cfgPath, csvPath;
    std::vector<std::string> sets;
    double fromRpm = 0, toRpm = 0, stepRpm = 250, throttle = 1.0;
    uint64_t seed = 1;
    bool showChart = true;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "--from") fromRpm = parseDoubleArg(a, next());
        else if (a == "--to") toRpm = parseDoubleArg(a, next());
        else if (a == "--step") stepRpm = parseDoubleArg(a, next());
        else if (a == "--throttle") throttle = parseDoubleArg(a, next());
        else if (a == "--csv") csvPath = next();
        else if (a == "--seed") seed = parseU64Arg(a, next());
        else if (a == "--no-chart") showChart = false;
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { th::printError(err); return 1; }

    auto pts = runDynoSweep(cfg, fromRpm, toRpm, stepRpm, throttle, seed);
    std::ostringstream sub;
    sub << cfg.layoutName() << " · " << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6
        << " cc · " << std::setprecision(1) << cfg.compression << ":1 · "
        << std::setprecision(0) << throttle * 100 << "% WOT";
    std::cout << th::banner(cfg.name + " Dyno Sweep", sub.str()) << "\n";

    DynoPoint maxT, maxP;
    for (auto& p : pts) {
        if (p.torqueNm > maxT.torqueNm) maxT = p;
        if (p.powerKw > maxP.powerKw) maxP = p;
    }

    if (showChart && pts.size() >= 2) {
        std::cout << th::dynoChart(pts, 64, 13) << "\n";
    }

    std::cout << th::dim()
              << "    RPM   Torque(Nm)  Power(kW)  Power(hp)  BMEP(bar)  IMEP(bar)  PeakP(bar)   VE(%)  Spark  Lambda"
              << th::reset() << "\n";
    std::cout << "  " << th::hrule(98) << "\n";

    std::ofstream csv;
    if (!csvPath.empty()) {
        csv.open(csvPath);
        csv << "rpm,torque_nm,power_kw,power_hp,bmep_bar,imep_bar,peak_p_bar,ve_pct,spark_deg,lambda\n";
    }
    for (auto& p : pts) {
        double hp = p.powerKw * 1.34102209;
        bool isPeakT = std::fabs(p.rpm - maxT.rpm) < 1e-3;
        bool isPeakP = std::fabs(p.rpm - maxP.rpm) < 1e-3;
        std::cout << th::dim() << std::setw(7) << std::fixed << std::setprecision(0) << p.rpm << th::reset()
                  << (isPeakT ? th::bold() : "") << (isPeakT ? th::accent() : "")
                  << std::setw(12) << std::setprecision(1) << p.torqueNm << th::reset()
                  << std::setw(11) << p.powerKw
                  << (isPeakP ? th::bold() : "") << (isPeakP ? th::cyan() : "")
                  << std::setw(11) << hp << th::reset()
                  << std::setw(11) << std::setprecision(2) << p.bmepBar
                  << std::setw(11) << p.imepBar
                  << std::setw(12) << p.peakPBar
                  << (p.vePct >= 100.0 ? th::green() : "") << std::setw(8) << std::setprecision(1) << p.vePct << th::reset()
                  << std::setw(7) << p.sparkDeg
                  << std::setw(8) << std::setprecision(2) << p.lambda << "\n";
        if (csv.is_open()) {
            csv << p.rpm << "," << p.torqueNm << "," << p.powerKw << "," << hp << ","
                << p.bmepBar << "," << p.imepBar << "," << p.peakPBar << ","
                << p.vePct << "," << p.sparkDeg << "," << p.lambda << "\n";
        }
    }
    std::cout << "\n  " << th::accent() << "● Peak Torque : " << th::bold() << th::bright()
              << std::setprecision(1) << maxT.torqueNm << " Nm" << th::reset()
              << th::dim() << " @ " << std::setprecision(0) << maxT.rpm << " rpm" << th::reset()
              << "     " << th::cyan() << "◆ Peak Power : " << th::bold() << th::bright()
              << std::setprecision(1) << maxP.powerKw << " kW (" << maxP.powerKw * 1.34102209 << " hp)" << th::reset()
              << th::dim() << " @ " << std::setprecision(0) << maxP.rpm << " rpm" << th::reset() << "\n";
    if (!csvPath.empty()) std::cout << "  " << th::badgeOk("Saved CSV: " + csvPath) << "\n";
    return 0;
}

int cmdAnalyze(const std::vector<std::string>& args) {
    std::string path;
    double rpm = 0, start = 0, dur = 0;
    int cyl = 0;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "--rpm") rpm = parseDoubleArg(a, next());
        else if (a == "--cyl") cyl = parseIntArg(a, next());
        else if (a == "--start") start = parseDoubleArg(a, next());
        else if (a == "--duration") dur = parseDoubleArg(a, next());
        else if (path.empty() && a[0] != '-') path = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    if (path.empty()) { th::printError("usage: soundsim analyze <file.wav> [--rpm R] [--cyl N]"); return 1; }
    WavData w; std::string err;
    if (!readWav(path, w, err)) { th::printError(err); return 1; }
    std::cout << th::banner("WAV Acoustic Analysis", path) << "\n";
    auto rep = analyzeSignal(w.samples, w.sampleRate, w.channels, 1.0, rpm, start, dur);
    std::cout << formatReport(rep, cyl, false);
    return 0;
}

int cmdPlay(const std::vector<std::string>& args) {
    std::string preset, cfgPath, micName = "exhaust";
    std::vector<std::string> sets;
    int outSr = 48000, os = 2;
    double gainDb = 0.0;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-m" || a == "--mic") micName = next();
        else if (a == "--sr") outSr = parseIntArg(a, next());
        else if (a == "--os") os = parseIntArg(a, next());
        else if (a == "--gain-db") gainDb = parseDoubleArg(a, next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, sets, cfg, err)) { th::printError(err); return 1; }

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

    for (int i = 0; i < (int)(0.3 * simRate); ++i) {
        eng.step();
        double L, R; mix.process(eng.sourceSignals(), L, R);
    }

    std::mutex mtx;
    double thrCmd = 0.0;
    double blipTimer = 0.0;
    bool ign = true, starter = false, clutchIn = false;
    int gear = 0;
    bool micDirty = false;
    double gain = (1.0 / 90.0) * std::pow(10.0, gainDb / 20.0);
    double curGainDb = gainDb;
    Telemetry snap = eng.telemetry();

    LiveAudioOut out;
    if (!out.start(outSr, 512, [&](float* dst, int frames) {
        std::lock_guard<std::mutex> lk(mtx);
        if (micDirty) {
            makeMic(mics[micIdx], eng, mic);
            mix.configure(eng.sources(), mic, simRate);
            micDirty = false;
        }
        double effectiveThr = thrCmd;
        if (blipTimer > 0.0) {
            effectiveThr = std::max(effectiveThr, 0.78);
            blipTimer = std::max(0.0, blipTimer - (double)frames / (double)outSr);
        }
        eng.setThrottle(effectiveThr);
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
                oL = std::tanh(dcL.process(oL) * gain);
                oR = std::tanh(dcR.process(oR) * gain);
                dst[written * 2] = (float)oL;
                dst[written * 2 + 1] = (float)oR;
                ++written;
            }
        }
        snap = eng.telemetry();
    }, err)) {
        th::printError(err);
        return 1;
    }

    TermRaw raw;
    CursorGuard cg;
    gStop.store(false);

    std::ostringstream sub;
    sub << cfg.layoutName() << " · " << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6
        << " cc · redline " << cfg.redlineRpm << " rpm";
    std::cout << th::banner("LIVE COCKPIT · " + cfg.name, sub.str());

    const bool isTty = isatty(STDOUT_FILENO) != 0;
    const int kPanelLines = 7;
    bool drawnOnce = false;

    while (!gStop.load()) {
        char buf[16];
        ssize_t nr = read(STDIN_FILENO, buf, sizeof(buf));
        if (nr > 0) {
            std::lock_guard<std::mutex> lk(mtx);
            for (ssize_t k = 0; k < nr; ++k) {
                char ch = buf[k];
                if (ch == 27 && k + 2 < nr && buf[k + 1] == '[') {
                    char code = buf[k + 2];
                    if (code == 'A') thrCmd = clampd(thrCmd + 0.05, 0, 1);      // Up arrow
                    else if (code == 'B') thrCmd = clampd(thrCmd - 0.05, 0, 1); // Down arrow
                    else if (code == 'C') gear = std::min(gear + 1, eng.numGears()); // Right arrow
                    else if (code == 'D') gear = std::max(gear - 1, 0);              // Left arrow
                    k += 2;
                    continue;
                }
                if (ch == 'q' || ch == 3) { gStop.store(true); break; }
                else if (ch == 'w' || ch == 'W') thrCmd = clampd(thrCmd + 0.05, 0, 1);
                else if (ch == 's' || ch == 'S') thrCmd = clampd(thrCmd - 0.05, 0, 1);
                else if (ch == 'r' || ch == 'R') blipTimer = 0.25;
                else if (ch == ' ') { thrCmd = 0.0; blipTimer = 0.0; }
                else if (ch >= '0' && ch <= '9') thrCmd = (double)(ch - '0') / 9.0;
                else if (ch == 'e' || ch == 'E') gear = std::min(gear + 1, eng.numGears());
                else if (ch == 'd' || ch == 'D') gear = std::max(gear - 1, 0);
                else if (ch == 'c' || ch == 'C') clutchIn = !clutchIn;
                else if (ch == 'i' || ch == 'I') ign = !ign;
                else if (ch == 'k' || ch == 'K') starter = !starter;
                else if (ch == 'm' || ch == 'M') { micIdx = (micIdx + 1) % mics.size(); micDirty = true; }
                else if (ch == '+' || ch == '=') { curGainDb = clampd(curGainDb + 2.0, -24.0, 24.0); gain = (1.0 / 90.0) * std::pow(10.0, curGainDb / 20.0); }
                else if (ch == '-' || ch == '_') { curGainDb = clampd(curGainDb - 2.0, -24.0, 24.0); gain = (1.0 / 90.0) * std::pow(10.0, curGainDb / 20.0); }
            }
        }

        Telemetry t;
        std::string curMic;
        double curThr, dispGain;
        bool curIgn, curCl, curSt;
        {
            std::lock_guard<std::mutex> lk(mtx);
            t = snap; curMic = mics[micIdx]; curThr = t.throttle; curIgn = ign; curCl = clutchIn; curSt = starter; dispGain = curGainDb;
        }

        if (isTty && drawnOnce) std::cout << "\x1b[" << kPanelLines << "A";
        drawnOnce = true;

        std::string gearStr = t.gear == 0 ? "N" : std::to_string(t.gear);
        const char* rpmCol = t.limiter ? th::red() : (t.rpm > cfg.redlineRpm * 0.85 ? th::yellow() : th::bright());

        std::cout << "  " << th::dim() << "TACH " << th::reset()
                  << th::tachBar(t.rpm, cfg.redlineRpm, cfg.limiterRpm, 40) << "  "
                  << th::bold() << rpmCol << std::setw(5) << std::fixed << std::setprecision(0) << t.rpm
                  << " rpm" << th::reset()
                  << (t.limiter ? (std::string(" ") + th::badgeErr("LIMITER")) : "           ") << "\x1b[K\n";

        std::cout << "  " << th::dim() << "THR  " << th::reset()
                  << th::bar(curThr, 22, th::cyan()) << " "
                  << th::cyan() << std::setw(3) << std::setprecision(0) << curThr * 100.0 << "%" << th::reset()
                  << "    " << th::dim() << "GEAR " << th::reset()
                  << th::bold() << th::accent() << "[" << gearStr << "]" << th::reset()
                  << (curCl ? (std::string(" ") + th::yellow() + "CLUTCH" + th::reset()) : "       ")
                  << "  " << th::dim() << "SPD " << th::reset()
                  << th::bright() << std::setw(5) << std::setprecision(1) << t.speedKmh << " km/h" << th::reset() << "\x1b[K\n";

        std::cout << "  " << th::dim() << "TRQ  " << th::reset()
                  << th::accent() << std::setw(6) << std::setprecision(1) << t.torque << " Nm" << th::reset()
                  << "   " << th::dim() << "PWR " << th::reset()
                  << th::cyan() << std::setw(6) << std::setprecision(1) << std::max(0.0, t.powerKw * 1.34102209) << " hp" << th::reset()
                  << "   " << th::dim() << "MAP " << th::reset()
                  << std::setw(5) << std::setprecision(1) << t.map / 1000.0 << " kPa"
                  << "   " << th::dim() << "SPK " << th::reset()
                  << std::setw(4) << std::setprecision(1) << t.spark << "°"
                  << "   " << th::dim() << "λ " << th::reset()
                  << std::setprecision(2) << t.lambda << "\x1b[K\n";

        std::cout << "  " << th::dim() << "MIC  " << th::reset()
                  << th::yellow() << std::left << std::setw(8) << curMic << std::right << th::reset()
                  << "  " << th::dim() << "GAIN " << th::reset()
                  << std::showpos << std::setprecision(0) << std::setw(3) << dispGain << std::noshowpos << " dB"
                  << "   " << th::dim() << "IGN " << th::reset()
                  << (curIgn ? th::badgeOk("ON ") : th::badgeErr("OFF"))
                  << "  " << (curSt ? th::badgeWarn("CRANK") : "       ")
                  << "  " << th::dim() << "POPS " << th::reset()
                  << (t.afterfires > 0 ? th::accent() : th::dim()) << t.afterfires << th::reset() << "\x1b[K\n";

        std::cout << "  " << th::hrule(76) << "\x1b[K\n";
        std::cout << "  " << th::dim() << "[w/s/↑↓]" << th::reset() << " thr  "
                  << th::dim() << "[r]" << th::reset() << " blip  "
                  << th::dim() << "[space]" << th::reset() << " 0%  "
                  << th::dim() << "[0-9]" << th::reset() << " %  "
                  << th::dim() << "[e/d/←→]" << th::reset() << " gear  "
                  << th::dim() << "[c]" << th::reset() << " clutch\x1b[K\n";
        std::cout << "  " << th::dim() << "[i]" << th::reset() << " ign  "
                  << th::dim() << "[k]" << th::reset() << " starter  "
                  << th::dim() << "[m]" << th::reset() << " mic  "
                  << th::dim() << "[+/-]" << th::reset() << " vol  "
                  << th::dim() << "[q]" << th::reset() << " quit\x1b[K\n" << std::flush;

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    out.stop();
    std::cout << "\n";
    return 0;
}

int cmdSelftest() {
    std::cout << th::banner("Physics & Acoustics Selftest",
                            "testing all " + std::to_string(presets().size()) + " presets") << "\n";
    std::cout << th::dim()
              << "  " << std::left << std::setw(12) << "PRESET" << std::setw(14) << "LAYOUT"
              << std::setw(6) << "NET" << std::setw(9) << "PEAK NM" << std::setw(8) << "PEAK HP"
              << std::setw(12) << "IDLE(TGT)" << std::setw(9) << "HOLDSPL" << std::setw(9) << "EXH/INT"
              << std::setw(11) << "FIREORD" << "STATUS" << th::reset() << "\n";
    std::cout << "  " << th::hrule(98) << "\n";

    int failures = 0;
    for (auto& c : presets()) {
        EngineSim check(c, 96000.0, 1, false);
        bool netOk = check.networkError().empty();

        auto dynoPts = runDynoSweep(c, c.redlineRpm * 0.55, c.redlineRpm * 0.90,
                                    std::max(500.0, c.redlineRpm * 0.17), 1.0, 1);
        double maxNm = 0, maxHp = 0;
        for (auto& p : dynoPts) { maxNm = std::max(maxNm, p.torqueNm); maxHp = std::max(maxHp, p.powerKw * 1.34102209); }

        Scenario scIdle;
        scIdle.name = "idle"; scIdle.duration = 1.5; scIdle.preroll = 2.0;
        scIdle.tracks["thr"] = {{0, 0.0, false}};
        RenderOptions ro;
        ro.micName = "exhaust"; ro.outSampleRate = 48000; ro.oversample = 2; ro.progress = false;
        RenderResult ri = renderScenario(c, scIdle, ro);
        bool idleOk = ri.error.empty() && ri.minRpm > 250.0 && std::fabs(ri.avgRpm - c.idleRpm) <= 0.25 * c.idleRpm;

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

        std::cout << "  " << th::bold() << (c.isBike() ? th::yellow() : th::cyan())
                  << std::left << std::setw(12) << c.name << th::reset()
                  << std::setw(14) << c.layoutName()
                  << (netOk ? th::green() : th::red()) << std::setw(6) << (netOk ? "OK" : "ERR") << th::reset()
                  << std::setw(9) << std::fixed << std::setprecision(1) << maxNm
                  << std::setw(8) << maxHp
                  << (idleOk ? "" : th::red()) << std::setw(12) << idleInfo.str() << th::reset()
                  << std::setw(9) << toDb(rr.rmsPa)
                  << th::dim() << std::setw(9) << shareInfo.str() << th::reset()
                  << std::setw(11) << fireInfo.str()
                  << (ok ? th::badgeOk("PASS") : th::badgeErr("FAIL")) << "\n";
        if (!netOk) std::cout << "    " << th::red() << "network error: " << check.networkError() << th::reset() << "\n";
        if (!idleOk) std::cout << "    " << th::red() << "idle error   : min=" << ri.minRpm << " avg=" << ri.avgRpm << " max=" << ri.maxRpm << " target=" << c.idleRpm << th::reset() << "\n";
        if (!rr.error.empty()) std::cout << "    " << th::red() << "render error : " << rr.error << th::reset() << "\n";
    }
    std::cout << "\n  " << (failures == 0
        ? th::badgeOk("ALL " + std::to_string(presets().size()) + " PRESETS PASSED")
        : th::badgeErr(std::to_string(failures) + " FAILED")) << "\n";
    return failures == 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSigInt);

    ColorMode cm = ColorMode::Auto;
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--color") cm = ColorMode::Always;
        else if (a == "--no-color") cm = ColorMode::Never;
        else positional.push_back(a);
    }
    th::init(cm);

    if (positional.empty()) { printUsage(); return 0; }
    std::string cmd = positional[0];
    std::vector<std::string> subArgs(positional.begin() + 1, positional.end());

    try {
        if (cmd == "-h" || cmd == "--help" || cmd == "help") { printUsage(); return 0; }
        if (cmd == "presets" || cmd == "list") return cmdPresets();
        if (cmd == "params") return cmdParams();
        if (cmd == "mics") return cmdMics();
        if (cmd == "scenarios") return cmdScenarios();
        if (cmd == "info") return cmdInfo(subArgs);
        if (cmd == "render") return cmdRender(subArgs);
        if (cmd == "dyno") return cmdDyno(subArgs);
        if (cmd == "analyze") return cmdAnalyze(subArgs);
        if (cmd == "play") return cmdPlay(subArgs);
        if (cmd == "selftest") return cmdSelftest();
        th::printError("unknown command '" + cmd + "'. Run `soundsim --help`.");
        return 1;
    } catch (const std::exception& ex) {
        th::printError(ex.what());
        return 1;
    }
}
