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

#include "analysis/analysis.hpp"
#include "analysis/identifier.hpp"
#include "app/scenario.hpp"
#include "app/simulator.hpp"
#include "cli/cockpit.hpp"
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
    std::cout << th::banner("soundsim", "Car and motorcycle engine sound simulator") << "\n";

    auto cmdRow = [](const char* cmd, const char* desc) {
        std::cout << "  " << th::bold() << th::cyan() << std::left << std::setw(34) << cmd << th::reset()
                  << desc << "\n";
    };
    auto optRow = [](const char* flag, const char* desc) {
        std::cout << "  " << th::yellow() << std::left << std::setw(28) << flag << th::reset()
                  << desc << "\n";
    };

    std::cout << th::section("Commands", 78) << "\n";
    cmdRow("play [preset] [options]",      "Drive or record live on macOS (A loops the demo)");
    cmdRow("presets",                      "List the built-in car and motorcycle engines");
    cmdRow("tunes",                        "List tuning options for each engine");
    cmdRow("info <preset> [cfg opts]",     "Inspect geometry, firing timeline & exhaust layout");
    cmdRow("render <preset> [options]",    "Simulate & render stereo 24-bit WAV (+ --analyze / --play)");
    cmdRow("dyno <preset> [options]",      "Run headless dyno sweep with terminal Torque/HP plot");
    cmdRow("compare <A> <B> [options]",    "Side-by-side dyno, idle & acoustic comparison (supports A+tune)");
    cmdRow("dump <preset> [-o file.cfg]",  "Export preset (+ --tune / --set) to a reusable .cfg file");
    cmdRow("params",                       "List the settings you can change with --set");
    cmdRow("mics / scenarios",             "List stereo microphone positions or built-in driving scenarios");
    cmdRow("identify <audio> --car|--bike","Find the closest built-in engines to a recording");
    cmdRow("analyze <file> [options]",     "Analyze spectrum, bands, and engine orders of an audio file");
    cmdRow("selftest",                     "Verify physics, idle stability & acoustics across all presets");

    std::cout << "\n" << th::section("Engine Options", 78) << "\n";
    optRow("-t, --tune <profile>",     "stock, sport, straight, track, crackle, quiet, turbo, supercharged");
    optRow("-c, --config <file>",      "Load key=value engine config file (supports `base = <preset>`)");
    optRow("--set <key=value>",        "Change one setting after applying the tune (repeatable)");
    optRow("--color / --no-color",     "Force ANSI colors on or off (auto-detects TTY)");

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
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim play                                   " << th::dim() << "# start with the V8 on macOS" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim play street765 -t sport                " << th::dim() << "# Triumph Street Triple 765 RS live" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render i4 -s rev -o rev.wav            " << th::dim() << "# save a few throttle blips" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render classic350 -s overrun -m engine --play\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim render gt650 -t straight -s rev --analyze --play\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim compare speed400 duke390               " << th::dim() << "# compare 400cc singles side-by-side" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim identify clip.wav --bike               " << th::dim() << "# blind engine guess + confidence" << th::reset() << "\n";
    std::cout << "  " << th::dim() << "$ " << th::reset() << "soundsim dyno street765 --step 500\n";
}

// Split optional "preset+tune" shorthand into (preset, inlineTune).
void splitPresetTune(const std::string& spec, std::string& presetOut, std::string& inlineTuneOut) {
    auto plus = spec.find('+');
    if (plus != std::string::npos) {
        presetOut = spec.substr(0, plus);
        inlineTuneOut = spec.substr(plus + 1);
    } else {
        presetOut = spec;
        inlineTuneOut.clear();
    }
}

bool loadEngine(const std::string& presetOrEmpty, const std::string& cfgPath,
                const std::string& tuneNameIn, const std::vector<std::string>& sets,
                EngineConfig& cfg, std::string& err, std::string* resolvedTune = nullptr) {
    bool loaded = false;
    std::string presetName, inlineTune;
    splitPresetTune(presetOrEmpty, presetName, inlineTune);
    std::string tuneName = !tuneNameIn.empty() ? tuneNameIn : inlineTune;

    if (!presetName.empty()) {
        if (!getPreset(presetName, cfg)) {
            err = "unknown preset '" + presetName + "' (see `soundsim presets`)";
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
    if (!tuneName.empty()) {
        if (!applyTune(cfg, tuneName, err)) return false;
    }
    if (resolvedTune) *resolvedTune = tuneName.empty() ? "stock" : tuneName;
    for (auto& kv : sets) {
        auto eq = kv.find('=');
        if (eq == std::string::npos) { err = "--set expects key=value, got: " + kv; return false; }
        if (!setParam(cfg, kv.substr(0, eq), kv.substr(eq + 1), err)) return false;
    }
    err = finalizeConfig(cfg);
    return err.empty();
}

int cmdTunes() {
    std::cout << th::banner("Tuning Profiles", "one-word builds via -t / --tune <name> (or <preset>+<tune>)") << "\n";
    for (auto& t : tuneList()) {
        std::cout << "  " << th::bold() << th::accent() << std::left << std::setw(15) << t.first << th::reset()
                  << t.second << "\n";
    }
    std::cout << "\n  " << th::dim() << "Tip: " << th::reset()
              << "combine with granular " << th::cyan() << "--set key=value" << th::reset()
              << " overrides, export with " << th::cyan() << "soundsim dump v8 -t track" << th::reset()
              << ", or cycle live in " << th::cyan() << "soundsim play" << th::reset() << " with " << th::bold() << "T" << th::reset() << ".\n";
    return 0;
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

    std::cout << th::section("Aliases", 78) << "\n";
    for (const auto& c : presets()) {
        const auto& aliases = presetAliases(c.name);
        if (aliases.empty()) continue;
        std::cout << "  " << std::left << std::setw(13) << c.name << th::dim();
        for (const auto& alias : aliases) std::cout << " " << alias;
        std::cout << th::reset() << "\n";
    }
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
        if (p == "boost") return "Forced Induction (Turbo / Supercharger)";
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
    std::string preset, cfgPath, tuneName;
    std::vector<std::string> sets;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "-t" || a == "--tune") tuneName = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err, resolvedTune;
    if (!loadEngine(preset, cfgPath, tuneName, sets, cfg, err, &resolvedTune)) { th::printError(err); return 1; }

    std::ostringstream sub;
    sub << cfg.layoutName() << " · " << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6
        << " cc · " << std::setprecision(1) << cfg.compression << ":1";
    if (resolvedTune != "stock") sub << " · tune=" << resolvedTune;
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

    std::cout << "\n" << th::section(std::to_string((int)std::lround(cfg.cycleDegrees())) + "° Firing Cycle", 78) << "\n";
    std::cout << th::firingTimeline(cfg, 64);
    return 0;
}

int cmdRender(const std::vector<std::string>& args) {
    std::string preset, cfgPath, tuneName, outPath, scenarioName = "rev", script;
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
        else if (a == "-t" || a == "--tune") tuneName = next();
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

    EngineConfig cfg; std::string err, resolvedTune;
    if (!loadEngine(preset, cfgPath, tuneName, sets, cfg, err, &resolvedTune)) { th::printError(err); return 1; }

    Scenario sc;
    if (!script.empty()) {
        sc.name = "script"; sc.duration = 8.0; sc.preroll = 1.0;
        if (!parseScript(script, sc, err)) { th::printError(err); return 1; }
    } else {
        if (!buildScenario(scenarioName, cfg, sc, err)) { th::printError(err); return 1; }
    }
    if (durOverride > 0) sc.duration = durOverride;
    if (prerollOverride >= 0) sc.preroll = prerollOverride;
    if (outPath.empty()) {
        outPath = cfg.name + (resolvedTune != "stock" ? ("_" + resolvedTune) : "") + "_" + sc.name + ".wav";
    }

    std::cout << th::bold() << th::accent() << "◈ " << th::bright() << cfg.name << th::reset();
    if (resolvedTune != "stock") std::cout << " " << th::accent() << "[" << resolvedTune << "]" << th::reset();
    std::cout << th::dim() << " (" << cfg.layoutName() << ", "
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
    std::string preset, cfgPath, tuneName, csvPath;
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
        else if (a == "-t" || a == "--tune") tuneName = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err, resolvedTune;
    if (!loadEngine(preset, cfgPath, tuneName, sets, cfg, err, &resolvedTune)) { th::printError(err); return 1; }

    auto pts = runDynoSweep(cfg, fromRpm, toRpm, stepRpm, throttle, seed);
    std::ostringstream sub;
    sub << cfg.layoutName() << " · " << std::fixed << std::setprecision(0) << cfg.displacement() * 1e6
        << " cc · " << std::setprecision(1) << cfg.compression << ":1 · "
        << std::setprecision(0) << throttle * 100 << "% WOT";
    if (resolvedTune != "stock") sub << " · tune=" << resolvedTune;
    std::cout << th::banner(cfg.name + " Dyno Sweep", sub.str()) << "\n";

    DynoPoint maxT, maxP;
    for (auto& p : pts) {
        if (p.torqueNm > maxT.torqueNm) maxT = p;
        if (p.powerKw > maxP.powerKw) maxP = p;
    }

    if (showChart && pts.size() >= 2) {
        std::cout << th::dynoChart(pts, 64, 13) << "\n";
    }

    const bool hasBoost = cfg.boost.enabled();
    std::cout << th::dim()
              << "    RPM   Torque(Nm)  Power(kW)  Power(hp)  BMEP(bar)  IMEP(bar)  PeakP(bar)   VE(%)  Spark  Lambda"
              << (hasBoost ? "  Boost" : "") << th::reset() << "\n";
    std::cout << "  " << th::hrule(hasBoost ? 105 : 98) << "\n";

    std::ofstream csv;
    if (!csvPath.empty()) {
        csv.open(csvPath);
        csv << "rpm,torque_nm,power_kw,power_hp,bmep_bar,imep_bar,peak_p_bar,ve_pct,spark_deg,lambda,boost_bar\n";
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
                  << std::setw(8) << std::setprecision(2) << p.lambda;
        if (hasBoost) std::cout << th::cyan() << std::setw(7) << std::setprecision(2) << p.boostBar << th::reset();
        std::cout << "\n";
        if (csv.is_open()) {
            csv << p.rpm << "," << p.torqueNm << "," << p.powerKw << "," << hp << ","
                << p.bmepBar << "," << p.imepBar << "," << p.peakPBar << ","
                << p.vePct << "," << p.sparkDeg << "," << p.lambda << "," << p.boostBar << "\n";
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
    if (path.empty()) { th::printError("usage: soundsim analyze <audio-file> [--rpm R] [--cyl N]"); return 1; }
    WavData w; std::string err;
    if (!readAudioFile(path, w, err)) { th::printError(err); return 1; }
    std::cout << th::banner("Audio Acoustic Analysis", path) << "\n";
    auto rep = analyzeSignal(w.samples, w.sampleRate, w.channels, 1.0, rpm, start, dur);
    std::cout << formatReport(rep, cyl, false);
    return 0;
}

int cmdIdentify(const std::vector<std::string>& args) {
    std::string path;
    IdentifyOptions opt;
    opt.category.clear();
    bool asJson = false;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "--car") opt.category = "car";
        else if (a == "--bike" || a == "--motorcycle") opt.category = "bike";
        else if (a == "--type" || a == "-t" || a == "--category") {
            std::string v = next();
            if (v == "motorcycle") v = "bike";
            opt.category = v;
        }
        else if (a == "--top") opt.topN = parseIntArg(a, next());
        else if (a == "--start") opt.sliceStartSec = parseDoubleArg(a, next());
        else if (a == "--duration" || a == "-d") opt.sliceDurSec = parseDoubleArg(a, next());
        else if (a == "--json") asJson = true;
        else if (path.empty() && a[0] != '-') path = a;
        else if (opt.category.empty() && (a == "car" || a == "bike" || a == "motorcycle")) {
            opt.category = (a == "motorcycle") ? "bike" : a;
        } else {
            throw std::runtime_error("unknown option: " + a);
        }
    }
    if (path.empty()) {
        th::printError("usage: soundsim identify <audio-file> --car|--bike [--top N] [--start S] [--duration D] [--json]");
        return 1;
    }
    if (opt.category != "car" && opt.category != "bike") {
        th::printError("specify vehicle category: --car or --bike (or --type car|bike)");
        return 1;
    }
    WavData w; std::string err;
    if (!readAudioFile(path, w, err)) { th::printError(err); return 1; }
    IdentifyResult res = identifyEngine(w.samples, w.sampleRate, w.channels, opt);
    if (!res.error.empty()) { th::printError(res.error); return 1; }
    if (asJson) std::cout << formatIdentifyJson(res, opt.topN);
    else std::cout << formatIdentifyReport(res, opt.topN);
    return 0;
}

int cmdDump(const std::vector<std::string>& args) {
    std::string preset, cfgPath, tuneName, outPath;
    std::vector<std::string> sets;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-o" || a == "--out") outPath = next();
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "-t" || a == "--tune") tuneName = next();
        else if (a == "--set") sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    EngineConfig cfg; std::string err;
    if (!loadEngine(preset, cfgPath, tuneName, sets, cfg, err)) { th::printError(err); return 1; }
    std::string text = exportConfig(cfg);
    if (outPath.empty()) {
        std::cout << text;
    } else {
        std::ofstream f(outPath);
        if (!f) { th::printError("cannot write config file: " + outPath); return 1; }
        f << text;
        std::cout << "  " << th::badgeOk("Exported " + cfg.name + " to " + outPath) << "\n";
    }
    return 0;
}

int cmdCompare(const std::vector<std::string>& args) {
    std::string pA, pB, micName = "exhaust";
    double holdRpmOverride = 0;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-m" || a == "--mic") micName = next();
        else if (a == "--rpm") holdRpmOverride = parseDoubleArg(a, next());
        else if (pA.empty() && a[0] != '-') pA = a;
        else if (pB.empty() && a[0] != '-') pB = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    if (pA.empty() || pB.empty()) {
        th::printError("usage: soundsim compare <presetA[+tune]> <presetB[+tune]> [-m mic] [--rpm R]");
        return 1;
    }
    auto loadOne = [](const std::string& spec, EngineConfig& out, std::string& label) {
        std::string err, baseName, inlineTune;
        splitPresetTune(spec, baseName, inlineTune);
        if (baseName.size() > 4 && baseName.substr(baseName.size() - 4) == ".cfg") {
            if (!loadConfigFile(baseName, out, err)) throw std::runtime_error(err);
        } else if (!getPreset(baseName, out)) {
            throw std::runtime_error("unknown preset '" + baseName + "'");
        }
        if (!inlineTune.empty()) {
            if (!applyTune(out, inlineTune, err)) throw std::runtime_error(err);
            label = out.name + "+" + inlineTune;
        } else {
            label = out.name;
        }
        err = finalizeConfig(out);
        if (!err.empty()) throw std::runtime_error(err);
    };

    EngineConfig cA, cB;
    std::string lblA, lblB;
    loadOne(pA, cA, lblA);
    loadOne(pB, cB, lblB);

    struct Metrics {
        double maxNm = 0, nmRpm = 0, maxHp = 0, hpRpm = 0, maxBmep = 0, maxBoost = 0;
        double idleAvg = 0, holdRpm = 0, holdSpl = 0, domHz = 0, centroidHz = 0;
        double exhShare = 0, intShare = 0, bodyShare = 0;
        std::string topOrders;
    };
    auto eval = [&](const EngineConfig& c) {
        Metrics m;
        auto pts = runDynoSweep(c, c.redlineRpm * 0.25, c.redlineRpm, std::max(400.0, c.redlineRpm * 0.12), 1.0, 1);
        for (auto& p : pts) {
            double hp = p.powerKw * 1.34102209;
            if (p.torqueNm > m.maxNm) { m.maxNm = p.torqueNm; m.nmRpm = p.rpm; }
            if (hp > m.maxHp) { m.maxHp = hp; m.hpRpm = p.rpm; }
            m.maxBmep = std::max(m.maxBmep, p.bmepBar);
            m.maxBoost = std::max(m.maxBoost, p.boostBar);
        }
        RenderOptions ro; ro.micName = micName; ro.progress = false;
        Scenario si; si.name = "idle"; si.duration = 1.5; si.preroll = 1.8; si.tracks["thr"] = {{0, 0, false}};
        m.idleAvg = renderScenario(c, si, ro).avgRpm;

        m.holdRpm = holdRpmOverride > 0 ? holdRpmOverride : std::max(1800.0, std::round(c.redlineRpm * 0.45 / 100.0) * 100.0);
        Scenario sh; sh.name = "hold"; sh.duration = 2.0; sh.preroll = 0.8; sh.mode = LoadMode::Dyno;
        sh.prerollDynoRpm = m.holdRpm; sh.tracks["rpm"] = {{0, m.holdRpm, false}}; sh.tracks["thr"] = {{0, 0.55, false}};
        auto rh = renderScenario(c, sh, ro);
        double paScale = rh.paToNormalized > 0 ? 1.0 / rh.paToNormalized : 1.0;
        auto rep = analyzeSignal(rh.audio, rh.sampleRate, 2, paScale, m.holdRpm);
        m.holdSpl = rep.rmsSplDb; m.domHz = rep.dominantHz; m.centroidHz = rep.spectralCentroidHz;
        m.exhShare = rh.exhaustShareDb; m.intShare = rh.intakeShareDb; m.bodyShare = rh.bodyShareDb;
        auto ords = rep.orders;
        std::sort(ords.begin(), ords.end(), [](auto& a, auto& b) { return a.ampDb > b.ampDb; });
        std::ostringstream os;
        for (size_t k = 0; k < std::min<size_t>(3, ords.size()); ++k) {
            if (k) os << ", ";
            os << std::fixed << std::setprecision(1) << ords[k].order << " (" << std::setprecision(0) << ords[k].ampDb << " dB)";
        }
        m.topOrders = os.str();
        return m;
    };

    Metrics mA = eval(cA), mB = eval(cB);
    std::cout << th::banner("Engine Comparison · " + lblA + " vs " + lblB, "mic=" + micName) << "\n";
    auto row = [&](const std::string& label, const std::string& vA, const std::string& vB) {
        std::cout << "  " << th::dim() << std::left << std::setw(22) << label << th::reset()
                  << th::cyan() << std::setw(38) << vA << th::reset()
                  << th::accent() << vB << th::reset() << "\n";
    };
    auto fmt = [](double v, int prec, const std::string& suf = "") {
        std::ostringstream o; o << std::fixed << std::setprecision(prec) << v << suf; return o.str();
    };
    auto fiStr = [](const EngineConfig& c) {
        std::ostringstream o; auto iv = firingIntervals(c);
        for (size_t i = 0; i < iv.size(); ++i) o << (i ? "-" : "") << (int)std::lround(iv[i]);
        o << "°"; return o.str();
    };
    auto aspStr = [](const EngineConfig& c, double b) {
        if (!c.boost.enabled()) return std::string("Naturally aspirated");
        std::ostringstream o; o << (c.boost.isTurbo() ? "Turbo" : "Supercharged") << " (+" << std::fixed << std::setprecision(2) << b << " bar)";
        return o.str();
    };

    std::cout << "  " << th::dim() << std::left << std::setw(22) << "METRIC"
              << th::bold() << th::cyan() << std::setw(38) << lblA
              << th::accent() << lblB << th::reset() << "\n";
    std::cout << "  " << th::hrule(92) << "\n";
    row("Layout",           cA.layoutName() + " (" + cA.category + ")", cB.layoutName() + " (" + cB.category + ")");
    row("Displacement",     fmt(cA.displacement() * 1e6, 0, " cc"),     fmt(cB.displacement() * 1e6, 0, " cc"));
    row("Compression",      fmt(cA.compression, 1, ":1"),               fmt(cB.compression, 1, ":1"));
    row("Aspiration",       aspStr(cA, mA.maxBoost),                    aspStr(cB, mB.maxBoost));
    row("Firing intervals", fiStr(cA),                                  fiStr(cB));
    row("Peak Torque",      fmt(mA.maxNm, 1, " Nm @ ") + fmt(mA.nmRpm, 0, " rpm"), fmt(mB.maxNm, 1, " Nm @ ") + fmt(mB.nmRpm, 0, " rpm"));
    row("Peak Power",       fmt(mA.maxHp, 1, " hp @ ") + fmt(mA.hpRpm, 0, " rpm"), fmt(mB.maxHp, 1, " hp @ ") + fmt(mB.hpRpm, 0, " rpm"));
    row("Peak BMEP",        fmt(mA.maxBmep, 2, " bar"),                 fmt(mB.maxBmep, 2, " bar"));
    row("Idle (target)",    fmt(mA.idleAvg, 0, " (") + fmt(cA.idleRpm, 0, ") rpm"), fmt(mB.idleAvg, 0, " (") + fmt(cB.idleRpm, 0, ") rpm"));
    row("Hold SPL @ RPM",   fmt(mA.holdSpl, 1, " dB @ ") + fmt(mA.holdRpm, 0, " rpm"), fmt(mB.holdSpl, 1, " dB @ ") + fmt(mB.holdRpm, 0, " rpm"));
    row("Dom / Centroid",   fmt(mA.domHz, 0, " / ") + fmt(mA.centroidHz, 0, " Hz"), fmt(mB.domHz, 0, " / ") + fmt(mB.centroidHz, 0, " Hz"));
    row("Mix Exh/Int/Body", fmt(mA.exhShare, 0) + " / " + fmt(mA.intShare, 0) + " / " + fmt(mA.bodyShare, 0) + " dB",
                            fmt(mB.exhShare, 0) + " / " + fmt(mB.intShare, 0) + " / " + fmt(mB.bodyShare, 0) + " dB");
    row("Top Orders",       mA.topOrders,                               mB.topOrders);
    return 0;
}

int cmdPlay(const std::vector<std::string>& args) {
    std::string preset, cfgPath, tuneName;
    CockpitOptions opt;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::runtime_error("missing value for " + a);
            return args[++i];
        };
        if (a == "-m" || a == "--mic") opt.initialMic = next();
        else if (a == "-t" || a == "--tune") tuneName = next();
        else if (a == "--sr") opt.outSampleRate = parseIntArg(a, next());
        else if (a == "--os") opt.oversample = parseIntArg(a, next());
        else if (a == "--gain-db") opt.gainDb = parseDoubleArg(a, next());
        else if (a == "-c" || a == "--config") cfgPath = next();
        else if (a == "--set") opt.sets.push_back(next());
        else if (preset.empty() && a[0] != '-') preset = a;
        else throw std::runtime_error("unknown option: " + a);
    }
    if (preset.empty() && cfgPath.empty()) preset = "v8";

    std::string basePreset, inlineTune;
    splitPresetTune(preset, basePreset, inlineTune);
    std::string chosenTune = !tuneName.empty() ? tuneName : (inlineTune.empty() ? "stock" : inlineTune);

    // Load base config (without tune) so live T-cycling swaps tunes cleanly on top of base config.
    std::string err;
    if (!loadEngine(basePreset, cfgPath, "", opt.sets, opt.initialConfig, err)) {
        th::printError(err);
        return 1;
    }
    // Validate tune up front so typos fail cleanly before opening audio
    EngineConfig checkTune = opt.initialConfig;
    if (!applyTune(checkTune, chosenTune, err)) {
        th::printError(err);
        return 1;
    }
    opt.initialTune = chosenTune;
    opt.hasCustomConfig = !cfgPath.empty() || !opt.sets.empty();
    return runLiveCockpit(opt);
}

int cmdSelftest() {
    std::cout << th::banner("Physics & Acoustics Selftest",
                            "testing all " + std::to_string(presets().size()) + " presets") << "\n";
    std::cout << th::dim()
              << "  " << std::left << std::setw(12) << "PRESET" << std::setw(16) << "LAYOUT"
              << std::setw(6) << "NET" << std::setw(9) << "PEAK NM" << std::setw(8) << "PEAK HP"
              << std::setw(12) << "IDLE(TGT)" << std::setw(9) << "HOLDSPL" << std::setw(9) << "EXH/INT"
              << std::setw(13) << "FIRE Hz(dB)" << "STATUS" << th::reset() << "\n";
    std::cout << "  " << th::hrule(102) << "\n";

    int failures = 0;
    for (auto& c : presets()) {
        EngineSim check(c, 96000.0, 1, false);
        bool netOk = check.networkError().empty();

        auto dynoPts = runDynoSweep(c, c.redlineRpm * 0.55, c.redlineRpm * 0.90,
                                    std::max(500.0, c.redlineRpm * 0.17), 1.0, 1);
        double maxNm = 0, maxHp = 0, maxBoost = 0;
        for (auto& p : dynoPts) {
            maxNm = std::max(maxNm, p.torqueNm);
            maxHp = std::max(maxHp, p.powerKw * 1.34102209);
            maxBoost = std::max(maxBoost, p.boostBar);
        }
        bool boostOk = !c.boost.enabled() || maxBoost >= 0.45 * c.boost.maxBoostBar;

        Scenario scIdle;
        scIdle.name = "idle"; scIdle.duration = 1.5; scIdle.preroll = 2.0;
        scIdle.tracks["thr"] = {{0, 0.0, false}};
        RenderOptions ro;
        ro.micName = "exhaust"; ro.outSampleRate = 48000; ro.oversample = 2; ro.progress = false;
        RenderResult ri = renderScenario(c, scIdle, ro);
        const double idleTolerance = c.isBike() ? 0.25 : 0.05;
        bool idleOk = ri.error.empty() && ri.minRpm > 250.0
                   && std::fabs(ri.avgRpm - c.idleRpm) <= idleTolerance * c.idleRpm;

        Scenario sc;
        sc.name = "ordercheck"; sc.duration = 2.0; sc.preroll = 0.8; sc.mode = LoadMode::Dyno;
        double holdRpm = c.isBike() ? std::max(1800.0, c.redlineRpm * 0.45) : 3000.0;
        sc.prerollDynoRpm = holdRpm;
        sc.tracks["rpm"] = {{0, holdRpm, false}};
        sc.tracks["thr"] = {{0, 0.5, false}};

        RenderResult rr = renderScenario(c, sc, ro);
        double paScale = rr.paToNormalized > 0 ? 1.0 / rr.paToNormalized : 1.0;
        AcousticReport rep = analyzeSignal(rr.audio, rr.sampleRate, 2, paScale, holdRpm);

        const double firingOrd = c.firingOrder();
        double fireDb = -120;
        for (const auto& op : rep.orders) {
            if (std::fabs(op.order - firingOrd) < 0.01) fireDb = op.ampDb;
        }
        // Check a measured peak, since the order labels are calculated from the requested RPM.
        // At 48 kHz the nearest bin in the 16384-point spectrum is within 1.5 Hz.
        const double firingHz = holdRpm * firingOrd / 60.0;
        bool firingOk = c.isBike() || std::any_of(rep.topPeaks.begin(), rep.topPeaks.end(),
            [firingHz](const auto& peak) { return std::fabs(peak.first - firingHz) <= 1.5; });
        bool ok = netOk && idleOk && firingOk && boostOk && rr.error.empty() && rep.nanCount == 0
               && maxNm > 5.0 && rr.rmsPa > 0.05 && std::isfinite(rr.rmsPa);
        if (!ok) failures++;

        std::ostringstream fireInfo, shareInfo, idleInfo;
        fireInfo << std::fixed << std::setprecision(1) << firingHz << "(" << fireDb << ")";
        shareInfo << std::fixed << std::setprecision(0) << rr.exhaustShareDb << "/" << rr.intakeShareDb;
        idleInfo << std::fixed << std::setprecision(0) << ri.avgRpm << "(" << c.idleRpm << ")";

        std::cout << "  " << th::bold() << (c.isBike() ? th::yellow() : th::cyan())
                  << std::left << std::setw(12) << c.name << th::reset()
                  << std::setw(16) << c.layoutName()
                  << (netOk ? th::green() : th::red()) << std::setw(6) << (netOk ? "OK" : "ERR") << th::reset()
                  << std::setw(9) << std::fixed << std::setprecision(1) << maxNm
                  << std::setw(8) << maxHp
                  << (idleOk ? "" : th::red()) << std::setw(12) << idleInfo.str() << th::reset()
                  << std::setw(9) << toDb(rr.rmsPa)
                  << th::dim() << std::setw(9) << shareInfo.str() << th::reset()
                  << std::setw(13) << fireInfo.str()
                  << (ok ? th::badgeOk("PASS") : th::badgeErr("FAIL")) << "\n";
        if (!netOk) std::cout << "    " << th::red() << "network error: " << check.networkError() << th::reset() << "\n";
        if (!firingOk) std::cout << "    " << th::red() << "missing firing peak near " << firingHz << " Hz at " << holdRpm << " rpm" << th::reset() << "\n";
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
    flushDenormals();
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
        if (cmd == "tunes" || cmd == "tune") return cmdTunes();
        if (cmd == "params") return cmdParams();
        if (cmd == "mics") return cmdMics();
        if (cmd == "scenarios") return cmdScenarios();
        if (cmd == "info") return cmdInfo(subArgs);
        if (cmd == "render") return cmdRender(subArgs);
        if (cmd == "dyno") return cmdDyno(subArgs);
        if (cmd == "dump") return cmdDump(subArgs);
        if (cmd == "compare") return cmdCompare(subArgs);
        if (cmd == "identify" || cmd == "id" || cmd == "guess") return cmdIdentify(subArgs);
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
