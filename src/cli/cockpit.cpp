#include "cockpit.hpp"
#include "cli/theme.hpp"
#include "core/constants.hpp"
#include "core/dsp.hpp"
#include "io/audio_out.hpp"
#include "io/wav.hpp"
#include "sim/engine.hpp"
#include "sim/mixer.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <termios.h>
#include <unistd.h>

namespace ss {
namespace th = ss::theme;

namespace {

std::atomic<bool> gCockpitStop{false};
void onCockpitSignal(int) { gCockpitStop.store(true); }

void screenWrite(const std::string& s) {
    if (!s.empty()) {
        if (std::fwrite(s.data(), 1, s.size(), stdout) != s.size()) return;
        std::fflush(stdout);
    }
}

enum SpecialKey { KNone = 0, KUp = 1000, KDown, KLeft, KRight };

// Non-blocking keyboard input with Kitty key-release protocol + repeat fallback for older terminals.
// Concepts adapted from Meenic/firing-order (MIT License).
class CockpitConsole {
public:
    bool gas = false, braking = false, clutch = false;
    bool realKeys = false;
    bool active = false;

    double gasLevel() const { return gas ? (realKeys || repeating_ ? 1.0 : 0.42) : 0.0; }

    CockpitConsole() {
        if (!isatty(STDIN_FILENO) || !isatty(STDOUT_FILENO)) return;
        tcgetattr(STDIN_FILENO, &old_);
        termios t = old_;
        t.c_lflag &= (tcflag_t)~(ICANON | ECHO);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &t);
        active = true;
        // Enter alternate screen, hide cursor, clear, ask for Kitty key-up + focus events.
        screenWrite("\x1b[?1049h\x1b[?25l\x1b[2J\x1b[>11u\x1b[?1004h");
    }

    ~CockpitConsole() {
        if (!active) return;
        screenWrite("\x1b[?1004l\x1b[<u\x1b[0m\x1b[?25h\x1b[?1049l");
        tcsetattr(STDIN_FILENO, TCSANOW, &old_);
    }

    std::vector<int> poll() {
        std::vector<int> keys;
        if (!active) return keys;
        char b[256];
        ssize_t n;
        while ((n = read(STDIN_FILENO, b, sizeof b)) > 0) in_.append(b, (size_t)n);
        const auto now = Clock::now();
        size_t i = 0;
        while (i < in_.size()) {
            const unsigned char c = (unsigned char)in_[i];
            if (c != 27) {
                press(c, 1, now, keys);
                ++i;
                continue;
            }
            if (i + 1 >= in_.size()) { ++i; continue; }
            if (in_[i + 1] != '[' && in_[i + 1] != 'O') { i += 2; continue; }
            size_t e = i + 2;
            while (e < in_.size() && !(in_[e] >= '@' && in_[e] <= '~')) ++e;
            if (e >= in_.size()) break; // wait for remainder of escape sequence
            sequence(in_.substr(i + 2, e - i - 2), in_[e], now, keys);
            i = e + 1;
        }
        in_.erase(0, i);
        if (!realKeys) {
            if (now > gasUntil_) { gas = false; repeating_ = false; }
            if (now > brakeUntil_) braking = false;
            if (now > clutchUntil_) clutch = false;
        }
        return keys;
    }

private:
    using Clock = std::chrono::steady_clock;
    termios old_{};
    std::string in_;
    bool repeating_ = false;
    Clock::time_point gasUntil_{}, brakeUntil_{}, clutchUntil_{};

    void sequence(const std::string& p, char end, Clock::time_point now, std::vector<int>& keys) {
        if (end == 'O' && p.empty()) { gas = braking = clutch = false; return; } // focus lost
        int code = 0, mods = 1, event = 1;
        std::sscanf(p.c_str(), "%d", &code);
        const size_t semi = p.find(';');
        if (semi != std::string::npos) std::sscanf(p.c_str() + semi + 1, "%d:%d", &mods, &event);
        if (end == 'u') {
            realKeys = true;
            if (((mods - 1) & 4) && code == 'c') code = 3; // Ctrl+C
        } else if (end >= 'A' && end <= 'D') {
            const int map[4] = {KUp, KDown, KRight, KLeft};
            code = map[end - 'A'];
        } else {
            return;
        }
        press(code, event, now, keys);
    }

    void press(int k, int event, Clock::time_point now, std::vector<int>& keys) {
        if (k >= 'A' && k <= 'Z') k += 32;
        if (k == KUp) k = 'w';
        if (k == KDown) k = 's';
        auto pedalKey = [&](bool& on, Clock::time_point& until) {
            if (realKeys) { on = (event != 3); return; }
            if (on && k == 'w') repeating_ = true;
            until = now + std::chrono::milliseconds(on ? 150 : 540);
            on = true;
        };
        if (k == 'w') pedalKey(gas, gasUntil_);
        else if (k == 's') pedalKey(braking, brakeUntil_);
        else if (k == 'v') { pedalKey(clutch, clutchUntil_); return; }
        else if (event == 2 && k != '+' && k != '=' && k != '-') return;
        if (event != 3) keys.push_back(k);
    }
};

// Audio-thread engine + mixer + master chain bundle (built & warmed on UI thread, swapped cleanly).
struct EngineBundle {
    EngineConfig cfg;
    std::string tuneName;
    std::string micName;
    std::unique_ptr<EngineSim> eng;
    Mixer mix;
    Decimator dec;
    MasterStage master;
};

std::string effectiveMic(const std::string& micBase, const EngineConfig& cfg) {
    if (micBase == "cabin" && cfg.isBike()) return "rider";
    if (micBase == "rider" && !cfg.isBike()) return "cabin";
    return micBase;
}

std::unique_ptr<EngineBundle> buildBundle(const EngineConfig& baseCfg, const std::string& tuneName,
                                          const std::string& micBase, int outSr, int os) {
    auto b = std::make_unique<EngineBundle>();
    b->cfg = baseCfg;
    b->tuneName = tuneName;
    std::string err;
    applyTune(b->cfg, tuneName, err);
    finalizeConfig(b->cfg);

    const double simRate = (double)(outSr * os);
    b->eng = std::make_unique<EngineSim>(b->cfg, simRate, 1, true);
    b->eng->startRunning(b->cfg.idleRpm);
    b->eng->setLoadMode(LoadMode::Free);
    b->eng->setGear(0);
    b->eng->setClutch(1.0);

    b->micName = effectiveMic(micBase, b->cfg);
    MicSpec mic;
    if (!makeMic(b->micName, *b->eng, mic)) {
        b->micName = "exhaust";
        makeMic("exhaust", *b->eng, mic);
    }
    b->mix.configure(b->eng->sources(), mic, simRate);
    b->dec.init(os);
    b->master.configure(b->micName, (double)outSr);

    // Pre-warm waveguides and idle PI loop for 0.16 s so live swap is seamless
    const int warmSteps = (int)(0.16 * simRate);
    for (int i = 0; i < warmSteps; ++i) {
        b->eng->step();
        double L = 0, R = 0, oL = 0, oR = 0;
        b->mix.process(b->eng->sourceSignals(), L, R);
        if (b->dec.push(L, R, oL, oR)) {
            float fL = 0, fR = 0;
            b->master.processLive(oL, oR, 1.0, fL, fR);
        }
    }
    return b;
}

// Smooth clutch/gearbox assistant (runs at audio block rate ~94 Hz).
class LiveDrivetrain {
public:
    void reset() {
        shifting_ = false;
        shiftTimer_ = 0.0;
        shiftDir_ = 0;
        shiftDone_ = false;
        shiftCooldown_ = 0.0;
        autoStart_ = false;
        starterCatch_ = 0.0;
    }

    double gearRpm(const EngineSim& e, int g) const {
        double G = e.gearRatio(g);
        if (G <= 0) return e.rpm();
        double w = e.vehicleSpeed() / e.config().vehicle.wheelRadius * G;
        return w * 60.0 / (2.0 * kPi);
    }

    // Returns false if downshift would over-rev the engine.
    bool requestShift(EngineSim& e, int dir) {
        if (shifting_) return true;
        int cur = e.gear();
        int target = std::clamp(cur + dir, 0, e.numGears());
        if (target == cur) return true;
        if (dir < 0 && target >= 1) {
            if (gearRpm(e, target) > e.config().redlineRpm * 1.04) return false;
        }
        if (cur == 0 && target == 1) {
            e.setLoadMode(LoadMode::Vehicle);
            e.setGear(1);
            shiftCooldown_ = 0.25;
            return true;
        }
        if (target == 0) {
            e.setGear(0);
            e.setLoadMode(LoadMode::Free);
            e.setClutch(1.0);
            shiftCooldown_ = 0.25;
            return true;
        }
        shifting_ = true;
        shiftTimer_ = 0.0;
        shiftDir_ = dir;
        shiftDone_ = false;
        return true;
    }

    void toggleIgnition(EngineSim& e) {
        if (e.ignition() && e.rpm() > 250.0) {
            e.setIgnition(false);
            e.setStarter(false);
            autoStart_ = false;
        } else {
            e.setIgnition(true);
            e.setStarter(true);
            autoStart_ = true;
            starterCatch_ = 0.0;
        }
    }

    bool isShifting() const { return shifting_; }

    void update(EngineSim& e, double dt, double thrCmd, double brakeCmd, double clutchPedal, bool autoGear) {
        const auto& cfg = e.config();
        shiftCooldown_ = std::max(0.0, shiftCooldown_ - dt);

        // Auto-release starter once engine catches
        if (autoStart_) {
            if (e.rpm() > std::max(450.0, cfg.idleRpm * 0.65)) {
                starterCatch_ += dt;
                if (starterCatch_ > 0.18) { e.setStarter(false); autoStart_ = false; }
            } else {
                starterCatch_ = 0.0;
            }
        }

        // Automatic gearbox logic (when in gear and not mid-shift)
        if (autoGear && !shifting_ && shiftCooldown_ <= 0.0 && e.gear() >= 1) {
            const double r = e.rpm();
            const double idle = cfg.idleRpm;
            const double red = cfg.redlineRpm;
            // Shift earlier on light throttle, hold to redline at WOT
            double upRpm = lerp(idle + 0.36 * (red - idle), red * 0.94, clampd(thrCmd, 0.0, 1.0));
            if (e.gear() < e.numGears() && r > upRpm && thrCmd > 0.05 && e.vehicleSpeed() > 3.0) {
                requestShift(e, +1);
            } else if (e.gear() > 1) {
                double dnRpm = idle + 0.20 * (red - idle);
                bool kickdown = thrCmd > 0.80 && gearRpm(e, e.gear() - 1) < red * 0.78;
                if ((r < dnRpm || kickdown) && gearRpm(e, e.gear() - 1) < red * 0.90) {
                    requestShift(e, -1);
                }
            }
        }

        double thr = thrCmd;
        double clutchEngage = 1.0 - clampd(clutchPedal, 0.0, 1.0);
        bool sparkCut = false;

        if (shifting_) {
            shiftTimer_ += dt;
            if (shiftDir_ > 0 && cfg.vehicle.quickshifter) {
                // Crisp quickshifter / DCT spark-cut upshift
                sparkCut = shiftTimer_ < 0.055;
                if (!shiftDone_ && shiftTimer_ >= 0.012) {
                    e.setGear(std::min(e.gear() + 1, e.numGears()));
                    shiftDone_ = true;
                }
                if (shiftTimer_ >= 0.085) { shifting_ = false; shiftCooldown_ = 0.22; }
            } else if (shiftDir_ > 0) {
                // Smooth manual upshift
                if (shiftTimer_ < 0.16) thr = 0.0;
                if (shiftTimer_ < 0.08) clutchEngage = 0.0;
                else if (shiftTimer_ < 0.24) clutchEngage = (shiftTimer_ - 0.08) / 0.16;
                if (!shiftDone_ && shiftTimer_ >= 0.08) {
                    e.setGear(std::min(e.gear() + 1, e.numGears()));
                    shiftDone_ = true;
                }
                if (shiftTimer_ >= 0.24) { shifting_ = false; shiftCooldown_ = 0.24; }
            } else {
                // Downshift with rev-match throttle blip
                if (shiftTimer_ < 0.09) {
                    clutchEngage = 0.0;
                    thr = std::max(thr, 0.45); // heel-toe auto-blip
                } else if (shiftTimer_ < 0.22) {
                    clutchEngage = (shiftTimer_ - 0.09) / 0.13;
                }
                if (!shiftDone_ && shiftTimer_ >= 0.09) {
                    e.setGear(std::max(e.gear() - 1, 1));
                    shiftDone_ = true;
                }
                if (shiftTimer_ >= 0.22) { shifting_ = false; shiftCooldown_ = 0.26; }
            }
        } else if (e.gear() >= 1 && clutchPedal < 0.1) {
            // Anti-stall launch & stop clutch assistant
            const double v = e.vehicleSpeed();
            const double r = e.rpm();
            const double idle = cfg.idleRpm;
            if (v < 1.8 && thr < 0.03) {
                clutchEngage = 0.0; // coasting/stopped in gear -> hold clutch in
            } else if (e.gear() == 1 && v < 6.0) {
                double rpmSlip = clampd((r - idle * 0.92) / (idle * 1.15), 0.0, 1.0);
                double spdSlip = clampd(v / 5.0, 0.0, 1.0);
                clutchEngage = std::max(spdSlip, rpmSlip * clampd(thr * 2.5, 0.0, 1.0));
            } else if (r < idle * 0.85 && brakeCmd > 0.1) {
                clutchEngage = 0.0;
            }
        }

        e.setLoadMode(e.gear() == 0 ? LoadMode::Free : LoadMode::Vehicle);
        e.setSparkCut(sparkCut);
        e.setThrottle(thr);
        e.setBrake(brakeCmd);
        e.setClutch(clutchEngage);
    }

private:
    bool shifting_ = false;
    double shiftTimer_ = 0.0;
    int shiftDir_ = 0;
    bool shiftDone_ = false;
    double shiftCooldown_ = 0.0;
    bool autoStart_ = false;
    double starterCatch_ = 0.0;
};

// Demo auto-driver that showcases idle, blips, limiter, standing launch, cruise & downshifts.
class AutoDriver {
public:
    void reset() { tp_ = 0.0; phase_ = 0; top_ = 0.0; }

    void drive(EngineSim& e, LiveDrivetrain& dtDrv, double dt) {
        const auto& cfg = e.config();
        const Telemetry tm = e.telemetry();
        tp_ += dt;
        double gas = 0.0, brk = 0.0;
        auto next = [&] { ++phase_; tp_ = 0.0; };
        const int maxPullGear = std::min(4, e.numGears());

        switch (phase_) {
        case 0: // settle at idle
            if (e.gear() != 0) dtDrv.requestShift(e, -e.gear());
            if (tp_ > 2.2) next();
            break;
        case 1: // crisp warm-up blip
            gas = tp_ < 0.22 ? 0.45 : 0.0;
            if (tp_ > 1.3) next();
            break;
        case 2: // bigger rev blip
            gas = tp_ < 0.34 ? 0.85 : 0.0;
            if (tp_ > 1.6) next();
            break;
        case 3: // pull to limiter & let off for overrun pops/flutter
            if (top_ == 0.0 && (tm.limiter || tp_ > 2.6)) top_ = tp_;
            gas = (top_ == 0.0 || tp_ < top_ + 0.55) ? 1.0 : 0.0;
            if (top_ > 0.0 && tp_ > top_ + 2.0) {
                top_ = 0.0;
                dtDrv.requestShift(e, +1); // drop into 1st
                next();
            }
            break;
        case 4: // standing launch through gears 1..4
            if (e.gear() == 0) dtDrv.requestShift(e, +1);
            gas = clampd(tp_ / 0.45, 0.35, 1.0);
            if (!dtDrv.isShifting() && tp_ > 0.45 && e.gear() >= 1 && tm.rpm > cfg.redlineRpm * 0.94) {
                if (e.gear() < maxPullGear) { dtDrv.requestShift(e, +1); tp_ = 0.46; }
                else next();
            }
            if (tp_ > 8.5) next();
            break;
        case 5: // lift off in gear -> overrun crackles / flutter
            gas = 0.0;
            if (tp_ > 1.2) next();
            break;
        case 6: // part-throttle cruise
            gas = 0.28;
            if (tp_ > 1.8) { dtDrv.requestShift(e, -1); next(); }
            break;
        case 7: // roll-on acceleration after downshift
            gas = 1.0;
            if (tp_ > 1.8 || (tp_ > 0.5 && tm.rpm > cfg.redlineRpm * 0.95)) next();
            break;
        case 8: // brake down through the gears back to a stop
            brk = 0.72;
            if (!dtDrv.isShifting() && e.gear() > 1 && dtDrv.gearRpm(e, e.gear() - 1) < cfg.redlineRpm * 0.76) {
                dtDrv.requestShift(e, -1);
                tp_ = 0.01;
            }
            if (tm.speedKmh < 2.5 || tp_ > 8.0) {
                e.setGear(0);
                e.setLoadMode(LoadMode::Free);
                e.setVehicleSpeed(0.0);
                next();
            }
            break;
        default:
            brk = 0.4;
            if (tp_ > 1.8) { phase_ = 1; tp_ = 0.0; }
            break;
        }
        dtDrv.update(e, dt, gas, brk, 0.0, false);
    }

private:
    double tp_ = 0.0, top_ = 0.0;
    int phase_ = 0;
};

} // namespace

int runLiveCockpit(const CockpitOptions& opt) {
    // Build selectable roster: all built-in presets (+ custom config at top if loaded via -c/--set)
    std::vector<EngineConfig> roster;
    int currentIdx = 0;
    if (opt.hasCustomConfig) {
        roster.push_back(opt.initialConfig);
        currentIdx = 0;
    }
    for (const auto& p : presets()) {
        if (!opt.hasCustomConfig && p.name == opt.initialConfig.name) {
            currentIdx = (int)roster.size();
        }
        roster.push_back(p);
    }

    auto tunes = tuneList();
    int tuneIdx = 0;
    for (size_t i = 0; i < tunes.size(); ++i) {
        if (tunes[i].first == opt.initialTune) { tuneIdx = (int)i; break; }
    }

    // Simplified mic cycle: exhaust -> engine -> cabin/rider -> passby -> far
    const std::vector<std::string> micCycle = {"exhaust", "engine", "cabin", "passby", "far"};
    int micIdx = 0;
    for (size_t i = 0; i < micCycle.size(); ++i) {
        if (micCycle[i] == opt.initialMic || (opt.initialMic == "rider" && micCycle[i] == "cabin")) {
            micIdx = (int)i;
            break;
        }
    }

    const int outSr = opt.outSampleRate;
    const int os = std::max(1, opt.oversample);
    const double simRate = (double)(outSr * os);

    // Build initial engine bundle before opening audio
    auto initialBundle = buildBundle(roster[currentIdx], tunes[tuneIdx].first, micCycle[micIdx], outSr, os);

    std::mutex mtx;
    std::unique_ptr<EngineBundle> running = std::move(initialBundle);
    std::unique_ptr<EngineBundle> incoming, outgoing;

    int cmdShift = 0;
    bool cmdIgnition = false;
    bool cmdAutoReset = false;
    bool cmdMicChange = false;
    std::string pendingMic;

    std::atomic<double> thrCmd{0.0}, brakeCmd{0.0}, clutchCmd{0.0};
    std::atomic<double> volLin{std::pow(10.0, opt.gainDb / 20.0)};
    std::atomic<bool> autoDrive{false}, autoGear{true}, tooFast{false};
    std::atomic<double> cpuLoad{0.0};

    Telemetry snap = running->eng->telemetry();
    bool snapShifting = false;
    bool recording = false;
    std::vector<float> recQueue;

    LiveDrivetrain drivetrain;
    AutoDriver driver;
    double fadeLevel = 0.0;

    LiveAudioOut out;
    std::string err;
    if (!out.start(outSr, 512, [&](float* dst, int frames) {
        const auto t0 = std::chrono::steady_clock::now();
        const double blockDt = (double)frames / (double)outSr;

        std::unique_ptr<EngineBundle> next;
        bool wantIgn = false;
        int wantShift = 0;
        bool wantAutoReset = false;
        std::string newMic;
        {
            std::lock_guard<std::mutex> lk(mtx);
            if (incoming && !outgoing) next = std::move(incoming);
            wantShift = cmdShift; cmdShift = 0;
            wantIgn = cmdIgnition; cmdIgnition = false;
            wantAutoReset = cmdAutoReset; cmdAutoReset = false;
            if (cmdMicChange) { newMic = pendingMic; cmdMicChange = false; }
        }

        if (!newMic.empty()) {
            std::string eff = effectiveMic(newMic, running->cfg);
            MicSpec ms;
            if (makeMic(eff, *running->eng, ms)) {
                running->micName = eff;
                running->mix.configure(running->eng->sources(), ms, simRate);
                running->master.configure(eff, (double)outSr);
            }
        }
        if (wantAutoReset) {
            driver.reset();
            if (!autoDrive.load(std::memory_order_relaxed)) {
                running->eng->setGear(0);
                running->eng->setLoadMode(LoadMode::Free);
            }
        }
        if (wantIgn) drivetrain.toggleIgnition(*running->eng);
        if (wantShift != 0) {
            if (!drivetrain.requestShift(*running->eng, wantShift)) {
                tooFast.store(true, std::memory_order_relaxed);
            }
        }

        if (autoDrive.load(std::memory_order_relaxed)) {
            driver.drive(*running->eng, drivetrain, blockDt);
        } else {
            drivetrain.update(*running->eng, blockDt,
                              thrCmd.load(std::memory_order_relaxed),
                              brakeCmd.load(std::memory_order_relaxed),
                              clutchCmd.load(std::memory_order_relaxed),
                              autoGear.load(std::memory_order_relaxed));
        }

        const double vol = volLin.load(std::memory_order_relaxed);
        const double fadeStart = next ? fadeLevel : fadeLevel;
        const double fadeEnd = next ? 0.0 : std::min(1.0, fadeLevel + 0.25);

        int written = 0;
        while (written < frames) {
            running->eng->step();
            double L = 0, R = 0, oL = 0, oR = 0;
            running->mix.process(running->eng->sourceSignals(), L, R);
            if (running->dec.push(L, R, oL, oR)) {
                float fL = 0, fR = 0;
                running->master.processLive(oL, oR, vol, fL, fR);
                const float g = (float)lerp(fadeStart, fadeEnd, (double)written / (double)std::max(1, frames - 1));
                dst[written * 2] = fL * g;
                dst[written * 2 + 1] = fR * g;
                ++written;
            }
        }

        if (next) {
            drivetrain.reset();
            driver.reset();
            std::swap(running, next);
            fadeLevel = 0.0;
            std::lock_guard<std::mutex> lk(mtx);
            outgoing = std::move(next);
        } else {
            fadeLevel = fadeEnd;
        }

        const double used = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        double prevCpu = cpuLoad.load(std::memory_order_relaxed);
        cpuLoad.store(prevCpu * 0.94 + 0.06 * (used / blockDt), std::memory_order_relaxed);

        std::lock_guard<std::mutex> lk(mtx);
        snap = running->eng->telemetry();
        snapShifting = drivetrain.isShifting();
        if (recording) recQueue.insert(recQueue.end(), dst, dst + frames * 2);
    }, err)) {
        th::printError("live audio unavailable: " + err);
        std::cerr << "  " << th::errDim()
                  << "Tip: render to WAV instead, e.g. `soundsim render " << opt.initialConfig.name
                  << " -s rev --play`" << th::errReset() << "\n";
        return 1;
    }

    gCockpitStop.store(false);
    auto prevSigInt = std::signal(SIGINT, onCockpitSignal);
    auto prevSigTerm = std::signal(SIGTERM, onCockpitSignal);

    CockpitConsole con;
    double curGainDb = opt.gainDb;
    double latchedThr = 0.0;
    double blipTimer = 0.0;
    std::string note = "Hold W/↑ for gas · Space to blip · ←/→ switch engine · T cycle tune · A auto-drive";
    double noteUntil = 5.0;

    bool isRecording = false;
    int recIndex = 0;
    std::string recFile;
    std::vector<float> recBuffer;

    auto tStart = std::chrono::steady_clock::now();
    auto tPrev = tStart;
    unsigned tick = 0;

    auto saveRecording = [&]() {
        std::vector<float> tail;
        {
            std::lock_guard<std::mutex> lk(mtx);
            recording = false;
            tail.swap(recQueue);
        }
        recBuffer.insert(recBuffer.end(), tail.begin(), tail.end());
        isRecording = false;
        std::string werr;
        if (!recBuffer.empty() && writeWav24(recFile, recBuffer, outSr, 2, werr)) {
            double sec = (double)(recBuffer.size() / 2) / (double)outSr;
            std::ostringstream oss;
            oss << "Saved " << recFile << " (" << std::fixed << std::setprecision(1) << sec << " s, 24-bit WAV)";
            note = oss.str();
        } else {
            note = "Recording failed: " + (werr.empty() ? "no audio captured" : werr);
        }
        recBuffer.clear();
    };

    while (!gCockpitStop.load()) {
        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - tPrev).count();
        const double elapsed = std::chrono::duration<double>(now - tStart).count();
        tPrev = now;
        blipTimer = std::max(0.0, blipTimer - dt);

        auto say = [&](const std::string& msg) { note = msg; noteUntil = elapsed + 3.8; };

        int wantIdx = currentIdx;
        int wantTune = tuneIdx;

        for (int k : con.poll()) {
            if (k == 'q' || k == 3) {
                gCockpitStop.store(true);
                break;
            } else if (k == 'w' || k == 's') {
                if (autoDrive.exchange(false)) {
                    std::lock_guard<std::mutex> lk(mtx);
                    cmdAutoReset = true;
                    say("Auto-drive off — you have the pedals");
                }
                latchedThr = 0.0;
            } else if (k >= '0' && k <= '9') {
                latchedThr = (k == '0') ? 0.0 : (double)(k - '0') / 9.0;
                if (autoDrive.exchange(false)) { std::lock_guard<std::mutex> lk(mtx); cmdAutoReset = true; }
                say(k == '0' ? "Throttle latch cleared" : "Throttle latched at " + std::to_string((int)std::lround(latchedThr * 100)) + "%");
            } else if (k == ' ') {
                blipTimer = 0.24;
                if (autoDrive.exchange(false)) { std::lock_guard<std::mutex> lk(mtx); cmdAutoReset = true; }
            } else if (k == KRight || k == 'n') {
                wantIdx = (currentIdx + 1) % (int)roster.size();
            } else if (k == KLeft || k == 'p') {
                wantIdx = (currentIdx + (int)roster.size() - 1) % (int)roster.size();
            } else if (k == 't') {
                wantTune = (tuneIdx + 1) % (int)tunes.size();
            } else if (k == 'x') {
                if (autoDrive.exchange(false)) { std::lock_guard<std::mutex> lk(mtx); cmdAutoReset = true; }
                std::lock_guard<std::mutex> lk(mtx);
                cmdShift = +1;
            } else if (k == 'z') {
                if (autoDrive.exchange(false)) { std::lock_guard<std::mutex> lk(mtx); cmdAutoReset = true; }
                std::lock_guard<std::mutex> lk(mtx);
                cmdShift = -1;
            } else if (k == 'g') {
                bool ag = !autoGear.load();
                autoGear.store(ag);
                say(ag ? "Automatic gearbox ON (press X for 1st, then just use W/S)"
                       : "Manual gearbox (X shifts up, Z shifts down)");
            } else if (k == 'a') {
                bool ad = !autoDrive.load();
                autoDrive.store(ad);
                latchedThr = 0.0;
                {
                    std::lock_guard<std::mutex> lk(mtx);
                    cmdAutoReset = true;
                }
                say(ad ? "Auto-drive demo ON — sit back and listen (W/S/Space to take over)"
                       : "Auto-drive OFF — back in Neutral");
            } else if (k == 'e') {
                std::lock_guard<std::mutex> lk(mtx);
                cmdIgnition = true;
            } else if (k == 'c') {
                micIdx = (micIdx + 1) % (int)micCycle.size();
                std::string eff = effectiveMic(micCycle[micIdx], roster[currentIdx]);
                {
                    std::lock_guard<std::mutex> lk(mtx);
                    pendingMic = micCycle[micIdx];
                    cmdMicChange = true;
                }
                say("Mic position: " + eff);
            } else if (k == '+' || k == '=') {
                curGainDb = clampd(curGainDb + 2.0, -24.0, 12.0);
                volLin.store(std::pow(10.0, curGainDb / 20.0));
            } else if (k == '-' || k == '_') {
                curGainDb = clampd(curGainDb - 2.0, -24.0, 12.0);
                volLin.store(std::pow(10.0, curGainDb / 20.0));
            } else if (k == 'r') {
                if (!isRecording) {
                    do {
                        recFile = "soundsim_rec_" + std::to_string(++recIndex) + ".wav";
                        FILE* f = std::fopen(recFile.c_str(), "rb");
                        if (!f) break;
                        std::fclose(f);
                    } while (true);
                    recBuffer.clear();
                    {
                        std::lock_guard<std::mutex> lk(mtx);
                        recQueue.clear();
                        recording = true;
                    }
                    isRecording = true;
                    say("Recording live audio to " + recFile + " (press R to stop)");
                } else {
                    saveRecording();
                    noteUntil = elapsed + 4.5;
                }
            }
        }

        if (wantIdx != currentIdx || wantTune != tuneIdx) {
            bool engineChanged = (wantIdx != currentIdx);
            currentIdx = wantIdx;
            tuneIdx = wantTune;
            latchedThr = 0.0;
            auto b = buildBundle(roster[currentIdx], tunes[tuneIdx].first, micCycle[micIdx], outSr, os);
            {
                std::lock_guard<std::mutex> lk(mtx);
                incoming = std::move(b);
            }
            if (engineChanged) {
                say("Switched to " + roster[currentIdx].name + " (" + roster[currentIdx].layoutName() + ")");
            } else {
                say("Tune: " + tunes[tuneIdx].first + " — " + tunes[tuneIdx].second);
            }
        }

        thrCmd.store(std::max({con.gasLevel(), latchedThr, blipTimer > 0.0 ? 0.85 : 0.0}), std::memory_order_relaxed);
        brakeCmd.store(con.braking ? 0.88 : 0.0, std::memory_order_relaxed);
        clutchCmd.store(con.clutch ? 1.0 : 0.0, std::memory_order_relaxed);

        if (tooFast.exchange(false)) say("Too fast for that gear — would over-rev the engine");

        Telemetry t;
        std::unique_ptr<EngineBundle> dead;
        std::vector<float> chunk;
        bool shiftingNow = false;
        {
            std::lock_guard<std::mutex> lk(mtx);
            t = snap;
            shiftingNow = snapShifting;
            dead = std::move(outgoing);
            if (isRecording && !recQueue.empty()) chunk.swap(recQueue);
        }
        dead.reset(); // free old EngineSim safely on UI thread
        if (!chunk.empty()) recBuffer.insert(recBuffer.end(), chunk.begin(), chunk.end());

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (++tick % 4 != 0) continue; // ~25 FPS UI redraw

        if (!con.active) continue;

        // ---- render full-screen dashboard in one single write ----
        const EngineConfig& cur = roster[currentIdx];
        const std::string activeTune = tunes[tuneIdx].first;
        const std::string activeMic = effectiveMic(micCycle[micIdx], cur);
        const int cols = (th::termWidth() >= 90) ? 4 : 3;
        const int rows = ((int)roster.size() + cols - 1) / cols;

        std::ostringstream o;
        o << "\x1b[H";
        auto put = [&](const std::string& line) { o << line << "\x1b[K\r\n"; };

        {
            std::ostringstream hdr;
            hdr << "  " << th::bold() << th::accent() << "◈ soundsim" << th::reset()
                << th::dim() << "  live physics cockpit  ·  " << th::reset()
                << th::cyan() << roster.size() << " engines" << th::reset()
                << th::dim() << "  ·  " << (outSr * os / 1000) << "→" << (outSr / 1000) << " kHz" << th::reset();
            if (isRecording) hdr << "   " << th::bold() << th::red() << "● REC " << recFile << th::reset();
            put(hdr.str());
        }

        // Engine selector grid (cars cyan, bikes yellow, active inverted)
        for (int r = 0; r < rows; ++r) {
            std::ostringstream row;
            row << " ";
            for (int c = 0; c < cols; ++c) {
                int idx = r + c * rows;
                if (idx >= (int)roster.size()) continue;
                const auto& e = roster[idx];
                char cell[64];
                std::snprintf(cell, sizeof cell, "%2d %-14.14s", idx + 1, e.name.c_str());
                row << " ";
                if (idx == currentIdx) {
                    row << (th::colorEnabled() ? "\x1b[1;48;5;208;30m " : "[")
                        << cell
                        << (th::colorEnabled() ? " \x1b[0m" : "]");
                } else {
                    row << (e.isBike() ? th::yellow() : th::cyan()) << " " << cell << " " << th::reset();
                }
            }
            put(row.str());
        }

        put("");

        // Active engine description & tune badge
        {
            std::ostringstream desc;
            desc << "  " << th::bold() << th::bright() << cur.name << th::reset()
                 << " " << (activeTune == "stock" ? th::dim() : th::accent()) << "[" << activeTune << "]" << th::reset()
                 << th::dim() << "  " << cur.description << th::reset();
            put(desc.str());
        }

        // Tachometer bar with shift light & limiter alert
        {
            const bool shiftNow = t.gear > 0 && t.gear < (int)cur.vehicle.gears.size() && t.rpm > cur.redlineRpm * 0.92;
            const char* rpmCol = t.limiter ? th::red() : (shiftNow ? th::yellow() : th::bright());
            std::ostringstream tl;
            tl << "  " << th::bold() << rpmCol << std::setw(5) << std::fixed << std::setprecision(0) << t.rpm << th::reset()
               << th::dim() << " rpm  " << th::reset()
               << th::tachBar(t.rpm, cur.redlineRpm, cur.limiterRpm, 50);
            if (t.limiter) tl << " " << th::badgeErr("LIMIT");
            else if (shiftNow) tl << " " << th::badgeOk("SHIFT ▲");
            put(tl.str());
        }

        // G-meter
        {
            double gShow = std::fabs(t.accelG) < 0.005 ? 0.0 : t.accelG;
            std::ostringstream gl;
            gl << "  " << th::dim() << std::showpos << std::setw(5) << std::fixed << std::setprecision(2) << gShow
               << std::noshowpos << " g    " << th::reset()
               << th::gMeter(t.accelG, 50);
            put(gl.str());
        }

        // Pedal bars (gas, brake, clutch)
        {
            std::ostringstream pl;
            pl << "  " << th::dim() << "gas   " << th::reset() << th::bar(t.throttle, 24, th::cyan())
               << "   " << th::dim() << "brake " << th::reset() << th::bar(t.brake, 12, th::accent())
               << "   " << th::dim() << "clutch " << th::reset() << th::bar(t.clutch, 8, th::green());
            put(pl.str());
        }

        // Telemetry readout row
        {
            std::string gStr = t.gear == 0 ? "N" : std::to_string(t.gear);
            double hp = std::max(0.0, t.powerKw * 1.34102209);
            std::ostringstream tel;
            tel << "  " << th::dim() << "gear " << th::reset() << th::bold() << th::accent() << std::left << std::setw(3) << gStr << std::right << th::reset()
                << "  " << th::bright() << std::setw(5) << std::fixed << std::setprecision(0) << t.speedKmh << th::reset() << th::dim() << " km/h" << th::reset()
                << "  " << th::cyan() << std::setw(5) << std::setprecision(0) << hp << th::reset() << th::dim() << " hp" << th::reset()
                << "  " << th::accent() << std::setw(6) << std::setprecision(0) << t.torque << th::reset() << th::dim() << " Nm" << th::reset();
            if (cur.boost.enabled() || activeTune == "turbo" || activeTune == "supercharged") {
                tel << "  " << th::dim() << "boost " << th::reset()
                    << (t.boostBar > 0.08 ? th::cyan() : th::dim())
                    << std::showpos << std::setprecision(2) << t.boostBar << std::noshowpos << " bar" << th::reset();
            } else {
                tel << "  " << th::dim() << "MAP " << th::reset()
                    << std::setprecision(2) << (t.map / 1e5) << " bar";
            }
            tel << "  " << th::dim() << "pops " << th::reset()
                << (t.afterfires > 0 ? th::accent() : th::dim()) << t.afterfires << th::reset();
            put(tel.str());
        }

        // Mode / status row
        {
            const char* gbMode = autoDrive.load() ? "auto-drive" : (autoGear.load() ? "automatic" : "manual");
            std::ostringstream st;
            st << "  " << (t.starter ? th::badgeWarn("CRANKING")
                           : (t.running ? th::badgeOk("RUNNING") : th::badgeWarn("OFF (E to start)")))
               << "   " << th::dim() << "gearbox " << th::reset() << th::bright() << gbMode << th::reset()
               << "   " << th::dim() << "tune " << th::reset() << th::accent() << activeTune << th::reset()
               << "   " << th::dim() << "mic " << th::reset() << th::yellow() << activeMic << th::reset()
               << "   " << th::dim() << "vol " << th::reset()
               << std::showpos << std::setprecision(0) << curGainDb << std::noshowpos << " dB";
            if (shiftingNow) st << "   " << th::dim() << "shifting" << th::reset();
            put(st.str());
        }

        put("  " + th::hrule(76));
        put(std::string("  ") + th::bold() + "W" + th::reset() + "/↑ gas   "
            + th::bold() + "S" + th::reset() + "/↓ brake   "
            + th::bold() + "Space" + th::reset() + " blip   "
            + th::bold() + "0-9" + th::reset() + " hold throttle   "
            + th::bold() + "X" + th::reset() + "/" + th::bold() + "Z" + th::reset() + " gear up/down   "
            + th::bold() + "V" + th::reset() + " clutch");
        put(std::string("  ") + th::bold() + "← →" + th::reset() + " switch engine   "
            + th::bold() + "T" + th::reset() + " cycle tune   "
            + th::bold() + "A" + th::reset() + " auto-drive   "
            + th::bold() + "G" + th::reset() + " auto-gearbox   "
            + th::bold() + "C" + th::reset() + " mic   "
            + th::bold() + "R" + th::reset() + " record   "
            + th::bold() + "E" + th::reset() + " ign   "
            + th::bold() + "+/-" + th::reset() + " vol   "
            + th::bold() + "Q" + th::reset() + " quit");

        double cpu = cpuLoad.load(std::memory_order_relaxed);
        std::string statusMsg = (elapsed < noteUntil) ? note
                              : (cpu > 0.88 ? "Audio CPU high (" + std::to_string((int)(cpu * 100)) + "%) — build in Release mode" : "");
        o << "  " << th::yellow() << statusMsg << th::reset() << "\x1b[K\x1b[J";
        screenWrite(o.str());
    }

    out.stop();
    if (isRecording) saveRecording();

    std::signal(SIGINT, prevSigInt);
    std::signal(SIGTERM, prevSigTerm);
    return 0;
}

} // namespace ss
