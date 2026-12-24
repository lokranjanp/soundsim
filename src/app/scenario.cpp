#include "scenario.hpp"
#include <sstream>
#include <algorithm>
#include <cmath>

namespace ss {

double Scenario::eval(const std::string& k, double t, double def) const {
    auto it = tracks.find(k);
    if (it == tracks.end() || it->second.empty()) return def;
    const auto& kf = it->second;
    if (t <= kf.front().t) return kf.front().v;
    for (size_t i = 0; i + 1 < kf.size(); ++i) {
        if (t < kf[i + 1].t) {
            if (kf[i + 1].ramp) {
                double u = (t - kf[i].t) / std::max(1e-9, kf[i + 1].t - kf[i].t);
                return kf[i].v + (kf[i + 1].v - kf[i].v) * u;
            }
            return kf[i].v;
        }
    }
    return kf.back().v;
}

std::vector<std::pair<std::string, std::string>> scenarioList() {
    return {
        {"idle", "warm idle, free revving engine (hear the firing pattern and cycle-to-cycle variation)"},
        {"rev", "idle with throttle blips of increasing size, a full-throttle rev and a hold"},
        {"sweep", "dyno pull: full throttle while the dyno sweeps rpm from low to redline"},
        {"limiter", "free rev into the rev limiter, hold, release (overrun / afterfire)"},
        {"startup", "cold crank with the starter motor, catch, settle to idle, two blips"},
        {"drive", "standing start, full-throttle run up through the gears with auto shifts"},
        {"cruise", "steady part-throttle cruise in a middle gear, then roll-on to WOT"},
        {"overrun", "closed-throttle engine braking in gear from high rpm (pops on carb bikes)"},
    };
}

static void add(Scenario& s, const std::string& ch, double t, double v, bool ramp = false) {
    s.tracks[ch].push_back({t, v, ramp});
}

bool buildScenario(const std::string& name, const EngineConfig& cfg, Scenario& s, std::string& err) {
    s = Scenario{};
    s.name = name;
    for (auto& p : scenarioList()) if (p.first == name) s.description = p.second;
    const double idle = cfg.idleRpm, red = cfg.redlineRpm;
    const bool bike = cfg.isBike();
    if (name == "idle") {
        s.duration = 8; add(s, "thr", 0, 0);
    } else if (name == "rev") {
        s.duration = 12;
        double wot = bike ? 0.35 : 0.5;
        add(s, "thr", 0, 0);
        add(s, "thr", 1.5, 0.30); add(s, "thr", 1.75, 0);
        add(s, "thr", 3.5, 0.55); add(s, "thr", 3.85, 0);
        add(s, "thr", 6.0, 1.0); add(s, "thr", 6.0 + wot, 0);
        add(s, "thr", 8.5, 0); add(s, "thr", 9.3, 0.22, true); add(s, "thr", 10.3, 0.22); add(s, "thr", 10.4, 0);
    } else if (name == "sweep") {
        s.duration = 14; s.mode = LoadMode::Dyno;
        double r0 = std::max(1000.0, idle * 1.4);
        add(s, "rpm", 0, r0); add(s, "rpm", s.duration - 1.2, red, true);
        add(s, "thr", 0, 1.0); add(s, "thr", s.duration - 1.0, 0.0);
        s.prerollDynoRpm = r0;
    } else if (name == "limiter") {
        s.duration = 9;
        add(s, "thr", 0, 0); add(s, "thr", 1.0, 1.0); add(s, "thr", 5.5, 0);
    } else if (name == "startup") {
        s.duration = 10; s.preroll = 0; s.startRunning = false; s.autoStarterRelease = true;
        add(s, "thr", 0, 0); add(s, "starter", 0, 0); add(s, "starter", 0.5, 1);
        add(s, "thr", 6.0, 0.3); add(s, "thr", 6.3, 0); add(s, "thr", 7.8, 0.5); add(s, "thr", 8.15, 0);
    } else if (name == "drive") {
        s.duration = 24; s.mode = LoadMode::Vehicle; s.startGear = 1; s.autoShift = true;
        s.shiftRpm = red * 0.97;
        add(s, "clutch", 0, 0); add(s, "clutch", 1.0, 0); add(s, "clutch", 2.2, 1.0, true);
        add(s, "thr", 0, 0); add(s, "thr", 0.6, bike ? 0.3 : 0.35, true); add(s, "thr", 1.8, 1.0, true);
        add(s, "thr", s.duration - 3.0, 1.0); add(s, "thr", s.duration - 2.9, 0.0);
    } else if (name == "cruise") {
        s.duration = 14; s.mode = LoadMode::Vehicle;
        int ng = (int)cfg.vehicle.gears.size();
        s.startGear = std::max(1, ng - 2);
        s.prerollDynoRpm = idle + 0.3 * (red - idle);
        add(s, "clutch", 0, 1.0);
        add(s, "thr", 0, 0.12); add(s, "thr", 5.0, 0.12); add(s, "thr", 5.6, 0.5, true);
        add(s, "thr", 8.0, 1.0); add(s, "thr", 12.0, 0.0);
        s.autoShift = true; s.shiftRpm = red * 0.97;
    } else if (name == "overrun") {
        s.duration = 9; s.mode = LoadMode::Vehicle;
        s.startGear = std::max(1, std::min(3, (int)cfg.vehicle.gears.size()));
        s.prerollDynoRpm = red * 0.85;
        add(s, "clutch", 0, 1.0); add(s, "thr", 0, 0.0);
    } else {
        err = "unknown scenario '" + name + "' (try: idle, rev, sweep, limiter, startup, drive, cruise, overrun)";
        return false;
    }
    return true;
}

bool parseScript(const std::string& script, Scenario& sc, std::string& err) {
    std::stringstream ss(script);
    std::string item;
    double maxT = 0;
    while (std::getline(ss, item, ',')) {
        auto trimmed = [](std::string x) {
            size_t a = x.find_first_not_of(" \t"), b = x.find_last_not_of(" \t");
            return a == std::string::npos ? std::string() : x.substr(a, b - a + 1);
        };
        item = trimmed(item);
        if (item.empty()) continue;
        std::string ch = "thr";
        auto colon = item.find(':');
        if (colon != std::string::npos) { ch = trimmed(item.substr(0, colon)); item = item.substr(colon + 1); }
        if (ch == "throttle") ch = "thr";
        static const char* valid[] = {"thr", "rpm", "clutch", "gear", "starter", "ign"};
        bool ok = false; for (auto v : valid) if (ch == v) ok = true;
        if (!ok) { err = "unknown script channel '" + ch + "'"; return false; }
        auto op = item.find_first_of("=~");
        if (op == std::string::npos) { err = "script item needs T=V or T~V: " + item; return false; }
        try {
            double t = std::stod(item.substr(0, op));
            double v = std::stod(item.substr(op + 1));
            if (ch == "thr" && v > 1.0) v /= 100.0;     // allow percent
            sc.tracks[ch].push_back({t, v, item[op] == '~'});
            maxT = std::max(maxT, t);
        } catch (...) { err = "bad number in script item: " + item; return false; }
    }
    for (auto& [k, v] : sc.tracks)
        std::stable_sort(v.begin(), v.end(), [](const Keyframe& a, const Keyframe& b) { return a.t < b.t; });
    if (sc.has("rpm") && sc.mode == LoadMode::Free) sc.mode = LoadMode::Dyno;
    if (sc.has("gear") && sc.mode == LoadMode::Free) sc.mode = LoadMode::Vehicle;
    if (sc.mode == LoadMode::Dyno && sc.has("rpm")) sc.prerollDynoRpm = sc.tracks["rpm"].front().v;
    if (sc.mode == LoadMode::Vehicle && !sc.has("clutch")) sc.tracks["clutch"].push_back({0, 1.0, false});
    if (sc.mode == LoadMode::Vehicle && sc.startGear == 0) sc.startGear = (int)sc.eval("gear", 0, 1);
    sc.duration = std::max(sc.duration, maxT + 1.0);
    return true;
}

void Driver::begin(EngineSim& e) {
    if (sc_.startRunning) e.startRunning(sc_.prerollDynoRpm > 0 ? sc_.prerollDynoRpm : e.config().idleRpm);
    if (sc_.prerollDynoRpm > 0 && sc_.preroll > 0) {
        e.setLoadMode(LoadMode::Dyno);
        e.setDynoRpm(sc_.prerollDynoRpm);
    } else {
        e.setLoadMode(sc_.mode);
    }
    e.setGear(sc_.startGear);
    e.setClutch(sc_.eval("clutch", 0, 1.0));
    released_ = !(sc_.prerollDynoRpm > 0 && sc_.preroll > 0);
}

void Driver::apply(EngineSim& e, double t) {
    if (!released_ && t >= 0) {
        released_ = true;
        if (sc_.mode != LoadMode::Dyno) {
            e.setLoadMode(sc_.mode);
            if (sc_.mode == LoadMode::Vehicle) {
                double G = e.gearRatio(sc_.startGear);
                if (G > 0) e.setVehicleSpeed(e.rpm() * 2 * kPi / 60.0 / G * e.config().vehicle.wheelRadius);
            }
        }
    }
    double thr = sc_.eval("thr", std::max(t, 0.0), 0.0);
    if (t < 0 && sc_.prerollDynoRpm > 0) thr = std::max(thr, 0.3);
    double clutch = sc_.eval("clutch", std::max(t, 0.0), e.clutch());

    if (sc_.has("rpm") && released_) e.setDynoRpm(sc_.eval("rpm", std::max(t, 0.0), 3000));
    if (sc_.has("gear")) {
        int g = (int)std::lround(sc_.eval("gear", std::max(t, 0.0), 0));
        if (g != lastGearTrack_) { e.setGear(g); lastGearTrack_ = g; }
    }
    if (sc_.has("starter")) {
        int s = sc_.eval("starter", t, 0) > 0.5;
        if (s != lastStarter_) { e.setStarter(s); lastStarter_ = s; starterOkSince_ = -1; }
    }
    if (sc_.has("ign")) {
        int s = sc_.eval("ign", t, 1) > 0.5;
        if (s != lastIgn_) { e.setIgnition(s); lastIgn_ = s; }
    }
    if (sc_.autoStarterRelease && e.telemetry().starter) {
        // a driver lets go of the key once the engine has clearly caught
        if (e.rpm() > std::max(500.0, e.config().idleRpm * 0.6)) {
            if (starterOkSince_ < 0) starterOkSince_ = t;
            else if (t - starterOkSince_ > 0.15) e.setStarter(false);
        } else starterOkSince_ = -1;
    }

    // automatic upshifts
    if (sc_.autoShift && released_ && e.loadMode() == LoadMode::Vehicle && !shifting_ && e.gear() >= 1
        && e.gear() < e.numGears() && clutch > 0.99 && e.rpm() > sc_.shiftRpm) {
        shifting_ = true; shiftT0_ = t; shifted_ = false;
    }
    bool sparkCut = false;
    if (shifting_) {
        double st = t - shiftT0_;
        if (e.config().vehicle.quickshifter) {
            sparkCut = st < 0.06;
            if (!shifted_ && st >= 0.012) { e.setGear(e.gear() + 1); shifted_ = true; }
            if (st > 0.09) shifting_ = false;
        } else {
            if (st < 0.25) thr = 0;
            if (st < 0.10) clutch = 0;
            else if (st < 0.35) clutch = (st - 0.10) / 0.25;
            if (!shifted_ && st >= 0.10) { e.setGear(e.gear() + 1); shifted_ = true; }
            if (st >= 0.35) shifting_ = false;
        }
    }
    e.setSparkCut(sparkCut);
    e.setThrottle(thr);
    e.setClutch(clutch);
}

} // namespace ss
