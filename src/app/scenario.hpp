#pragma once
#include <string>
#include <vector>
#include <map>
#include "sim/engine.hpp"

namespace ss {

struct Keyframe { double t; double v; bool ramp; };

// A scenario is a set of control tracks over time (throttle, dyno rpm, clutch, gear, starter,
// ignition) plus the load mode and initial state.
struct Scenario {
    std::string name, description;
    double duration = 8.0;
    double preroll = 1.5;              // simulated but not recorded (settles waves / idle control)
    LoadMode mode = LoadMode::Free;
    bool startRunning = true;
    double prerollDynoRpm = 0;         // > 0: hold this rpm during preroll (then release into `mode`)
    int startGear = 0;
    std::map<std::string, std::vector<Keyframe>> tracks;   // thr, rpm, clutch, gear, starter, ign
    bool autoShift = false;
    double shiftRpm = 0;
    bool autoStarterRelease = false;

    bool has(const std::string& k) const { auto it = tracks.find(k); return it != tracks.end() && !it->second.empty(); }
    double eval(const std::string& k, double t, double def) const;
};

std::vector<std::pair<std::string, std::string>> scenarioList();
bool buildScenario(const std::string& name, const EngineConfig& cfg, Scenario& out, std::string& err);
// Script: comma separated "[channel:]T=V" (step) or "[channel:]T~V" (linear ramp to V at T).
bool parseScript(const std::string& script, Scenario& sc, std::string& err);

class Driver {
public:
    explicit Driver(const Scenario& s) : sc_(s) {}
    void begin(EngineSim& e);                  // set up initial state (before preroll)
    void apply(EngineSim& e, double t);        // t = seconds since recording start (< 0 in preroll)
private:
    const Scenario& sc_;
    bool released_ = false;
    int lastGearTrack_ = -999, lastStarter_ = -1, lastIgn_ = -1;
    bool shifting_ = false; double shiftT0_ = 0; bool shifted_ = false;
    double starterOkSince_ = -1;
};

} // namespace ss
