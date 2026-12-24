#include "config.hpp"
#include "constants.hpp"
#include <cctype>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <cstdio>
#include <set>
#include <map>

namespace ss {

double EngineConfig::pistonArea() const { return kPi * bore * bore / 4.0; }
double EngineConfig::displacement() const {
    double raw = pistonArea() * stroke * cylinders.size();
    return rotary ? raw / 3.0 : raw;
}

std::string EngineConfig::layoutName() const {
    if (rotary) return std::to_string(std::max(1, numCylinders() / 3)) + "-rotor Wankel";
    int n = numCylinders();
    std::set<int> banks;
    double maxDiff = 0;
    for (auto& c : cylinders) banks.insert(c.bank);
    for (auto& a : cylinders) for (auto& b : cylinders) maxDiff = std::max(maxDiff, std::fabs(a.bankAngle - b.bankAngle));
    std::string s;
    if (n == 1) s = twoStroke ? "2-stroke 1cyl" : "single";
    else if (banks.size() <= 1) s = (n == 2 ? "parallel-twin" : "inline-" + std::to_string(n));
    else if (std::fabs(maxDiff - 180) < 1) s = "boxer-" + std::to_string(n);
    else {
        char buf[64];
        if (n == 2) std::snprintf(buf, sizeof buf, "%g-deg V-twin", maxDiff);
        else std::snprintf(buf, sizeof buf, "%g-deg V%d", maxDiff, n);
        s = buf;
    }
    if (twoStroke && n > 1) s += " 2T";
    return s;
}

void setCylinders(EngineConfig& c, const std::vector<double>& bankAngles,
                  const std::vector<double>& fireAngles, const std::vector<int>& banks) {
    c.cylinders.clear();
    const double cyc = c.cycleDegrees();
    for (size_t i = 0; i < fireAngles.size(); ++i) {
        CylinderSpec s;
        s.bankAngle = i < bankAngles.size() ? bankAngles[i] : 0;
        double f = std::fmod(fireAngles[i], cyc);
        s.fireAngle = f < 0 ? f + cyc : f;
        s.bank = i < banks.size() ? banks[i] : 0;
        c.cylinders.push_back(s);
    }
}

std::vector<double> firingIntervals(const EngineConfig& c) {
    const double cyc = c.cycleDegrees();
    std::vector<double> a;
    for (auto& cy : c.cylinders) {
        double f = std::fmod(cy.fireAngle, cyc);
        if (f < 0) f += cyc;
        a.push_back(f);
    }
    std::sort(a.begin(), a.end());
    std::vector<double> out;
    for (size_t i = 0; i < a.size(); ++i) {
        double next = (i + 1 < a.size()) ? a[i + 1] : a[0] + cyc;
        out.push_back(next - a[i]);
    }
    return out;
}

std::string finalizeConfig(EngineConfig& c) {
    std::ostringstream err;
    const int n = c.numCylinders();
    const double cyc = c.cycleDegrees();
    if (n < 1 || n > 16) return "cylinder count must be 1..16";
    if (c.bore <= 0.01 || c.stroke <= 0.01) return "bore/stroke too small";
    if (c.conrod < c.stroke * 0.8) c.conrod = c.stroke * 1.7;
    if (c.compression < 4 || c.compression > 20) return "compression ratio out of range (4..20)";
    for (auto& cy : c.cylinders) {
        double f = std::fmod(cy.fireAngle, cyc);
        cy.fireAngle = f < 0 ? f + cyc : f;
        double tdc = wrap360(cy.fireAngle);
        cy.crankPin = wrap360(cy.bankAngle - tdc);
    }
    // default exhaust grouping: everything into one collector
    if (c.exhaust.groups.empty()) {
        std::vector<int> g; for (int i = 0; i < n; ++i) g.push_back(i);
        c.exhaust.groups.push_back(g);
    }
    std::vector<int> seen(n, 0);
    for (auto& g : c.exhaust.groups) {
        if (g.empty()) return "empty exhaust group";
        for (int i : g) { if (i < 0 || i >= n) return "exhaust group references unknown cylinder"; seen[i]++; }
    }
    for (int i = 0; i < n; ++i) if (seen[i] != 1) return "each cylinder must be in exactly one exhaust group";
    if (c.exhaust.dual && c.exhaust.groups.size() < 2) c.exhaust.dual = false;
    if (c.exhaust.crossover && (!c.exhaust.dual || c.exhaust.groups.size() != 2)) c.exhaust.crossover = false;
    if (c.limiterRpm <= c.redlineRpm) c.limiterRpm = c.redlineRpm + (c.isBike() ? 300 : 200);
    if (c.wallTemp <= 0) c.wallTemp = c.airCooled ? 520 : 440;
    if (c.knockCR <= 0) {
        // Pent-roof 4-valve central-plug chambers tolerate ~1.0 CR more than 2-valve chambers
        double headBonus = (c.valves.intakeCount >= 2) ? 0.9 : 0.0;
        c.knockCR = (c.airCooled ? 9.6 : 11.0) + headBonus + (0.086 - c.bore) * 60.0;
    }
    if (c.vehicle.gears.empty()) c.vehicle.gears = {1.0};
    if (c.idleRpm < 300) c.idleRpm = 300;
    if (c.redlineRpm < c.idleRpm * 2) return "redline must be well above idle";
    if (c.valves.intakeCount < 1 || c.valves.exhaustCount < 1) return "need at least one valve per type";
    auto fi = firingIntervals(c);
    for (double d : fi) if (d < 1e-6) return "two cylinders share the same firing angle";
    return {};
}

// --------------------------------------------------------------------------------------------
// Parameter table

namespace {

struct ParamDef {
    const char* key; const char* unit; const char* help;
    std::function<double(const EngineConfig&)> get;
    std::function<void(EngineConfig&, double)> set;
};

#define PD(K, U, H, F, S) ParamDef{K, U, H, [](const EngineConfig& c) { return c.F / (S); }, [](EngineConfig& c, double v) { c.F = v * (S); }}
#define PB(K, H, F) ParamDef{K, "bool", H, [](const EngineConfig& c) { return c.F ? 1.0 : 0.0; }, [](EngineConfig& c, double v) { c.F = v != 0; }}
#define PN(K, H, F) ParamDef{K, "int", H, [](const EngineConfig& c) { return (double)c.F; }, [](EngineConfig& c, double v) { c.F = (int)std::lround(v); }}

const std::vector<ParamDef>& defs() {
    static const std::vector<ParamDef> d = {
        PD("bore", "mm", "Cylinder bore", bore, 1e-3),
        PD("stroke", "mm", "Piston stroke", stroke, 1e-3),
        PD("conrod", "mm", "Connecting rod length (centre-centre)", conrod, 1e-3),
        PD("compression", "ratio", "Geometric compression ratio", compression, 1.0),
        PD("idle_rpm", "rpm", "Target idle speed", idleRpm, 1.0),
        PD("redline", "rpm", "Redline (auto-shift point basis)", redlineRpm, 1.0),
        PD("limiter", "rpm", "Rev limiter cut-in", limiterRpm, 1.0),
        PD("flywheel", "kg m^2", "Rotating inertia of crank+flywheel+clutch", flywheelInertia, 1.0),
        PD("recip_mass", "kg", "Reciprocating mass per cylinder", recipMass, 1.0),
        PB("air_cooled", "Air cooled (hotter walls, finned ringing structure)", airCooled),
        PB("carbureted", "Carburettor: linear slide throttle, slow idle control", carbureted),
        PB("two_stroke", "Two-stroke cycle (360 deg, crankcase pumping + expansion chamber)", twoStroke),
        PB("rotary", "Wankel rotary cycle (1080 deg eccentric shaft, 3 faces per rotor)", rotary),
        PB("dfco", "Decel fuel cut-off on closed throttle overrun", decelFuelCut),
        PB("limiter_spark_cut", "Rev limiter cuts spark (fuel keeps flowing -> pops) instead of fuel", limiterSparkCut),
        PD("burn_duration", "deg", "0-100% burn duration at 3000 rpm", burnDuration, 1.0),
        PD("cyclic_variability", "sigma", "Cycle-to-cycle combustion variation", cyclicVariability, 1.0),
        PD("friction_scale", "x", "Multiplier on mechanical friction", frictionScale, 1.0),
        PD("wall_temp", "K", "Combustion chamber wall temperature", wallTemp, 1.0),
        PD("knock_cr", "ratio", "Compression ratio above which spark is knock-retarded", knockCR, 1.0),

        PN("valve.intake_count", "Intake valves per cylinder", valves.intakeCount),
        PD("valve.intake_dia", "mm", "Intake valve head diameter", valves.intakeDia, 1e-3),
        PD("valve.intake_lift", "mm", "Intake valve max lift", valves.intakeLift, 1e-3),
        PD("valve.ivo", "deg BTDC", "Intake valve opening", valves.ivoBTDC, 1.0),
        PD("valve.ivc", "deg ABDC", "Intake valve closing", valves.ivcABDC, 1.0),
        PN("valve.exhaust_count", "Exhaust valves per cylinder", valves.exhaustCount),
        PD("valve.exhaust_dia", "mm", "Exhaust valve head diameter", valves.exhaustDia, 1e-3),
        PD("valve.exhaust_lift", "mm", "Exhaust valve max lift", valves.exhaustLift, 1e-3),
        PD("valve.evo", "deg BBDC", "Exhaust valve opening", valves.evoBBDC, 1.0),
        PD("valve.evc", "deg ATDC", "Exhaust valve closing", valves.evcATDC, 1.0),
        PD("valve.cd", "-", "Valve discharge coefficient", valves.cd, 1.0),

        PB("intake.itb", "Individual throttle bodies (one per cylinder)", intake.itb),
        PD("intake.throttle_dia", "mm", "Throttle bore (per throttle)", intake.throttleDia, 1e-3),
        PD("intake.plenum_volume", "L", "Intake plenum volume", intake.plenumVolume, 1e-3),
        PD("intake.runner_len", "mm", "Intake runner length", intake.runnerLength, 1e-3),
        PD("intake.runner_dia", "mm", "Intake runner diameter", intake.runnerDia, 1e-3),
        PD("intake.airbox_volume", "L", "Airbox volume", intake.airboxVolume, 1e-3),
        PD("intake.snorkel_len", "mm", "Airbox snorkel length", intake.snorkelLength, 1e-3),
        PD("intake.snorkel_dia", "mm", "Airbox snorkel diameter", intake.snorkelDia, 1e-3),
        PD("intake.air_temp", "K", "Intake air temperature", intake.airTemp, 1.0),

        PD("exhaust.header_len", "mm", "Header (primary) length", exhaust.headerLength, 1e-3),
        PD("exhaust.header_dia", "mm", "Header diameter", exhaust.headerDia, 1e-3),
        PD("exhaust.collector_len", "mm", "Collector / secondary length", exhaust.collectorLength, 1e-3),
        PD("exhaust.collector_dia", "mm", "Collector diameter", exhaust.collectorDia, 1e-3),
        PB("exhaust.dual", "Separate exhaust per group (true dual)", exhaust.dual),
        PB("exhaust.crossover", "H-pipe crossover between dual systems", exhaust.crossover),
        PD("exhaust.mid_len", "mm", "Mid pipe length", exhaust.midLength, 1e-3),
        PD("exhaust.mid_dia", "mm", "Mid pipe diameter", exhaust.midDia, 1e-3),
        PN("exhaust.muffler_chambers", "Muffler chambers (0 = straight pipe)", exhaust.mufflerChambers),
        PD("exhaust.muffler_len", "mm", "Total muffler length", exhaust.mufflerLength, 1e-3),
        PD("exhaust.muffler_dia", "mm", "Muffler shell diameter", exhaust.mufflerDia, 1e-3),
        PD("exhaust.muffler_absorption", "0..1", "Muffler packing absorption", exhaust.mufflerAbsorption, 1.0),
        PD("exhaust.tail_len", "mm", "Tailpipe length", exhaust.tailLength, 1e-3),
        PD("exhaust.tail_dia", "mm", "Tailpipe diameter", exhaust.tailDia, 1e-3),
        PD("exhaust.header_temp", "K", "Gas temperature in headers", exhaust.headerTemp, 1.0),
        PD("exhaust.tail_temp", "K", "Gas temperature at the tailpipe", exhaust.tailTemp, 1.0),
        PD("exhaust.pop_rate", "1/s", "Afterfire tendency of unburnt fuel in the exhaust", exhaust.popRate, 1.0),
        PD("exhaust.rasp", "0..1.6", "Nonlinear finite-amplitude wave steepening (exhaust rasp)", exhaust.rasp, 1.0),
        PD("exhaust.crackle", "0..1", "Overrun crackle-tune late ignition pops/bangs", exhaust.crackle, 1.0),
        PD("exhaust.turbulence", "0..2", "Exhaust valve blowdown turbulence grit", exhaust.valveTurbulence, 1.0),

        PD("vehicle.mass", "kg", "Vehicle mass incl. driver", vehicle.mass, 1.0),
        PD("vehicle.final_drive", "ratio", "Final drive (incl. bike primary)", vehicle.finalDrive, 1.0),
        PD("vehicle.wheel_radius", "mm", "Driven wheel radius", vehicle.wheelRadius, 1e-3),
        PD("vehicle.clutch_torque", "Nm", "Clutch torque capacity", vehicle.clutchTorque, 1.0),
        PB("vehicle.quickshifter", "Clutchless ignition-cut upshifts", vehicle.quickshifter),

        PD("sound.exhaust_gain", "x", "Exhaust radiation level trim", sound.exhaustGain, 1.0),
        PD("sound.intake_gain", "x", "Intake radiation level trim", sound.intakeGain, 1.0),
        PD("sound.body_gain", "x", "Combustion/structure noise trim", sound.bodyGain, 1.0),
        PD("sound.mech_gain", "x", "Mechanical (valvetrain, slap) noise trim", sound.mechGain, 1.0),
        PD("sound.fin_ringing", "x", "Cooling-fin ringing amount (air cooled)", sound.finRinging, 1.0),
        PN("sound.cam_teeth", "Timing drive mesh orders (0=off)", sound.camTeeth),
        PN("sound.primary_teeth", "Primary gear mesh orders (0=off)", sound.primaryTeeth),

        PD("boost.max_boost", "bar", "Peak gauge boost pressure (turbo / supercharger)", boost.maxBoostBar, 1.0),
        PD("boost.spool_rpm", "rpm", "Turbo spool midpoint RPM", boost.spoolRpm, 1.0),
        PD("boost.spool_tau", "s", "Turbo rotational lag time constant", boost.spoolTau, 1.0),
        PD("boost.whistle_gain", "x", "Turbo spool whistle / supercharger whine level", boost.whistleGain, 1.0),
        PD("boost.bov_flutter", "0..1", "Turbo lift-off sound: 0=clean BOV hiss, 1=surge flutter", boost.bovFlutter, 1.0),
        PD("boost.intercooler_eff", "0..1", "Intercooler effectiveness (reduces charge heating)", boost.intercoolerEff, 1.0),
    };
    return d;
}

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

bool parseNumber(const std::string& v, double& out) {
    std::string t = trim(v);
    std::string l; for (char ch : t) l += (char)std::tolower((unsigned char)ch);
    if (l == "true" || l == "yes" || l == "on") { out = 1; return true; }
    if (l == "false" || l == "no" || l == "off") { out = 0; return true; }
    try { size_t idx; out = std::stod(t, &idx); return idx == t.size(); } catch (...) { return false; }
}

bool parseList(const std::string& v, std::vector<double>& out) {
    out.clear();
    std::stringstream ss(v); std::string item;
    while (std::getline(ss, item, ',')) {
        double x; if (!parseNumber(item, x)) return false; out.push_back(x);
    }
    return !out.empty();
}

} // namespace

std::vector<ParamInfo> paramList() {
    std::vector<ParamInfo> v;
    v.push_back({"name", "text", "Engine name"});
    v.push_back({"description", "text", "Free text description"});
    v.push_back({"category", "car|bike", "Vehicle category (affects mic positions, vehicle)"});
    v.push_back({"fire_angles", "deg list", "Firing TDC crank angle per cylinder (0..720), e.g. 0,180,540,360"});
    v.push_back({"bank_angles", "deg list", "Cylinder axis angle per cylinder"});
    v.push_back({"banks", "int list", "Bank index per cylinder"});
    v.push_back({"exhaust.groups", "list", "Collector groups, cylinders joined with '+', e.g. 0+3,1+2"});
    v.push_back({"exhaust.header_lengths", "mm list", "Per-cylinder header length (unequal-length headers)"});
    v.push_back({"vehicle.gears", "list", "Gear ratios, e.g. 3.5,2.0,1.4,1.0"});
    v.push_back({"boost.type", "none|turbo|supercharger", "Forced induction type"});
    for (auto& d : defs()) v.push_back({d.key, d.unit, d.help});
    return v;
}

bool setParam(EngineConfig& c, const std::string& keyIn, const std::string& value, std::string& err) {
    std::string key = trim(keyIn);
    std::string val = trim(value);
    if (key == "name") { c.name = val; return true; }
    if (key == "description") { c.description = val; return true; }
    if (key == "category") {
        if (val != "car" && val != "bike") { err = "category must be car or bike"; return false; }
        c.category = val; return true;
    }
    if (key == "boost.type") {
        std::string l; for (char ch : val) l += (char)std::tolower((unsigned char)ch);
        if (l == "sc") l = "supercharger";
        if (l != "none" && l != "turbo" && l != "supercharger") {
            err = "boost.type must be none, turbo, or supercharger"; return false;
        }
        c.boost.type = l; return true;
    }
    if (key == "fire_angles") {
        std::vector<double> f; if (!parseList(val, f)) { err = "bad list for fire_angles"; return false; }
        std::vector<double> b; std::vector<int> bk;
        for (size_t i = 0; i < f.size(); ++i) {
            b.push_back(i < c.cylinders.size() ? c.cylinders[i].bankAngle : 0);
            bk.push_back(i < c.cylinders.size() ? c.cylinders[i].bank : 0);
        }
        setCylinders(c, b, f, bk);
        if (c.exhaust.groups.size()) {
            bool ok = true;
            for (auto& g : c.exhaust.groups) for (int i : g) if (i >= (int)f.size()) ok = false;
            if (!ok) c.exhaust.groups.clear();
        }
        return true;
    }
    if (key == "bank_angles" || key == "banks" || key == "exhaust.header_lengths") {
        std::vector<double> f; if (!parseList(val, f)) { err = "bad list for " + key; return false; }
        if (f.size() != c.cylinders.size()) { err = key + " needs one value per cylinder (set fire_angles first)"; return false; }
        for (size_t i = 0; i < f.size(); ++i) {
            if (key == "bank_angles") c.cylinders[i].bankAngle = f[i];
            else if (key == "banks") c.cylinders[i].bank = (int)f[i];
            else c.cylinders[i].headerLength = f[i] * 1e-3;
        }
        return true;
    }
    if (key == "vehicle.gears") {
        std::vector<double> f; if (!parseList(val, f)) { err = "bad gear list"; return false; }
        c.vehicle.gears = f; return true;
    }
    if (key == "exhaust.groups") {
        std::vector<std::vector<int>> groups;
        std::stringstream ss(val); std::string g;
        while (std::getline(ss, g, ',')) {
            std::vector<int> grp; std::stringstream gs(g); std::string it;
            while (std::getline(gs, it, '+')) { double x; if (!parseNumber(it, x)) { err = "bad exhaust.groups"; return false; } grp.push_back((int)x); }
            groups.push_back(grp);
        }
        c.exhaust.groups = groups; return true;
    }
    for (auto& d : defs()) {
        if (key == d.key) {
            double x; if (!parseNumber(val, x)) { err = "value for " + key + " is not a number: " + val; return false; }
            d.set(c, x); return true;
        }
    }
    err = "unknown parameter '" + key + "' (see `soundsim params`)";
    return false;
}

std::string getParam(const EngineConfig& c, const std::string& key) {
    for (auto& d : defs()) if (key == d.key) { std::ostringstream o; o << d.get(c); return o.str(); }
    return "";
}

bool loadConfigFile(const std::string& path, EngineConfig& c, std::string& err) {
    std::ifstream f(path);
    if (!f) { err = "cannot open " + path; return false; }
    std::string line; int ln = 0; bool first = true;
    while (std::getline(f, line)) {
        ++ln;
        auto hash = line.find('#'); if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line); if (line.empty()) continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) { err = path + ":" + std::to_string(ln) + ": expected key = value"; return false; }
        std::string k = trim(line.substr(0, eq)), v = trim(line.substr(eq + 1));
        if (k == "base") {
            if (!first) { err = path + ": 'base' must be the first entry"; return false; }
            if (!getPreset(v, c)) { err = path + ": unknown base preset '" + v + "'"; return false; }
            first = false; continue;
        }
        first = false;
        std::string e;
        if (!setParam(c, k, v, e)) { err = path + ":" + std::to_string(ln) + ": " + e; return false; }
    }
    return true;
}

static bool hasCustomHeaders(const EngineConfig& c) {
    return std::any_of(c.cylinders.begin(), c.cylinders.end(),
                       [](const CylinderSpec& cy) { return cy.headerLength > 0; });
}

std::string describeConfig(const EngineConfig& c) {
    std::ostringstream o;
    o << std::fixed;
    const int n = c.numCylinders();
    o << c.name << " — " << c.description << "\n";
    o << "  layout        : " << c.layoutName() << " (" << c.category << ")"
      << (c.airCooled ? ", air cooled" : ", liquid cooled") << (c.carbureted ? ", carburetted" : ", fuel injected") << "\n";
    o << std::setprecision(1);
    o << "  displacement  : " << c.displacement() * 1e6 << " cc  (bore " << c.bore * 1e3 << " x stroke " << c.stroke * 1e3
      << " mm, rod " << c.conrod * 1e3 << " mm)\n";
    o << "  compression   : " << c.compression << ":1\n";
    o << "  valvetrain    : " << c.valves.intakeCount << "x" << c.valves.intakeDia * 1e3 << " mm intake / "
      << c.valves.exhaustCount << "x" << c.valves.exhaustDia * 1e3 << " mm exhaust;  IVO " << c.valves.ivoBTDC
      << " BTDC, IVC " << c.valves.ivcABDC << " ABDC, EVO " << c.valves.evoBBDC << " BBDC, EVC " << c.valves.evcATDC << " ATDC\n";
    o << "  firing angles : ";
    std::vector<std::pair<double, int>> order;
    for (int i = 0; i < n; ++i) order.push_back({c.cylinders[i].fireAngle, i});
    std::sort(order.begin(), order.end());
    for (auto& p : order) o << "cyl" << p.second + 1 << "@" << (int)std::lround(p.first) << " ";
    o << "\n  intervals     : ";
    for (double d : firingIntervals(c)) o << (int)std::lround(d) << " ";
    o << "deg\n";
    o << "  crank pins    : ";
    for (int i = 0; i < n; ++i) o << (int)std::lround(c.cylinders[i].crankPin) << " ";
    o << "deg   bank angles: ";
    for (int i = 0; i < n; ++i) o << c.cylinders[i].bankAngle << " ";
    o << "\n";
    o << "  intake        : " << (c.intake.itb ? "individual throttles " : "single throttle ") << c.intake.throttleDia * 1e3 << " mm";
    if (!c.intake.itb) o << ", plenum " << c.intake.plenumVolume * 1e3 << " L";
    o << ", runners " << c.intake.runnerLength * 1e3 << "x" << c.intake.runnerDia * 1e3 << " mm, airbox " << c.intake.airboxVolume * 1e3 << " L\n";
    o << "  exhaust       : headers ";
    if (hasCustomHeaders(c)) {
        for (int i = 0; i < n; ++i) o << (i ? "/" : "") << c.headerLength(i) * 1e3;
    } else {
        o << c.exhaust.headerLength * 1e3;
    }
    o << "x" << c.exhaust.headerDia * 1e3 << " mm, groups ";
    for (auto& g : c.exhaust.groups) { o << "["; for (size_t k = 0; k < g.size(); ++k) o << (k ? "+" : "") << g[k] + 1; o << "]"; }
    o << (c.exhaust.dual ? " dual" : " merged") << (c.exhaust.crossover ? " +H-pipe" : "");
    if (c.exhaust.mufflerChambers == 0) o << ", straight-through";
    else o << ", muffler " << c.exhaust.mufflerChambers << " chamber(s) " << c.exhaust.mufflerLength * 1e3 << "x" << c.exhaust.mufflerDia * 1e3 << " mm";
    o << "\n";
    if (c.boost.enabled()) {
        o << "  aspiration    : " << (c.boost.isTurbo() ? "turbocharged" : "supercharged")
          << " (" << std::setprecision(2) << c.boost.maxBoostBar << " bar max";
        if (c.boost.isTurbo()) o << ", spool ~" << std::setprecision(0) << c.boost.spoolRpm << " rpm, tau " << std::setprecision(2) << c.boost.spoolTau << " s";
        o << ", IC eff " << std::setprecision(0) << c.boost.intercoolerEff * 100 << "%)\n";
    }
    o << std::setprecision(0);
    o << "  speeds        : idle " << c.idleRpm << ", redline " << c.redlineRpm << ", limiter " << c.limiterRpm
      << (c.limiterSparkCut ? " (spark cut)" : " (fuel cut)") << " rpm\n";
    o << std::setprecision(1);
    double fo = c.firingOrder();
    o << "  firing freq   : " << c.idleRpm / 60.0 * fo << " Hz at idle, " << c.redlineRpm / 60.0 * fo
      << " Hz at redline (order " << fo << ")\n";
    o << std::setprecision(3);
    o << "  inertia       : " << c.flywheelInertia << " kg m^2, recip mass " << c.recipMass << " kg/cyl\n";
    return o.str();
}

std::string exportConfig(const EngineConfig& c) {
    std::ostringstream o;
    o << "# soundsim engine configuration\n";
    o << "name = " << c.name << "\n";
    o << "description = " << c.description << "\n";
    o << "category = " << c.category << "\n\n";

    o << "# Cylinder layout & firing order\n";
    o << "fire_angles = ";
    for (size_t i = 0; i < c.cylinders.size(); ++i) o << (i ? "," : "") << c.cylinders[i].fireAngle;
    o << "\nbank_angles = ";
    for (size_t i = 0; i < c.cylinders.size(); ++i) o << (i ? "," : "") << c.cylinders[i].bankAngle;
    o << "\nbanks = ";
    for (size_t i = 0; i < c.cylinders.size(); ++i) o << (i ? "," : "") << c.cylinders[i].bank;
    o << "\n";
    if (hasCustomHeaders(c)) {
        o << "exhaust.header_lengths = ";
        for (int i = 0; i < c.numCylinders(); ++i) o << (i ? "," : "") << c.headerLength(i) * 1e3;
        o << "\n";
    }
    o << "exhaust.groups = ";
    for (size_t g = 0; g < c.exhaust.groups.size(); ++g) {
        if (g) o << ",";
        for (size_t k = 0; k < c.exhaust.groups[g].size(); ++k) o << (k ? "+" : "") << c.exhaust.groups[g][k];
    }
    o << "\nvehicle.gears = ";
    for (size_t i = 0; i < c.vehicle.gears.size(); ++i) o << (i ? "," : "") << c.vehicle.gears[i];
    o << "\nboost.type = " << c.boost.type << "\n";

    std::string prevGrp;
    for (auto& d : defs()) {
        std::string k = d.key;
        std::string grp = k.find('.') == std::string::npos ? "core" : k.substr(0, k.find('.'));
        if (grp != prevGrp) { o << "\n# " << grp << "\n"; prevGrp = grp; }
        double v = d.get(c);
        if (std::string(d.unit) == "bool") o << k << " = " << (v != 0 ? "true" : "false") << "\n";
        else o << k << " = " << v << "\n";
    }
    return o.str();
}

std::vector<std::pair<std::string, std::string>> tuneList() {
    return {
        {"stock",        "Factory preset configuration as designed"},
        {"sport",        "Freer-flowing 1-chamber sport exhaust, sharper rasp & subtle overrun crackle"},
        {"straight",     "Straight-piped (0 muffler chambers), maximum rasp & sharp pops"},
        {"track",        "High-CR (+1.0), light flywheel (-25%), quickshifter, sport pipe & spark-cut limiter"},
        {"crackle",      "Aggressive overrun pop-and-bang tune (DFCO off, crackle ignition, spark-cut)"},
        {"quiet",        "Refined 2-chamber high-absorption touring exhaust with smooth tone"},
        {"turbo",        "Bolt-on 1.1 bar turbocharger with BOV surge flutter (auto-lowers CR for boost)"},
        {"supercharged", "Bolt-on 0.75 bar Roots supercharger with rotor whine"},
    };
}

bool applyTune(EngineConfig& c, const std::string& tuneName, std::string& err) {
    std::string t;
    for (char ch : tuneName) t += (char)std::tolower((unsigned char)ch);
    if (t.empty() || t == "stock") return true;
    if (t == "sport") {
        c.exhaust.mufflerChambers = std::min(c.exhaust.mufflerChambers, 1);
        c.exhaust.mufflerAbsorption = std::min(c.exhaust.mufflerAbsorption, 0.30);
        c.exhaust.rasp = std::max(c.exhaust.rasp, 1.15);
        c.exhaust.crackle = std::max(c.exhaust.crackle, 0.35);
        c.exhaust.popRate = std::max(c.exhaust.popRate, 12.0);
        return true;
    }
    if (t == "straight" || t == "open") {
        c.exhaust.mufflerChambers = 0;
        c.exhaust.rasp = std::max(c.exhaust.rasp, 1.35);
        c.exhaust.crackle = std::max(c.exhaust.crackle, 0.50);
        c.exhaust.popRate = std::max(c.exhaust.popRate, 20.0);
        c.exhaust.valveTurbulence = std::max(c.exhaust.valveTurbulence, 1.25);
        return true;
    }
    if (t == "track" || t == "race") {
        c.compression = std::min(14.5, c.compression + (c.boost.enabled() ? 0.3 : 1.0));
        c.flywheelInertia *= 0.75;
        c.exhaust.mufflerChambers = std::min(c.exhaust.mufflerChambers, 1);
        c.exhaust.mufflerAbsorption = std::min(c.exhaust.mufflerAbsorption, 0.25);
        c.exhaust.rasp = std::max(c.exhaust.rasp, 1.30);
        c.exhaust.crackle = std::max(c.exhaust.crackle, 0.55);
        c.exhaust.popRate = std::max(c.exhaust.popRate, 18.0);
        c.limiterSparkCut = true;
        c.vehicle.quickshifter = true;
        return true;
    }
    if (t == "crackle" || t == "pops") {
        c.decelFuelCut = false;
        c.limiterSparkCut = true;
        c.exhaust.crackle = 0.90;
        c.exhaust.popRate = std::max(c.exhaust.popRate, 32.0);
        c.exhaust.mufflerChambers = std::min(c.exhaust.mufflerChambers, 1);
        c.exhaust.mufflerAbsorption = std::min(c.exhaust.mufflerAbsorption, 0.32);
        c.exhaust.rasp = std::max(c.exhaust.rasp, 1.15);
        return true;
    }
    if (t == "quiet" || t == "touring") {
        c.exhaust.mufflerChambers = 2;
        c.exhaust.mufflerLength = std::max(c.exhaust.mufflerLength, 0.70);
        c.exhaust.mufflerDia = std::max(c.exhaust.mufflerDia, 0.130);
        c.exhaust.mufflerAbsorption = 0.52;
        c.exhaust.rasp = 0.55;
        c.exhaust.crackle = 0.0;
        c.exhaust.popRate = 0.0;
        return true;
    }
    if (t == "turbo") {
        c.compression = std::min(c.compression, 9.0);
        c.boost = {"turbo", 1.10, std::max(2200.0, c.redlineRpm * 0.40), 0.38, 1.15, 0.75, 0.74};
        c.exhaust.crackle = std::max(c.exhaust.crackle, 0.50);
        c.exhaust.popRate = std::max(c.exhaust.popRate, 16.0);
        c.limiterSparkCut = true;
        c.vehicle.clutchTorque *= 1.6;
        return true;
    }
    if (t == "supercharged" || t == "sc") {
        c.compression = std::min(c.compression, 9.6);
        c.boost = {"supercharger", 0.75, 2000.0, 0.05, 1.30, 0.0, 0.68};
        c.vehicle.clutchTorque *= 1.5;
        return true;
    }
    err = "unknown tune '" + tuneName + "' (try: stock, sport, straight, track, crackle, quiet, turbo, supercharged)";
    return false;
}

} // namespace ss
