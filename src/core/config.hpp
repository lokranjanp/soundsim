#pragma once
#include <string>
#include <vector>
#include <functional>

namespace ss {

// All values are SI internally (m, m^3, kg, K, deg for angles). The CLI/config-file layer
// converts from friendlier units (mm, litres) — see paramList().

struct CylinderSpec {
    double bankAngle = 0;     // deg, cylinder axis angle (0 = vertical/inline)
    double fireAngle = 0;     // deg in [0,720): crank angle at this cylinder's firing TDC
    double crankPin = 0;      // deg, derived from bank and fire angle (informational)
    int bank = 0;             // bank index (V / boxer engines)
    double headerLength = -1; // m, < 0 -> use exhaust.headerLength (allows unequal-length headers)
};

struct ValveSpec {
    int intakeCount = 2;  double intakeDia = 0.033;  double intakeLift = 0.0095;
    double ivoBTDC = 10;  double ivcABDC = 45;      // intake opens before TDC / closes after BDC
    int exhaustCount = 2; double exhaustDia = 0.028; double exhaustLift = 0.009;
    double evoBBDC = 45;  double evcATDC = 10;      // exhaust opens before BDC / closes after TDC
    double cd = 0.62;     // valve discharge coefficient
};

struct IntakeSpec {
    bool itb = false;              // individual throttle bodies / carbs (one per cylinder)
    double throttleDia = 0.060;    // per throttle
    double plenumVolume = 0.003;   // shared plenum (non-ITB)
    double throttleBodyLength = 0.12;
    double runnerLength = 0.30, runnerDia = 0.038;
    double airboxVolume = 0.008;
    double snorkelLength = 0.25, snorkelDia = 0.060;
    double airTemp = 310;
};

struct ExhaustSpec {
    double headerLength = 0.5, headerDia = 0.040;
    std::vector<std::vector<int>> groups;   // cylinders (0-based) merging into each collector
    double collectorLength = 0.3, collectorDia = 0.050;
    bool dual = false;                      // every group keeps its own muffler + tailpipe
    bool crossover = false;                 // H-pipe between the two systems (dual only)
    double crossoverLength = 0.25, crossoverDia = 0.050;
    double midLength = 1.0, midDia = 0.055;
    int mufflerChambers = 1;                // 0 = straight-through (no muffler)
    double mufflerLength = 0.45, mufflerDia = 0.14, mufflerAbsorption = 0.6;
    double tailLength = 0.4, tailDia = 0.055;
    double headerTemp = 900, tailTemp = 600;
    double popRate = 0;                     // 1/s afterfire hazard for unburnt fuel in the exhaust
    double rasp = 0.9;                      // nonlinear wave steepening (0 = smooth .. 1.5 = race rasp)
    double crackle = 0.0;                   // 0..1 overrun crackle-tune late ignition bangs
    double valveTurbulence = 1.0;           // turbulent blowdown roughness at exhaust valve
};

struct VehicleSpec {
    double mass = 1450;                     // kg incl. driver/rider
    double wheelRadius = 0.315;
    std::vector<double> gears{3.5, 2.0, 1.4, 1.05, 0.82};
    double finalDrive = 4.1;                // everything after the gearbox (incl. bike primary drive)
    double cdA = 0.65, crr = 0.012;
    double clutchTorque = 450;              // Nm
    bool quickshifter = false;
};

struct SoundSpec {
    double exhaustGain = 1, intakeGain = 1, bodyGain = 1, mechGain = 1;
    double finRinging = 0;                  // 0 liquid cooled .. 1+ strongly ringing cooling fins
    int camTeeth = 0;                       // timing chain/gear whine (teeth per crank rev), 0 = off
    int primaryTeeth = 0;                   // straight-cut primary gear whine (bikes), 0 = off
};

struct BoostSpec {
    std::string type = "none";              // "none", "turbo", "supercharger"
    double maxBoostBar = 0.0;               // target gauge boost (bar)
    double spoolRpm = 2800.0;               // turbo spool midpoint RPM
    double spoolTau = 0.42;                 // turbo spool lag (s)
    double whistleGain = 1.0;               // turbo whistle / supercharger whine level
    double bovFlutter = 0.55;               // 0 = clean BOV hiss .. 1 = rally surge flutter
    double intercoolerEff = 0.72;           // intercooler effectiveness (0..0.95)
    bool enabled() const { return type != "none" && maxBoostBar > 0.01; }
    bool isTurbo() const { return type == "turbo" && maxBoostBar > 0.01; }
    bool isSupercharger() const { return type == "supercharger" && maxBoostBar > 0.01; }
};

struct EngineConfig {
    std::string name, description, category = "car";
    std::vector<CylinderSpec> cylinders;
    double bore = 0.086, stroke = 0.086, conrod = 0.14, compression = 10.5;
    ValveSpec valves; IntakeSpec intake; ExhaustSpec exhaust; VehicleSpec vehicle; SoundSpec sound;
    BoostSpec boost;
    double flywheelInertia = 0.15;          // kg m^2 (crank + flywheel + clutch)
    double recipMass = 0.45;                // kg per cylinder (piston, pin, rings, small end)
    bool airCooled = false, carbureted = false, decelFuelCut = true, limiterSparkCut = false;
    bool twoStroke = false, rotary = false;
    double idleRpm = 800, redlineRpm = 6500, limiterRpm = 6700;
    double burnDuration = 45;               // deg 0-100% burn at 3000 rpm, stoich, low residual
    double cyclicVariability = 0.05;        // sigma of cycle-to-cycle burn variation
    double frictionScale = 1.0;
    double wallTemp = 0;                    // K, 0 = auto (liquid 440 K, air 520 K)
    double knockCR = 0;                     // 0 = auto

    int numCylinders() const { return (int)cylinders.size(); }
    double headerLength(int cylinder) const {
        double length = cylinders[cylinder].headerLength;
        return length > 0 ? length : exhaust.headerLength;
    }
    double cycleDegrees() const { return twoStroke ? 360.0 : (rotary ? 1080.0 : 720.0); }
    double firingOrder() const {
        if (twoStroke) return (double)numCylinders();
        if (rotary) return (double)numCylinders() / 3.0;
        return (double)numCylinders() / 2.0;
    }
    double pistonArea() const;
    double displacement() const;            // m^3 total (rotary uses standard 2-chamber-per-rotor convention)
    bool isBike() const { return category == "bike"; }
    std::string layoutName() const;
};

// Presets & one-word tuning bundles (granular --set overrides still apply on top)
const std::vector<EngineConfig>& presets();
const std::vector<std::string>& presetAliases(const std::string& name);
bool getPreset(const std::string& name, EngineConfig& out);
std::vector<std::pair<std::string, std::string>> tuneList();
bool applyTune(EngineConfig& c, const std::string& tuneName, std::string& err);

// Derive crank pins, defaults and sanity checks. Returns empty string when OK.
std::string finalizeConfig(EngineConfig& c);

// Parameter overrides ("--set key=value" / config files)
struct ParamInfo { std::string key, unit, help; };
std::vector<ParamInfo> paramList();
bool setParam(EngineConfig& c, const std::string& key, const std::string& value, std::string& err);
std::string getParam(const EngineConfig& c, const std::string& key);
bool loadConfigFile(const std::string& path, EngineConfig& c, std::string& err);

std::string describeConfig(const EngineConfig& c);
std::string exportConfig(const EngineConfig& c);
std::vector<double> firingIntervals(const EngineConfig& c);

// Helper used by presets: assigns cylinders from bank angles and firing angles.
void setCylinders(EngineConfig& c, const std::vector<double>& bankAngles,
                  const std::vector<double>& fireAngles, const std::vector<int>& banks = {});

} // namespace ss
