#pragma once
#include <vector>
#include <string>
#include "core/config.hpp"
#include "core/dsp.hpp"
#include "core/rng.hpp"
#include "sim/network.hpp"

namespace ss {

enum class LoadMode { Free, Dyno, Vehicle };
enum class SourceKind { Exhaust = 0, Intake = 1, Body = 2 };
constexpr int kNumSourceKinds = 3;

struct SourceInfo { std::string name; SourceKind kind; double x, y, z; };

// Single-zone, filling-and-emptying cylinder model.
struct Cylinder {
    // geometry
    double A = 0, a = 0, l = 0, Vc = 0, Vd = 0, fireAngle = 0;
    // thermodynamic state
    double m = 0, T = 300, p = kP0, V = 0, mFresh = 0;
    double back = 0;                      // exhaust gas pushed into intake during overlap
    double pCc = kP0, vCc = 0;            // crankcase pressure/volume (two-stroke)
    double trim = 1.0;                    // slight organic cylinder-to-cylinder burn trim
    double phi = 0;                       // cycle angle, 0 = firing TDC
    double mdotI = 0, mdotE = 0;          // valve mass flows (+ = out of cylinder)
    bool rotary = false;                  // sinusoidal Wankel chamber volume law
    // charge / combustion
    bool fueled = false; double fuelFrac = 0, lambda = 1;
    bool sparkArmed = false, misfire = false, burning = false, firedThisCycle = false;
    double sparkAngle = 700, burnDur = 45, delay = 10, Q = 0, burnClock = 0, xb = 0, mFreshAtSpark = 0;
    double residual = 0.1;
    double pIvc = kP0, VIvc = 1e-4, TIvc = 340.0; // trapped state at IVC for Woschni motored pressure
    // diagnostics
    double peakP = 0, lastPeakP = 0, cycleWork = 0, lastImep = 0, pPrevAc = kP0;
    double lastSparkAdv = 0;

    double x(double phiDeg) const {
        double th = deg2rad(phiDeg);
        if (rotary) return a * (1.0 - std::cos(th));
        double s = std::sin(th);
        return a * (1 - std::cos(th)) + l - std::sqrt(l * l - a * a * s * s);
    }
    double dxdth(double phiDeg) const {          // m / rad (exact slider-crank velocity)
        double th = deg2rad(phiDeg), s = std::sin(th);
        if (rotary) return a * s;
        double c = std::cos(th);
        return a * s + a * a * s * c / std::sqrt(l * l - a * a * s * s);
    }
    double d2xdth2(double phiDeg) const {        // m / rad^2 (exact slider-crank acceleration)
        double th = deg2rad(phiDeg);
        if (rotary) return a * std::cos(th);
        double s = std::sin(th), c = std::cos(th);
        double r2 = l * l - a * a * s * s;
        double r = std::sqrt(r2);
        return a * c + a * a * ((c * c - s * s) / r + (a * a * s * s * c * c) / (r2 * r));
    }
    double volume(double phiDeg) const { return Vc + A * x(phiDeg); }
};

struct Telemetry {
    double time = 0, rpm = 0, throttle = 0, brake = 0, torque = 0, powerKw = 0, map = kP0, boostBar = 0, lambda = 1, spark = 0;
    double load = 0, imep = 0, peakPressure = 0, speedKmh = 0, accelG = 0, clutch = 1, idleValve = 0;
    int gear = 0;
    bool limiter = false, running = false, fuelCut = false, starter = false;
    int afterfires = 0, misfires = 0;
};

// Accumulators for dyno measurements.
struct DynoAccum {
    double torqueSum = 0; long samples = 0;
    double freshAirSum = 0; long ivcCount = 0;
    double imepSum = 0, peakPSum = 0; long cycles = 0;
    void reset() { *this = DynoAccum{}; }
};

class EngineSim {
public:
    EngineSim(const EngineConfig& cfg, double simRate, uint64_t seed, bool acoustics = true);

    void startRunning(double rpm);     // warm state, spinning at rpm
    void step();                       // advance one sample at the simulation rate

    // ---- controls
    void setThrottle(double t) { throttleCmd_ = clampd(t, 0, 1); }
    double throttleCmd() const { return throttleCmd_; }
    void setBrake(double b) { brakeCmd_ = clampd(b, 0, 1); }
    double brakeCmd() const { return brakeCmd_; }
    void setIgnition(bool on) { ignition_ = on; }
    bool ignition() const { return ignition_; }
    void setStarter(bool on) { starter_ = on; }
    void setSparkCut(bool on) { sparkCutReq_ = on; }      // quickshifter / launch control
    void setLoadMode(LoadMode m);
    LoadMode loadMode() const { return mode_; }
    void setDynoRpm(double r) { dynoRpm_ = std::max(0.0, r); }
    void setGear(int g);
    int gear() const { return gear_; }
    int numGears() const { return (int)cfg_.vehicle.gears.size(); }
    void setClutch(double c) { clutch_ = clampd(c, 0, 1); }
    double clutch() const { return clutch_; }
    void setVehicleSpeed(double mps) { vehSpeed_ = std::max(0.0, mps); }
    double vehicleSpeed() const { return vehSpeed_; }

    // ---- state
    double rpm() const { return omega_ * 60.0 / (2 * kPi); }
    double time() const { return time_; }
    double simRate() const { return fs_; }
    const EngineConfig& config() const { return cfg_; }
    const Telemetry& telemetry() const { return tel_; }
    const std::vector<SourceInfo>& sources() const { return sources_; }
    const std::vector<double>& sourceSignals() const { return srcSig_; }
    const std::vector<Cylinder>& cylinders() const { return cyl_; }
    DynoAccum& dyno() { return acc_; }
    double brakeTorqueInstant() const { return brakeTorque_; }
    std::string networkError() const { return netError_; }
    double gearRatio(int g) const;

private:
    void build();
    void updateEcu(double dt);
    void advanceCylinder(int i, double dphi);
    void advanceTwoStroke(int i, double dphi);
    void onIntakeClose(Cylinder& c);
    void onSpark(Cylinder& c, int i);
    double valveFlow(Cylinder& c, double area, PipeEnd e, double turb = 0.0);
    double valveArea(double phi, bool intake) const;
    void acoustics();
    void triggerAfterfire(int group, double fuelKg);
    double wrapCycle(double d) const {
        double m = std::fmod(d, cylCycle_);
        return m < 0 ? m + cylCycle_ : m;
    }
    bool crossedCycle(double a0, double da, double target) const {
        if (da <= 0) return false;
        double rel = target - a0;
        if (rel <= 0) rel += cylCycle_;
        return rel <= da;
    }

    EngineConfig cfg_;
    double fs_, dt_;
    Rng rng_;
    bool acousticsOn_;
    AcousticNetwork net_;
    std::string netError_;

    std::vector<Cylinder> cyl_;
    std::vector<PipeEnd> intakeEnd_, exhaustEnd_;
    std::vector<int> cylGroup_;          // exhaust group per cylinder
    std::vector<int> groupJunction_;     // junction id per exhaust group
    std::vector<double> groupFuel_;      // unburnt fuel pool per group (kg)
    struct Pop { int junction; double env, tail, rise, tau, peak; };
    std::vector<Pop> pops_;
    int intakeOpen_ = -1, plenum_ = -1;
    std::vector<int> exhaustOpens_;
    std::vector<int> throttles_;

    // cam / port events (cycle degrees)
    double cylCycle_ = 720.0, phaseNorm_ = 1.0;
    double ivo_, ivc_, evo_, evc_, ivDur_, evDur_;
    double intakeCurtain_, intakeThroat_, exhaustCurtain_, exhaustThroat_;

    // crank
    double theta_ = 0, omega_ = 0, J_;
    double brakeTorque_ = 0, torqueAvg_ = 0;
    double time_ = 0, heat_ = 0.35;

    // ECU
    int ecuDiv_ = 16, ecuCount_ = 0;
    double throttleCmd_ = 0, throttleAct_ = 0, brakeCmd_ = 0, brakeAct_ = 0;
    bool ignition_ = true, starter_ = false, sparkCutReq_ = false;
    bool limiterActive_ = false, dfcoActive_ = false, prevDfco_ = false, fuelOn_ = true, sparkOn_ = true;
    double lambdaTarget_ = 1.0;
    double idleArea_ = 0, idleFF_ = 0, idleInt_ = 0, throttleFull_ = 0, dashpot_ = 0, prevThrAct_ = 0;
    double load_ = 0.3;
    double wallTemp_, woschniW_ = 5, woschniC_ = 10, sparkShown_ = 0;
    double frictionTorqueBase_ = 0;
    double starterTorque_ = 0;
    int afterfireCount_ = 0, misfireCount_ = 0;

    // forced induction
    double turboSpeed_ = 0, boostBar_ = 0, chargeTemp_ = 310, scTorque_ = 0;
    double prevThrForBov_ = 0, bovAmp_ = 0, bovTime_ = 0, bovDur_ = 0, bovPhase_ = 0, boostWob_ = 0;
    double boostWhinePhase_ = 0;
    Biquad bovBP_, turboAirBP_;

    // drivetrain
    LoadMode mode_ = LoadMode::Free;
    double dynoRpm_ = 3000;
    int gear_ = 0; double clutch_ = 1.0, vehSpeed_ = 0, accelG_ = 0;

    // acoustics
    std::vector<SourceInfo> sources_;
    std::vector<double> srcSig_;
    int bodySrc_ = 0, intakeSrc_ = 0;
    std::vector<Biquad> bodyModes_; std::vector<double> bodyModeGain_;
    std::vector<Biquad> finModes_; std::vector<double> finModeGain_;
    Biquad hissBP_;
    std::vector<Biquad> jetBP_;
    double mechImpulse_ = 0, finImpulse_ = 0;
    double whinePhase_ = 0, primaryPhase_ = 0, starterPhase_ = 0;

    DynoAccum acc_;
    Telemetry tel_;
};

} // namespace ss
