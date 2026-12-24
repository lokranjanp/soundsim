#include "engine.hpp"
#include <cmath>
#include <algorithm>

namespace ss {

namespace {
constexpr double kChokeFlux = 228.0;      // kg/s per m^2 of effective area, choked ambient air (310 K)
constexpr double kIdleVacuum = -0.84 * kP0; // plenum gauge pressure where the idle bypass opens
constexpr double kCombToPa = 2.6e-7;      // structure transfer: Pa @1 m per N/s of gas-force rate
constexpr double kMechToPa = 1.6e-6;      // mechanical impact transfer (valves, slap, injectors, fins)
constexpr double kPopFraction = 0.25;     // share of afterfire heat converted into a pressure pulse

// Temperature-dependent constant-volume heat capacity for air / combustion products (J/(kg K)).
// Approximates JANAF curve: ~740 at 300 K, ~895 at 1000 K, ~1170 at 2250 K.
inline double cvCyl(double T) {
    return 740.0 + 0.22 * clampd(T - 300.0, 0.0, 2900.0);
}
inline double cpCyl(double T) { return cvCyl(T) + kR; }
inline double gammaCyl(double T) { double cv = cvCyl(T); return (cv + kR) / cv; }
}

EngineSim::EngineSim(const EngineConfig& cfg, double fs, uint64_t seed, bool acoustics)
    : cfg_(cfg), fs_(fs), dt_(1.0 / fs), rng_(seed), acousticsOn_(acoustics), net_(fs) {
    build();
}

double EngineSim::gearRatio(int g) const {
    if (g <= 0 || g > numGears()) return 0;
    return cfg_.vehicle.gears[g - 1] * cfg_.vehicle.finalDrive;
}

void EngineSim::setGear(int g) {
    int ng = std::clamp(g, 0, numGears());
    if (ng != gear_ && omega_ > 30.0) {
        mechImpulse_ += 2400.0 * cfg_.sound.mechGain; // dog/synchro gear engagement clunk
    }
    gear_ = ng;
}

void EngineSim::setLoadMode(LoadMode m) {
    if (m == LoadMode::Dyno && mode_ != LoadMode::Dyno) dynoRpm_ = rpm();
    mode_ = m;
}

void EngineSim::build() {
    const int n = cfg_.numCylinders();
    const double A = cfg_.pistonArea();
    const double Vd = A * cfg_.stroke;
    const auto& vt = cfg_.valves;

    cylCycle_ = cfg_.twoStroke ? 360.0 : 720.0;
    phaseNorm_ = cfg_.rotary ? (720.0 / 1080.0) : 1.0;

    cyl_.assign(n, Cylinder{});
    for (int i = 0; i < n; ++i) {
        Cylinder& c = cyl_[i];
        c.A = A; c.a = cfg_.stroke / 2; c.l = cfg_.conrod; c.Vd = Vd; c.Vc = Vd / (cfg_.compression - 1.0);
        c.rotary = cfg_.rotary;
        c.trim = 1.0 + 0.014 * rng_.bipolar();
        c.fireAngle = cfg_.cylinders[i].fireAngle * phaseNorm_;
        c.phi = wrapCycle(-c.fireAngle);
        c.V = c.volume(c.phi); c.T = kT0; c.p = kP0;
        c.pIvc = c.p; c.VIvc = c.V; c.TIvc = c.T;
        c.m = c.p * c.V / (kR * c.T); c.mFresh = c.m * 0.9; c.pPrevAc = c.p;
        c.vCc = 2.4 * c.Vd - (c.V - c.Vc); c.pCc = kP0;
    }

    // cam / port events in effective cylinder degrees (0 = firing TDC)
    if (cfg_.twoStroke) {
        evo_ = 180.0 - vt.evoBBDC; evc_ = 180.0 + vt.evoBBDC; evDur_ = evc_ - evo_;
        ivo_ = 180.0 - vt.ivcABDC; ivc_ = 180.0 + vt.ivcABDC; ivDur_ = ivc_ - ivo_;
    } else {
        double ivoStart = 360.0 - vt.ivoBTDC;
        ivo_ = ivoStart; ivc_ = 540.0 + vt.ivcABDC; ivDur_ = ivc_ - ivoStart;
        evo_ = 180.0 - vt.evoBBDC; evc_ = 360.0 + vt.evcATDC; evDur_ = evc_ - evo_;
        ivc_ = wrap720(ivc_); evc_ = wrap720(evc_);
    }
    intakeCurtain_ = vt.intakeCount * kPi * vt.intakeDia;
    intakeThroat_ = vt.intakeCount * 0.85 * kPi * vt.intakeDia * vt.intakeDia / 4.0;
    exhaustCurtain_ = vt.exhaustCount * kPi * vt.exhaustDia;
    exhaustThroat_ = vt.exhaustCount * 0.85 * kPi * vt.exhaustDia * vt.exhaustDia / 4.0;

    // ---------------- intake network
    const auto& in = cfg_.intake;
    const double Ti = in.airTemp;
    intakeEnd_.assign(n, {});
    int snork = net_.addPipe(in.snorkelLength, in.snorkelDia, Ti, kGammaAir);
    intakeOpen_ = net_.addOpenEnd({snork, 0});
    int airbox = net_.addVolume(in.airboxVolume, Ti, kGammaAir);
    net_.attachToVolume(airbox, {snork, 1});
    if (in.itb) {
        for (int i = 0; i < n; ++i) {
            int r = net_.addPipe(in.runnerLength, in.runnerDia, Ti, kGammaAir);
            throttles_.push_back(net_.addOrifice(airbox, {r, 0}, 0.78));
            intakeEnd_[i] = {r, 1};
        }
    } else {
        int tb = net_.addPipe(in.throttleBodyLength, in.throttleDia, Ti, kGammaAir);
        throttles_.push_back(net_.addOrifice(airbox, {tb, 0}, 0.78));
        plenum_ = net_.addVolume(in.plenumVolume, Ti, kGammaAir);
        net_.attachToVolume(plenum_, {tb, 1});
        for (int i = 0; i < n; ++i) {
            int r = net_.addPipe(in.runnerLength, in.runnerDia, Ti, kGammaAir);
            net_.attachToVolume(plenum_, {r, 0});
            intakeEnd_[i] = {r, 1};
        }
    }
    for (auto& e : intakeEnd_) net_.markExternal(e);

    // ---------------- exhaust network
    const auto& ex = cfg_.exhaust;
    auto Tat = [&](double f) { return lerp(ex.headerTemp, ex.tailTemp, f); };
    exhaustEnd_.assign(n, {});
    cylGroup_.assign(n, 0);
    std::vector<int> collectors;
    for (int g = 0; g < (int)ex.groups.size(); ++g) {
        std::vector<PipeEnd> ends;
        for (int ci : ex.groups[g]) {
            double L = cfg_.headerLength(ci);
            L *= (1.0 + 0.008 * rng_.bipolar()); // natural manufacturing variation avoids cloned phase
            int h = net_.addPipe(L, ex.headerDia, ex.headerTemp, kGammaExh, 0.0, true, ex.rasp);
            exhaustEnd_[ci] = {h, 0};
            net_.markExternal({h, 0});
            ends.push_back({h, 1});
            cylGroup_[ci] = g;
        }
        int col = net_.addPipe(ex.collectorLength, ex.collectorDia, Tat(0.2), kGammaExh, 0.0, true, ex.rasp);
        ends.push_back({col, 0});
        groupJunction_.push_back(net_.addJunction(ends));
        collectors.push_back(col);
    }
    groupFuel_.assign(ex.groups.size(), 0.0);

    auto chain = [&](int cur, double L, double d, double T, double absorption, double st = -1.0) {
        double useSt = st >= 0.0 ? st : ex.rasp;
        int p = net_.addPipe(L, d, T, kGammaExh, absorption, true, useSt);
        net_.addJunction({{cur, 1}, {p, 0}});
        return p;
    };
    std::vector<int> sys;
    bool midDone = false;
    if (ex.dual || collectors.size() == 1) sys = collectors;
    else {
        int mid = net_.addPipe(std::max(ex.midLength, 0.05), ex.midDia, Tat(0.45), kGammaExh, 0.0, true, ex.rasp);
        std::vector<PipeEnd> ends;
        for (int c : collectors) ends.push_back({c, 1});
        ends.push_back({mid, 0});
        net_.addJunction(ends);
        sys = {mid}; midDone = true;
    }
    if (!midDone && ex.midLength > 0.01) {
        for (size_t idx = 0; idx < sys.size(); ++idx)
            sys[idx] = chain(sys[idx], ex.midLength * (1.0 + 0.025 * (double)idx), ex.midDia, Tat(0.45), 0);
    }
    if (ex.crossover && sys.size() == 2) {
        int x = net_.addPipe(ex.crossoverLength, ex.crossoverDia, Tat(0.5), kGammaExh, 0.0, true, ex.rasp * 0.5);
        for (int k = 0; k < 2; ++k) {
            int nxt = net_.addPipe(0.25, ex.midDia, Tat(0.55), kGammaExh, 0.0, true, ex.rasp);
            net_.addJunction({{sys[k], 1}, {nxt, 0}, {x, k}});
            sys[k] = nxt;
        }
    }
    for (size_t idx = 0; idx < sys.size(); ++idx) {
        int s = sys[idx];
        double asym = 1.0 + 0.022 * (double)idx; // slight L/R asymmetry keeps dual pipes organic
        if (cfg_.twoStroke) {
            // Tuned two-stroke expansion chamber: diffuser -> belly -> baffle cone -> stinger -> silencer
            s = chain(s, 0.16 * asym, ex.headerDia * 1.65, Tat(0.35), 0.0);
            s = chain(s, 0.22 * asym, ex.headerDia * 2.55, Tat(0.45), 0.0);
            s = chain(s, 0.11 * asym, ex.headerDia * 1.40, Tat(0.55), 0.0);
            s = chain(s, 0.20 * asym, ex.headerDia * 0.62, Tat(0.68), 0.02);
        }
        int ch = std::max(0, ex.mufflerChambers);
        for (int k = 0; k < ch; ++k) {
            s = chain(s, (ex.mufflerLength / ch) * asym, ex.mufflerDia, Tat(0.8), ex.mufflerAbsorption, ex.rasp * 0.4);
            if (k < ch - 1) s = chain(s, 0.08, ex.midDia * 0.92, Tat(0.8), 0, ex.rasp * 0.4);
        }
        s = chain(s, ex.tailLength * asym, ex.tailDia, ex.tailTemp, 0);
        exhaustOpens_.push_back(net_.addOpenEnd({s, 1}));
    }
    netError_ = net_.validate();

    // ---------------- ECU / mechanics
    J_ = cfg_.flywheelInertia;
    throttleFull_ = kPi * in.throttleDia * in.throttleDia / 4.0 * (in.itb ? n : 1);
    {
        double rho = kP0 / (kR * Ti);
        double SpIdle = 2.0 * cfg_.stroke * cfg_.idleRpm / 60.0;
        double effDisp = cfg_.rotary ? cfg_.displacement() * 2.0 : cfg_.displacement();
        double fmepIdle = cfg_.frictionScale * (52e3 + 4.6e3 * SpIdle + 0.16e3 * SpIdle * SpIdle);
        double accPa = (cfg_.isBike() ? 0.75 : 3.5) * (4.0 * kPi) / effDisp;
        // Required gross IMEP at idle covers friction + accessories + pumping (2-stroke has minimal PMEP)
        double imepNeeded = fmepIdle + accPa + (cfg_.twoStroke ? 12e3 : 50e3);
        double veIdle = clampd(imepNeeded / 12.0e5, 0.04, 0.25);
        if (cfg_.twoStroke) veIdle *= 0.42;
        double cyclesPerSec = cfg_.idleRpm / (cfg_.twoStroke ? 60.0 : 120.0);
        double mdotIdle = rho * effDisp * veIdle * cyclesPerSec;
        // Account for orifice discharge coefficient (cd = 0.78)
        idleFF_ = mdotIdle / (0.78 * kChokeFlux);
        idleArea_ = idleFF_;
    }
    wallTemp_ = cfg_.wallTemp;
    starterTorque_ = std::clamp(0.07 * cfg_.displacement() * 1e6, 15.0, 400.0);

    // ---------------- acoustic sources
    const bool bike = cfg_.isBike();
    sources_.clear();
    int nt = (int)exhaustOpens_.size();
    for (int k = 0; k < nt; ++k) {
        SourceInfo s; s.kind = SourceKind::Exhaust;
        s.name = nt == 1 ? "exhaust" : (k == 0 ? "exhaust L" : "exhaust R");
        if (bike) {
            if (nt == 1) { s.x = 0.22; s.y = -0.85; s.z = 0.60; }
            else { s.x = 0.20 + 0.05 * k; s.y = -0.90 - 0.05 * k; s.z = 0.55 + 0.15 * k; }
        } else {
            if (nt == 1) { s.x = 0.45; s.y = -2.25; s.z = 0.30; }
            else { s.x = k == 0 ? -0.50 : 0.50; s.y = -2.25; s.z = 0.30; }
        }
        sources_.push_back(s);
    }
    intakeSrc_ = (int)sources_.size();
    sources_.push_back(bike ? SourceInfo{"intake", SourceKind::Intake, 0.0, 0.15, 0.85}
                            : SourceInfo{"intake", SourceKind::Intake, 0.35, 1.90, 0.70});
    bodySrc_ = (int)sources_.size();
    sources_.push_back(bike ? SourceInfo{"engine", SourceKind::Body, 0.0, 0.0, 0.45}
                            : SourceInfo{"engine", SourceKind::Body, 0.0, 1.50, 0.50});
    srcSig_.assign(sources_.size(), 0.0);

    // structural modes of block/head (lower for bigger engines); fins ring with high Q
    double f0 = (bike ? 950.0 : 680.0) * std::pow(0.086 / cfg_.bore, 0.7);
    const double ratios[] = {1.0, 1.62, 2.45, 3.6, 5.1, 7.3};
    const double qs[] = {9, 11, 13, 13, 12, 10};
    const double gains[] = {1.0, 0.85, 0.65, 0.5, 0.32, 0.18};
    for (int k = 0; k < 6; ++k) {
        Biquad b; b.setBandpass(f0 * ratios[k] * (1 + 0.03 * rng_.bipolar()), qs[k] * (cfg_.airCooled ? 1.3 : 1.0), fs_);
        bodyModes_.push_back(b); bodyModeGain_.push_back(gains[k]);
    }
    if (cfg_.airCooled && cfg_.sound.finRinging > 0) {
        const double ff[] = {1850, 2600, 3350, 4400, 5600, 7100, 8700};
        double sc = std::pow(0.09 / cfg_.bore, 0.3);
        for (double f : ff) {
            Biquad b; b.setBandpass(f * sc * (1 + 0.04 * rng_.bipolar()), 45 + 15 * rng_.uniform(), fs_);
            finModes_.push_back(b); finModeGain_.push_back(0.55 + 0.3 * rng_.uniform());
        }
    }
    hissBP_.setBandpass(2100, 0.7, fs_);
    bovBP_.setBandpass(1650, 2.1, fs_);
    turboAirBP_.setBandpass(3800, 1.4, fs_);
    chargeTemp_ = cfg_.intake.airTemp;
    jetBP_.resize(exhaustOpens_.size());
    for (auto& b : jetBP_) b.setBandpass(680, 0.65, fs_);
    updateEcu(0.001);
}

void EngineSim::startRunning(double rpmStart) {
    omega_ = rpmStart * 2 * kPi / 60.0;
    for (auto& c : cyl_) {
        c.T = 400; c.p = kP0 * 0.65; c.m = c.p * c.V / (kR * c.T); c.mFresh = c.m * 0.85;
        c.pIvc = c.p; c.VIvc = c.V; c.TIvc = c.T;
        c.back = 0.0;
        c.fueled = true; c.fuelFrac = 1.0 / (1.0 + kAFRStoich); c.pPrevAc = c.p;
    }
    if (plenum_ >= 0) {
        // A warm idle already has manifold vacuum. Excess air here causes an initial
        // rev flare and winds down the idle controller before recording starts.
        const bool warmIdle = rpmStart <= cfg_.idleRpm && throttleCmd_ == 0;
        net_.volumes[plenum_].p = warmIdle ? kIdleVacuum : -0.70 * kP0;
        for (auto& e : net_.volumes[plenum_].ends) {
            Pipe& P = net_.pipes[e.pipe];
            double w = 0.5 * net_.volumes[plenum_].p;
            P.dc = w;
            for (int k = 0; k < 2; ++k) {
                P.line[k].fill(w);
                P.inc[k] = w; P.out[k] = w;
                P.lp[k].s = w;
            }
        }
    }
    throttleAct_ = throttleCmd_;
    idleInt_ = 0.0; dashpot_ = 0.0; prevDfco_ = false;
    turboSpeed_ = 0.0; boostBar_ = 0.0; scTorque_ = 0.0; bovAmp_ = 0.0;
    net_.opens[intakeOpen_].pBias = 0.0;
}

double EngineSim::valveArea(double phi, bool intake) const {
    double open = intake ? ivo_ : evo_, dur = intake ? ivDur_ : evDur_;
    double rel = wrapCycle(phi - open);
    if (rel >= dur) return 0.0;
    double s = std::sin(kPi * rel / dur);
    double shape = cfg_.twoStroke
                       ? std::sqrt(std::max(0.0, s)) // quick square piston-controlled ports
                       : (cfg_.rotary ? s : (s * s * (1.5 - 0.5 * s * s)));
    double lift = (intake ? cfg_.valves.intakeLift : cfg_.valves.exhaustLift) * shape;
    double curtain = (intake ? intakeCurtain_ : exhaustCurtain_) * lift;
    return std::min(curtain, intake ? intakeThroat_ : exhaustThroat_);
}

double EngineSim::valveFlow(Cylinder& c, double area, PipeEnd e, double turb) {
    Pipe& P = net_.pipes[e.pipe];
    double inc = P.inc[e.end];
    if (area <= 1e-9) { P.out[e.end] = inc; return 0.0; }
    double D = (c.p - kP0) - 2.0 * inc;
    double pUp, TUp, g;
    if (D >= 0) { pUp = c.p; TUp = c.T; g = gammaCyl(c.T); }
    else { pUp = std::max(kP0 + 2.0 * inc, 0.05 * kP0); TUp = P.T; g = P.gamma; }
    double rho = pUp / (kR * TUp);
    double effA = cfg_.valves.cd * area;
    double K0 = effA * std::sqrt(2.0 * rho);
    // Two-pass implicit compressible coupling: compute actual valve dP after pipe impedance drop,
    // then apply the isentropic expansion factor Y so subsonic flow meets choked flow with zero kink.
    double m0 = solveOrifice(D, K0, P.Z);
    double dpTrue = std::fabs(D - P.Z * m0);
    double dpFrac = clampd(dpTrue / std::max(pUp, 1.0), 0.0, 0.472);
    double Y = 1.0 - 0.62 * dpFrac;
    double m = solveOrifice(D, K0 * Y, P.Z);
    double mmax = chokedFlow(effA, pUp, TUp, g);
    m = clampd(m, -mmax, mmax);
    // Subtle turbulent jet grit right at the exhaust valve for organic blowdown texture
    double mWave = (turb > 0.0 && m > 0.0) ? m * (1.0 + 0.04 * turb * rng_.bipolar()) : m;
    P.out[e.end] = inc + P.Z * mWave;
    return m;
}

void EngineSim::updateEcu(double dte) {
    const double r = rpm();
    // throttle & brake actuators
    double tau = cfg_.carbureted ? 0.015 : (cfg_.isBike() ? 0.03 : 0.06);
    throttleAct_ += (throttleCmd_ - throttleAct_) * (1.0 - std::exp(-dte / tau));
    brakeAct_ += (brakeCmd_ - brakeAct_) * (1.0 - std::exp(-dte / 0.08));
    // Exhaust thermal state tracks load -> shifts exhaust sound speed organically as engine warms/pulls
    double heatTgt = clampd(0.20 + 0.80 * load_ * (0.35 + 0.65 * r / cfg_.redlineRpm), 0.10, 1.15);
    heat_ += (heatTgt - heat_) * (1.0 - std::exp(-dte / 0.85));

    double hyst = cfg_.isBike() ? 300 : 180;
    if (r > cfg_.limiterRpm) limiterActive_ = true;
    else if (r < cfg_.limiterRpm - hyst) limiterActive_ = false;

    if (cfg_.decelFuelCut && throttleAct_ < 0.01 && r > cfg_.idleRpm + 1300) dfcoActive_ = true;
    if (throttleAct_ > 0.02 || r < cfg_.idleRpm + 750) dfcoActive_ = false;

    fuelOn_ = ignition_ && !dfcoActive_ && !(limiterActive_ && !cfg_.limiterSparkCut);
    sparkOn_ = ignition_ && !(limiterActive_ && cfg_.limiterSparkCut) && !sparkCutReq_;

    // Decaying dashpot when throttle snaps shut or when exiting DFCO back toward idle
    if (!cfg_.carbureted && ((prevThrAct_ > 0.12 && throttleAct_ < 0.04) || (prevDfco_ && !dfcoActive_)))
        dashpot_ = std::max(dashpot_, 0.85);
    prevThrAct_ = throttleAct_;
    prevDfco_ = dfcoActive_;
    dashpot_ *= std::exp(-dte / 0.45);

    // Idle air control (PI) with asymmetric low-speed recovery (anti-stall).
    double e = (cfg_.idleRpm - r) / cfg_.idleRpm;
    bool idleMode = throttleAct_ < 0.04 && r > 180 && !starter_;
    double kp = cfg_.carbureted ? 1.0 : (plenum_ >= 0 ? (e > 0 ? 3.2 : 1.2) : 2.0);
    double ki = cfg_.carbureted ? 0.7 : (plenum_ >= 0 ? 0.6 : 1.2);
    if (idleMode && !dfcoActive_) {
        // Freeze integrator only during high-RPM overrun/DFCO so a blip doesn't wind it down.
        double intLo = cfg_.carbureted ? -0.78 : -0.55;
        if (r < cfg_.idleRpm * 2.2 && (e < 0 || r < cfg_.idleRpm * 1.15))
            idleInt_ = clampd(idleInt_ + e * ki * dte, intLo, 2.0);
    }
    double area = idleFF_ * (1.0 + idleInt_);
    if (idleMode) area += idleFF_ * kp * clampd(e, -0.90, 1.8);
    // Decel air bypass (throttle follower): keeps big-plenum vacuum from collapsing below ~24 kPa
    // during overrun/DFCO without propping up non-DFCO engines above idle.
    if (!cfg_.carbureted) {
        if (dfcoActive_ && r > cfg_.idleRpm * 1.6) {
            double decelAir = idleFF_ * clampd(0.85 * (r - cfg_.idleRpm * 1.6) / cfg_.idleRpm, 0.0, 2.5);
            area += std::max(idleFF_ * dashpot_, decelAir);
        } else if (dashpot_ > 0.01 && r > cfg_.idleRpm * 0.80) {
            area += idleFF_ * dashpot_;
        }
        if (plenum_ >= 0 && r > cfg_.idleRpm * 0.5 && net_.volumes[plenum_].p < kIdleVacuum) {
            double vacDef = (kIdleVacuum - net_.volumes[plenum_].p) / (0.08 * kP0);
            area += idleFF_ * clampd(vacDef * 1.8, 0.0, 2.5);
        }
    }
    idleArea_ = clampd(area, 0.04 * idleFF_, 4.0 * idleFF_);

    double t = throttleAct_;
    double plate;
    if (cfg_.carbureted) plate = t;
    else {
        const double a0 = deg2rad(6.0);
        plate = 1.0 - std::cos(a0 + t * (kPi / 2 - a0)) / std::cos(a0);
    }
    double total = throttleFull_ * plate * 0.92 + idleArea_;
    double per = total / (double)throttles_.size();
    for (int o : throttles_) net_.orifices[o].area = per;

    // forced induction (turbocharger spool / supercharger boost & parasitic drag)
    if (cfg_.boost.isTurbo()) {
        double spoolRatio = r / std::max(500.0, cfg_.boost.spoolRpm);
        double exhDrive = clampd(spoolRatio * (0.25 + 0.75 * t) * (0.30 + 0.70 * std::min(load_, 1.5)), 0.0, 2.2);
        double tgtSpeed = t < 0.05 ? 0.0 : clampd(std::pow(exhDrive, 1.35) / (0.55 + std::pow(exhDrive, 1.35)) * 1.42, 0.0, 1.0);
        double tau = tgtSpeed > turboSpeed_ ? std::max(0.05, cfg_.boost.spoolTau) : 0.24;
        turboSpeed_ += (tgtSpeed - turboSpeed_) * (1.0 - std::exp(-dte / tau));
        boostBar_ = cfg_.boost.maxBoostBar * std::pow(turboSpeed_, 1.75);
        // Trigger blow-off valve / compressor surge flutter on throttle lift under boost
        if (prevThrForBov_ > 0.30 && t < 0.10 && boostBar_ > 0.22) {
            bovAmp_ = clampd(boostBar_ / 0.9, 0.35, 1.5);
            bovTime_ = 0.0;
            bovPhase_ = 0.0;
            bovDur_ = 0.45 + 0.48 * cfg_.boost.bovFlutter;
        }
        prevThrForBov_ = t;
        scTorque_ = 0.0;
    } else if (cfg_.boost.isSupercharger()) {
        double bypass = clampd((t - 0.12) / 0.42, 0.0, 1.0);
        double rpmFac = clampd(0.42 + 0.58 * (r / cfg_.redlineRpm), 0.30, 1.05);
        double tgtBar = cfg_.boost.maxBoostBar * bypass * rpmFac;
        boostBar_ += (tgtBar - boostBar_) * (1.0 - std::exp(-dte / 0.045));
        turboSpeed_ = clampd(r / cfg_.redlineRpm, 0.0, 1.1);
        double boostPa = boostBar_ * 1e5;
        double mdotEst = (kP0 / (kR * cfg_.intake.airTemp)) * cfg_.displacement() * std::max(load_, 0.2) * (r / 120.0);
        double pr = (kP0 + boostPa) / kP0;
        double dT = cfg_.intake.airTemp * (std::pow(pr, 0.286) - 1.0) / 0.65;
        double pwrW = mdotEst * 1005.0 * dT;
        scTorque_ = pwrW / std::max(omega_, 20.0);
    } else {
        boostBar_ = 0.0; turboSpeed_ = 0.0; scTorque_ = 0.0;
    }
    double boostPa = boostBar_ * 1e5;
    net_.opens[intakeOpen_].pBias = boostPa;
    // Exhaust turbine backpressure on turbocharged engines (physically increases pumping & densifies tone)
    double exhBias = cfg_.boost.isTurbo() ? 0.42 * boostPa : 0.0;
    for (int eo : exhaustOpens_) net_.opens[eo].pBias = exhBias;
    if (boostPa > 100.0) {
        double pr = (kP0 + boostPa) / kP0;
        double dT = cfg_.intake.airTemp * (std::pow(pr, 0.286) - 1.0) / 0.72;
        chargeTemp_ = cfg_.intake.airTemp + dT * (1.0 - clampd(cfg_.boost.intercoolerEff, 0.0, 0.95));
    } else {
        chargeTemp_ = cfg_.intake.airTemp;
    }

    // mixture (boosted WOT runs richer for knock protection)
    if (r < 450) lambdaTarget_ = 0.80;
    else if (t > 0.75) lambdaTarget_ = clampd(0.87 - 0.04 * boostBar_, 0.78, 0.87);
    else if (cfg_.carbureted) lambdaTarget_ = r < cfg_.idleRpm * 1.3 ? 0.90 : 0.94;
    else lambdaTarget_ = clampd(1.0 - 0.07 * std::max(0.0, boostBar_ - 0.2), 0.85, 1.0);

    // friction (Chen-Flynn mechanical FMEP vs mean piston speed & peak pressure; pumping is explicit)
    double Sp = 2.0 * cfg_.stroke * r / 60.0;
    double meanPeakP = 0.0;
    for (auto& c : cyl_) meanPeakP += c.lastPeakP;
    meanPeakP /= std::max(1, (int)cyl_.size());
    double fmep = cfg_.frictionScale * (46e3 + 0.0045 * meanPeakP + 4.6e3 * Sp + 0.16e3 * Sp * Sp);
    double accessory = cfg_.isBike() ? 0.75 : 3.5;
    double effDisp = cfg_.rotary ? cfg_.displacement() * 2.0 : cfg_.displacement();
    double strokeDiv = cfg_.twoStroke ? (2 * kPi) : (4 * kPi);
    frictionTorqueBase_ = fmep * effDisp / strokeDiv + accessory;
    woschniW_ = 2.28 * Sp + 0.8;
    woschniC_ = 3.26 * std::pow(cfg_.bore, -0.2);

    // telemetry
    tel_.time = time_; tel_.rpm = r; tel_.throttle = t; tel_.brake = brakeAct_; tel_.torque = torqueAvg_;
    tel_.powerKw = torqueAvg_ * omega_ / 1000.0;
    tel_.map = plenum_ >= 0 ? kP0 + net_.volumes[plenum_].p : kP0 * clampd(load_, 0, 2.8);
    tel_.boostBar = boostBar_;
    tel_.lambda = lambdaTarget_; tel_.spark = sparkShown_; tel_.load = load_;
    double im = 0, pk = 0;
    for (auto& c : cyl_) { im += c.lastImep; pk = std::max(pk, c.lastPeakP); }
    tel_.imep = im / cyl_.size(); tel_.peakPressure = pk;
    tel_.gear = gear_; tel_.speedKmh = vehSpeed_ * 3.6; tel_.accelG = accelG_; tel_.clutch = clutch_;
    tel_.limiter = limiterActive_; tel_.fuelCut = dfcoActive_; tel_.starter = starter_;
    tel_.running = r > 250 && ignition_; tel_.afterfires = afterfireCount_; tel_.misfires = misfireCount_;
    tel_.idleValve = idleFF_ > 0 ? idleArea_ / idleFF_ : 0;
}

void EngineSim::onIntakeClose(Cylinder& c) {
    c.pIvc = std::max(c.p, 0.1 * kP0);
    c.VIvc = std::max(c.V, 1e-6);
    c.TIvc = clampd(c.T, 250.0, 900.0);
    c.residual = clampd(1.0 - c.mFresh / std::max(c.m, 1e-12), 0.0, 1.0);
    c.fueled = fuelOn_;
    c.lambda = lambdaTarget_;
    c.fuelFrac = c.fueled ? 1.0 / (1.0 + c.lambda * kAFRStoich) : 0.0;
    const double rhoRef = kP0 / (kR * cfg_.intake.airTemp);
    double air = c.mFresh * (1.0 - c.fuelFrac);
    acc_.freshAirSum += air; acc_.ivcCount++;
    c.lastImep = c.cycleWork / c.Vd; c.cycleWork = 0;
    c.lastPeakP = c.peakP; c.peakP = 0;
    acc_.imepSum += c.lastImep; acc_.peakPSum += c.lastPeakP; acc_.cycles++;
    double ld = air / (rhoRef * c.Vd);
    load_ += (ld - load_) * 0.2;

    // combustion plan: burn rate from speed, bore, dilution and mixture; spark at MBT minus
    // knock and idle-reserve retard.
    double r = std::max(rpm(), 150.0);
    double res = c.residual;
    double dil = 1.0 + 3.0 * std::max(0.0, res - 0.06);
    double lam = c.lambda;
    double burn = cfg_.burnDuration * std::pow(r / 3000.0, 0.30) * std::pow(cfg_.bore / 0.086, 0.4) * dil
                  * (1.0 + 3.0 * (lam - 0.90) * (lam - 0.90));
    double delay = (6.0 + 7.0 * std::sqrt(r / 6000.0)) * (1.0 + 1.5 * std::max(0.0, res - 0.06));
    double mbt = delay + 0.517 * burn - 8.0;
    // End-gas autoignition knock scales inversely with RPM (less residence time at high speed)
    double rpmKnock = clampd(4000.0 / std::max(r, 1500.0), 0.10, 1.0);
    double kr = (std::max(0.0, cfg_.compression - cfg_.knockCR) * 3.0 * std::min(ld, 1.3) * std::min(ld, 1.3)
                 + boostBar_ * 4.5 * clampd(ld, 0.0, 1.6)) * rpmKnock;
    kr = clampd(kr, 0.0, 20.0);
    // Proportional idle spark reserve: retards ~10 deg at target idle, advances quickly on dips
    // (removing retard below idle) and retards smoothly on flares to stabilize plenum fill lag.
    double ret = 0.0;
    if (throttleAct_ < 0.03 && r > 200 && r < cfg_.idleRpm + 500) {
        double blend = clampd((cfg_.idleRpm + 500.0 - r) / 250.0, 0.0, 1.0);
        double trim = clampd((r - cfg_.idleRpm) * 0.05, -10.0, 15.0);
        ret = (8.0 + trim) * blend;
    }
    double sa = mbt - kr - ret;
    if (r < 450) sa = 5.0;                                    // cranking
    sa = clampd(sa, 0.0, 55.0);
    // Overrun crackle-tune: occasionally fires very late ATDC straight into the opening exhaust valve
    bool crackleShot = cfg_.exhaust.crackle > 0.02 && throttleAct_ < 0.04 && r > cfg_.idleRpm + 750
                       && !cfg_.twoStroke && rng_.uniform() < cfg_.exhaust.crackle * 0.35;
    if (crackleShot) {
        c.fueled = true;
        c.fuelFrac = 1.0 / (1.0 + kAFRStoich);
        sa = -(42.0 + 26.0 * rng_.uniform()); // late after TDC
    }
    c.lastSparkAdv = sa; sparkShown_ = std::max(0.0, sa);
    double sigma = cfg_.cyclicVariability * (1.0 + 5.0 * std::max(0.0, res - 0.08));
    c.burnDur = clampd(burn * std::exp(sigma * rng_.gauss()), 15.0, 200.0);
    c.delay = std::max(1.0, delay * std::exp(0.6 * sigma * rng_.gauss()));
    double pmis = clampd((res - 0.30) * 2.0, 0.0, 0.85) + 0.0002;
    c.misfire = !crackleShot && (rng_.uniform() < pmis);
    c.firedThisCycle = false;
    c.sparkAngle = wrapCycle(cylCycle_ - sa);
    c.sparkArmed = true;
}

void EngineSim::onSpark(Cylinder& c, int i) {
    c.sparkArmed = false;
    if (!c.fueled || c.mFresh <= 0) return;
    if (!sparkOn_ || c.misfire) { misfireCount_++; return; }
    double mf = c.mFresh * c.fuelFrac, ma = c.mFresh - mf;
    double burnable = std::min(mf, ma / kAFRStoich);
    double lamEta = c.lambda < 0.95 ? clampd(1.0 - 0.35 * (0.95 - c.lambda), 0.85, 1.0) : 1.0;
    double eta = 0.94 * lamEta * clampd(1.0 - (c.residual - 0.22) * 1.5, 0.35, 1.0);
    c.Q = eta * kLHV * burnable * c.trim;
    c.burning = true; c.firedThisCycle = true; c.burnClock = -c.delay; c.xb = 0; c.mFreshAtSpark = c.mFresh;
}

void EngineSim::triggerAfterfire(int group, double fuelKg) {
    double E = fuelKg * kLHV * kPopFraction;
    double dV = E * (kGammaExh - 1.0) / (kGammaExh * kP0);
    double rho = kP0 / (kR * cfg_.exhaust.headerTemp);
    double tau = 0.0010 + 0.0020 * rng_.uniform();
    double mass = rho * dV;
    // Sharp crack-and-cool pulse (swells rapidly in 0.12 ms, then cools with a brief negative tail)
    pops_.push_back({groupJunction_[group], 1.0, 1.0, 0.0, tau, std::min(mass / tau * 1.4, 2.2)});
    afterfireCount_++;
    mechImpulse_ += 0.25 * E;
}

void EngineSim::advanceCylinder(int i, double dphi) {
    Cylinder& c = cyl_[i];
    const double phi0 = c.phi;
    const double r = rpm();
    const double rr = r / 3000.0;

    if (crossed720(phi0, dphi, ivc_)) {
        onIntakeClose(c);
        mechImpulse_ += 900.0 * rr * rr * (cfg_.valves.intakeDia / 0.035) * cfg_.sound.mechGain;
    }
    if (c.sparkArmed && crossed720(phi0, dphi, c.sparkAngle > 719.999 ? 0.0 : c.sparkAngle)) onSpark(c, i);
    if (crossed720(phi0, dphi, evo_) && c.burning) c.burning = false;
    if (crossed720(phi0, dphi, evc_))
        mechImpulse_ += 1000.0 * rr * rr * (cfg_.valves.exhaustDia / 0.030) * cfg_.sound.mechGain;
    if (crossed720(phi0, dphi, 12.0)) {    // piston slap as side thrust reverses after firing TDC
        double f = std::max(0.0, c.lastPeakP - kP0) * c.A;
        mechImpulse_ += 0.02 * f * (cfg_.airCooled ? 1.6 : 1.0) * cfg_.sound.mechGain;
        finImpulse_ += 0.02 * f;
    }
    if (!cfg_.carbureted && crossed720(phi0, dphi, 300.0))   // port injector tick
        mechImpulse_ += 120.0 * cfg_.sound.mechGain;

    // combustion heat release (Wiebe a=5, m=2)
    double dQ = 0;
    if (c.burning) {
        c.burnClock += dphi;
        if (c.burnClock > 0) {
            double u = c.burnClock / c.burnDur;
            double xb = 1.0 - std::exp(-5.0 * u * u * u);
            double dx = xb - c.xb;
            dQ = c.Q * dx;
            c.mFresh = std::max(0.0, c.mFresh - c.mFreshAtSpark * dx);
            c.xb = xb;
            if (u > 1.6) { c.burning = false; c.mFresh = 0; }
        }
    }

    const double phi1 = wrap720(phi0 + dphi);
    const double V1 = c.volume(phi1);
    const double dV = V1 - c.V;

    const double dmIin = std::max(-c.mdotI, 0.0) * dt_, dmIout = std::max(c.mdotI, 0.0) * dt_;
    const double dmEin = std::max(-c.mdotE, 0.0) * dt_, dmEout = std::max(c.mdotE, 0.0) * dt_;
    const double xf = c.mFresh / std::max(c.m, 1e-12);
    if (dmEout > 0 && c.fueled && xf > 0) {
        if (!c.firedThisCycle) {
            groupFuel_[cylGroup_[i]] += xf * dmEout * c.fuelFrac;
        } else if (throttleAct_ < 0.04 && rpm() > cfg_.idleRpm + 700 && (!dfcoActive_ || cfg_.exhaust.crackle > 0.1)) {
            groupFuel_[cylGroup_[i]] += (0.45 + 0.55 * cfg_.exhaust.crackle) * xf * dmEout * c.fuelFrac;
        }
    }
    // Track exhaust gas pushed back into the intake runner during overlap: re-breathed first
    // on the next intake stroke, producing organic lumpy cam idle on high-overlap engines.
    if (dmIout > 0) c.back = std::min(c.back + dmIout * (1.0 - xf), 0.35 * c.m);
    double burntBack = std::min(c.back, dmIin);
    c.back -= burntBack;
    c.mFresh = std::max(0.0, c.mFresh + (dmIin - burntBack) - xf * (dmIout + dmEout));

    // wall heat transfer (Woschni)
    // wall heat transfer (Woschni 1967 with real combustion-driven swirl term p - p_motored)
    double wGas = woschniW_;
    bool closedCycle = (phi1 < evo_ || phi1 > ivc_);
    if (closedCycle && c.firedThisCycle) {
        double pMot = c.pIvc * std::pow(c.VIvc / std::max(V1, 1e-7), 1.34);
        double dP = std::max(0.0, c.p - pMot);
        wGas += 3.24e-3 * (c.Vd * c.TIvc / (c.pIvc * c.VIvc)) * dP;
    }
    double hc = woschniC_ * std::pow(std::max(wGas, 0.5), 0.8)
                * std::exp(0.8 * std::log(c.p * 1e-3) - 0.55 * std::log(c.T));
    double Awall = 2.2 * c.A + kPi * cfg_.bore * (V1 / c.A);
    double dQw = hc * Awall * (c.T - wallTemp_) * dt_;

    double cv = cvCyl(c.T);
    double cp = cv + kR;
    double dm = dmIin + dmEin - dmIout - dmEout;
    double tInEff = dmIin > 1e-15 ? lerp(chargeTemp_, chargeTemp_ + 220.0, burntBack / dmIin) : chargeTemp_;
    double dU = dQ - dQw - c.p * dV
                + cpCyl(tInEff) * tInEff * dmIin
                + cpCyl(cfg_.exhaust.headerTemp) * cfg_.exhaust.headerTemp * dmEin
                - cp * c.T * (dmIout + dmEout);
    double m1 = std::max(c.m + dm, 1e-9);
    // Energy balance using temperature-dependent cv(T)
    double T1 = clampd(c.T + (dU - cv * c.T * dm) / (m1 * cv), 200.0, 3200.0);
    c.cycleWork += c.p * dV;
    c.m = m1; c.T = T1; c.V = V1; c.phi = phi1;
    c.p = m1 * kR * T1 / V1;
    c.peakP = std::max(c.peakP, c.p);
}

void EngineSim::advanceTwoStroke(int i, double dphi) {
    Cylinder& c = cyl_[i];
    const double phi0 = c.phi;
    const double phi1 = wrapCycle(phi0 + dphi);
    const double V1 = c.volume(phi1);
    const double dV = V1 - c.V;

    if (crossedCycle(phi0, dphi, ivc_)) onIntakeClose(c);
    if (c.sparkArmed && crossedCycle(phi0, dphi, c.sparkAngle > 359.999 ? 0.0 : c.sparkAngle)) onSpark(c, i);
    if (crossedCycle(phi0, dphi, evo_) && c.burning) c.burning = false;
    if (crossedCycle(phi0, dphi, 12.0)) {
        double f = std::max(0.0, c.lastPeakP - kP0) * c.A;
        mechImpulse_ += 0.02 * f * cfg_.sound.mechGain;
    }

    // Crankcase pumping (volume moves opposite to cylinder swept volume)
    double vCc1 = std::max(0.5 * c.Vd, 2.4 * c.Vd - (V1 - c.Vc));
    c.pCc = clampd(c.pCc * std::pow(c.vCc / vCc1, 1.32), 0.35 * kP0, 2.6 * kP0);
    c.vCc = vCc1;

    // One-way reed valve: intake pipe -> crankcase (only when port pressure exceeds crankcase)
    Pipe& inP = net_.pipes[intakeEnd_[i].pipe];
    int inE = intakeEnd_[i].end;
    double inInc = inP.inc[inE];
    double D = (c.pCc - kP0) - 2.0 * inInc; // D < 0 -> flow into crankcase
    double mReed = 0.0;
    if (D < 0) {
        double pUp = std::max(kP0 + 2.0 * inInc, 0.1 * kP0);
        double rho = pUp / (kR * inP.T);
        double effA = cfg_.valves.cd * intakeThroat_ * 1.15;
        double m = solveOrifice(D, effA * std::sqrt(2.0 * rho), inP.Z);
        double mmax = chokedFlow(effA, pUp, inP.T, inP.gamma);
        mReed = clampd(m, -mmax, 0.0); // <= 0 (entering crankcase)
        inP.out[inE] = inInc + inP.Z * mReed;
        c.pCc += kGammaAir * kR * 315.0 * (-mReed * dt_) / c.vCc;
    } else {
        inP.out[inE] = inInc;
    }
    c.mdotI = mReed;

    // Transfer ports: crankcase -> cylinder
    double mTrans = 0.0; // > 0 into cylinder
    double aTrans = valveArea(phi0, true) * 1.5;
    if (aTrans > 1e-9) {
        double dP = c.pCc - c.p;
        double pUp = dP >= 0 ? c.pCc : c.p;
        double TUp = dP >= 0 ? 330.0 : c.T;
        double rho = pUp / (kR * TUp);
        double effA = cfg_.valves.cd * aTrans;
        double m = (dP >= 0 ? 1.0 : -1.0) * effA * std::sqrt(2.0 * rho * std::fabs(dP));
        double mmax = chokedFlow(effA, pUp, TUp, kGammaAir);
        mTrans = clampd(m, -mmax, mmax);
        c.pCc = clampd(c.pCc - kGammaAir * kR * 330.0 * (mTrans * dt_) / c.vCc, 0.35 * kP0, 2.6 * kP0);
    }

    // Combustion heat release (Wiebe)
    double dQ = 0;
    if (c.burning) {
        c.burnClock += dphi;
        if (c.burnClock > 0) {
            double u = c.burnClock / c.burnDur;
            double xb = 1.0 - std::exp(-5.0 * u * u * u);
            double dx = xb - c.xb;
            dQ = c.Q * dx;
            c.mFresh = std::max(0.0, c.mFresh - c.mFreshAtSpark * dx);
            c.xb = xb;
            if (u > 1.6) { c.burning = false; c.mFresh = 0; }
        }
    }

    const double dmTin = std::max(mTrans, 0.0) * dt_, dmTout = std::max(-mTrans, 0.0) * dt_;
    const double dmEin = std::max(-c.mdotE, 0.0) * dt_, dmEout = std::max(c.mdotE, 0.0) * dt_;
    const double xf = c.mFresh / std::max(c.m, 1e-12);
    // Loop scavenging steers fresh charge away from the exhaust port (only ~30% fresh leaves)
    c.mFresh = std::max(0.0, c.mFresh + dmTin - xf * (dmTout + 0.30 * dmEout));
    if (dmEout > 0 && c.fueled && !c.firedThisCycle && xf > 0)
        groupFuel_[cylGroup_[i]] += 0.30 * xf * dmEout * c.fuelFrac;

    // wall heat transfer (Woschni 1967 with real combustion-driven swirl term p - p_motored)
    double wGas = woschniW_;
    bool closedCycle = (phi1 < evo_ || phi1 > ivc_);
    if (closedCycle && c.firedThisCycle) {
        double pMot = c.pIvc * std::pow(c.VIvc / std::max(V1, 1e-7), 1.34);
        double dP = std::max(0.0, c.p - pMot);
        wGas += 3.24e-3 * (c.Vd * c.TIvc / (c.pIvc * c.VIvc)) * dP;
    }
    double hc = woschniC_ * std::pow(std::max(wGas, 0.5), 0.8)
                * std::exp(0.8 * std::log(c.p * 1e-3) - 0.55 * std::log(c.T));
    double Awall = 2.2 * c.A + kPi * cfg_.bore * (V1 / c.A);
    double dQw = hc * Awall * (c.T - wallTemp_) * dt_;

    double cv = cvCyl(c.T);
    double cp = cv + kR;
    double dm = dmTin + dmEin - dmTout - dmEout;
    double dU = dQ - dQw - c.p * dV
                + cpCyl(330.0) * 330.0 * dmTin
                + cpCyl(cfg_.exhaust.headerTemp) * cfg_.exhaust.headerTemp * dmEin
                - cp * c.T * (dmTout + dmEout);
    double m1 = std::max(c.m + dm, 1e-9);
    double T1 = clampd(c.T + (dU - cv * c.T * dm) / (m1 * cv), 200.0, 3200.0);
    c.cycleWork += (c.p - c.pCc) * dV;
    c.m = m1; c.T = T1; c.V = V1; c.phi = phi1;
    c.p = m1 * kR * T1 / V1;
    c.peakP = std::max(c.peakP, c.p);
}

void EngineSim::step() {
    if (++ecuCount_ >= ecuDiv_) { ecuCount_ = 0; updateEcu(dt_ * ecuDiv_); }

    // afterfire pulses -> collector junction sources (sharp crack-and-cool envelope)
    for (int j : groupJunction_) net_.junctions[j].source = 0;
    for (auto& p : pops_) {
        p.env -= p.env * dt_ / p.tau;
        p.tail -= p.tail * dt_ / (p.tau * 4.0);
        p.rise += (1.0 - p.rise) * dt_ / 0.00012;
        double swell = (p.env - 0.25 * p.tail) * p.rise;
        net_.junctions[p.junction].source += p.peak * swell * (1.0 + 0.40 * rng_.bipolar());
    }
    pops_.erase(std::remove_if(pops_.begin(), pops_.end(), [](const Pop& p) { return p.tail <= 1e-4; }), pops_.end());

    const double exGasSpeed = 0.88 + 0.16 * heat_;
    net_.readAll(exGasSpeed);
    net_.solveBoundaries();
    const int n = (int)cyl_.size();
    const double exTurb = cfg_.exhaust.valveTurbulence;
    for (int i = 0; i < n; ++i) {
        Cylinder& c = cyl_[i];
        if (!cfg_.twoStroke) {
            c.mdotI = valveFlow(c, valveArea(c.phi, true), intakeEnd_[i], 0.0);
        }
        c.mdotE = valveFlow(c, valveArea(c.phi, false), exhaustEnd_[i], exTurb);
    }

    // thermodynamics + crank torque
    const double omega = omega_;
    const double dphi = rad2deg(omega * dt_) * phaseNorm_;
    double Tgas = 0, Tin = 0;
    for (int i = 0; i < n; ++i) {
        if (cfg_.twoStroke) advanceTwoStroke(i, dphi);
        else advanceCylinder(i, dphi);
        const Cylinder& c = cyl_[i];
        double dx = c.dxdth(c.phi) * phaseNorm_;
        double pUnder = cfg_.twoStroke ? c.pCc : kP0;
        Tgas += (c.p - pUnder) * c.A * dx;
        Tin += -cfg_.recipMass * omega * omega * c.d2xdth2(c.phi) * dx * phaseNorm_;
    }
    net_.writeAll();
    net_.updateVolumes();
    double Tf = (frictionTorqueBase_ + scTorque_) * std::tanh(omega / 3.0);
    brakeTorque_ = Tgas + Tin - Tf;
    double Tst = 0;
    if (starter_) Tst = starterTorque_ * std::max(0.0, 1.0 - rpm() / 350.0);

    switch (mode_) {
    case LoadMode::Free:
        omega_ += dt_ * (brakeTorque_ + Tst) / J_;
        break;
    case LoadMode::Dyno: {
        double target = dynoRpm_ * 2 * kPi / 60.0;
        double maxStep = 4000.0 * 2 * kPi / 60.0 * dt_;
        omega_ += clampd(target - omega_, -maxStep, maxStep);
        break;
    }
    case LoadMode::Vehicle: {
        const auto& vh = cfg_.vehicle;
        double v = vehSpeed_;
        double Fbrake = brakeAct_ * vh.mass * 9.5 * std::min(1.0, v / 0.5);
        double Froad = vh.mass * 9.81 * vh.crr * std::min(1.0, v / 0.5) + 0.5 * 1.2 * vh.cdA * v * v + Fbrake;
        double G = gearRatio(gear_);
        double vPrev = v;
        if (G <= 0) {
            omega_ += dt_ * (brakeTorque_ + Tst) / J_;
            v = std::max(0.0, v - dt_ * Froad / vh.mass);
        } else {
            double wv = v / vh.wheelRadius * G;
            double effMass = vh.mass * 1.06; // includes wheel/tire/rotor rotational inertia
            double gboxJ = cfg_.isBike() ? 0.005 : 0.02;
            double Jv = effMass * vh.wheelRadius * vh.wheelRadius / (G * G) + gboxJ;
            double cvisc = 0.4 * std::min(J_, Jv) / dt_;
            double Tmax = clutch_ * vh.clutchTorque;
            double Tc = clampd(cvisc * (omega_ - wv), -Tmax, Tmax);
            omega_ += dt_ * (brakeTorque_ + Tst - Tc) / J_;
            wv += dt_ * (Tc - Froad * vh.wheelRadius / G) / Jv;
            v = std::max(0.0, wv * vh.wheelRadius / G);
        }
        vehSpeed_ = v;
        double instG = (v - vPrev) / (dt_ * 9.81);
        accelG_ += (instG - accelG_) * (dt_ * 12.0);
        break;
    }
    }
    if (omega_ < 0) omega_ = 0;
    theta_ = std::fmod(theta_ + omega * dt_, 4 * kPi);
    torqueAvg_ += (brakeTorque_ - torqueAvg_) * (dt_ / 0.25);
    acc_.torqueSum += brakeTorque_; acc_.samples++;

    // unburnt fuel in the exhaust: washes out, or lights off in the hot collector
    if (cfg_.exhaust.popRate > 0) {
        double fuelRef = 0.25 * kRhoAir * cyl_[0].Vd * 0.09 / kAFRStoich;
        for (size_t g = 0; g < groupFuel_.size(); ++g) {
            groupFuel_[g] *= (1.0 - dt_ / 0.15);
            if (groupFuel_[g] > fuelRef && rng_.uniform() < cfg_.exhaust.popRate * dt_) {
                triggerAfterfire((int)g, groupFuel_[g]);
                groupFuel_[g] = 0;
            }
        }
    } else {
        for (auto& f : groupFuel_) f = 0;
    }

    if (acousticsOn_) acoustics();
    time_ += dt_;
}

void EngineSim::acoustics() {
    // --- structure-borne radiation driven by the rate of change of gas force + mechanical impacts
    double fdot = 0;
    for (auto& c : cyl_) { fdot += (c.p - c.pPrevAc) * c.A; c.pPrevAc = c.p; }
    fdot *= fs_;
    double combIn = fdot * cfg_.sound.bodyGain * kCombToPa;
    double mechIn = mechImpulse_ * fs_ * kMechToPa;
    double in = combIn + mechIn;
    double body = 0;
    for (size_t k = 0; k < bodyModes_.size(); ++k) body += bodyModeGain_[k] * bodyModes_[k].process(in);
    if (!finModes_.empty()) {
        double fin = (combIn * 0.45 + (finImpulse_ * fs_ * kMechToPa * 1.4 + mechIn * 0.8)) * cfg_.sound.finRinging;
        for (size_t k = 0; k < finModes_.size(); ++k) body += finModeGain_[k] * finModes_[k].process(fin);
    }
    mechImpulse_ = 0; finImpulse_ = 0;

    const double r = rpm();
    double tonal = 0;
    if (cfg_.sound.camTeeth > 0) {
        double fCam = cfg_.sound.camTeeth * r / 60.0;
        if (fCam < 0.40 * fs_) {
            whinePhase_ += 2 * kPi * fCam * dt_;
            if (whinePhase_ > 2 * kPi) whinePhase_ -= 2 * kPi;
            tonal += 0.035 * (r / 3000.0) * std::sin(whinePhase_) * (1 + 0.25 * rng_.bipolar());
        }
    }
    if (cfg_.sound.primaryTeeth > 0) {
        double fPri = cfg_.sound.primaryTeeth * r / 60.0;
        if (fPri < 0.40 * fs_) {
            primaryPhase_ += 2 * kPi * fPri * dt_;
            if (primaryPhase_ > 2 * kPi) primaryPhase_ -= 2 * kPi;
            double loadW = clampd(0.25 + std::abs(torqueAvg_) / 90.0, 0.25, 1.4);
            tonal += 0.028 * clampd(r / 4500.0, 0.0, 2.2) * loadW * std::sin(primaryPhase_);
        }
    }
    if (starter_) {
        starterPhase_ += 2 * kPi * 11.0 * r / 60.0 * 9 * dt_;
        tonal += 0.45 * std::sin(starterPhase_) + 0.09 * rng_.bipolar();
    }
    srcSig_[bodySrc_] = body + tonal;

    // --- intake: snorkel radiation + throttle hiss + forced-induction whistle / whine / BOV flutter
    double hiss = 0;
    for (int o : throttles_) {
        const Orifice& t = net_.orifices[o];
        hiss += std::fabs(t.mdot) * std::sqrt(std::fabs(t.dp));
    }
    hiss = hissBP_.process(hiss * rng_.bipolar() * 0.012);
    double boostAc = 0.0;
    boostWob_ += 0.0006 * (rng_.bipolar() - boostWob_);
    if (cfg_.boost.isTurbo()) {
        double fWhistle = (1400.0 + 7600.0 * turboSpeed_) * (1.0 + 0.03 * boostWob_);
        boostWhinePhase_ += 2 * kPi * fWhistle * dt_;
        if (boostWhinePhase_ > 2 * kPi) boostWhinePhase_ -= 2 * kPi;
        double lvl = std::pow(turboSpeed_, 1.5) * (0.35 + 0.65 * throttleAct_) * cfg_.boost.whistleGain;
        double air = turboAirBP_.process(rng_.bipolar()) * 1.5 * lvl;
        boostAc += (0.72 * std::sin(boostWhinePhase_) + 0.28 * std::sin(2.0 * boostWhinePhase_) + air) * lvl;
        if (bovAmp_ > 0.001 && bovTime_ < bovDur_) {
            double nz = bovBP_.process(rng_.bipolar());
            if (cfg_.boost.bovFlutter < 0.25) {
                // Crisp venting blow-off valve ("psssshh")
                double env = std::exp(-bovTime_ * 8.5) * (1.0 - std::exp(-bovTime_ * 220.0));
                boostAc += nz * 7.5 * bovAmp_ * env * cfg_.boost.whistleGain;
            } else {
                // Compressor surge flutter ("stu-tu-tu-tu") with decelerating chop rate
                double chopHz = std::max(9.0, 26.0 - 15.0 * bovTime_);
                bovPhase_ += chopHz * dt_;
                if (bovPhase_ >= 1.0) bovPhase_ -= std::floor(bovPhase_);
                double chop = std::exp(-bovPhase_ * 5.2) * (1.0 - std::exp(-bovPhase_ * 60.0));
                double env = std::exp(-bovTime_ * 2.7);
                double mix = lerp(1.0, chop, cfg_.boost.bovFlutter);
                boostAc += (nz * 9.5 * mix + std::sin(0.5 * boostWhinePhase_) * 0.55 * chop)
                           * bovAmp_ * env * cfg_.boost.whistleGain;
            }
            bovTime_ += dt_;
            if (bovTime_ >= bovDur_) bovAmp_ = 0.0;
        }
    } else if (cfg_.boost.isSupercharger()) {
        // Positive-displacement 4-lobe Roots/TVS whine: 4 rich meshing harmonics locked to crank
        double f1 = std::min(12.2 * (r / 60.0) * (1.0 + 0.004 * boostWob_), 0.22 * fs_);
        boostWhinePhase_ += 2 * kPi * f1 * dt_;
        if (boostWhinePhase_ > 2 * kPi) boostWhinePhase_ -= 2 * kPi;
        double loadFac = 0.14 + 0.86 * clampd(boostBar_ / std::max(0.1, cfg_.boost.maxBoostBar), 0.0, 1.2);
        double spdFac = clampd(r / cfg_.redlineRpm * 1.5, 0.10, 1.8);
        double p = boostWhinePhase_;
        double whine = (std::sin(p) + 0.55 * std::sin(2 * p + 0.7) + 0.32 * std::sin(3 * p + 1.9)
                        + 0.15 * std::sin(4 * p)) * loadFac * spdFac * 0.75 * cfg_.boost.whistleGain;
        boostAc += whine;
    }
    srcSig_[intakeSrc_] = (net_.opens[intakeOpen_].radiated + hiss + boostAc) * cfg_.sound.intakeGain;

    // --- exhaust tailpipes: monopole pulse radiation + jet (flow) noise (capped near Mach 0.7)
    for (size_t k = 0; k < exhaustOpens_.size(); ++k) {
        const OpenEnd& o = net_.opens[exhaustOpens_[k]];
        const Pipe& p = net_.pipes[o.e.pipe];
        double rho = kP0 / (kR * p.T);
        double v = std::min(std::fabs(o.mdot) / (rho * p.area), 0.70 * p.c);
        double jet = 1.6e-4 * std::pow(v, 2.2) * rng_.bipolar();
        srcSig_[k] = (o.radiated + jetBP_[k].process(jet)) * cfg_.sound.exhaustGain;
    }
}

} // namespace ss
