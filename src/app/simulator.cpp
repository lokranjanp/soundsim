#include "simulator.hpp"
#include "cli/theme.hpp"
#include "core/dsp.hpp"
#include "core/constants.hpp"
#include "sim/environment.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <algorithm>

namespace ss {

RenderResult renderScenario(const EngineConfig& cfgIn, const Scenario& sc, const RenderOptions& opt) {
    RenderResult res;
    EngineConfig cfg = cfgIn;
    cfg.sound.mechGain *= opt.mechGain;
    res.error = finalizeConfig(cfg);
    if (!res.error.empty()) return res;

    const int os = std::max(1, opt.oversample);
    const double simRate = (double)(opt.outSampleRate * os);
    res.sampleRate = opt.outSampleRate;

    EngineSim eng(cfg, simRate, opt.seed, true);
    if (!eng.networkError().empty()) {
        res.error = "acoustic network invalid: " + eng.networkError();
        return res;
    }

    MicSpec mic;
    if (!makeMic(opt.micName, eng, mic)) {
        res.error = "unknown mic position '" + opt.micName + "'";
        return res;
    }
    Mixer mix;
    mix.configure(eng.sources(), mic, simRate);
    mix.setKindGain(SourceKind::Exhaust, opt.exhaustGain);
    mix.setKindGain(SourceKind::Intake, opt.intakeGain);
    mix.setKindGain(SourceKind::Body, opt.bodyGain);

    Decimator dec;
    dec.init(os);
    Environment env;
    if (!env.configure(opt.envName, (double)opt.outSampleRate)) {
        res.error = "unknown environment '" + opt.envName + "' (try: open, garage, tunnel)";
        return res;
    }
    OnePoleHP dcL, dcR;
    dcL.setCutoff(12.0, (double)opt.outSampleRate);
    dcR.setCutoff(12.0, (double)opt.outSampleRate);

    Driver drv(sc);
    drv.begin(eng);

    std::ofstream csv;
    if (!opt.telemetryCsv.empty()) {
        csv.open(opt.telemetryCsv);
        if (!csv) { res.error = "cannot write telemetry csv: " + opt.telemetryCsv; return res; }
        csv << "time,rpm,throttle,torque_nm,power_kw,map_kpa,boost_bar,lambda,spark_deg,load,imep_bar,peak_p_bar,speed_kmh,gear,clutch,limiter,fuel_cut,afterfires,misfires\n";
    }

    const long long prerollSamples = (long long)std::llround(sc.preroll * simRate);
    const long long recSamples = (long long)std::llround(sc.duration * simRate);
    const long long totalSamples = prerollSamples + recSamples;
    const long long csvEvery = std::max(1LL, (long long)opt.outSampleRate / 50); // 50 Hz
    const long long progEvery = std::max(1LL, totalSamples / 40);

    res.audio.reserve((size_t)(sc.duration * opt.outSampleRate) * 2 + 16);

    auto t0 = std::chrono::steady_clock::now();
    long long outCount = 0;
    double sumSq = 0, peakPa = 0;
    double rpmSum = 0, minRpm = 1e9, maxRpm = 0;
    long long rpmN = 0;

    for (long long i = 0; i < totalSamples; ++i) {
        double t = (double)(i - prerollSamples) / simRate;
        if ((i & 63) == 0) drv.apply(eng, t);
        eng.step();

        double L = 0, R = 0;
        mix.process(eng.sourceSignals(), L, R);

        double oL = 0, oR = 0;
        bool emit = dec.push(L, R, oL, oR);
        if (i == prerollSamples) mix.resetStats();

        if (i >= prerollSamples && emit) {
            oL = dcL.process(oL);
            oR = dcR.process(oR);
            double eL = oL, eR = oR;
            env.process(oL, oR, eL, eR);
            res.audio.push_back((float)eL);
            res.audio.push_back((float)eR);
            peakPa = std::max(peakPa, std::max(std::fabs(eL), std::fabs(eR)));
            sumSq += 0.5 * (eL * eL + eR * eR);
            ++outCount;

            double r = eng.rpm();
            rpmSum += r; minRpm = std::min(minRpm, r); maxRpm = std::max(maxRpm, r); ++rpmN;

            if (csv.is_open() && (outCount % csvEvery) == 0) {
                const auto& tl = eng.telemetry();
                csv << std::fixed << std::setprecision(4) << t << ","
                    << std::setprecision(1) << tl.rpm << ","
                    << std::setprecision(3) << tl.throttle << ","
                    << std::setprecision(2) << tl.torque << ","
                    << tl.powerKw << ","
                    << tl.map / 1000.0 << ","
                    << std::setprecision(3) << tl.boostBar << ","
                    << tl.lambda << ","
                    << std::setprecision(1) << tl.spark << ","
                    << std::setprecision(3) << tl.load << ","
                    << std::setprecision(2) << tl.imep / 1e5 << ","
                    << tl.peakPressure / 1e5 << ","
                    << std::setprecision(1) << tl.speedKmh << ","
                    << tl.gear << ","
                    << std::setprecision(2) << tl.clutch << ","
                    << (tl.limiter ? 1 : 0) << ","
                    << (tl.fuelCut ? 1 : 0) << ","
                    << tl.afterfires << ","
                    << tl.misfires << "\n";
            }
        }
        if (opt.progress && i > 0 && (i % progEvery) == 0) {
            double frac = (double)i / (double)totalSamples;
            int pct = (int)std::lround(100.0 * frac);
            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            double simSec = (double)i / simRate;
            double rtNow = elapsed > 1e-3 ? simSec / elapsed : 0.0;
            std::cerr << "\r  " << theme::bar(frac, 24, theme::errAccent(), true)
                      << " " << theme::errBold() << std::setw(3) << pct << "%" << theme::errReset()
                      << theme::errDim() << " · " << theme::errReset()
                      << theme::errCyan() << std::setw(5) << std::fixed << std::setprecision(0) << eng.rpm() << " rpm" << theme::errReset()
                      << theme::errDim() << " · " << std::setprecision(1) << rtNow << "x rt   " << theme::errReset() << std::flush;
        }
    }
    if (opt.progress) {
        std::cerr << "\r  " << theme::bar(1.0, 24, theme::errGreen(), true)
                  << " " << theme::errBold() << theme::errGreen() << "100%" << theme::errReset()
                  << "                              \n";
    }

    auto t1 = std::chrono::steady_clock::now();
    res.wallSec = std::chrono::duration<double>(t1 - t0).count();
    res.peakPa = peakPa;
    res.rmsPa = outCount > 0 ? std::sqrt(sumSq / (double)outCount) : 0;
    res.avgRpm = rpmN > 0 ? rpmSum / (double)rpmN : 0;
    res.minRpm = rpmN > 0 ? minRpm : 0;
    res.maxRpm = rpmN > 0 ? maxRpm : 0;
    res.finalTelemetry = eng.telemetry();
    res.afterfires = res.finalTelemetry.afterfires;
    res.misfires = res.finalTelemetry.misfires;

    double pe = mix.kindPower(SourceKind::Exhaust);
    double pi = mix.kindPower(SourceKind::Intake);
    double pb = mix.kindPower(SourceKind::Body);
    double pt = std::max(pe + pi + pb, 1e-24);
    res.exhaustShareDb = 10.0 * std::log10(std::max(pe, 1e-24) / pt);
    res.intakeShareDb = 10.0 * std::log10(std::max(pi, 1e-24) / pt);
    res.bodyShareDb = 10.0 * std::log10(std::max(pb, 1e-24) / pt);

    // Gain / soft-limit staging
    double scale = 1.0;
    if (opt.normalize) {
        double target = std::pow(10.0, opt.targetPeakDbfs / 20.0);
        if (peakPa > 1e-9) scale = target / peakPa;
    } else {
        // default physical sensitivity: ~100 Pa peak maps near 0 dBFS before gainDb
        scale = (1.0 / 100.0) * std::pow(10.0, opt.gainDb / 20.0);
    }
    res.paToNormalized = scale;

    // Tiny fade in/out (5 ms) to avoid end clicks, plus soft clip only if exceeding 0.99
    const size_t frames = res.audio.size() / 2;
    const size_t fadeN = std::min<size_t>(frames / 10, (size_t)(opt.outSampleRate * 0.005));
    for (size_t k = 0; k < frames; ++k) {
        double env = 1.0;
        if (k < fadeN) env = (double)k / (double)fadeN;
        else if (k + fadeN > frames) env = (double)(frames - k) / (double)fadeN;
        for (int ch = 0; ch < 2; ++ch) {
            double x = res.audio[k * 2 + ch] * scale * env;
            if (!opt.normalize && std::fabs(x) > 0.85) {
                double sgn = x >= 0 ? 1.0 : -1.0;
                x = sgn * (0.85 + 0.14 * std::tanh((std::fabs(x) - 0.85) / 0.14));
            }
            res.audio[k * 2 + ch] = (float)clampd(x, -1.0, 1.0);
        }
    }
    return res;
}

std::vector<DynoPoint> runDynoSweep(const EngineConfig& cfgIn, double fromRpm, double toRpm,
                                    double stepRpm, double throttle, uint64_t seed) {
    EngineConfig cfg = cfgIn;
    finalizeConfig(cfg);
    if (fromRpm <= 0) fromRpm = std::max(1000.0, std::ceil(cfg.idleRpm * 1.4 / 250.0) * 250.0);
    if (toRpm <= 0) toRpm = cfg.redlineRpm;
    stepRpm = std::max(100.0, stepRpm);

    const double simRate = 96000.0;
    EngineSim eng(cfg, simRate, seed, false);
    eng.startRunning(fromRpm);
    eng.setLoadMode(LoadMode::Dyno);
    eng.setThrottle(throttle);

    const double rhoRef = kP0 / (kR * cfg.intake.airTemp);
    const double Vd = cfg.displacement();
    std::vector<DynoPoint> pts;

    for (double r = fromRpm; r <= toRpm + 1.0; r += stepRpm) {
        eng.setDynoRpm(r);
        // Settle longer on turbo engines so spool reaches steady state
        double minSettle = cfg.boost.isTurbo() ? std::max(0.45, cfg.boost.spoolTau * 2.6) : 0.25;
        int settleSteps = (int)std::max(minSettle * simRate, 6.0 * (120.0 / r) * simRate);
        for (int i = 0; i < settleSteps; ++i) eng.step();
        eng.dyno().reset();
        int measSteps = (int)std::max(0.20 * simRate, 6.0 * (120.0 / r) * simRate);
        for (int i = 0; i < measSteps; ++i) eng.step();

        const auto& a = eng.dyno();
        const auto& tl = eng.telemetry();
        DynoPoint dp;
        dp.rpm = r;
        dp.torqueNm = a.samples > 0 ? a.torqueSum / (double)a.samples : 0;
        dp.powerKw = dp.torqueNm * (r * 2.0 * kPi / 60.0) / 1000.0;
        dp.bmepBar = (4.0 * kPi * dp.torqueNm / Vd) / 1e5;
        dp.imepBar = a.cycles > 0 ? (a.imepSum / (double)a.cycles) / 1e5 : 0;
        dp.peakPBar = a.cycles > 0 ? (a.peakPSum / (double)a.cycles) / 1e5 : 0;
        double airPerCyl = a.ivcCount > 0 ? a.freshAirSum / (double)a.ivcCount : 0;
        dp.vePct = 100.0 * airPerCyl / (rhoRef * (Vd / cfg.numCylinders()));
        dp.sparkDeg = tl.spark;
        dp.lambda = tl.lambda;
        dp.boostBar = tl.boostBar;
        pts.push_back(dp);
    }
    return pts;
}

} // namespace ss
