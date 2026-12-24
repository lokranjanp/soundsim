#include "identifier.hpp"
#include "cli/theme.hpp"
#include "core/config.hpp"
#include "core/constants.hpp"
#include "core/dsp.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ss {
namespace th = ss::theme;

namespace {

void fftInPlace(std::vector<std::complex<double>>& a, bool inverse = false) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = (inverse ? 2.0 : -2.0) * kPi / (double)len;
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t j = 0; j < len / 2; ++j) {
                auto u = a[i + j];
                auto v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
    if (inverse && n > 0) {
        for (auto& x : a) x /= (double)n;
    }
}

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    double idx = clampd(p, 0.0, 1.0) * (double)(v.size() - 1);
    size_t i0 = (size_t)std::floor(idx);
    size_t i1 = std::min(v.size() - 1, i0 + 1);
    return lerp(v[i0], v[i1], idx - (double)i0);
}

// Narrow-band prominence lookup with capped bandwidth so high-frequency hypotheses never get
// an unfair multi-bin max jackpot over low-frequency fundamentals.
double peakNear(const std::vector<double>& arr, double df, double fHz,
                double tolFrac = 0.018, double minHz = 1.8, double maxHz = 13.0) {
    if (arr.empty() || df <= 0.0 || fHz < 3.0) return 0.0;
    double bw = clampd(fHz * tolFrac, minHz, maxHz);
    int b0 = std::max(1, (int)std::floor((fHz - bw) / df));
    int b1 = std::min((int)arr.size() - 1, (int)std::ceil((fHz + bw) / df));
    double mx = 0.0;
    for (int b = b0; b <= b1; ++b) mx = std::max(mx, arr[(size_t)b]);
    return mx;
}

double powerDb(double p, double ref) {
    return 10.0 * std::log10(std::max(p, 1e-24) / std::max(ref, 1e-24));
}

// Constant-Q log-power spectral whitening: preserves closely spaced low-Hz fundamentals while
// stripping broadband muffler/microphone EQ tilt across the spectrum.
void computeConstantQProminence(const std::vector<double>& logP, std::vector<double>& promDb,
                                int minHalf = 2, int maxHalf = 14, double qFrac = 0.16) {
    const size_t n = logP.size();
    promDb.assign(n, 0.0);
    std::vector<double> pref(n + 1, 0.0);
    for (size_t b = 0; b < n; ++b) pref[b + 1] = pref[b] + logP[b];
    for (size_t b = 1; b < n; ++b) {
        size_t hw = (size_t)std::clamp((int)std::lround(qFrac * (double)b), minHalf, maxHalf);
        size_t a0 = (b > hw) ? (b - hw) : 1;
        size_t a1 = std::min(n - 1, b + hw);
        double bg = (pref[a1 + 1] - pref[a0]) / (double)(a1 - a0 + 1);
        promDb[b] = clampd(10.0 * (logP[b] - bg), 0.0, 34.0);
    }
}

struct FrameData {
    double timeSec = 0.0;
    double rms = 0.0;
    double crestDb = 0.0;
    double centroidHz = 0.0;
    double hfPeakHz = 0.0;
    double hfPeakPromDb = 0.0;
    double hfPeakSharpDb = 0.0;
    std::vector<double> promHi;      // full-band whitened prominence (dfHi ~5.86 Hz, up to 10.5 kHz)
    std::vector<double> promLo;      // high-res decimated whitened prominence (dfLo ~1.46 Hz, up to 1.2 kHz)
    std::vector<double> cep;         // normalized real power cepstrum
    std::vector<double> envSpec;     // 200 Hz envelope modulation FFT (dfEnv = 0.78125 Hz, 4..90 Hz)
};

// Dual-resolution prominence lookup: 256 ms low-band FFT (1.46 Hz spacing) resolves ultra-low
// 8-55 Hz idle fundamentals, while 64 ms full-band FFT (zero-padded to 5.86 Hz) stays razor-sharp
// during rapid rev blips with zero smearing and zero boundary cliff!
double dualProm(const FrameData& fr, double dfLo, double dfHi, double dfEnv, double fHz, bool includeEnv = true) {
    if (fHz < 4.5) return 0.0;
    double pLo = (fHz < 150.0 && !fr.promLo.empty())
                     ? peakNear(fr.promLo, dfLo, fHz, 0.022, 1.8, 5.5)
                     : 0.0;
    double pHi = (fHz >= 45.0 && !fr.promHi.empty())
                     ? peakNear(fr.promHi, dfHi, fHz, 0.017, 4.5, 13.0)
                     : 0.0;
    double p = 0.0;
    if (fHz < 52.0) p = pLo;
    else if (fHz < 145.0) p = std::max(pLo, pHi);
    else p = pHi;
    if (includeEnv && fHz < 42.0 && !fr.envSpec.empty()) {
        p += 4.8 * peakNear(fr.envSpec, dfEnv, fHz, 0.042, 0.9, 2.2);
    }
    return p;
}

// Analytical engine order & physical signature template derived directly from EngineConfig.
struct EngineTemplate {
    const EngineConfig* cfg = nullptr;
    double firingOrder = 1.0;
    double bankOrder = 1.0;          // single-bank firing order for dual exhausts (e.g. 2.0 on flat-V8, 2.5 on V10, 3.0 on V12)
    static constexpr int kNumHalfOrders = 48; // half-orders 0.5, 1.0, ..., 24.0
    double orderW[kNumHalfOrders]{};
    double unevenness = 0.0;
    double expectedCrestDb = 11.0;
    double expectedCentroidHz = 600.0;
    double expectedRolloffHz = 1200.0;
    double expectedRevAgility = 2.0;
    bool hasUel = false;
    bool hasDualBankSub = false;
};

EngineTemplate buildTemplate(const EngineConfig& c) {
    EngineTemplate t;
    t.cfg = &c;
    t.firingOrder = c.firingOrder();
    t.bankOrder = t.firingOrder;

    double meanHdr = c.exhaust.headerLength;
    bool anyCustom = false;
    {
        double sumL = 0.0;
        for (const auto& cy : c.cylinders) {
            double L = cy.headerLength > 0 ? cy.headerLength : c.exhaust.headerLength;
            sumL += L;
            if (cy.headerLength > 0) anyCustom = true;
        }
        meanHdr = sumL / std::max(1, c.numCylinders());
        if (anyCustom) {
            double maxDiff = 0.0;
            for (const auto& cy : c.cylinders) {
                double L = cy.headerLength > 0 ? cy.headerLength : c.exhaust.headerLength;
                maxDiff = std::max(maxDiff, std::fabs(L - meanHdr));
            }
            t.hasUel = maxDiff > 0.06;
        }
    }

    const int n = c.numCylinders();
    const double cExh = soundSpeed(c.exhaust.headerTemp, kGammaExh);
    const double fSpeeds[3] = {
        c.idleRpm / 60.0,
        (c.idleRpm + 0.40 * (c.redlineRpm - c.idleRpm)) / 60.0,
        (c.idleRpm + 0.80 * (c.redlineRpm - c.idleRpm)) / 60.0
    };

    // Preceding firing interval per cylinder (uneven firing like 90-deg V4 creates asymmetric backpressure pulses)
    std::vector<double> cylAmp((size_t)n, 1.0);
    {
        const double cyc = c.cycleDegrees();
        const double meanInt = cyc / std::max(1, n);
        std::vector<std::pair<double, int>> ord;
        for (int i = 0; i < n; ++i) ord.push_back({c.cylinders[i].fireAngle, i});
        std::sort(ord.begin(), ord.end());
        for (int k = 0; k < n; ++k) {
            double prev = (k > 0) ? ord[(size_t)(k - 1)].first : (ord.back().first - cyc);
            double dt = ord[(size_t)k].first - prev;
            int ci = ord[(size_t)k].second;
            double L = c.cylinders[ci].headerLength > 0 ? c.cylinders[ci].headerLength : c.exhaust.headerLength;
            double lenAtten = std::pow(meanHdr / std::max(0.15, L), 0.35);
            double bpMod = 1.0 + 0.22 * clampd((dt - meanInt) / std::max(30.0, meanInt), -0.8, 0.8);
            cylAmp[(size_t)ci] = lenAtten * bpMod;
        }
    }

    if (c.exhaust.groups.size() >= 2 && (c.exhaust.dual || c.rotary)) {
        double perBank = t.firingOrder / (double)c.exhaust.groups.size();
        if (perBank >= 0.49) {
            t.bankOrder = perBank;
            t.hasDualBankSub = true;
        }
    }

    // Physical bank-isolation blend: true dual without crossover has strong bank orders,
    // dual+H/X-pipe blends banks at low Hz, merged 2-group Y-pipe retains moderate bank asymmetry.
    double bankBlend = 0.0;
    if (c.exhaust.groups.size() > 1) {
        if (c.exhaust.dual) bankBlend = c.exhaust.crossover ? 0.24 : 0.42;
        else bankBlend = c.rotary ? 0.08 : 0.18;
    }

    for (int idx = 0; idx < EngineTemplate::kNumHalfOrders; ++idx) {
        const double ord = 0.5 * (double)(idx + 1);
        double aTot = 0.0, ampSum = 0.0;
        for (int i = 0; i < n; ++i) ampSum += cylAmp[(size_t)i];
        ampSum = std::max(ampSum, 1e-6);
        for (int sp = 0; sp < 3; ++sp) {
            std::complex<double> sumTot(0.0, 0.0);
            for (int i = 0; i < n; ++i) {
                double L = c.cylinders[i].headerLength > 0 ? c.cylinders[i].headerLength : c.exhaust.headerLength;
                double dDelay = (L - meanHdr) / cExh;
                double phase = 2.0 * kPi * (ord * c.cylinders[i].fireAngle / 360.0 + ord * fSpeeds[sp] * dDelay);
                sumTot += cylAmp[(size_t)i] * std::complex<double>(std::cos(phase), -std::sin(phase));
            }
            aTot += std::abs(sumTot) / ampSum;
        }
        aTot /= 3.0;

        double aBank = 0.0;
        if (!c.exhaust.groups.empty()) {
            for (const auto& grp : c.exhaust.groups) {
                std::complex<double> sb(0.0, 0.0);
                double gAmp = 0.0;
                for (int ci : grp) {
                    double phase = 2.0 * kPi * (ord * c.cylinders[ci].fireAngle / 360.0);
                    sb += cylAmp[(size_t)ci] * std::complex<double>(std::cos(phase), -std::sin(phase));
                    gAmp += cylAmp[(size_t)ci];
                }
                aBank += std::abs(sb) / std::max(gAmp, 1e-6);
            }
            aBank /= (double)c.exhaust.groups.size();
        } else {
            aBank = aTot;
        }

        double w = (1.0 - bankBlend) * aTot + bankBlend * aBank;
        t.orderW[idx] = clampd(w, 0.0, 1.0);
    }

    // Unevenness: non-firing-harmonic energy below 3.1 * firingOrder
    double subSum = 0.0, fireSum = 0.0;
    for (int idx = 0; idx < EngineTemplate::kNumHalfOrders; ++idx) {
        double ord = 0.5 * (double)(idx + 1);
        if (ord > 3.1 * t.firingOrder + 0.5) break;
        double ratio = ord / std::max(0.5, t.firingOrder);
        bool isFireHarm = std::fabs(ratio - std::round(ratio)) < 0.04;
        if (isFireHarm) fireSum += t.orderW[idx];
        else subSum += t.orderW[idx];
    }
    t.unevenness = clampd(subSum / std::max(0.25, fireSum + subSum), 0.0, 1.0);
    if (c.numCylinders() == 1) t.unevenness = 0.14;

    // Expected frame crest factor (decreases smoothly with cylinder firing overlap)
    double effCyl = c.rotary ? 4.0 : (double)c.numCylinders();
    t.expectedCrestDb = clampd(13.8 - 1.9 * std::log2(std::max(1.0, effCyl))
                               + c.exhaust.crackle * 1.1 + (c.exhaust.mufflerChambers == 0 ? 0.8 : 0.0),
                               7.5, 16.0);

    // First-principles expected spectral centroid & 85% rolloff (Hz):
    // driven by firing frequency at redline, muffler chambers/length/absorption, blowdown sharpness, rasp & boost.
    double maxFireHz = c.redlineRpm / 60.0 * t.firingOrder;
    double mufLenFac = std::pow(0.45 / std::max(0.24, c.exhaust.mufflerLength), 0.30);
    double mufAbsFac = clampd(1.15 - 0.45 * c.exhaust.mufflerAbsorption, 0.68, 1.22);
    double blowdown = std::pow(c.compression / 10.0, 0.35) * std::pow(42.0 / std::max(28.0, c.burnDuration), 0.30)
                    * (0.68 + 0.46 * c.exhaust.rasp);
    double boostB = c.boost.enabled() ? (c.boost.isTurbo() ? 1.38 : 1.30) : 1.0;
    double rotB = c.rotary ? 1.25 : 1.0;
    double baseCent = 0.0;
    if (c.isBike()) {
        // On bikes, firing frequency, muffler chambers/length & CR govern brightness:
        // classic350 ~305 Hz, speed400 ~275 Hz, gt650 ~350 Hz, duke390 ~380 Hz, street765 ~1580 Hz.
        double bikeMuff = (c.exhaust.mufflerChambers == 0) ? 1.50
                        : (c.exhaust.mufflerChambers == 1 ? 1.06 : 0.80);
        double bikeGeom = std::pow(0.45 / std::max(0.32, c.exhaust.mufflerLength), 0.18)
                        * std::pow(c.compression / 10.5, 0.24);
        double bikeRasp = 0.85 + 0.16 * c.exhaust.rasp;
        baseCent = 318.0 * std::pow(maxFireHz / 80.0, 0.90) * bikeMuff * bikeGeom * bikeRasp * boostB;
    } else {
        // Even-fire high-order engines keep power above fFire; muffled uneven/cross-plane engines
        // dump major power into low sub-harmonics, pulling the spectral centroid downward.
        // For 2-chamber mufflers, tailpipe gas velocity (jet ~ v^2.2) strongly controls HF energy (i3/v8 vs single-exit v6!).
        double unevenCent = (c.exhaust.mufflerChambers >= 2)
                                ? clampd(1.10 - 0.65 * t.unevenness, 0.55, 1.12)
                                : clampd(1.06 - 0.22 * t.unevenness, 0.85, 1.08);
        int nTails = c.exhaust.dual ? std::max(1, (int)c.exhaust.groups.size()) : 1;
        double tailArea = (double)nTails * kPi * 0.25 * c.exhaust.tailDia * c.exhaust.tailDia;
        double dispL = c.displacement() * 1e3;
        double boostMul = 1.0 + (c.boost.enabled() ? 0.55 * c.boost.maxBoostBar : 0.0);
        double flowIdx = (dispL * (c.redlineRpm / 7000.0) * boostMul) / std::max(0.0012, tailArea * 1e3);
        double jetExp = (c.exhaust.mufflerChambers >= 2) ? 1.35 : 0.20;
        double jetFac = clampd(std::pow(flowIdx / 0.78, jetExp), 0.60, 1.85);
        double carMuff = (c.exhaust.mufflerChambers == 0) ? 1.75
                       : (c.exhaust.mufflerChambers == 1 ? 1.20 : 0.64);
        double muffC = carMuff * mufLenFac * mufAbsFac;
        baseCent = 700.0 * std::pow(maxFireHz / 200.0, 0.76) * muffC * blowdown * boostB * rotB * jetFac * unevenCent;
    }
    t.expectedCentroidHz = clampd(baseCent, 180.0, 4200.0);
    // 85% rolloff: ~1.82x centroid on open/1-ch/high-velocity cars, <1.0x only on heavily muffled low-velocity engines (i3, v8, classic350)
    double rollRatio = c.isBike()
                           ? (c.stroke > c.bore ? 0.50 : (c.numCylinders() >= 3 ? 1.95 : (c.exhaust.mufflerChambers >= 2 ? 1.18 : 0.80)))
                           : ((c.exhaust.mufflerChambers >= 2 && (t.expectedCentroidHz < 420.0 || c.numCylinders() >= 8)) ? 0.80 : 1.82);
    t.expectedRolloffHz = clampd(t.expectedCentroidHz * rollRatio, 120.0, 8500.0);

    double dispCc = c.displacement() * 1e6;
    double agilityRaw = (dispCc / 1000.0) / std::max(0.015, c.flywheelInertia);
    t.expectedRevAgility = clampd(0.70 + 0.08 * agilityRaw, 0.7, 5.5);
    return t;
}

} // namespace

IdentifyResult identifyEngine(const std::vector<float>& interleaved, int sampleRate, int channels,
                              const IdentifyOptions& opt) {
    flushDenormals();
    IdentifyResult res;
    res.category = opt.category;
    if (opt.category != "car" && opt.category != "bike") {
        res.error = "vehicle category must be 'car' or 'bike'";
        return res;
    }
    if (sampleRate < 8000 || channels <= 0 || interleaved.empty()) {
        res.error = "invalid or empty audio input";
        return res;
    }

    const size_t totalFrames = interleaved.size() / (size_t)channels;
    size_t i0 = (size_t)std::clamp<long long>((long long)std::llround(opt.sliceStartSec * sampleRate), 0, (long long)totalFrames);
    size_t i1 = opt.sliceDurSec > 0
                    ? (size_t)std::clamp<long long>((long long)std::llround((opt.sliceStartSec + opt.sliceDurSec) * sampleRate), (long long)i0, (long long)totalFrames)
                    : totalFrames;
    if (i1 <= i0) { i0 = 0; i1 = totalFrames; }
    const size_t N = i1 - i0;
    if (N < (size_t)(sampleRate / 4)) {
        res.error = "audio clip too short for reliable spectral analysis (need at least 0.25 s)";
        return res;
    }

    // Mono mixdown + DC removal
    std::vector<double> mono(N, 0.0);
    double sum = 0.0, sumSq = 0.0, peak = 0.0;
    for (size_t k = 0; k < N; ++k) {
        double m = 0.0;
        for (int c = 0; c < channels; ++c) {
            double s = interleaved[(i0 + k) * (size_t)channels + (size_t)c];
            if (!std::isfinite(s)) s = 0.0;
            m += s;
            peak = std::max(peak, std::fabs(s));
        }
        m /= (double)channels;
        mono[k] = m;
        sum += m;
    }
    const double dc = sum / (double)N;
    for (size_t k = 0; k < N; ++k) {
        mono[k] -= dc;
        sumSq += mono[k] * mono[k];
    }
    const double globalRms = std::sqrt(sumSq / (double)N);
    if (globalRms < 1e-7) {
        res.error = "audio clip is silent";
        return res;
    }

    auto& prof = res.profile;
    prof.sampleRate = sampleRate;
    prof.channels = channels;
    prof.durationSec = (double)N / (double)sampleRate;
    prof.rmsDbfs = 20.0 * std::log10(std::max(globalRms, 1e-12));
    prof.peakDbfs = 20.0 * std::log10(std::max(peak, 1e-12));
    prof.crestDb = prof.peakDbfs - prof.rmsDbfs;

    // ---- 1. Decimated low-band signal (~6 kHz) for razor-sharp 1.46 Hz low-frequency FFT ----
    const int decFactor = std::max(1, (int)std::lround((double)sampleRate / 6000.0));
    const double srLo = (double)sampleRate / (double)decFactor;
    const size_t nLo = N / (size_t)decFactor;
    std::vector<double> monoLo(nLo, 0.0);
    {
        Biquad aaLp;
        aaLp.setLowpass(0.38 * srLo, 0.707, (double)sampleRate);
        double acc = 0.0;
        int cnt = 0;
        size_t outIdx = 0;
        for (size_t k = 0; k < N && outIdx < nLo; ++k) {
            acc += aaLp.process(mono[k]);
            if (++cnt >= decFactor) {
                monoLo[outIdx++] = acc / (double)decFactor;
                acc = 0.0;
                cnt = 0;
            }
        }
    }

    // ---- 2. Multi-Band Envelopes (200 Hz broadband/BOV/low + 400 Hz HPF crackle transient) ----
    const double envRate = 200.0;
    const size_t envHop = std::max<size_t>(1, (size_t)std::llround((double)sampleRate / envRate));
    const size_t envWin = std::max<size_t>(envHop * 2, (size_t)std::llround(0.020 * (double)sampleRate));
    const size_t nEnv = N > envWin ? (N - envWin) / envHop + 1 : 1;

    Biquad bovBp, lowLp, popHp;
    bovBp.setBandpass(1700.0, 1.8, (double)sampleRate);   // matches physical BOV/surge 1.3-2.2 kHz band
    lowLp.setLowpass(420.0, 0.707, (double)sampleRate);
    popHp.setHighpass(950.0, 0.707, (double)sampleRate);  // isolates sharp supersonic afterfire cracks, rejects 10 Hz thump!

    std::vector<double> bovSig(N, 0.0), lowSig(N, 0.0), hpSig(N, 0.0);
    for (size_t k = 0; k < N; ++k) {
        bovSig[k] = bovBp.process(mono[k]);
        lowSig[k] = lowLp.process(mono[k]);
        hpSig[k]  = popHp.process(mono[k]);
    }

    std::vector<double> envRms(nEnv, 0.0), envBov(nEnv, 0.0), envLow(nEnv, 0.0);
    for (size_t e = 0; e < nEnv; ++e) {
        size_t s0 = e * envHop;
        size_t s1 = std::min(N, s0 + envWin);
        double a = 0.0, b = 0.0, l = 0.0;
        for (size_t k = s0; k < s1; ++k) {
            a += mono[k] * mono[k];
            b += bovSig[k] * bovSig[k];
            l += lowSig[k] * lowSig[k];
        }
        double inv = 1.0 / (double)std::max<size_t>(1, s1 - s0);
        envRms[e] = std::sqrt(a * inv);
        envBov[e] = std::sqrt(b * inv);
        envLow[e] = std::sqrt(l * inv);
    }

    // Fast 500 Hz (2 ms hop, 3 ms window) 950 Hz high-pass transient envelope for sharp afterfire cracks
    const double popRate = 500.0;
    const size_t popHop = std::max<size_t>(1, (size_t)std::llround((double)sampleRate / popRate));
    const size_t popWin = std::max<size_t>(popHop, (size_t)std::llround(0.003 * (double)sampleRate));
    const size_t nPop = N > popWin ? (N - popWin) / popHop + 1 : 1;
    std::vector<double> popEnv(nPop, 0.0);
    for (size_t e = 0; e < nPop; ++e) {
        size_t s0 = e * popHop;
        size_t s1 = std::min(N, s0 + popWin);
        double s = 0.0;
        for (size_t k = s0; k < s1; ++k) s += hpSig[k] * hpSig[k];
        popEnv[e] = std::sqrt(s / (double)std::max<size_t>(1, s1 - s0));
    }

    // ---- 3. Zero-Padded Dual-Window STFT (64 ms fast full-band + 256 ms low-band) + Cepstrum ----
    size_t nfftHi = 8192;
    if (sampleRate < 28000) nfftHi = 4096;
    else if (sampleRate > 64000) nfftHi = 16384;
    while (nfftHi > N && nfftHi > 1024) nfftHi >>= 1;
    // Active analysis window is ~64 ms (zero-padded into nfftHi) so fast WOT rev blips NEVER smear!
    const size_t winHi = std::min(nfftHi, std::max<size_t>(1024, (size_t)std::llround(0.064 * (double)sampleRate)));
    const size_t binsHi = nfftHi / 2 + 1;
    const double dfHi = (double)sampleRate / (double)nfftHi;
    const size_t maxBin10k = std::min(binsHi, (size_t)std::ceil(10500.0 / dfHi) + 1);

    size_t nfftLo = 4096;
    while (nfftLo > nLo * 2 && nfftLo > 512) nfftLo >>= 1;
    // Active low-band window is ~256 ms (zero-padded into nfftLo -> 1.465 Hz grid) for crisp 8-140 Hz resolution!
    const size_t winLo = std::min(nfftLo, std::max<size_t>(256, (size_t)std::llround(0.256 * srLo)));
    const double dfLo = srLo / (double)nfftLo;
    const size_t maxBinLo = std::min(nfftLo / 2 + 1, (size_t)std::ceil(400.0 / dfLo) + 1);

    std::vector<double> hannHi(winHi, 0.0), hannLo(winLo, 0.0);
    double winPowHi = 0.0, winPowLo = 0.0;
    for (size_t i = 0; i < winHi; ++i) {
        hannHi[i] = 0.5 * (1.0 - std::cos(2.0 * kPi * (double)i / (double)(winHi - 1)));
        winPowHi += hannHi[i] * hannHi[i];
    }
    for (size_t i = 0; i < winLo; ++i) {
        hannLo[i] = 0.5 * (1.0 - std::cos(2.0 * kPi * (double)i / (double)(winLo - 1)));
        winPowLo += hannLo[i] * hannLo[i];
    }

    size_t stftHop = std::max<size_t>(1, (size_t)std::llround(0.036 * (double)sampleRate));
    size_t estFrames = N > winHi ? (N - winHi) / stftHop + 1 : 1;
    if (estFrames > 340) stftHop = std::max<size_t>(stftHop, (N - winHi) / 340);

    std::vector<FrameData> allFrames;
    allFrames.reserve(std::min<size_t>(estFrames + 2, 380));

    std::vector<std::complex<double>> fftBuf(nfftHi), loBuf(nfftLo), cepBuf(nfftHi);
    std::vector<double> welchPsd(binsHi, 0.0);
    std::vector<double> sumLogPHi(maxBin10k, 0.0);

    const size_t envFftN = 256; // 1.28 s @ 200 Hz -> dfEnv = 0.78125 Hz
    const double dfEnv = envRate / (double)envFftN;
    std::vector<std::complex<double>> envBuf(envFftN);
    std::vector<double> envHann(envFftN);
    for (size_t i = 0; i < envFftN; ++i)
        envHann[i] = 0.5 * (1.0 - std::cos(2.0 * kPi * (double)i / (double)(envFftN - 1)));

    const size_t maxCepIdx = std::min(nfftHi / 2, (size_t)std::ceil((double)sampleRate / 7.5));

    for (size_t off = 0; off + winHi <= N || allFrames.empty(); off += stftHop) {
        double fSq = 0.0, fPk = 0.0;
        std::fill(fftBuf.begin(), fftBuf.end(), std::complex<double>(0.0, 0.0));
        for (size_t i = 0; i < winHi; ++i) {
            double s = (off + i < N) ? mono[off + i] : 0.0;
            fSq += s * s;
            fPk = std::max(fPk, std::fabs(s));
            fftBuf[i] = {s * hannHi[i], 0.0};
        }
        fftInPlace(fftBuf, false);

        FrameData fd;
        fd.timeSec = ((double)off + 0.5 * (double)winHi) / (double)sampleRate;
        fd.rms = std::sqrt(fSq / (double)winHi);
        fd.crestDb = 20.0 * std::log10(std::max(fPk, 1e-12) / std::max(fd.rms, 1e-12));

        double totP = 0.0, centNum = 0.0;
        std::vector<double> logPHi(maxBin10k, 0.0);
        for (size_t b = 0; b < binsHi; ++b) {
            double m2 = std::norm(fftBuf[b]);
            double scale = (b == 0 || b == binsHi - 1) ? 1.0 : 2.0;
            double p = scale * m2 / (winPowHi * (double)winHi);
            welchPsd[b] += p;
            if (b < maxBin10k) {
                logPHi[b] = std::log10(std::max(p, 1e-22));
                double f = (double)b * dfHi;
                if (f >= 15.0) { totP += p; centNum += f * p; }
            }
        }
        fd.centroidHz = totP > 0.0 ? centNum / totP : 0.0;
        computeConstantQProminence(logPHi, fd.promHi, 3, 14, 0.16);

        // Low-band 256 ms FFT (zero-padded to 4096) centered on fd.timeSec
        if (nLo >= winLo / 2) {
            long long loCenter = (long long)std::llround(fd.timeSec * srLo);
            long long loStart = loCenter - (long long)(winLo / 2);
            std::fill(loBuf.begin(), loBuf.end(), std::complex<double>(0.0, 0.0));
            for (size_t i = 0; i < winLo; ++i) {
                long long idx = loStart + (long long)i;
                double s = (idx >= 0 && idx < (long long)nLo) ? monoLo[(size_t)idx] : 0.0;
                loBuf[i] = {s * hannLo[i], 0.0};
            }
            fftInPlace(loBuf, false);
            std::vector<double> logPLo(maxBinLo, 0.0);
            for (size_t b = 0; b < maxBinLo; ++b) {
                double p = 2.0 * std::norm(loBuf[b]) / (winPowLo * (double)winLo);
                logPLo[b] = std::log10(std::max(p, 1e-22));
            }
            computeConstantQProminence(logPLo, fd.promLo, 4, 18, 0.22);
        }

        // Strongest solitary narrowband HF tonal peak (3.8-9.2 kHz) for true turbo spool whistle detection.
        // Compares peak prominence against the strongest independent neighbor within ±500 Hz to reject harmonic combs!
        size_t hf0 = std::min(maxBin10k - 6, (size_t)std::ceil(3800.0 / dfHi));
        size_t hf1 = std::min(maxBin10k - 6, (size_t)std::floor(9200.0 / dfHi));
        double bestHf = 0.0;
        size_t bestHfBin = hf0;
        for (size_t b = hf0; b <= hf1; ++b) {
            if (fd.promHi[b] > bestHf) { bestHf = fd.promHi[b]; bestHfBin = b; }
        }
        // Solitary isolation check: max other peak within [±60 Hz .. ±500 Hz]
        size_t excl = std::max<size_t>(6, (size_t)std::llround(75.0 / dfHi));
        size_t span = std::max<size_t>(20, (size_t)std::llround(500.0 / dfHi));
        size_t nb0 = (bestHfBin > span) ? (bestHfBin - span) : hf0;
        size_t nb1 = std::min(maxBin10k - 2, bestHfBin + span);
        double secondPk = 0.0;
        for (size_t b = nb0; b <= nb1; ++b) {
            if (b + excl >= bestHfBin && b <= bestHfBin + excl) continue;
            secondPk = std::max(secondPk, fd.promHi[b]);
        }
        fd.hfPeakHz = (double)bestHfBin * dfHi;
        fd.hfPeakPromDb = bestHf;
        fd.hfPeakSharpDb = std::max(0.0, bestHf - secondPk);

        // Real power cepstrum (band-limited 18..3600 Hz)
        for (size_t b = 0; b < binsHi; ++b) {
            double lp = (b < maxBin10k) ? logPHi[b] : -22.0;
            double f = (double)b * dfHi;
            double w = (f >= 18.0 && f <= 3600.0) ? 1.0 : 0.0;
            cepBuf[b] = {lp * w, 0.0};
            if (b > 0 && b < nfftHi / 2) cepBuf[nfftHi - b] = {lp * w, 0.0};
        }
        fftInPlace(cepBuf, true);
        fd.cep.resize(maxCepIdx, 0.0);
        double cepMax = 1e-12;
        size_t qMin = std::max<size_t>(2, (size_t)std::floor((double)sampleRate / 920.0));
        for (size_t q = qMin; q < maxCepIdx; ++q) {
            fd.cep[q] = std::max(0.0, cepBuf[q].real());
            cepMax = std::max(cepMax, fd.cep[q]);
        }
        for (size_t q = qMin; q < maxCepIdx; ++q) fd.cep[q] /= cepMax;

        // Local 1.28 s amplitude-envelope FFT (resolves 4..90 Hz even under high-pass phone mics)
        fd.envSpec.assign(envFftN / 2 + 1, 0.0);
        size_t eCenter = (size_t)std::clamp<long long>((long long)std::llround(fd.timeSec * envRate), 0, (long long)nEnv - 1);
        long long eStart = (long long)eCenter - (long long)(envFftN / 2);
        double eMean = 0.0;
        std::vector<double> eSlice(envFftN, 0.0);
        for (size_t k = 0; k < envFftN; ++k) {
            size_t idx = (size_t)std::clamp<long long>(eStart + (long long)k, 0, (long long)nEnv - 1);
            eSlice[k] = envRms[idx];
            eMean += eSlice[k];
        }
        eMean /= (double)envFftN;
        if (eMean > 1e-9) {
            for (size_t k = 0; k < envFftN; ++k) envBuf[k] = {(eSlice[k] - eMean) / eMean * envHann[k], 0.0};
            fftInPlace(envBuf, false);
            double eMax = 1e-12;
            for (size_t b = 5; b <= envFftN / 2; ++b) {
                fd.envSpec[b] = std::abs(envBuf[b]);
                eMax = std::max(eMax, fd.envSpec[b]);
            }
            for (size_t b = 5; b <= envFftN / 2; ++b) fd.envSpec[b] /= eMax;
        }

        // Accumulate log-power for stationary-mode (air-cooled fin) analysis
        for (size_t b = 0; b < maxBin10k; ++b) sumLogPHi[b] += logPHi[b];

        allFrames.push_back(std::move(fd));
        if (off + winHi >= N) break;
    }

    // Active-frame gate at -52 dB below rms95 so quiet idle stays included alongside roaring WOT
    std::vector<double> allRms;
    allRms.reserve(allFrames.size());
    for (const auto& f : allFrames) allRms.push_back(f.rms);
    const double rms95 = percentile(allRms, 0.95);
    const double gate = std::max(rms95 * 0.0025, 1e-6);

    std::vector<size_t> activeIdx;
    for (size_t i = 0; i < allFrames.size(); ++i) {
        if (allFrames[i].rms >= gate) activeIdx.push_back(i);
    }
    if (activeIdx.empty()) {
        for (size_t i = 0; i < allFrames.size(); ++i) activeIdx.push_back(i);
    }
    const double frameStepSec = (double)stftHop / (double)sampleRate;
    prof.activeSec = std::min(prof.durationSec, (double)activeIdx.size() * frameStepSec);

    // ---- 4. Global Welch Spectral Breakdown ----
    const double invAll = 1.0 / (double)std::max<size_t>(1, allFrames.size());
    double totalPow = 0.0, centNum = 0.0, logGeo = 0.0;
    size_t geoN = 0, domBin = 1;
    for (size_t b = 0; b < binsHi; ++b) {
        welchPsd[b] *= invAll;
        double f = (double)b * dfHi;
        if (f >= 15.0) {
            totalPow += welchPsd[b];
            centNum += f * welchPsd[b];
            if (f <= 8000.0) { logGeo += std::log(std::max(welchPsd[b], 1e-24)); ++geoN; }
            if (welchPsd[b] > welchPsd[domBin]) domBin = b;
        }
    }
    prof.dominantHz = (double)domBin * dfHi;
    prof.spectralCentroidHz = totalPow > 0.0 ? centNum / totalPow : 0.0;
    {
        double acc = 0.0;
        for (size_t b = 1; b < binsHi; ++b) {
            double f = (double)b * dfHi;
            if (f < 15.0) continue;
            acc += welchPsd[b];
            if (acc >= 0.85 * totalPow) { prof.rolloff85Hz = f; break; }
        }
        double arith = 0.0; size_t aN = 0;
        for (size_t b = 1; b < binsHi; ++b) {
            double f = (double)b * dfHi;
            if (f >= 15.0 && f <= 8000.0) { arith += welchPsd[b]; ++aN; }
        }
        arith /= (double)std::max<size_t>(1, aN);
        double geom = std::exp(logGeo / (double)std::max<size_t>(1, geoN));
        prof.spectralFlatness = arith > 1e-24 ? clampd(geom / arith, 0.0, 1.0) : 1.0;
    }

    struct BandDef { const char* lbl; double lo, hi; };
    static const BandDef kBands[] = {
        {"Sub   20-60",    20,    60},
        {"Bass  60-160",   60,   160},
        {"LowM 160-400",  160,   400},
        {"Mid  400-1k",   400,  1000},
        {"HiM   1k-2.5k",1000,  2500},
        {"Pres 2.5k-6k", 2500,  6000},
        {"Air   6k-16k", 6000, 16000},
    };
    for (const auto& bd : kBands) {
        double p = 0.0;
        for (size_t b = 1; b < binsHi; ++b) {
            double f = (double)b * dfHi;
            if (f >= bd.lo && f < bd.hi) p += welchPsd[b];
        }
        prof.bands.push_back({bd.lbl, bd.lo, bd.hi, powerDb(p, totalPow), std::sqrt(p)});
    }
    {
        std::vector<std::pair<double, size_t>> cands;
        for (size_t b = 2; b + 2 < binsHi; ++b) {
            double f = (double)b * dfHi;
            if (f < 15.0 || f > 10000.0) continue;
            if (welchPsd[b] >= welchPsd[b - 1] && welchPsd[b] >= welchPsd[b + 1] && welchPsd[b] > 0.0)
                cands.push_back({welchPsd[b], b});
        }
        std::sort(cands.begin(), cands.end(), [](auto& a, auto& b) { return a.first > b.first; });
        double refPk = cands.empty() ? 1.0 : cands.front().first;
        for (const auto& c : cands) {
            double f = (double)c.second * dfHi;
            bool close = false;
            for (const auto& tp : prof.topPeaks) if (std::fabs(tp.first - f) < 22.0) close = true;
            if (close) continue;
            prof.topPeaks.push_back({f, powerDb(c.first, refPk)});
            if (prof.topPeaks.size() >= 6) break;
        }
    }

    // ---- 5. Model-Free Physical-Inertia Fundamental Pitch Contour (7.5 Hz .. 880 Hz) ----
    const size_t T = activeIdx.size();
    std::vector<double> frameCrests;
    frameCrests.reserve(T);
    for (size_t idx : activeIdx) frameCrests.push_back(allFrames[idx].crestDb);
    prof.frameCrestDb = percentile(frameCrests, 0.50);

    const int nF0 = 148;
    const double f0Min = 7.5;
    const double f0Max = (opt.category == "bike") ? 440.0 : 880.0;
    const double f0OctStep = std::log2(f0Max / f0Min) / (double)(nF0 - 1);
    const double maxOctHop = clampd(frameStepSec * 8.6, 0.26, 0.68);
    const int f0Band = std::max(5, (int)std::ceil(maxOctHop / f0OctStep));
    std::vector<double> f0Grid(nF0);
    for (int j = 0; j < nF0; ++j)
        f0Grid[j] = f0Min * std::pow(f0Max / f0Min, (double)j / (double)(nF0 - 1));

    std::vector<double> trackedF0(T, 40.0);
    std::vector<double> f0EmitScore(T, 0.0);
    double harmSum = 0.0;
    {
        std::vector<std::vector<double>> dp(T, std::vector<double>(nF0, -1e9));
        std::vector<std::vector<int>> back(T, std::vector<int>(nF0, 0));
        for (size_t t = 0; t < T; ++t) {
            const auto& fr = allFrames[activeIdx[t]];
            for (int j = 0; j < nF0; ++j) {
                const double f0 = f0Grid[j];
                double s = 0.0, wSum = 0.0;
                for (int h = 1; h <= 6; ++h) {
                    double fh = f0 * (double)h;
                    if (fh > 4200.0) break;
                    double w = 1.0 / std::pow((double)h, 0.52);
                    s += w * dualProm(fr, dfLo, dfHi, dfEnv, fh, h <= 2);
                    wSum += w;
                }
                if (wSum > 0.0) s *= (2.9 / wSum); // normalize across f0 so low/high f0 are directly comparable

                // Gentle anti-octave-up falsification: penalize high-f0 harmonic lock when strong sub-harmonics
                // (f0/2, f0/3) OR strong low-Hz amplitude envelope modulation (steady single-cyl idle!) exist.
                double e1 = dualProm(fr, dfLo, dfHi, dfEnv, f0, true);
                double sub2 = dualProm(fr, dfLo, dfHi, dfEnv, 0.5 * f0, true);
                double sub15 = dualProm(fr, dfLo, dfHi, dfEnv, 1.5 * f0, false);
                double sub3 = dualProm(fr, dfLo, dfHi, dfEnv, f0 / 3.0, true);
                double sub23 = dualProm(fr, dfLo, dfHi, dfEnv, 2.0 * f0 / 3.0, true);
                if (f0 > 15.5 && sub2 > std::max(6.0, 0.60 * e1) && sub15 > std::max(5.0, 0.48 * e1))
                    s -= 0.78 * std::min(sub2, sub15);
                if (f0 > 24.0 && sub3 > std::max(6.5, 0.62 * e1) && sub23 > std::max(5.5, 0.52 * e1))
                    s -= 0.68 * std::min(sub3, sub23);
                // If amplitude envelope has a dominant sub-40 Hz periodic pulse (e.g. steady single-cyl idle
                // at 8-15 Hz), strongly reward matching that envelope fundamental and penalize >80 Hz harmonic lock!
                if (!fr.envSpec.empty()) {
                    double envHere = (f0 <= 45.0) ? peakNear(fr.envSpec, dfEnv, f0, 0.05, 1.0, 2.5) : 0.0;
                    if (envHere > 0.72) s += 6.5 * (envHere - 0.55);
                    else if (f0 > 75.0) {
                        double maxLowEnv = 0.0;
                        size_t ebHi = std::min(fr.envSpec.size() - 1, (size_t)std::floor(38.0 / dfEnv));
                        for (size_t eb = 9; eb <= ebHi; ++eb) maxLowEnv = std::max(maxLowEnv, fr.envSpec[eb]);
                        if (maxLowEnv > 0.85 && fr.crestDb > 12.5) s -= 6.5;
                    }
                }

                // Anti-octave-down falsification: only when f0 itself is nearly absent while 2*f0 & 4*f0 dominate
                double eOdd = e1 + dualProm(fr, dfLo, dfHi, dfEnv, 3.0 * f0, false);
                double eEvn = dualProm(fr, dfLo, dfHi, dfEnv, 2.0 * f0, false) + dualProm(fr, dfLo, dfHi, dfEnv, 4.0 * f0, false);
                if (eEvn > 12.0 && e1 < 3.5 && eOdd < 0.22 * eEvn) s -= 6.5;

                // Cepstrum confirmation at period sr / f0
                size_t q = (size_t)std::llround((double)sampleRate / f0);
                if (q >= 4 && q + 2 < fr.cep.size())
                    s += 7.5 * std::max({fr.cep[q - 1], fr.cep[q], fr.cep[q + 1]});

                if (t == 0) {
                    dp[0][j] = s;
                } else {
                    double best = -1e18; int bestP = j;
                    int p0 = std::max(0, j - f0Band);
                    int p1 = std::min(nF0 - 1, j + f0Band);
                    for (int p = p0; p <= p1; ++p) {
                        double dj = (double)std::abs(j - p);
                        double pen = 0.22 * dj * dj;
                        double cand = dp[t - 1][p] - pen;
                        if (cand > best) { best = cand; bestP = p; }
                    }
                    dp[t][j] = best + s;
                    back[t][j] = bestP;
                }
            }
        }
        int cur = 0;
        for (int j = 1; j < nF0; ++j) if (dp[T - 1][j] > dp[T - 1][cur]) cur = j;
        for (size_t t = T; t-- > 0;) {
            trackedF0[t] = f0Grid[cur];
            const auto& fr = allFrames[activeIdx[t]];
            double hProm = 0.0;
            for (int h = 1; h <= 4; ++h) hProm += dualProm(fr, dfLo, dfHi, dfEnv, trackedF0[t] * h, h == 1);
            f0EmitScore[t] = hProm;
            harmSum += clampd(hProm / 32.0, 0.0, 1.0);
            if (t > 0) cur = back[t][cur];
        }
    }
    // 3-point median smooth trackedF0 to remove any 1-frame transient glitches
    if (T >= 3) {
        std::vector<double> sm = trackedF0;
        for (size_t t = 1; t + 1 < T; ++t) {
            double a = trackedF0[t - 1], b = trackedF0[t], c = trackedF0[t + 1];
            sm[t] = std::max(std::min(a, b), std::min(std::max(a, b), c));
        }
        trackedF0 = std::move(sm);
    }

    prof.harmonicity = harmSum / (double)std::max<size_t>(1, T);
    std::vector<double> tonalF0;
    tonalF0.reserve(T);
    for (size_t t = 0; t < T; ++t) {
        if (f0EmitScore[t] >= 9.0 && allFrames[activeIdx[t]].rms >= rms95 * 0.004)
            tonalF0.push_back(trackedF0[t]);
    }
    if (tonalF0.size() < 4) tonalF0 = trackedF0;
    prof.pitchLoHz = percentile(tonalF0, 0.08);
    prof.pitchHiHz = percentile(tonalF0, 0.97);
    prof.dynamicRatio = prof.pitchLoHz > 1.0 ? prof.pitchHiHz / prof.pitchLoHz : 1.0;
    prof.hasRevOrSweep = prof.dynamicRatio >= 1.38;

    // Detect real rev agility & true throttle-lift crests (requiring BOTH pitch + RMS crest & drop!)
    double maxOctRate = 0.0;
    std::vector<size_t> liftFrames;
    for (size_t t = 2; t + 3 < T; ++t) {
        double dtSpan = allFrames[activeIdx[t + 1]].timeSec - allFrames[activeIdx[t - 1]].timeSec;
        if (dtSpan > 0.02) {
            double oct = std::log2(std::max(trackedF0[t + 1], 1.0) / std::max(trackedF0[t - 1], 1.0)) / dtSpan;
            if (oct < 9.0) maxOctRate = std::max(maxOctRate, oct);
        }
        const double rCur = allFrames[activeIdx[t]].rms;
        const double rNext = std::min(allFrames[activeIdx[t + 2]].rms, allFrames[activeIdx[t + 3]].rms);
        bool isCrest = (rCur >= rms95 * 0.35)
                       && (trackedF0[t] >= trackedF0[t - 1] * 0.99)
                       && (trackedF0[t] >= prof.pitchLoHz * 1.40)
                       && (trackedF0[t + 3] < trackedF0[t] * 0.93)
                       && (rNext < rCur * 0.72);
        if (isCrest && (liftFrames.empty() || allFrames[activeIdx[t]].timeSec - allFrames[activeIdx[liftFrames.back()]].timeSec > 0.55)) {
            liftFrames.push_back(t);
        }
    }
    prof.maxOctavesPerSec = maxOctRate;
    prof.hasThrottleLift = !liftFrames.empty();

    if (!prof.hasRevOrSweep) prof.activityProfile = "steady idle / cruise";
    else if (liftFrames.size() >= 2 || maxOctRate > 1.8) prof.activityProfile = "rev blips / dynamic driving";
    else prof.activityProfile = "pull / sweep";

    // ---- 6. Zero-False-Positive Physical Acoustic Signature Detectors ----

    // 6a. High-pass 950 Hz / 3 ms transient afterfire pop / crackle detector
    // Catches genuine overrun gunshot cracks while rejecting periodic low-RPM single-cyl thumping!
    {
        const double hpRms95 = percentile(popEnv, 0.95);
        int pops = 0;
        size_t lastPop = 0;
        const size_t medHalf = 70; // ±140 ms @ 500 Hz
        for (size_t e = medHalf; e + medHalf < nPop; ++e) {
            if (e - lastPop < 12) continue; // >= 24 ms between pops
            if (popEnv[e] < hpRms95 * 0.035) continue;
            if (popEnv[e] <= popEnv[e - 1] || popEnv[e] < popEnv[e + 1]) continue;
            double prevMin = std::min({popEnv[e - 2], popEnv[e - 3], popEnv[e - 4]});
            if (prevMin > 0.34 * popEnv[e]) continue; // sharp <6 ms attack

            double tSec = (double)(e * popHop) / (double)sampleRate;
            size_t tf = std::min(T - 1, (size_t)std::clamp<long long>((long long)std::llround(tSec / std::max(frameStepSec, 1e-3)), 0, (long long)T - 1));
            bool falling = (tf >= 2 && tf + 1 < T && trackedF0[tf + 1] < trackedF0[tf - 2] * 0.96);
            // Only count genuine overrun / limiter cracks: ignore steady-state single-cyl blowdown pulses!
            if (!falling && trackedF0[tf] < 55.0) continue;

            std::vector<double> winBase;
            winBase.reserve(medHalf);
            for (size_t k = e - medHalf; k <= e + medHalf; k += 2) if (k != e) winBase.push_back(popEnv[k]);
            double baseP35 = percentile(winBase, 0.35);
            double thresh = falling ? 7.8 : 10.5;
            if (popEnv[e] > std::max(baseP35 * thresh, hpRms95 * 0.065)) {
                size_t lag = (size_t)std::llround(popRate / std::max(trackedF0[tf], 5.0));
                bool periodic = (lag >= 6 && e > lag && e + lag < nPop
                                 && (popEnv[e - lag] > 0.52 * popEnv[e] || popEnv[e + lag] > 0.52 * popEnv[e]));
                if (!periodic) {
                    ++pops;
                    lastPop = e;
                }
            }
        }
        prof.detectedPops = pops;
        prof.crackleScore = clampd(((double)pops / std::max(1.0, prof.activeSec)) / 0.85, 0.0, 1.0);
    }

    // 6b. Strict Solitary-Tone Turbo Spool Whistle (3.8-9.2 kHz) + High-SNR BOV / Surge Flutter
    {
        std::vector<double> whistleFreqs, whistleProms;
        for (size_t t = 0; t < T; ++t) {
            const auto& fr = allFrames[activeIdx[t]];
            if (fr.rms < rms95 * 0.35 || fr.hfPeakHz < 3800.0 || fr.hfPeakHz > 9200.0) continue;
            // Require a genuinely solitary pure sine (>18.8 dB prominence AND >=11.2 dB above any other peak in ±500 Hz!)
            if (fr.hfPeakPromDb < 18.8 || fr.hfPeakSharpDb < 11.2) continue;
            whistleFreqs.push_back(fr.hfPeakHz);
            whistleProms.push_back(fr.hfPeakPromDb);
        }
        if (whistleFreqs.size() >= 6) {
            double sweepSpan = percentile(whistleFreqs, 0.90) - percentile(whistleFreqs, 0.10);
            double p75Prom = percentile(whistleProms, 0.75);
            if (sweepSpan > 750.0) {
                prof.turboWhistleScore = clampd((p75Prom - 18.2) / 8.0, 0.0, 1.0)
                                       * clampd(sweepSpan / 1500.0, 0.35, 1.0);
            }
        }

        // BOV hiss / compressor-surge flutter on genuine throttle lifts (requires strong BOV-to-exhaust dominance!)
        double maxBov = 0.0;
        for (size_t lt : liftFrames) {
            double tLift = allFrames[activeIdx[lt]].timeSec;
            size_t e0 = (size_t)std::clamp<long long>((long long)std::llround((tLift + 0.04) * envRate), 0, (long long)nEnv - 1);
            size_t e1 = (size_t)std::clamp<long long>((long long)std::llround((tLift + 0.56) * envRate), (long long)e0, (long long)nEnv);
            size_t eHissEnd = (size_t)std::clamp<long long>((long long)std::llround((tLift + 0.24) * envRate), (long long)e0, (long long)nEnv);
            size_t eb0 = (size_t)std::clamp<long long>((long long)std::llround((tLift - 0.22) * envRate), 0, (long long)nEnv - 1);
            if (e1 <= e0 + 24 || e0 <= eb0 + 6 || eHissEnd <= e0 + 8) continue;

            size_t eLate1 = (size_t)std::clamp<long long>((long long)std::llround((tLift + 0.72) * envRate), (long long)e1, (long long)nEnv);
            std::vector<double> preBovV, postHissV, postLateV, preLowV, postLowV, preRmsV, postRmsV;
            for (size_t k = eb0; k < e0; ++k) { preBovV.push_back(envBov[k]); preLowV.push_back(envLow[k]); preRmsV.push_back(envRms[k]); }
            for (size_t k = e0; k < eHissEnd; ++k) { postHissV.push_back(envBov[k]); postLowV.push_back(envLow[k]); postRmsV.push_back(envRms[k]); }
            for (size_t k = eHissEnd; k < eLate1; ++k) postLateV.push_back(envBov[k]);
            double preBovMed = percentile(preBovV, 0.50);
            double postHissMed = percentile(postHissV, 0.50);
            double postLateMed = postLateV.size() >= 6 ? percentile(postLateV, 0.50) : postHissMed;
            double preLowMed = percentile(preLowV, 0.50);
            double postLowMed = percentile(postLowV, 0.50);
            double preRmsMed = percentile(preRmsV, 0.50);
            double postRmsMed = percentile(postRmsV, 0.50);

            // Clean BOV hiss: must follow a genuinely loud WOT peak, exhaust bass drops, 1.3-2.2 kHz rises >= 1.85x AND decays after venting!
            double hissScore = 0.0;
            if (preRmsMed > rms95 * 0.42 && postRmsMed < preRmsMed * 0.65 && postLowMed < preLowMed * 0.55
                && postHissMed > rms95 * 0.09 && postHissMed > postLowMed * 0.42 && postHissMed > postLateMed * 1.75) {
                double jump = postHissMed / std::max(preBovMed, 1e-9);
                hissScore = clampd((jump - 1.85) / 1.5, 0.0, 1.0);
            }

            // Compressor surge flutter ("stu-tu-tu"): strong sustained 9.5-25.5 Hz periodic chop during genuine lift drop!
            std::vector<double> seg;
            seg.reserve(e1 - e0);
            for (size_t k = e0; k < e1; ++k) seg.push_back(envBov[k]);
            double postMed = percentile(seg, 0.50);
            double postMean = std::accumulate(seg.begin(), seg.end(), 0.0) / (double)seg.size();
            double chopScore = 0.0;
            if (preRmsMed > rms95 * 0.42 && postRmsMed < preRmsMed * 0.72 && postMed > rms95 * 0.085
                && postMed > postLowMed * 0.36 && postMed > preBovMed * 0.55 && postLowMed < preLowMed * 0.72) {
                std::vector<std::complex<double>> mb(128, {0.0, 0.0});
                size_t mLen = std::min<size_t>(seg.size(), 128);
                for (size_t k = 0; k < mLen; ++k) {
                    double w = 0.5 * (1.0 - std::cos(2.0 * kPi * (double)k / (double)std::max<size_t>(1, mLen - 1)));
                    mb[k] = {(seg[k] - postMean) / std::max(postMean, 1e-9) * w, 0.0};
                }
                fftInPlace(mb, false);
                double dfM = envRate / 128.0;
                double maxChopBin = 0.0, maxChopHz = 0.0, sumRest = 1e-12;
                int nRest = 0;
                for (size_t b = 2; b < 60; ++b) {
                    double fm = (double)b * dfM;
                    double p = std::norm(mb[b]);
                    if (fm >= 9.5 && fm <= 25.5) {
                        if (p > maxChopBin) { maxChopBin = p; maxChopHz = fm; }
                    } else if (fm > 28.0 && fm <= 75.0) {
                        sumRest += p; ++nRest;
                    }
                }
                double meanRest = sumRest / (double)std::max(1, nRest);
                double snr = maxChopBin / std::max(meanRest, 1e-12);
                double fPost = trackedF0[std::min(T - 1, lt + 3)];
                bool isEngineFire = (std::fabs(maxChopHz - fPost) / std::max(fPost, 1.0) < 0.18)
                                    || (std::fabs(maxChopHz - 0.5 * fPost) / std::max(0.5 * fPost, 1.0) < 0.18);
                if (!isEngineFire) {
                    chopScore = clampd((snr - 40.0) / 30.0, 0.0, 1.0);
                }
            }
            maxBov = std::max(maxBov, std::max(hissScore, chopScore));
        }
        prof.bovFlutterScore = maxBov;
    }

    // 6c. Strict High-Q Air-Cooled Fin-Ringing Detector (ONLY active when RPM sweeps so harmonics smear out!)
    if (prof.hasRevOrSweep) {
        std::vector<double> meanLogP(maxBin10k, 0.0);
        for (size_t b = 0; b < maxBin10k; ++b) meanLogP[b] = sumLogPHi[b] * invAll;

        // ±16 bins (±94 Hz) cleanly clears the 64 ms Hann main lobe (±31 Hz) and catches Q=45-60 fin modes
        // while still suppressing broad Q=10 liquid-cooled block modes (400-700 Hz wide).
        std::vector<double> sharpProm(maxBin10k, 0.0);
        computeConstantQProminence(meanLogP, sharpProm, 12, 18, 0.025);

        size_t b0 = std::min(maxBin10k - 2, (size_t)std::ceil(1850.0 / dfHi));
        size_t b1 = std::min(maxBin10k - 2, (size_t)std::floor(8800.0 / dfHi));
        int needleCount = 0;
        double needleStrength = 0.0;
        size_t minGap = std::max<size_t>(6, (size_t)std::llround(420.0 / dfHi));
        size_t lastBin = 0;
        for (size_t b = b0 + 1; b + 1 <= b1; ++b) {
            if (sharpProm[b] >= 3.4 && sharpProm[b] >= sharpProm[b - 1] && sharpProm[b] >= sharpProm[b + 1]) {
                if (needleCount == 0 || b - lastBin >= minGap) {
                    ++needleCount;
                    needleStrength += (sharpProm[b] - 2.6);
                    lastBin = b;
                }
            }
        }
        prof.airCooledScore = clampd(((double)std::max(0, needleCount - 1) / 2.2) * clampd(needleStrength / 5.5, 0.35, 1.3), 0.0, 1.0);
    }

    // ---- 7. Per-Engine Banded-Viterbi Hypothesis Testing & Hybrid Probabilistic Scoring ----
    std::vector<EngineTemplate> templates;
    for (const auto& c : presets()) {
        if (c.category == opt.category) templates.push_back(buildTemplate(c));
    }
    if (templates.empty()) {
        res.error = "no presets available for category '" + opt.category + "'";
        return res;
    }

    double bestScWhineGlobal = 0.0;
    double bestPrimaryWhineGlobal = 0.0;
    std::vector<std::pair<std::string, double>> candUneven;

    std::vector<CandidateMatch> matches;
    matches.reserve(templates.size());

    // Low-RMS frames for accurate steady-idle RPM checking
    std::vector<double> actRms;
    actRms.reserve(T);
    for (size_t idx : activeIdx) actRms.push_back(allFrames[idx].rms);
    const double actRms22 = percentile(actRms, 0.22);

    for (const auto& tmpl : templates) {
        const EngineConfig& cfg = *tmpl.cfg;
        CandidateMatch cm;
        cm.presetName = cfg.name;
        cm.layoutName = cfg.layoutName();
        cm.description = cfg.description;
        cm.firingOrder = tmpl.firingOrder;

        const int nRpm = 104;
        const double rLo = std::max(300.0, cfg.idleRpm * 0.52);
        const double rHi = cfg.limiterRpm * 1.12;
        const double rOctStep = std::log2(rHi / rLo) / (double)(nRpm - 1);
        const int rBand = std::max(5, (int)std::ceil(maxOctHop / rOctStep));
        std::vector<double> rGrid(nRpm);
        for (int j = 0; j < nRpm; ++j)
            rGrid[j] = rLo * std::pow(rHi / rLo, (double)j / (double)(nRpm - 1));

        struct OrdTerm { int idx; double ord; double w; };
        std::vector<OrdTerm> posTerms, forbTerms;
        const double maxCheckOrd = std::min(24.0, std::max(4.2 * tmpl.firingOrder, 6.0));
        double posWTotal = 0.0;
        for (int m = 0; m < EngineTemplate::kNumHalfOrders; ++m) {
            double ord = 0.5 * (double)(m + 1);
            if (ord > maxCheckOrd + 0.01) break;
            double w = tmpl.orderW[m];
            if (w >= 0.14) {
                double hDecay = 1.0 / std::pow(std::max(1.0, ord / std::max(0.5, tmpl.firingOrder)), 0.38);
                posTerms.push_back({m, ord, w * hDecay});
                posWTotal += w * hDecay;
            } else if (ord < 2.1 * tmpl.firingOrder) {
                // On strongly uneven / UEL engines, nonlinear blowdown coupling prevents strict cancellation
                // of integer sub-orders (1.0, 2.0, 3.0), so only strictly even-fire engines forbid them!
                bool allowUnevenInt = (tmpl.unevenness > 0.22 || tmpl.hasUel) && std::fabs(ord - std::round(ord)) < 0.05;
                if (!allowUnevenInt) forbTerms.push_back({m, ord, 1.0});
            }
        }
        posWTotal = std::max(posWTotal, 1.0);

        std::vector<std::vector<double>> dp(T, std::vector<double>(nRpm, -1e9));
        std::vector<std::vector<int>> back(T, std::vector<int>(nRpm, 0));

        for (size_t t = 0; t < T; ++t) {
            const auto& fr = allFrames[activeIdx[t]];
            const double f0Ref = trackedF0[t];
            for (int j = 0; j < nRpm; ++j) {
                const double rpm = rGrid[j];
                const double fCrank = rpm / 60.0;
                const double fFire = fCrank * tmpl.firingOrder;
                const double fBank = fCrank * tmpl.bankOrder;

                double posE = 0.0, negE = 0.0;
                for (const auto& pt : posTerms) {
                    double f = pt.ord * fCrank;
                    if (f > 5000.0) break;
                    posE += pt.w * dualProm(fr, dfLo, dfHi, dfEnv, f, pt.ord <= tmpl.firingOrder * 1.1);
                }
                for (const auto& ft : forbTerms) {
                    double f = ft.ord * fCrank;
                    if (f > 2800.0) break;
                    double pv = dualProm(fr, dfLo, dfHi, dfEnv, f, true);
                    if (pv > 4.2) negE += (pv - 4.2);
                }

                // Cepstrum match at firing period (or bank period on dual exhausts)
                double cepBonus = 0.0;
                auto cepAt = [&](double hz) {
                    size_t q = (size_t)std::llround((double)sampleRate / std::max(hz, 7.5));
                    if (q >= 4 && q + 2 < fr.cep.size())
                        return std::max({fr.cep[q - 1], fr.cep[q], fr.cep[q + 1]});
                    return 0.0;
                };
                cepBonus = 6.0 * std::max(cepAt(fFire), tmpl.hasDualBankSub ? 0.85 * cepAt(fBank) : 0.0);

                // Soft pitch lock to clean model-free trackedF0 (supports dual-bank & strong uneven sub-orders!)
                double dFire = std::fabs(std::log2(std::max(fFire, 5.0) / std::max(f0Ref, 5.0)));
                double dBank = tmpl.hasDualBankSub
                                   ? (std::fabs(std::log2(std::max(fBank, 5.0) / std::max(f0Ref, 5.0))) + 0.03)
                                   : 9.0;
                double dSubHalf = (tmpl.unevenness > 0.22 && tmpl.firingOrder >= 1.5)
                                      ? (std::fabs(std::log2(std::max(0.5 * fFire, 5.0) / std::max(f0Ref, 5.0))) + 0.08)
                                      : 9.0;
                double dSubCrank = (tmpl.unevenness > 0.22 && tmpl.orderW[0] >= 0.30)
                                       ? (std::fabs(std::log2(std::max(0.5 * fCrank, 5.0) / std::max(f0Ref, 5.0))) + 0.14)
                                       : 9.0;
                double d2nd  = std::fabs(std::log2(std::max(2.0 * fFire, 5.0) / std::max(f0Ref, 5.0))) + 0.42;
                double pitchDist = std::min({dFire, dBank, dSubHalf, dSubCrank, d2nd});
                double lockGain = (tmpl.unevenness > 0.22 || tmpl.hasUel) ? 3.2 : 5.5;
                double pitchLock = lockGain * std::exp(-0.5 * std::pow(pitchDist / 0.16, 2.0));

                // Soft operating-envelope prior
                double envPen = 0.0;
                if (rpm < cfg.idleRpm * 0.72) envPen = 18.0 * std::pow((cfg.idleRpm * 0.72 - rpm) / cfg.idleRpm, 2.0);
                else if (rpm > cfg.limiterRpm * 1.04) envPen = 24.0 * std::pow((rpm - cfg.limiterRpm * 1.04) / cfg.limiterRpm, 2.0);

                double negNorm = forbTerms.empty() ? 0.0 : (negE / (double)forbTerms.size());
                double emit = (posE / posWTotal) * 2.5 - negNorm * 1.45 + cepBonus * 0.38 + pitchLock - envPen;

                if (t == 0) {
                    dp[0][j] = emit;
                } else {
                    double best = -1e18; int bestP = j;
                    int p0 = std::max(0, j - rBand);
                    int p1 = std::min(nRpm - 1, j + rBand);
                    for (int p = p0; p <= p1; ++p) {
                        double dj = (double)std::abs(j - p);
                        double pen = 0.20 * dj * dj;
                        double cand = dp[t - 1][p] - pen;
                        if (cand > best) { best = cand; bestP = p; }
                    }
                    dp[t][j] = best + emit;
                    back[t][j] = bestP;
                }
            }
        }

        // Backtrack optimal RPM trajectory R_k(t)
        std::vector<double> rpmPath(T, cfg.idleRpm);
        int cur = 0;
        for (int j = 1; j < nRpm; ++j) if (dp[T - 1][j] > dp[T - 1][cur]) cur = j;
        for (size_t t = T; t-- > 0;) {
            rpmPath[t] = rGrid[cur];
            if (t > 0) cur = back[t][cur];
        }

        cm.impliedMinRpm = percentile(rpmPath, 0.08);
        cm.impliedAvgRpm = std::accumulate(rpmPath.begin(), rpmPath.end(), 0.0) / (double)T;
        cm.impliedMaxRpm = percentile(rpmPath, 0.97);

        // ---- Evaluate 5 clean, orthogonal sub-scores along R_k(t) ----
        double measOrd[EngineTemplate::kNumHalfOrders]{};
        double explainedSum = 0.0;
        double forbViolationSum = 0.0;
        double f0ConsistencySum = 0.0;
        std::vector<double> scVals, priVals;
        std::vector<double> idleRpms;
        idleRpms.reserve(T / 3 + 4);

        for (size_t t = 0; t < T; ++t) {
            const auto& fr = allFrames[activeIdx[t]];
            const double fCrank = rpmPath[t] / 60.0;
            const double fFire = fCrank * tmpl.firingOrder;
            const double fBank = fCrank * tmpl.bankOrder;

            // Steady low-RMS idle frames only (must be quasi-steady so decelerating coast-downs don't skew idle!)
            bool steady = (t > 0 && t + 1 < T
                           && std::fabs(rpmPath[t + 1] - rpmPath[t - 1]) < 0.12 * rpmPath[t]);
            if (steady && fr.rms <= actRms22 * 1.35 && rpmPath[t] <= cm.impliedMinRpm * 1.38 && f0EmitScore[t] >= 7.5)
                idleRpms.push_back(rpmPath[t]);

            // Firing/bank/uneven-sub consistency against clean model-free trackedF0[t]
            double errFire = std::fabs(std::log2(std::max(fFire, 5.0) / std::max(trackedF0[t], 5.0)));
            double errBank = tmpl.hasDualBankSub
                                 ? std::fabs(std::log2(std::max(fBank, 5.0) / std::max(trackedF0[t], 5.0)))
                                 : 9.0;
            double errSub  = (tmpl.unevenness > 0.22 && tmpl.firingOrder >= 1.5)
                                 ? (std::fabs(std::log2(std::max(0.5 * fFire, 5.0) / std::max(trackedF0[t], 5.0))) + 0.04)
                                 : 9.0;
            double logErr = std::min({errFire, errBank, errSub});
            f0ConsistencySum += std::exp(-0.5 * std::pow(logErr / 0.22, 2.0));

            // Fraction of strong narrowband peaks explained by this candidate's orders
            // Evaluated consistently on promHi up to min(2200 Hz, 3.2 * fFire) so V8flat/V10/V12 are NOT clipped at 400 Hz!
            double hitProm = 0.0, totProm = 1e-6;
            double scanLoHz = std::max(12.0, 0.45 * fCrank);
            double scanHiHz = std::min(2200.0, std::max(360.0, 3.2 * fFire));
            if (scanHiHz <= 380.0 && fr.promLo.size() > 4) {
                size_t bLo = std::max<size_t>(2, (size_t)std::floor(scanLoHz / dfLo));
                size_t bHi = std::min(fr.promLo.size() - 2, (size_t)std::ceil(scanHiHz / dfLo));
                for (size_t b = bLo; b <= bHi; ++b) {
                    if (fr.promLo[b] > 4.2 && fr.promLo[b] >= fr.promLo[b - 1] && fr.promLo[b] >= fr.promLo[b + 1])
                        totProm += fr.promLo[b];
                }
            } else {
                size_t bLo = std::max<size_t>(2, (size_t)std::floor(std::max(35.0, scanLoHz) / dfHi));
                size_t bHi = std::min(fr.promHi.size() - 2, (size_t)std::ceil(scanHiHz / dfHi));
                for (size_t b = bLo; b <= bHi; ++b) {
                    if (fr.promHi[b] > 4.2 && fr.promHi[b] >= fr.promHi[b - 1] && fr.promHi[b] >= fr.promHi[b + 1])
                        totProm += fr.promHi[b];
                }
            }
            for (int m = 0; m < EngineTemplate::kNumHalfOrders; ++m) {
                double ord = 0.5 * (double)(m + 1);
                if (ord > maxCheckOrd + 0.01) break;
                double f = ord * fCrank;
                if (f > 5000.0) break;
                double v = dualProm(fr, dfLo, dfHi, dfEnv, f, ord <= tmpl.firingOrder * 1.1);
                measOrd[m] += v;
                if (tmpl.orderW[m] >= 0.18 && f <= scanHiHz && v > 4.2) hitProm += v;
            }
            explainedSum += clampd(hitProm / std::max(totProm, 12.0), 0.0, 1.0);

            // Sub-fundamental / inter-harmonic falsification along R_k(t)
            if (!forbTerms.empty()) {
                double fv = 0.0;
                for (const auto& ft : forbTerms) {
                    double pv = dualProm(fr, dfLo, dfHi, dfEnv, ft.ord * fCrank, true);
                    if (pv > 4.8) fv += clampd((pv - 4.8) / 13.0, 0.0, 1.0);
                }
                forbViolationSum += fv / (double)forbTerms.size();
            }

            // Strict 12.2x Roots supercharger ladder: requires fCrank >= 68 Hz so 24.4x vs 24.0x (27+ Hz)
            // and 36.6x vs 36.0x (41+ Hz) sit cleanly outside the 64 ms Hann main lobe!
            if (fr.rms >= rms95 * 0.35 && fCrank >= 68.0) {
                double fSc1 = 12.2 * fCrank;
                if (fSc1 * 3.0 < 9500.0) {
                    double pSc1 = peakNear(fr.promHi, dfHi, fSc1, 0.006, 4.0, 7.0);
                    double p8   = peakNear(fr.promHi, dfHi, 8.0 * fCrank, 0.012, 5.0, 12.0);
                    double p16  = peakNear(fr.promHi, dfHi, 16.0 * fCrank, 0.012, 5.0, 12.0);
                    double pSc2 = peakNear(fr.promHi, dfHi, 24.4 * fCrank, 0.006, 4.0, 8.0);
                    double pInt2 = peakNear(fr.promHi, dfHi, 24.0 * fCrank, 0.006, 4.0, 8.0);
                    double pSc3 = peakNear(fr.promHi, dfHi, 36.6 * fCrank, 0.006, 4.0, 9.0);
                    double pInt3 = peakNear(fr.promHi, dfHi, 36.0 * fCrank, 0.006, 4.0, 9.0);
                    double ex1 = std::max(0.0, pSc1 - std::max(p8, p16) - 4.0);
                    double ex2 = std::max(0.0, pSc2 - pInt2 - 4.5);
                    double ex3 = std::max(0.0, pSc3 - pInt3 - 4.5);
                    double sc = (pSc1 > 14.5 && ex1 > 2.0 && ex2 > 2.5 && ex3 > 2.5)
                                    ? clampd((ex1 + ex2 + ex3) / 18.0, 0.0, 1.0)
                                    : 0.0;
                    scVals.push_back(sc);
                }
            }

            // Strict primary gear whine comb
            if (cfg.sound.primaryTeeth > 0 && fr.rms >= rms95 * 0.30) {
                double fPri = (double)cfg.sound.primaryTeeth * fCrank;
                if (fPri >= 700.0 && fPri < 9500.0) {
                    double pp = peakNear(fr.promHi, dfHi, fPri, 0.010, 5.0, 10.0);
                    double pSide = std::max(peakNear(fr.promHi, dfHi, fPri * 0.965, 0.010, 5.0, 10.0),
                                            peakNear(fr.promHi, dfHi, fPri * 1.035, 0.010, 5.0, 10.0));
                    double pr = (pp > 8.5 && pp - pSide > 4.2) ? clampd((pp - pSide - 4.2) / 10.0, 0.0, 1.0) : 0.0;
                    priVals.push_back(pr);
                }
            }
        }
        for (int m = 0; m < EngineTemplate::kNumHalfOrders; ++m) measOrd[m] /= (double)T;

        // 1) Order comb alignment score (0..1) — evaluated on first 3 firing harmonics (unbiased across 1..12 cyls!)
        double meanExplained = explainedSum / (double)T;
        double meanF0Match = f0ConsistencySum / (double)T;
        double meanForbViol = forbViolationSum / (double)T;
        double fireHit = 0.0, fireRef = 0.0;
        const double avgFCrank = cm.impliedAvgRpm / 60.0;
        for (int m = 0; m < EngineTemplate::kNumHalfOrders; ++m) {
            double ord = 0.5 * (double)(m + 1);
            if (ord > std::min(24.0, 3.2 * tmpl.firingOrder) + 0.01) break;
            if (tmpl.orderW[m] < 0.35) continue;
            if (ord * avgFCrank > 2200.0) break; // don't penalize V10/V12 for natural HF rolloff above 2.2 kHz
            double w = tmpl.orderW[m] / std::pow(std::max(1.0, ord / std::max(0.5, tmpl.firingOrder)), 0.55);
            fireHit += w * clampd(measOrd[m] / 11.0, 0.0, 1.0);
            fireRef += w;
        }
        double fireStrength = fireRef > 0.0 ? fireHit / fireRef : 0.0;
        double forbWeight = (tmpl.hasUel || tmpl.unevenness > 0.22) ? 0.35 : 0.62;
        cm.orderScore = clampd(0.32 * fireStrength + 0.36 * meanExplained + 0.32 * meanF0Match - forbWeight * meanForbViol, 0.0, 1.0);

        // 2) Sub-order & firing-symmetry profile match with adaptive noise-floor subtraction
        // (eliminates cylinder-count leakage bias on V6/V8/V10/V12 while sharpening notch/uneven contrast!)
        int nOrdCheck = std::min(EngineTemplate::kNumHalfOrders, (int)std::ceil(maxCheckOrd * 2.0));
        std::vector<double> ordVals((size_t)nOrdCheck, 0.0);
        for (int m = 0; m < nOrdCheck; ++m) ordVals[(size_t)m] = measOrd[m];
        double ordFloor = std::max(3.6, percentile(ordVals, 0.38) + 1.1);
        double ordPeak = percentile(ordVals, 0.98);
        if (ordFloor > ordPeak * 0.65) ordFloor = ordPeak * 0.45; // ensure flat singles don't subtract away all peaks

        double sumMv = 1e-6, sumWv = 1e-6;
        double measSubSum = 0.0, measFireSum = 1e-6;
        std::vector<double> mvArr((size_t)nOrdCheck, 0.0), wvArr((size_t)nOrdCheck, 0.0);
        for (int m = 0; m < nOrdCheck; ++m) {
            double ord = 0.5 * (double)(m + 1);
            double mv = std::pow(std::max(0.0, measOrd[m] - ordFloor), 1.35);
            // Physical harmonic decay above firingOrder distinguishes weak-bank/strong-firing (V8flat/V10/V12)
            // from monotonically decaying lower-order engines (i5turbo/i3/rotary)!
            double harmDecay = 1.0 / std::pow(std::max(1.0, ord / std::max(0.5, tmpl.firingOrder)), 0.45);
            double wv = std::pow(tmpl.orderW[m], 1.45) * harmDecay;
            mvArr[(size_t)m] = mv;
            wvArr[(size_t)m] = wv;
            sumMv += mv;
            sumWv += wv;
            if (ord <= 3.1 * tmpl.firingOrder + 0.5) {
                double rat = ord / std::max(0.5, tmpl.firingOrder);
                if (std::fabs(rat - std::round(rat)) < 0.04) measFireSum += mv;
                else measSubSum += mv;
            }
        }
        double bc = 0.0, l1 = 0.0;
        for (int m = 0; m < nOrdCheck; ++m) {
            double pm = mvArr[(size_t)m] / sumMv;
            double pw = wvArr[(size_t)m] / sumWv;
            bc += std::sqrt(pm * pw);
            l1 += std::fabs(pm - pw);
        }
        double distSim = clampd(0.55 * bc + 0.45 * (1.0 - 0.5 * l1), 0.0, 1.0);
        double measUneven = clampd(measSubSum / (measFireSum + measSubSum), 0.0, 1.0);
        double unevenMatch = 1.0 - std::fabs(measUneven - tmpl.unevenness);
        cm.subOrderScore = clampd(0.70 * distSim + 0.30 * unevenMatch - 0.40 * meanForbViol, 0.0, 1.0);
        candUneven.push_back({cfg.name, measUneven});

        // 3) Operating RPM & Clean Firing-Frequency Envelope Fit (0..1)
        // Works seamlessly on idle-only clips, idle+rev blips, AND high-RPM gear-shifting pulls (where idle is absent!)
        double rpmScore = 0.78;
        double effOrdMax = tmpl.firingOrder;
        double directMaxRpmFire = prof.pitchHiHz * 60.0 / std::max(0.5, effOrdMax);
        double directMinRpmFire = prof.pitchLoHz * 60.0 / std::max(0.5, effOrdMax);
        double directMinRpmBank = tmpl.hasDualBankSub ? (prof.pitchLoHz * 60.0 / std::max(0.5, tmpl.bankOrder)) : directMinRpmFire;
        double directMinRpm = (std::fabs(directMinRpmBank - cfg.idleRpm) < std::fabs(directMinRpmFire - cfg.idleRpm))
                                  ? directMinRpmBank : directMinRpmFire;

        // Hard redline ceiling check (penalizes clearly exceeding limiter, e.g. flat6 at 8261 rpm on v8sc!)
        if (cm.impliedMaxRpm > cfg.limiterRpm * 1.045) {
            rpmScore -= clampd((cm.impliedMaxRpm - cfg.limiterRpm * 1.045) / cfg.limiterRpm * 3.8, 0.0, 0.78);
        }
        if (directMaxRpmFire > cfg.limiterRpm * 1.10) {
            double halfMax = directMaxRpmFire * 0.5;
            if (halfMax > cfg.limiterRpm * 1.10) {
                rpmScore -= 0.55;
            } else {
                rpmScore -= clampd((directMaxRpmFire - cfg.limiterRpm * 1.10) / cfg.limiterRpm * 0.40, 0.0, 0.30);
            }
        }
        // Hard stall floor check: an engine can NEVER run far below its idle speed (regardless of drive/rev/idle!)
        if (directMinRpm < cfg.idleRpm * 0.82) {
            rpmScore -= clampd((cfg.idleRpm * 0.82 - directMinRpm) / cfg.idleRpm * 1.45, 0.0, 0.48);
        }
        if (cm.impliedMinRpm < cfg.idleRpm * 0.78) {
            rpmScore -= clampd((cfg.idleRpm * 0.78 - cm.impliedMinRpm) / cfg.idleRpm * 1.30, 0.0, 0.40);
        }

        // Only enforce upper-bound idle matching when the recording clearly transitions between quiet idle
        // and loud revving (dynamicRatio >= 2.0 with quiet frames). Steady cruise or full-throttle gear-shift
        // drives may never drop to idle, so we must not penalize minRpm > idleRpm on those!
        const bool hasQuietIdleSegment = (prof.dynamicRatio >= 2.0 && actRms22 < rms95 * 0.32);
        if (hasQuietIdleSegment) {
            double idleEst = (idleRpms.size() >= 3)
                                 ? 0.65 * percentile(idleRpms, 0.50) + 0.35 * directMinRpm
                                 : 0.55 * cm.impliedMinRpm + 0.45 * directMinRpm;
            double idleRelErr = std::fabs(idleEst - cfg.idleRpm) / cfg.idleRpm;
            if (idleRelErr < 0.16) {
                rpmScore += 0.22 * (1.0 - idleRelErr / 0.16);
            } else {
                rpmScore -= clampd((idleRelErr - 0.16) * 0.90, 0.0, 0.46);
            }
        } else {
            // Steady idle/cruise or full-throttle drive/pull: reward staying cleanly within [idle, limiter]
            if (cm.impliedMinRpm >= cfg.idleRpm * 0.88 && cm.impliedMaxRpm <= cfg.limiterRpm * 1.045) {
                rpmScore += 0.12;
                // Gentle bonus if a quiet steady clip sits right near target idle RPM
                if (!prof.hasRevOrSweep && std::fabs(directMinRpm - cfg.idleRpm) / cfg.idleRpm < 0.18)
                    rpmScore += 0.10;
            }
        }

        // Dynamic range utilization reward (compare against limiterRpm so 104% rev-limiter blips like V10 still score!)
        if (prof.hasRevOrSweep) {
            double peakFrac = cm.impliedMaxRpm / cfg.limiterRpm;
            if (peakFrac >= 0.76 && peakFrac <= 1.06) {
                rpmScore += 0.12 * clampd((peakFrac - 0.68) / 0.25, 0.3, 1.0);
            } else if (peakFrac < 0.58) {
                rpmScore -= clampd((0.58 - peakFrac) * 0.55, 0.0, 0.22);
            }
        }
        cm.rpmFitScore = clampd(rpmScore, 0.05, 1.0);

        // 4) Zero-False-Positive Physical Acoustic Signatures Score (0..1)
        double sigScore = 0.52;
        double scDetected = (cfg.boost.isSupercharger() && scVals.size() >= 8) ? percentile(scVals, 0.85) : 0.0;
        double priDetected = priVals.size() >= 6 ? percentile(priVals, 0.88) : 0.0;
        bestScWhineGlobal = std::max(bestScWhineGlobal, scDetected);
        bestPrimaryWhineGlobal = std::max(bestPrimaryWhineGlobal, priDetected);

        double turboEvidence = std::max(prof.turboWhistleScore, prof.bovFlutterScore);
        if (cfg.boost.isTurbo()) {
            if (turboEvidence > 0.25) sigScore += (turboEvidence - 0.20) * 0.65;
            if (prof.bovFlutterScore > 0.30 && cfg.boost.bovFlutter > 0.5) sigScore += 0.12;
        } else if (cfg.boost.isSupercharger()) {
            if (scDetected > 0.18) sigScore += (scDetected - 0.14) * 0.90;
        } else {
            if (turboEvidence > 0.40) sigScore -= 0.35 * turboEvidence;
            if (scDetected > 0.28) sigScore -= 0.38 * scDetected;
        }

        if (cfg.airCooled) {
            if (prof.airCooledScore > 0.25) sigScore += (prof.airCooledScore - 0.22) * 0.42;
        } else {
            if (prof.airCooledScore > 0.45) sigScore -= (prof.airCooledScore - 0.45) * 0.30;
        }

        if (cfg.sound.primaryTeeth > 0 && priDetected > 0.20) {
            sigScore += (priDetected - 0.15) * 0.42;
        }

        // Clean high-pass afterfire pop / crackle match (positive evidence when pops are clearly heard;
        // never unfairly penalize quiet-overrun/steady clips where no pops occurred!)
        if (prof.detectedPops >= 4) {
            double expectedCrackle = clampd(cfg.exhaust.crackle * 0.75 + (cfg.limiterSparkCut && !cfg.decelFuelCut ? 0.12 : 0.0),
                                            0.0, 1.0);
            double cErr = std::fabs(prof.crackleScore - expectedCrackle);
            sigScore += (0.48 - cErr) * 0.32;
        }
        cm.signatureScore = clampd(sigScore, 0.05, 1.0);

        // 5) Timbre & Dynamics Similarity (crest factor, physics spectral centroid, 85% rolloff & rev agility)
        // Scales centroid/rolloff down realistically on steady idle-only clips, and uses generous octave tolerance
        // so aftermarket mufflers & different mic positions never override primary order + RPM physics!
        double crestErr = std::fabs(prof.frameCrestDb - tmpl.expectedCrestDb);
        double crestSim = std::exp(-0.5 * std::pow(crestErr / 3.2, 2.0));

        double refAvgRpm = std::max(1000.0, cfg.idleRpm + 0.28 * (cfg.redlineRpm - cfg.idleRpm));
        double rpmScale = clampd(cm.impliedAvgRpm / refAvgRpm, 0.25, 1.75);
        double scaleExp = prof.hasRevOrSweep ? 0.35 : 0.78;
        double expCent = tmpl.expectedCentroidHz * std::pow(rpmScale, scaleExp);
        double centLogErr = std::fabs(std::log2(std::max(prof.spectralCentroidHz, 40.0) / std::max(expCent, 40.0)));
        double centSim = std::exp(-0.5 * std::pow(centLogErr / 0.95, 2.0));

        double expRoll = tmpl.expectedRolloffHz * std::pow(rpmScale, scaleExp);
        double rollLogErr = std::fabs(std::log2(std::max(prof.rolloff85Hz, 40.0) / std::max(expRoll, 40.0)));
        double rollSim = std::exp(-0.5 * std::pow(rollLogErr / 1.05, 2.0));

        double agilSim = 0.72;
        if (prof.hasRevOrSweep && prof.maxOctavesPerSec > 0.35) {
            double agilErr = std::fabs(prof.maxOctavesPerSec - tmpl.expectedRevAgility) / std::max(1.2, tmpl.expectedRevAgility);
            agilSim = std::exp(-0.5 * std::pow(agilErr / 0.80, 2.0));
        }
        cm.timbreScore = clampd(0.24 * crestSim + 0.38 * centSim + 0.20 * rollSim + 0.18 * agilSim, 0.05, 1.0);

        // Weighted hybrid log-likelihood (physics-first: orders + symmetry + RPM dominate over muffler-sensitive timbre)
        cm.rawScore = 3.85 * cm.orderScore
                    + 2.85 * cm.subOrderScore
                    + 3.25 * cm.rpmFitScore
                    + 1.90 * cm.signatureScore
                    + 1.75 * cm.timbreScore;

        auto addTag = [&](const std::string& tag) {
            if (cm.reasons.size() < 4) cm.reasons.push_back(tag);
        };
        if (cm.orderScore >= 0.58) {
            std::ostringstream o;
            o << "+Order " << std::fixed << std::setprecision(1) << cm.firingOrder << " comb";
            addTag(o.str());
        } else if (cm.orderScore < 0.34) {
            addTag("-Weak order lock");
        }
        if (cm.subOrderScore >= 0.72) {
            addTag(tmpl.unevenness > 0.36 ? "+Uneven cadence match" : "+Order symmetry match");
        } else if (cm.subOrderScore < 0.42) {
            addTag("-Order symmetry mismatch");
        }
        if (cm.rpmFitScore >= 0.80) {
            std::ostringstream o;
            o << "+RPM " << (int)std::lround(cm.impliedMinRpm) << "-" << (int)std::lround(cm.impliedMaxRpm) << " fit";
            addTag(o.str());
        } else if (cm.rpmFitScore < 0.55) {
            addTag(cm.impliedMaxRpm > cfg.limiterRpm * 1.04 ? "-Exceeds redline" : "-RPM envelope mismatch");
        }
        if (cfg.boost.isTurbo() && turboEvidence >= 0.30) addTag("+Turbo/BOV cue");
        if (cfg.boost.isSupercharger() && scDetected >= 0.22) addTag("+12.2x blower whine");
        if (cfg.airCooled && prof.airCooledScore >= 0.30) addTag("+Air-cooled fin ring");
        if (cfg.sound.primaryTeeth > 0 && priDetected >= 0.25) addTag("+Primary gear whine");
        if (prof.detectedPops >= 5 && cfg.exhaust.crackle >= 0.35) addTag("+Overrun crackle match");
        if (cm.timbreScore >= 0.80) addTag("+Timbre/centroid match");

        matches.push_back(std::move(cm));
    }

    prof.scWhineScore = bestScWhineGlobal;
    prof.primaryWhineScore = bestPrimaryWhineGlobal;

    // ---- 8. Softmax Posterior Probabilities & Calibrated Confidence ----
    std::sort(matches.begin(), matches.end(), [](const CandidateMatch& a, const CandidateMatch& b) {
        return a.rawScore > b.rawScore;
    });

    for (const auto& cu : candUneven) {
        if (cu.first == matches[0].presetName) { prof.unevennessScore = cu.second; break; }
    }

    const double temp = 0.56;
    const double maxRaw = matches.front().rawScore;
    double sumExp = 0.0;
    for (auto& m : matches) {
        m.probability = std::exp((m.rawScore - maxRaw) / temp);
        sumExp += m.probability;
    }
    for (auto& m : matches) m.probability /= std::max(sumExp, 1e-12);

    const double p1 = matches[0].probability;
    const double p2 = matches.size() > 1 ? matches[1].probability : 0.0;
    const double margin = std::max(0.0, p1 - p2);
    const double sigQuality = clampd(prof.harmonicity / 0.45, 0.20, 1.0)
                            * clampd(prof.activeSec / 1.2, 0.30, 1.0)
                            * (1.0 - 0.85 * clampd((prof.spectralFlatness - 0.55) / 0.30, 0.0, 1.0));
    res.confidence = clampd((0.55 * p1 + 0.45 * clampd(margin * 1.9, 0.0, 1.0)) * sigQuality, 0.05, 0.99);

    if (res.confidence >= 0.68) res.confidenceTier = "HIGH";
    else if (res.confidence >= 0.38) res.confidenceTier = "MEDIUM";
    else res.confidenceTier = "LOW";

    {
        std::ostringstream s;
        s << "Most likely " << matches[0].presetName << " (" << matches[0].layoutName << ") at "
          << std::fixed << std::setprecision(1) << matches[0].probability * 100.0 << "% probability";
        if (matches.size() > 1 && p1 - p2 < 0.18) {
            s << "; close runner-up: " << matches[1].presetName << " (" << matches[1].probability * 100.0 << "%)";
        }
        res.summary = s.str();
    }

    res.candidates = std::move(matches);
    return res;
}

std::string formatIdentifyReport(const IdentifyResult& res, int topN) {
    std::ostringstream o;
    const auto& p = res.profile;
    std::ostringstream sub;
    sub << "category=" << res.category << " · " << std::fixed << std::setprecision(1) << p.durationSec
        << " s · " << p.sampleRate << " Hz · " << p.channels << " ch";
    o << th::banner("Hybrid Engine Audio Identifier", sub.str()) << "\n";

    o << th::section("1 · Audio Breakdown & Spectral Profile", 82) << "\n";
    o << std::fixed << std::setprecision(1);
    o << "  " << th::dim() << "Activity      :" << th::reset() << " " << th::bright() << p.activityProfile << th::reset()
      << th::dim() << "  (" << p.activeSec << " s active, pitch " << p.pitchLoHz << "–" << p.pitchHiHz << " Hz, ratio "
      << std::setprecision(2) << p.dynamicRatio << "x)" << th::reset() << "\n";
    o << std::setprecision(1);
    o << "  " << th::dim() << "Dynamics      :" << th::reset() << " RMS " << p.rmsDbfs << " dBFS · Peak " << p.peakDbfs
      << " dBFS · Crest " << th::cyan() << p.crestDb << " dB" << th::reset()
      << th::dim() << " (frame med " << p.frameCrestDb << " dB)" << th::reset() << "\n";
    o << "  " << th::dim() << "Spectrum      :" << th::reset() << " Dominant " << th::bold() << th::accent()
      << p.dominantHz << " Hz" << th::reset() << " · Centroid " << th::cyan() << p.spectralCentroidHz << " Hz" << th::reset()
      << " · 85% Rolloff " << p.rolloff85Hz << " Hz · Flatness " << std::setprecision(2) << p.spectralFlatness << "\n";
    if (!p.topPeaks.empty()) {
        o << "  " << th::dim() << "Top FFT peaks :" << th::reset() << " ";
        for (size_t i = 0; i < p.topPeaks.size(); ++i) {
            if (i) o << th::dim() << " · " << th::reset();
            o << (i == 0 ? th::accent() : th::bright()) << std::setprecision(1) << p.topPeaks[i].first << " Hz" << th::reset()
              << th::dim() << " (" << p.topPeaks[i].second << " dB)" << th::reset();
        }
        o << "\n";
    }
    o << "\n";
    const char* bandCols[] = {th::accent(), th::accent(), th::yellow(), th::green(), th::cyan(), th::cyan(), th::magenta()};
    for (size_t i = 0; i < p.bands.size(); ++i) {
        const auto& b = p.bands[i];
        double frac = clampd((b.relDb + 45.0) / 45.0, 0.0, 1.0);
        o << "    " << th::dim() << std::left << std::setw(14) << b.label << th::reset()
          << std::right << std::setw(6) << std::setprecision(1) << b.relDb << " dB  "
          << th::bar(frac, 26, bandCols[i % 7]) << "\n";
    }

    o << "\n" << th::section("2 · Detected Acoustic Signatures", 82) << "\n";
    auto sigRow = [&](const char* label, double val, const char* col, const std::string& note) {
        o << "  " << th::dim() << std::left << std::setw(22) << label << th::reset()
          << th::bar(val, 18, col) << " " << std::right << std::setw(3) << (int)std::lround(val * 100.0) << "%  "
          << th::dim() << note << th::reset() << "\n";
    };
    sigRow("Harmonicity",       p.harmonicity,       th::green(),   p.harmonicity > 0.5 ? "strong tonal engine orders" : "noisy or broadband");
    sigRow("Uneven cadence",    p.unevennessScore,   th::yellow(),  p.unevennessScore > 0.35 ? "uneven / sub-order rich" : "smooth even-fire orders");
    sigRow("Turbo / BOV cue",   std::max(p.turboWhistleScore, p.bovFlutterScore), th::cyan(),
           "whistle " + std::to_string((int)std::lround(p.turboWhistleScore * 100)) + "%, lift BOV/flutter "
           + std::to_string((int)std::lround(p.bovFlutterScore * 100)) + "%");
    sigRow("Supercharger whine",p.scWhineScore,      th::magenta(), "strict non-integer 12.2x Roots ladder");
    sigRow("Air-cooled ring",   p.airCooledScore,    th::accent(),  "high-Q stationary cooling-fin modes (1.8-8.8 kHz)");
    sigRow("Overrun crackle",   p.crackleScore,      th::red(),     std::to_string(p.detectedPops) + " sharp high-band afterfire crack(s)");

    o << "\n" << th::section("3 · Probabilistic Engine Identification (" + res.category + ")", 82) << "\n";
    o << th::dim()
      << "  " << std::left << std::setw(4) << "#" << std::setw(13) << "PRESET" << std::setw(16) << "LAYOUT"
      << std::setw(26) << "PROBABILITY" << std::setw(15) << "IMPLIED RPM" << "KEY EVIDENCE" << th::reset() << "\n";
    o << "  " << th::hrule(96) << "\n";

    const int showN = std::min<int>((int)res.candidates.size(), std::max(1, topN));
    for (int i = 0; i < showN; ++i) {
        const auto& c = res.candidates[(size_t)i];
        const char* pCol = (i == 0) ? th::green() : (i == 1 ? th::cyan() : th::dim());
        std::ostringstream rpmS, evS;
        rpmS << (int)std::lround(c.impliedMinRpm) << "-" << (int)std::lround(c.impliedMaxRpm);
        for (size_t r = 0; r < c.reasons.size(); ++r) {
            if (r) evS << " · ";
            evS << c.reasons[r];
        }
        o << "  " << (i == 0 ? th::bold() : th::dim()) << std::left << std::setw(4) << (i + 1) << th::reset()
          << (i == 0 ? th::bold() : "") << (res.category == "bike" ? th::yellow() : th::cyan())
          << std::setw(13) << c.presetName << th::reset()
          << std::setw(16) << c.layoutName
          << th::bar(c.probability, 16, pCol) << " "
          << (i == 0 ? th::bold() : "") << pCol << std::right << std::setw(5) << std::setprecision(1)
          << c.probability * 100.0 << "%" << th::reset() << "   "
          << std::left << th::dim() << std::setw(15) << rpmS.str() << th::reset()
          << evS.str() << "\n";
    }

    if (!res.candidates.empty()) {
        const auto& top = res.candidates[0];
        o << "\n  " << th::dim() << "Top-1 breakdown :" << th::reset()
          << " order=" << (int)std::lround(top.orderScore * 100) << "%"
          << " · symmetry=" << (int)std::lround(top.subOrderScore * 100) << "%"
          << " · rpm-fit=" << (int)std::lround(top.rpmFitScore * 100) << "%"
          << " · signatures=" << (int)std::lround(top.signatureScore * 100) << "%"
          << " · timbre=" << (int)std::lround(top.timbreScore * 100) << "%\n";
    }

    std::string confBadge = res.confidenceTier == "HIGH"
                                ? th::badgeOk("CONFIDENCE: HIGH (" + std::to_string((int)std::lround(res.confidence * 100)) + "%)")
                                : (res.confidenceTier == "MEDIUM"
                                       ? th::badgeWarn("CONFIDENCE: MEDIUM (" + std::to_string((int)std::lround(res.confidence * 100)) + "%)")
                                       : th::badgeErr("CONFIDENCE: LOW (" + std::to_string((int)std::lround(res.confidence * 100)) + "%)"));
    o << "\n  " << th::bold() << th::accent() << "▶ Verdict: " << th::bright() << res.summary << th::reset()
      << "   " << confBadge << "\n";
    return o.str();
}

std::string formatIdentifyJson(const IdentifyResult& res, int topN) {
    auto esc = [](const std::string& s) {
        std::string out;
        for (char c : s) {
            if (c == '"' || c == '\\') out += '\\';
            out += c;
        }
        return out;
    };
    const auto& p = res.profile;
    std::ostringstream o;
    o << std::fixed << std::setprecision(4);
    o << "{\n"
      << "  \"category\": \"" << esc(res.category) << "\",\n"
      << "  \"confidence\": " << res.confidence << ",\n"
      << "  \"confidence_tier\": \"" << res.confidenceTier << "\",\n"
      << "  \"summary\": \"" << esc(res.summary) << "\",\n"
      << "  \"profile\": {\n"
      << "    \"duration_sec\": " << p.durationSec << ",\n"
      << "    \"active_sec\": " << p.activeSec << ",\n"
      << "    \"sample_rate\": " << p.sampleRate << ",\n"
      << "    \"dominant_hz\": " << p.dominantHz << ",\n"
      << "    \"centroid_hz\": " << p.spectralCentroidHz << ",\n"
      << "    \"rolloff85_hz\": " << p.rolloff85Hz << ",\n"
      << "    \"harmonicity\": " << p.harmonicity << ",\n"
      << "    \"pitch_lo_hz\": " << p.pitchLoHz << ",\n"
      << "    \"pitch_hi_hz\": " << p.pitchHiHz << ",\n"
      << "    \"turbo_whistle\": " << p.turboWhistleScore << ",\n"
      << "    \"bov_flutter\": " << p.bovFlutterScore << ",\n"
      << "    \"supercharger_whine\": " << p.scWhineScore << ",\n"
      << "    \"air_cooled_ring\": " << p.airCooledScore << ",\n"
      << "    \"crackle\": " << p.crackleScore << ",\n"
      << "    \"detected_pops\": " << p.detectedPops << "\n"
      << "  },\n"
      << "  \"predictions\": [\n";
    int n = std::min<int>((int)res.candidates.size(), std::max(1, topN));
    for (int i = 0; i < n; ++i) {
        const auto& c = res.candidates[(size_t)i];
        o << "    {\"rank\": " << (i + 1)
          << ", \"preset\": \"" << esc(c.presetName) << "\""
          << ", \"layout\": \"" << esc(c.layoutName) << "\""
          << ", \"probability\": " << c.probability
          << ", \"firing_order\": " << c.firingOrder
          << ", \"implied_rpm\": [" << std::setprecision(1) << c.impliedMinRpm << ", " << c.impliedMaxRpm << "]" << std::setprecision(4)
          << ", \"scores\": {\"order\": " << c.orderScore << ", \"symmetry\": " << c.subOrderScore
          << ", \"rpm_fit\": " << c.rpmFitScore << ", \"signatures\": " << c.signatureScore
          << ", \"timbre\": " << c.timbreScore << "}}" << (i + 1 < n ? "," : "") << "\n";
    }
    o << "  ]\n}\n";
    return o.str();
}

} // namespace ss
