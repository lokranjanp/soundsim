#include "environment.hpp"
#include <algorithm>
#include <cmath>

namespace ss {

std::vector<std::string> Environment::names() { return {"open", "garage", "tunnel"}; }

bool Environment::configure(const std::string& envName, double sr) {
    name_ = envName;
    taps_.clear(); combsL_.clear(); combsR_.clear();
    if (envName == "open" || envName.empty()) {
        name_ = "open";
        active_ = false;
        return true;
    }

    auto addComb = [&](std::vector<Comb>& vec, double ms, double rt60, double dampHz) {
        Comb c;
        c.delaySamples = std::max(8.0, ms * 1e-3 * sr);
        c.dl.init(c.delaySamples + 8);
        c.lp.setCutoff(clampd(dampHz, 400.0, 0.45 * sr), sr);
        c.fb = std::pow(10.0, -3.0 * (ms * 1e-3) / std::max(0.05, rt60));
        vec.push_back(std::move(c));
    };

    if (envName == "garage") {
        active_ = true;
        erWet_ = 0.48;
        wet_ = 0.24;
        erL_.init(0.06 * sr + 8); erR_.init(0.06 * sr + 8);
        // Tight concrete walls: strong early reflections (6..32 ms)
        const double ms[] = {6.2, 10.7, 15.1, 21.4, 27.8, 33.5};
        const double gL[] = {0.55, 0.30, 0.42, 0.24, 0.32, 0.18};
        const double gR[] = {0.32, 0.54, 0.26, 0.40, 0.20, 0.30};
        for (int i = 0; i < 6; ++i) taps_.push_back({ms[i] * 1e-3 * sr, gL[i], gR[i]});
        const double cL[] = {17.3, 23.9, 29.7, 36.1};
        const double cR[] = {18.7, 25.1, 31.3, 37.9};
        for (int i = 0; i < 4; ++i) {
            addComb(combsL_, cL[i], 0.45, 3400.0);
            addComb(combsR_, cR[i], 0.45, 3400.0);
        }
        wetHP_.setCutoff(65.0, sr);
        return true;
    }
    if (envName == "tunnel") {
        active_ = true;
        erWet_ = 0.55;
        wet_ = 0.42;
        erL_.init(0.12 * sr + 8); erR_.init(0.12 * sr + 8);
        // Wide arched concrete tunnel: distinct slapback + long damped tail
        const double ms[] = {16.5, 24.0, 35.8, 49.2, 64.5, 81.0};
        const double gL[] = {0.58, 0.28, 0.44, 0.24, 0.34, 0.20};
        const double gR[] = {0.28, 0.58, 0.24, 0.44, 0.20, 0.34};
        for (int i = 0; i < 6; ++i) taps_.push_back({ms[i] * 1e-3 * sr, gL[i], gR[i]});
        const double cL[] = {31.1, 41.9, 53.3, 67.7, 83.1};
        const double cR[] = {33.7, 44.3, 56.9, 71.1, 86.3};
        for (int i = 0; i < 5; ++i) {
            addComb(combsL_, cL[i], 1.45, 2600.0);
            addComb(combsR_, cR[i], 1.45, 2600.0);
        }
        wetHP_.setCutoff(80.0, sr);
        return true;
    }
    return false;
}

void Environment::reset() {
    if (!active_) return;
    erL_.clear(); erR_.clear();
    for (auto& c : combsL_) c.clear();
    for (auto& c : combsR_) c.clear();
    wetHP_.lp.s = 0;
}

void Environment::process(double inL, double inR, double& outL, double& outR) {
    if (!active_) { outL = inL; outR = inR; return; }
    erL_.push(inL); erR_.push(inR);
    double eL = 0, eR = 0;
    for (auto& t : taps_) {
        eL += erL_.read(t.delaySamples) * t.gL;
        eR += erR_.read(t.delaySamples) * t.gR;
    }
    double mono = wetHP_.process(0.5 * (inL + inR));
    double rL = 0, rR = 0;
    for (auto& c : combsL_) rL += c.process(mono);
    for (auto& c : combsR_) rR += c.process(mono);
    rL /= (double)combsL_.size();
    rR /= (double)combsR_.size();
    outL = inL + erWet_ * eL + wet_ * rL;
    outR = inR + erWet_ * eR + wet_ * rR;
}

} // namespace ss
