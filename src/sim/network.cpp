#include "network.hpp"
#include <string>
#include <map>

namespace ss {

int AcousticNetwork::addPipe(double length, double dia, double T, double gamma, double absorption,
                             bool isExhaust, double steepness) {
    Pipe p;
    p.dia = dia; p.area = kPi * dia * dia / 4.0; p.T = T; p.gamma = gamma;
    p.c = soundSpeed(T, gamma);
    p.length = std::max(length, 2.2 * p.c / fs_);          // headroom for thermal & nonlinear delay modulation
    p.Z = p.c / p.area;
    p.delay = p.length / p.c * fs_;
    p.isExhaust = isExhaust;
    p.steep = steepness;
    // Losses: turbulent visco-thermal wall/bend loss grows with L/d; packing removes highs.
    double ld = p.length / std::max(dia, 0.005);
    double alpha = 0.028 * ld / 10.0 + 0.30 * absorption * p.length;
    p.gain = std::exp(-alpha);
    double fc = 15000.0 / (1.0 + ld / 45.0);
    if (absorption > 0) fc = std::min(fc, 9000.0 * (1.0 - 0.65 * absorption) + 1200.0);
    fc = clampd(fc, 600.0, 0.45 * fs_);
    p.aDc = 1.0 - std::exp(-2.0 * kPi * 2.0 / fs_);
    for (int i = 0; i < 2; ++i) { p.line[i].init(p.delay * 1.45 + 8); p.lp[i].setCutoff(fc, fs_); }
    pipes.push_back(std::move(p));
    return (int)pipes.size() - 1;
}

int AcousticNetwork::addJunction(const std::vector<PipeEnd>& ends) {
    junctions.push_back({ends, 0.0});
    return (int)junctions.size() - 1;
}

int AcousticNetwork::addOpenEnd(PipeEnd e) {
    OpenEnd o; o.e = e;
    const Pipe& p = pipes[e.pipe];
    // radiation: reflection coefficient ~ -1 at low ka, falling off above ka ~ 1
    double fc = p.c / (2.0 * kPi * (p.dia / 2.0));
    o.refl.setCutoff(clampd(fc, 200.0, 0.45 * fs_), fs_);
    opens.push_back(o);
    return (int)opens.size() - 1;
}

int AcousticNetwork::addVolume(double V, double T, double gamma) {
    Volume v; v.V = std::max(V, 1e-5); v.T = T; v.gamma = gamma;
    volumes.push_back(v);
    return (int)volumes.size() - 1;
}

void AcousticNetwork::attachToVolume(int vol, PipeEnd e) { volumes[vol].ends.push_back(e); }

int AcousticNetwork::addOrifice(int vol, PipeEnd e, double cd) {
    Orifice o; o.volume = vol; o.e = e; o.cd = cd;
    orifices.push_back(o);
    return (int)orifices.size() - 1;
}

void AcousticNetwork::readAll(double exhaustGasSpeed) {
    const double exSpd = clampd(exhaustGasSpeed, 0.78, 1.25);
    for (auto& p : pipes) {
        double d = p.isExhaust ? (p.delay / exSpd) : p.delay;
        double dFwd = d;
        if (p.steep > 0.0) {
            // Finite-amplitude nonlinear wave steepening: high-pressure blowdown crests
            // travel faster than troughs, naturally producing authentic exhaust rasp.
            double k = clampd((p.inc[1] - p.dc) * 7.5e-6 * p.steep, -0.14, 0.14);
            p.shF += 0.25 * (k - p.shF);
            dFwd = std::max(1.0, d * (1.0 - p.shF));
        }
        double r0 = p.line[0].read(dFwd);
        double r1 = p.line[1].read(std::max(1.0, d));
        // Attenuate travelling/AC waves without draining static DC pressure/vacuum.
        p.dc += p.aDc * (0.5 * (r0 + r1) - p.dc);
        p.inc[1] = p.lp[0].process(p.dc + p.gain * (r0 - p.dc));
        p.inc[0] = p.lp[1].process(p.dc + p.gain * (r1 - p.dc));
    }
}

void AcousticNetwork::solveBoundaries() {
    // scattering junctions (with optional injected mass flow, used for afterfire bangs)
    for (auto& j : junctions) {
        double sy = 0, sp = 0;
        for (auto& e : j.ends) { const Pipe& p = pipes[e.pipe]; sy += 1.0 / p.Z; sp += p.inc[e.end] / p.Z; }
        double pj = (2.0 * sp + j.source) / sy;
        for (auto& e : j.ends) { Pipe& p = pipes[e.pipe]; p.out[e.end] = pj - p.inc[e.end]; }
    }
    // radiating open ends (optional pBias supports pressurized boosted intake supply)
    for (auto& o : opens) {
        Pipe& p = pipes[o.e.pipe];
        double in = p.inc[o.e.end];
        double r = o.pBias - o.refl.process(in);
        p.out[o.e.end] = r;
        o.prevMdot = o.mdot;
        o.mdot = (in - r) / p.Z;                          // mass flow leaving the pipe
        o.radiated = (o.mdot - o.prevMdot) * fs_ / (4.0 * kPi);   // monopole, Pa at 1 m
    }
    // 0-D volumes act as pressure sources for attached pipe ends
    for (auto& v : volumes) {
        v.netIn = 0;
        for (auto& e : v.ends) {
            Pipe& p = pipes[e.pipe];
            p.out[e.end] = v.p - p.inc[e.end];
            v.netIn -= p.flowInto(e.end);
        }
    }
    // orifices (throttles): implicit with the downstream pipe
    for (auto& o : orifices) {
        Volume& v = volumes[o.volume];
        Pipe& p = pipes[o.e.pipe];
        double inc = p.inc[o.e.end];
        double D = v.p - 2.0 * inc;
        double pUp, TUp, g;
        if (D >= 0) { pUp = kP0 + v.p; TUp = v.T; g = v.gamma; }
        else { pUp = std::max(kP0 + 2.0 * inc, 0.05 * kP0); TUp = p.T; g = p.gamma; }
        pUp = std::max(pUp, 0.05 * kP0);
        double rho = pUp / (kR * TUp);
        double effA = o.cd * o.area;
        double K0 = effA * std::sqrt(2.0 * rho);
        double m0 = solveOrifice(D, K0, p.Z);
        double dpTrue = std::fabs(D - p.Z * m0);
        double dpFrac = clampd(dpTrue / pUp, 0.0, 0.472);
        double Y = 1.0 - 0.62 * dpFrac;
        double m = solveOrifice(D, K0 * Y, p.Z);
        double mmax = chokedFlow(effA, pUp, TUp, g);
        m = clampd(m, -mmax, mmax);
        p.out[o.e.end] = inc + p.Z * m;
        o.mdot = m;
        o.dp = D - p.Z * m;
        v.netIn -= m;
    }
}

void AcousticNetwork::writeAll() {
    for (auto& p : pipes) { p.line[0].push(p.out[0]); p.line[1].push(p.out[1]); }
}

void AcousticNetwork::updateVolumes() {
    for (auto& v : volumes) {
        double c2 = v.gamma * kR * v.T;
        v.p += c2 / v.V * v.netIn * dt_;
        v.p = std::max(v.p, -0.97 * kP0);
    }
}

std::string AcousticNetwork::validate() const {
    std::map<std::pair<int, int>, int> uses;
    for (auto& j : junctions) for (auto& e : j.ends) uses[{e.pipe, e.end}]++;
    for (auto& o : opens) uses[{o.e.pipe, o.e.end}]++;
    for (auto& v : volumes) for (auto& e : v.ends) uses[{e.pipe, e.end}]++;
    for (auto& o : orifices) uses[{o.e.pipe, o.e.end}]++;
    for (auto& e : external_) uses[{e.pipe, e.end}]++;
    for (int i = 0; i < (int)pipes.size(); ++i)
        for (int e = 0; e < 2; ++e) {
            int u = uses[{i, e}];
            if (u != 1) return "pipe " + std::to_string(i) + " end " + std::to_string(e) + " attached " + std::to_string(u) + " times";
        }
    return {};
}

} // namespace ss
