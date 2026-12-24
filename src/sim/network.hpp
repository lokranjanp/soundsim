#pragma once
// 1-D digital-waveguide acoustic network for intake and exhaust gas dynamics.
//
// Every pipe carries two travelling pressure waves (p+ and p-) in delay lines whose length is
// L / c (c from the local gas temperature). Pressures are gauge (relative to ambient). Flows
// are mass flows; with the mass-flow impedance Z = c / A one has p = Z * mdot for a single wave,
// independent of gas density. Boundaries (junctions, open ends, volumes, orifices, valves)
// read the incoming waves of the pipe ends attached to them and write the outgoing waves.
#include <string>
#include <vector>
#include "core/dsp.hpp"
#include "core/rng.hpp"

namespace ss {

struct PipeEnd { int pipe = -1; int end = 0; };   // end 0 = "A", 1 = "B"

struct Pipe {
    double length = 0, dia = 0, area = 0, T = 300, gamma = 1.4, c = 343, Z = 1, delay = 1;
    double gain = 1;           // per-traversal AC amplitude loss
    double dc = 0, aDc = 0;    // slow DC baseline tracker (keeps static vacuum/pressure mass-conserving)
    double steep = 0, shF = 0; // finite-amplitude nonlinear wave steepening (exhaust rasp)
    bool isExhaust = false;    // thermal gas-speed modulation applies to exhaust pipes
    DelayLine line[2];         // line[0]: A -> B (away from engine), line[1]: B -> A (toward engine)
    OnePoleLP lp[2];           // frequency-dependent wall / packing loss
    double inc[2] = {0, 0};    // wave arriving at end e
    double out[2] = {0, 0};    // wave leaving end e (into the pipe)
    double endPressure(int e) const { return inc[e] + out[e]; }
    double flowInto(int e) const { return (out[e] - inc[e]) / Z; }
};

struct Junction { std::vector<PipeEnd> ends; double source = 0; /* injected mass flow kg/s */ };

struct OpenEnd {
    PipeEnd e; OnePoleLP refl; double pBias = 0, mdot = 0, prevMdot = 0, radiated = 0;
};

struct Volume {
    double V = 0.001, T = 300, gamma = 1.4, p = 0;  // p gauge
    std::vector<PipeEnd> ends;
    double netIn = 0;                                // kg/s from orifices this step
};

struct Orifice {   // volume -> pipe end (throttle plate / carb)
    int volume = -1; PipeEnd e; double area = 0, cd = 0.75; double mdot = 0, dp = 0;
};

// Solve mdot = K * sign(D') * sqrt(|D'|) with D' = D - Z * mdot (implicit pipe coupling).
inline double solveOrifice(double D, double K, double Z) {
    if (K <= 0) return 0;
    double s = D >= 0 ? 1.0 : -1.0, Da = std::fabs(D);
    double K2 = K * K, K2Z = K2 * Z;
    return s * (2.0 * K2 * Da) / (K2Z + std::sqrt(K2Z * K2Z + 4.0 * K2 * Da));
}

inline double chokedFlow(double effArea, double pUp, double TUp, double gamma) {
    double crit = std::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    return effArea * pUp * std::sqrt(gamma / (kR * TUp)) * crit;
}

class AcousticNetwork {
public:
    explicit AcousticNetwork(double fs) : fs_(fs), dt_(1.0 / fs) {}
    int addPipe(double length, double dia, double T, double gamma, double absorption = 0,
                bool isExhaust = false, double steepness = 0.0);
    int addJunction(const std::vector<PipeEnd>& ends);
    int addOpenEnd(PipeEnd e);
    int addVolume(double V, double T, double gamma);
    void attachToVolume(int vol, PipeEnd e);
    int addOrifice(int vol, PipeEnd e, double cd);

    void readAll(double exhaustGasSpeed = 1.0);
    void solveBoundaries();
    void writeAll();
    void updateVolumes();

    // Ends driven by external code (cylinder valves) must be registered for validation.
    void markExternal(PipeEnd e) { external_.push_back(e); }
    std::string validate() const;

    std::vector<Pipe> pipes;
    std::vector<Junction> junctions;
    std::vector<OpenEnd> opens;
    std::vector<Volume> volumes;
    std::vector<Orifice> orifices;
    double fs() const { return fs_; }
private:
    double fs_, dt_;
    std::vector<PipeEnd> external_;
};

} // namespace ss
