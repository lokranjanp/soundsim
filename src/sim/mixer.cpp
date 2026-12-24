#include "mixer.hpp"
#include <cmath>

namespace ss {

std::vector<std::string> micNames() { return {"exhaust", "engine", "cabin", "rider", "passby", "far"}; }

bool makeMic(const std::string& name, const EngineSim& eng, MicSpec& m) {
    const bool bike = eng.config().isBike();
    double tx = 0, ty = 0; int nt = 0;
    for (auto& s : eng.sources()) if (s.kind == SourceKind::Exhaust) { tx += s.x; ty += s.y; ++nt; }
    if (nt) { tx /= nt; ty /= nt; }
    m = MicSpec{}; m.name = name;
    if (name == "exhaust") {
        m.x = tx + (bike ? 0.35 : 0.0); m.y = ty - (bike ? 0.7 : 1.0); m.z = bike ? 0.9 : 0.6;
        m.description = "1 m behind the tailpipe(s)";
    } else if (name == "engine") {
        if (bike) { m.x = 0.9; m.y = 0.05; m.z = 0.6; m.description = "beside the engine, 0.9 m"; }
        else { m.x = 0.0; m.y = 3.2; m.z = 1.0; m.description = "in front of the car, hood open"; }
    } else if (name == "cabin" || name == "rider") {
        m.interior = true;
        if (bike) { m.x = 0.0; m.y = -0.35; m.z = 1.35; m.spacing = 0.18; m.description = "rider's head (helmet)"; }
        else { m.x = -0.35; m.y = 0.1; m.z = 1.1; m.spacing = 0.18; m.description = "driver's seat"; }
    } else if (name == "passby") {
        m.x = 7.5; m.y = 0.0; m.z = 1.2; m.description = "roadside at 7.5 m (ISO 362 position)";
    } else if (name == "far") {
        m.x = 15.0; m.y = -20.0; m.z = 1.5; m.description = "25 m away, rear quarter";
    } else return false;
    return true;
}

void Mixer::configure(const std::vector<SourceInfo>& sources, const MicSpec& mic, double fs) {
    mic_ = mic;
    const bool bike = mic.name == "rider" || mic.name == "cabin";
    lines_.assign(sources.size(), DelayLine{});
    kinds_.clear();
    for (auto& s : sources) kinds_.push_back((int)s.kind);
    for (int ch = 0; ch < 2; ++ch) taps_[ch].clear();

    double maxDist = 0;
    struct Path { int src; int ch; double dist; double gain; };
    std::vector<Path> paths;
    for (int ch = 0; ch < 2; ++ch) {
        double mx = mic.x + (ch == 0 ? -0.5 : 0.5) * mic.spacing;
        for (int i = 0; i < (int)sources.size(); ++i) {
            const auto& s = sources[i];
            double dx = s.x - mx, dy = s.y - mic.y;
            double dz = s.z - mic.z, dzr = -s.z - mic.z;
            double rd = std::max(0.25, std::sqrt(dx * dx + dy * dy + dz * dz));
            double rr = std::max(0.25, std::sqrt(dx * dx + dy * dy + dzr * dzr));
            paths.push_back({i, ch, rd, 1.0 / rd});
            paths.push_back({i, ch, rr, 0.75 / rr});          // ground (asphalt) reflection
            maxDist = std::max(maxDist, rr);
        }
    }
    double minDist = 1e9;
    for (auto& p : paths) minDist = std::min(minDist, p.dist);
    for (auto& l : lines_) l.init((maxDist - minDist) / kCAir * fs + 8);
    for (auto& p : paths) {
        Tap t;
        t.src = p.src; t.kind = kinds_[p.src];
        t.delay = 1.0 + (p.dist - minDist) / kCAir * fs;
        t.gain = p.gain;
        t.filt = false;
        double fc = 0;
        if (mic.interior) {
            // transmission loss through firewall/body (car) or helmet (bike)
            (void)bike;
            if (mic.name == "cabin") {
                if (t.kind == (int)SourceKind::Exhaust) { fc = 280; t.gain *= 0.35; }
                else if (t.kind == (int)SourceKind::Intake) { fc = 650; t.gain *= 0.25; }
                else { fc = 900; t.gain *= 0.15; }
            } else {
                fc = 3500; t.gain *= 0.6;
            }
        } else {
            // air absorption at long range
            double d = p.dist;
            if (d > 5) fc = std::max(2500.0, 16000.0 * 20.0 / (20.0 + d));
        }
        if (fc > 0) { t.filt = true; t.lp1.setCutoff(fc, fs); t.lp2.setCutoff(fc, fs); }
        taps_[p.ch].push_back(t);
    }
    resetStats();
}

void Mixer::process(const std::vector<double>& src, double& L, double& R) {
    for (size_t i = 0; i < lines_.size(); ++i) lines_[i].push(src[i] * kindGain_[kinds_[i]]);
    double out[2] = {0, 0};
    double kp[kNumSourceKinds] = {0, 0, 0};
    for (int ch = 0; ch < 2; ++ch) {
        for (auto& t : taps_[ch]) {
            double v = lines_[t.src].read(t.delay) * t.gain;
            if (t.filt) v = t.lp2.process(t.lp1.process(v));
            out[ch] += v;
            if (ch == 0) kp[t.kind] += v;
        }
    }
    for (int k = 0; k < kNumSourceKinds; ++k) kindPow_[k] += kp[k] * kp[k];
    n_ += 1;
    L = out[0]; R = out[1];
}

void MasterStage::configure(const std::string& micName, double sr) {
    const double sec[4] = {0.0297, 0.0371, 0.0411, 0.0437};
    for (int i = 0; i < 4; ++i) {
        fdnLen_[i] = sec[i] * sr;
        fdn_[i].init(fdnLen_[i] + 8);
        fdnLp_[i].setCutoff(2600.0, sr);
    }
    dcL_.setCutoff(14.0, sr);
    dcR_.setCutoff(14.0, sr);
    boomL_.setBandpass(95.0, 0.9, sr);
    boomR_.setBandpass(95.0, 0.9, sr);
    cabinBoom_ = (micName == "cabin");
    if (micName == "cabin") wet_ = 0.03;
    else if (micName == "engine" || micName == "rider") wet_ = 0.05;
    else wet_ = 0.08;
    reset();
}

void MasterStage::reset() {
    for (int i = 0; i < 4; ++i) { fdn_[i].clear(); fdnLp_[i].s = 0; }
    dcL_.lp.s = dcR_.lp.s = 0;
    boomL_.reset(); boomR_.reset();
    env_ = 0.0; agcGain_ = 0.04;
}

double MasterStage::softLimit(double x) {
    const double a = std::fabs(x);
    if (a <= 0.62) return x;
    const double y = 0.62 + 0.36 * std::tanh((a - 0.62) / 0.36);
    return x < 0 ? -y : y;
}

void MasterStage::processSpace(double inL, double inR, double& outL, double& outR) {
    double L = inL, R = inR;
    if (cabinBoom_) {
        L += 0.65 * boomL_.process(L);
        R += 0.65 * boomR_.process(R);
    }
    double f[4], sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        f[i] = fdnLp_[i].process(fdn_[i].read(fdnLen_[i])) * 0.76;
        sum += f[i];
    }
    for (int i = 0; i < 4; ++i) {
        fdn_[i].push((i & 1 ? R : L) * 0.5 + f[i] - 0.5 * sum);
    }
    L += wet_ * (f[0] + f[2] - f[3]) * 1.25;
    R += wet_ * (f[1] + f[3] - f[2]) * 1.25;
    outL = dcL_.process(L);
    outR = dcR_.process(R);
}

void MasterStage::processLive(double inL, double inR, double vol, float& outL, float& outR) {
    double L, R;
    processSpace(inL, inR, L, R);
    // Gentle recorder-style automatic level riding: idle stays rich, WOT never clips.
    const double pk = 0.5 * (L * L + R * R);
    env_ += (pk > env_ ? 0.0012 : 0.00012) * (pk - env_);
    const double rms = std::sqrt(env_) + 0.02;
    const double target = 0.28 * std::pow(rms, -0.68);
    agcGain_ += 0.0025 * (clampd(target, 0.003, 0.90) - agcGain_);
    outL = (float)softLimit(L * agcGain_ * vol);
    outR = (float)softLimit(R * agcGain_ * vol);
}

} // namespace ss
