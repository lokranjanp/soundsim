#pragma once
#include <vector>
#include <cmath>
#include <cstddef>
#include "constants.hpp"

namespace ss {

// Circular delay line with linear-interpolated fractional reads.
class DelayLine {
public:
    void init(double maxDelaySamples) {
        size_t n = 8;
        while (n < (size_t)maxDelaySamples + 4) n <<= 1;
        buf_.assign(n, 0.0); mask_ = n - 1; w_ = 0;
    }
    inline void push(double x) { buf_[w_] = x; w_ = (w_ + 1) & mask_; }
    // d >= 1. d == 1 returns the most recently pushed sample.
    inline double read(double d) const {
        size_t i = (size_t)d; double f = d - (double)i;
        double a = buf_[(w_ - i) & mask_];
        double b = buf_[(w_ - i - 1) & mask_];
        return a + (b - a) * f;
    }
    void clear() { std::fill(buf_.begin(), buf_.end(), 0.0); }
    void fill(double v) { std::fill(buf_.begin(), buf_.end(), v); }
private:
    std::vector<double> buf_; size_t mask_ = 0; size_t w_ = 0;
};

struct OnePoleLP {
    double a = 1.0, s = 0.0;
    void setCutoff(double fc, double fs) { a = 1.0 - std::exp(-2.0 * kPi * fc / fs); if (a > 1) a = 1; if (a < 0) a = 0; }
    inline double process(double x) { s += a * (x - s); return s; }
};

struct OnePoleHP {
    OnePoleLP lp;
    void setCutoff(double fc, double fs) { lp.setCutoff(fc, fs); }
    inline double process(double x) { return x - lp.process(x); }
};

// RBJ biquad, transposed direct form II.
struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void setBandpass(double f, double Q, double fs) {   // constant 0 dB peak gain
        double w = 2 * kPi * std::min(f, 0.49 * fs) / fs, al = std::sin(w) / (2 * Q), a0 = 1 + al;
        b0 = al / a0; b1 = 0; b2 = -al / a0; a1 = -2 * std::cos(w) / a0; a2 = (1 - al) / a0;
    }
    void setLowpass(double f, double Q, double fs) {
        double w = 2 * kPi * std::min(f, 0.49 * fs) / fs, al = std::sin(w) / (2 * Q), c = std::cos(w), a0 = 1 + al;
        b0 = (1 - c) / 2 / a0; b1 = (1 - c) / a0; b2 = b0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    void setHighpass(double f, double Q, double fs) {
        double w = 2 * kPi * std::min(f, 0.49 * fs) / fs, al = std::sin(w) / (2 * Q), c = std::cos(w), a0 = 1 + al;
        b0 = (1 + c) / 2 / a0; b1 = -(1 + c) / a0; b2 = b0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    inline double process(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void reset() { z1 = z2 = 0; }
};

// Windowed-sinc FIR decimator (stereo) from the physics rate down to the output rate.
class Decimator {
public:
    void init(int factor) {
        M_ = std::max(1, factor);
        if (M_ == 1) return;
        int N = 32 * M_ + 1;
        h_.assign(N, 0.0);
        double fc = 0.46 / M_;                       // normalized cutoff (cycles/sample)
        double c = (N - 1) / 2.0, sum = 0;
        for (int n = 0; n < N; ++n) {
            double x = n - c;
            double s = (x == 0) ? 2 * fc : std::sin(2 * kPi * fc * x) / (kPi * x);
            double w = 0.42 - 0.5 * std::cos(2 * kPi * n / (N - 1)) + 0.08 * std::cos(4 * kPi * n / (N - 1));
            h_[n] = s * w; sum += h_[n];
        }
        for (auto& v : h_) v /= sum;
        hl_.assign(2 * N, 0.0); hr_.assign(2 * N, 0.0); pos_ = 0; phase_ = 0;
    }
    // Returns true when an output sample is produced.
    inline bool push(double l, double r, double& ol, double& orr) {
        if (M_ == 1) { ol = l; orr = r; return true; }
        const int N = (int)h_.size();
        hl_[pos_] = l; hl_[pos_ + N] = l;
        hr_[pos_] = r; hr_[pos_ + N] = r;
        pos_ = (pos_ + 1) % N;
        if (++phase_ < M_) return false;
        phase_ = 0;
        double al = 0, ar = 0;
        const double* pl = &hl_[pos_];
        const double* pr = &hr_[pos_];
        for (int k = 0; k < N; ++k) { al += h_[k] * pl[k]; ar += h_[k] * pr[k]; }
        ol = al; orr = ar;
        return true;
    }
    int factor() const { return M_; }
private:
    int M_ = 1, pos_ = 0, phase_ = 0;
    std::vector<double> h_, hl_, hr_;
};

} // namespace ss
