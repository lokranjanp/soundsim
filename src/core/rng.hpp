#pragma once
#include <cstdint>
#include <cmath>
#include "constants.hpp"

namespace ss {

// Small, fast, deterministic RNG (xorshift64*), so renders are reproducible for a given seed.
class Rng {
public:
    explicit Rng(uint64_t seed = 1) { reseed(seed); }
    void reseed(uint64_t seed) {
        s_ = seed * 0x9E3779B97F4A7C15ull + 0x632BE59BD9B4E019ull;
        if (s_ == 0) s_ = 0x2545F4914F6CDD1Dull;
        for (int i = 0; i < 4; ++i) next();
    }
    inline uint64_t next() {
        s_ ^= s_ >> 12; s_ ^= s_ << 25; s_ ^= s_ >> 27;
        return s_ * 0x2545F4914F6CDD1Dull;
    }
    inline double uniform() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
    inline double bipolar() { return 2.0 * uniform() - 1.0; }
    inline double gauss() {
        if (hasSpare_) { hasSpare_ = false; return spare_; }
        double u1 = uniform(); if (u1 < 1e-300) u1 = 1e-300;
        double u2 = uniform();
        double r = std::sqrt(-2.0 * std::log(u1));
        spare_ = r * std::sin(2.0 * kPi * u2); hasSpare_ = true;
        return r * std::cos(2.0 * kPi * u2);
    }
private:
    uint64_t s_ = 1;
    double spare_ = 0; bool hasSpare_ = false;
};

} // namespace ss
