#pragma once
#include <cmath>
#include <algorithm>
#include <cstdint>
#if defined(__SSE2__) || defined(_M_X64)
#include <xmmintrin.h>
#endif

namespace ss {

// Flush subnormal floats to zero so quiet filter/reverb tails never stall the CPU.
inline void flushDenormals() {
#if defined(__SSE2__) || defined(_M_X64)
    _mm_setcsr(_mm_getcsr() | 0x8040u);
#elif defined(__aarch64__)
    uint64_t fpcr = 0;
    asm volatile("mrs %0, fpcr" : "=r"(fpcr));
    fpcr |= (1ull << 24); // FZ bit
    asm volatile("msr fpcr, %0" :: "r"(fpcr));
#endif
}

constexpr double kPi = 3.14159265358979323846;
constexpr double kR = 287.0;            // J/(kg K) specific gas constant (air / exhaust approx.)
constexpr double kP0 = 101325.0;        // Pa ambient pressure
constexpr double kT0 = 298.0;           // K ambient temperature
constexpr double kGammaAir = 1.40;
constexpr double kGammaExh = 1.33;
constexpr double kGammaCyl = 1.33;      // in-cylinder mixture (single-zone average)
constexpr double kLHV = 43.5e6;         // J/kg lower heating value of gasoline
constexpr double kAFRStoich = 14.7;
constexpr double kCAir = 343.0;         // m/s speed of sound in ambient air
constexpr double kRhoAir = kP0 / (kR * kT0);
constexpr double kPRef = 20e-6;         // Pa, SPL reference

inline double soundSpeed(double T, double gamma) { return std::sqrt(gamma * kR * T); }
inline double deg2rad(double d) { return d * (kPi / 180.0); }
inline double rad2deg(double r) { return r * (180.0 / kPi); }
inline double wrap720(double d) { d = std::fmod(d, 720.0); return d < 0 ? d + 720.0 : d; }
inline double wrap360(double d) { d = std::fmod(d, 360.0); return d < 0 ? d + 360.0 : d; }
inline double clampd(double x, double lo, double hi) { return std::min(hi, std::max(lo, x)); }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double toDb(double pa) { return 20.0 * std::log10(std::max(pa, 1e-12) / kPRef); }

// True when the angle `target` (0..720) lies in the half-open interval (a0, a0+da] travelled
// this step, where a0 is already wrapped into 0..720.
inline bool crossed720(double a0, double da, double target) {
    if (da <= 0) return false;
    double rel = target - a0;
    if (rel <= 0) rel += 720.0;
    return rel <= da;
}

} // namespace ss
