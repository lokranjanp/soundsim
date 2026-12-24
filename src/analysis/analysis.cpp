#include "analysis.hpp"
#include "cli/theme.hpp"
#include "core/constants.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <iomanip>
#include <sstream>

namespace ss {

namespace {

void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * kPi / (double)len;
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
}

double powerDb(double p, double ref) {
    return 10.0 * std::log10(std::max(p, 1e-24) / std::max(ref, 1e-24));
}

} // namespace

AcousticReport analyzeSignal(const std::vector<float>& interleaved, int sampleRate, int channels,
                             double paScale, double analyzeRpm,
                             double sliceStartSec, double sliceDurSec) {
    AcousticReport r;
    r.sampleRate = sampleRate;
    r.channels = channels;
    if (sampleRate <= 0 || channels <= 0 || interleaved.empty()) return r;

    const size_t totalFrames = interleaved.size() / (size_t)channels;
    r.durationSec = (double)totalFrames / sampleRate;

    size_t i0 = (size_t)std::clamp<long long>((long long)std::llround(sliceStartSec * sampleRate), 0, (long long)totalFrames);
    size_t i1 = sliceDurSec > 0
                    ? (size_t)std::clamp<long long>((long long)std::llround((sliceStartSec + sliceDurSec) * sampleRate), (long long)i0, (long long)totalFrames)
                    : totalFrames;
    if (i1 <= i0) { i0 = 0; i1 = totalFrames; }
    const size_t N = i1 - i0;

    std::vector<double> mono(N, 0.0);
    double sum = 0, sumSq = 0, peak = 0;
    double l2 = 0, r2 = 0, lr = 0;
    for (size_t k = 0; k < N; ++k) {
        double l = interleaved[(i0 + k) * (size_t)channels];
        double ri = channels > 1 ? interleaved[(i0 + k) * (size_t)channels + 1] : l;
        if (!std::isfinite(l) || !std::isfinite(ri)) { r.nanCount++; l = ri = 0; }
        if (std::fabs(l) >= 0.9999 && paScale == 1.0) r.clipCount++;
        double m = 0.5 * (l + ri) * paScale;
        mono[k] = m;
        sum += m;
        sumSq += m * m;
        peak = std::max(peak, std::max(std::fabs(l), std::fabs(ri)) * paScale);
        l2 += l * l; r2 += ri * ri; lr += l * ri;
    }
    r.dcOffset = sum / (double)std::max<size_t>(1, N);
    r.rmsPa = std::sqrt(sumSq / (double)std::max<size_t>(1, N));
    r.peakPa = peak;
    r.peakSplDb = toDb(r.peakPa);
    r.rmsSplDb = toDb(r.rmsPa);
    r.crestDb = 20.0 * std::log10(std::max(r.peakPa, 1e-12) / std::max(r.rmsPa, 1e-12));
    r.stereoCorr = (l2 > 1e-24 && r2 > 1e-24) ? lr / std::sqrt(l2 * r2) : 1.0;

    // Welch-averaged power spectrum (Hann window, 50% overlap)
    size_t nfft = 16384;
    while (nfft > N && nfft > 1024) nfft >>= 1;
    if (nfft > N) {
        nfft = 256;
        while (nfft < N) nfft <<= 1;
    }
    const size_t bins = nfft / 2 + 1;
    const double df = (double)sampleRate / (double)nfft;
    std::vector<double> psd(bins, 0.0);
    std::vector<double> win(nfft, 0.0);
    double winPow = 0;
    for (size_t i = 0; i < nfft; ++i) {
        win[i] = 0.5 * (1.0 - std::cos(2.0 * kPi * (double)i / (double)(nfft - 1)));
        winPow += win[i] * win[i];
    }

    const size_t hop = std::max<size_t>(1, nfft / 2);
    size_t frames = 0;
    std::vector<std::complex<double>> buf(nfft);
    for (size_t off = 0; off + nfft <= N || frames == 0; off += hop) {
        for (size_t i = 0; i < nfft; ++i) {
            double s = (off + i < N) ? (mono[off + i] - r.dcOffset) : 0.0;
            buf[i] = {s * win[i], 0.0};
        }
        fft(buf);
        for (size_t b = 0; b < bins; ++b) {
            double m2 = std::norm(buf[b]);
            double scale = (b == 0 || b == bins - 1) ? 1.0 : 2.0;
            psd[b] += scale * m2 / (winPow * (double)nfft);
        }
        ++frames;
        if (off + nfft >= N) break;
    }
    double totalPow = 0;
    double centNum = 0;
    size_t maxBin = 1;
    for (size_t b = 0; b < bins; ++b) {
        psd[b] /= (double)frames;
        double f = (double)b * df;
        if (f >= 15.0) {
            totalPow += psd[b];
            centNum += f * psd[b];
            if (psd[b] > psd[maxBin]) maxBin = b;
        }
    }
    r.spectralCentroidHz = totalPow > 0 ? centNum / totalPow : 0;
    r.dominantHz = (double)maxBin * df;

    // Octave-like bands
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
    for (auto& bd : kBands) {
        double p = 0;
        for (size_t b = 1; b < bins; ++b) {
            double f = (double)b * df;
            if (f >= bd.lo && f < bd.hi) p += psd[b];
        }
        BandEnergy be;
        be.label = bd.lbl; be.lowHz = bd.lo; be.highHz = bd.hi;
        be.relDb = powerDb(p, totalPow);
        be.rmsPa = std::sqrt(p);
        r.bands.push_back(be);
    }

    // Top local spectral peaks (min separation ~25 Hz)
    std::vector<std::pair<double, size_t>> cands;
    for (size_t b = 2; b + 2 < bins; ++b) {
        double f = (double)b * df;
        if (f < 15.0 || f > 10000.0) continue;
        if (psd[b] >= psd[b - 1] && psd[b] >= psd[b + 1] && psd[b] > 0) cands.push_back({psd[b], b});
    }
    std::sort(cands.begin(), cands.end(), [](auto& a, auto& b) { return a.first > b.first; });
    double refPeak = cands.empty() ? 1.0 : cands.front().first;
    for (auto& c : cands) {
        double f = (double)c.second * df;
        bool tooClose = false;
        for (auto& tp : r.topPeaks) if (std::fabs(tp.first - f) < 20.0) tooClose = true;
        if (tooClose) continue;
        r.topPeaks.push_back({f, powerDb(c.first, refPeak)});
        if (r.topPeaks.size() >= 8) break;
    }

    // Engine order extraction around exact multiples of shaft frequency (rpm / 60).
    if (analyzeRpm > 100.0) {
        const double fShaft = analyzeRpm / 60.0;
        const double halfOrders[] = {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 12.0};
        double maxOp = 1e-24;
        std::vector<std::pair<double, double>> rawOrders;
        for (double ord : halfOrders) {
            double f = ord * fShaft;
            if (f >= 0.45 * sampleRate) continue;
            double bw = std::max(df * 1.5, fShaft * 0.12);
            double p = 0;
            for (size_t b = 1; b < bins; ++b) {
                double fb = (double)b * df;
                if (std::fabs(fb - f) <= bw) p = std::max(p, psd[b]);
            }
            maxOp = std::max(maxOp, p);
            rawOrders.push_back({ord, p});
        }
        for (auto& ro : rawOrders) {
            r.orders.push_back({ro.first, ro.first * fShaft, powerDb(ro.second, maxOp)});
        }
    }
    return r;
}

std::string formatReport(const AcousticReport& r, int numCylinders, bool isPa) {
    namespace th = ss::theme;
    std::ostringstream o;
    o << std::fixed << std::setprecision(1);
    std::ostringstream hdr;
    hdr << "Acoustic Report · " << std::fixed << std::setprecision(1) << r.durationSec
        << " s · " << r.sampleRate << " Hz · " << r.channels << " ch";
    o << th::section(hdr.str(), 76) << "\n";
    if (isPa) {
        o << "  " << th::dim() << "SPL (re 20 uPa) :" << th::reset()
          << " RMS " << th::bold() << th::bright() << r.rmsSplDb << " dB" << th::reset()
          << "  Peak " << th::accent() << r.peakSplDb << " dB" << th::reset()
          << "  " << th::splMeter(r.rmsSplDb, 16)
          << th::dim() << "  (" << std::setprecision(2) << r.rmsPa << " / " << r.peakPa << " Pa)" << th::reset() << "\n";
    } else {
        double rmsFs = 20.0 * std::log10(std::max(r.rmsPa, 1e-9));
        double pkFs = 20.0 * std::log10(std::max(r.peakPa, 1e-9));
        o << "  " << th::dim() << "Level (dBFS)    :" << th::reset()
          << " RMS " << th::bold() << std::setprecision(1) << rmsFs << " dBFS" << th::reset()
          << "  Peak " << th::accent() << pkFs << " dBFS" << th::reset() << "\n";
    }
    o << std::setprecision(1);
    o << "  " << th::dim() << "Dynamics        :" << th::reset()
      << " Crest " << th::cyan() << r.crestDb << " dB" << th::reset()
      << "   DC " << std::setprecision(4) << r.dcOffset
      << "   Stereo corr " << th::cyan() << std::setprecision(2) << r.stereoCorr << th::reset() << "\n";
    o << std::setprecision(1);
    o << "  " << th::dim() << "Spectral        :" << th::reset()
      << " Dominant " << th::bold() << th::accent() << r.dominantHz << " Hz" << th::reset()
      << "   Centroid " << th::cyan() << r.spectralCentroidHz << " Hz" << th::reset();
    if (r.nanCount || r.clipCount) {
        o << "   " << th::badgeWarn("nan=" + std::to_string(r.nanCount) + " clip=" + std::to_string(r.clipCount));
    }
    o << "\n\n  " << th::bold() << "Frequency Bands" << th::reset() << th::dim() << " (rel. total energy)" << th::reset() << "\n";
    const char* bandColors[] = {th::accent(), th::accent(), th::yellow(), th::green(), th::cyan(), th::cyan(), th::magenta()};
    for (size_t bi = 0; bi < r.bands.size(); ++bi) {
        const auto& b = r.bands[bi];
        double frac = clampd((b.relDb + 45.0) / 45.0, 0.0, 1.0);
        o << "    " << th::dim() << std::left << std::setw(14) << b.label << th::reset()
          << std::right << std::setw(6) << b.relDb << " dB  "
          << th::bar(frac, 26, bandColors[bi % 7]) << "\n";
    }
    if (!r.topPeaks.empty()) {
        o << "\n  " << th::dim() << "Top peaks :" << th::reset() << " ";
        for (size_t i = 0; i < r.topPeaks.size(); ++i) {
            if (i) o << th::dim() << " · " << th::reset();
            o << (i == 0 ? th::accent() : th::bright()) << std::setprecision(1) << r.topPeaks[i].first
              << " Hz" << th::reset() << th::dim() << " (" << r.topPeaks[i].second << " dB)" << th::reset();
        }
        o << "\n";
    }
    if (!r.orders.empty()) {
        double firingOrd = numCylinders > 0 ? numCylinders / 2.0 : 0.0;
        o << "\n  " << th::bold() << "Engine Order Spectrum" << th::reset()
          << th::dim() << " (rel. strongest order)" << th::reset() << "\n";
        for (auto& op : r.orders) {
            if (op.ampDb < -35.0) continue;
            bool isFire = firingOrd > 0 && std::fabs(op.order - firingOrd) < 0.01;
            double frac = clampd((op.ampDb + 35.0) / 35.0, 0.0, 1.0);
            o << "    " << (isFire ? th::bold() : "") << (isFire ? th::accent() : th::cyan())
              << "ord " << std::setw(4) << std::setprecision(1) << op.order << th::reset()
              << th::dim() << " (" << std::setw(6) << std::setprecision(1) << op.freqHz << " Hz) " << th::reset()
              << std::setw(6) << op.ampDb << " dB  "
              << th::bar(frac, 26, isFire ? th::accent() : (op.ampDb > -3.0 ? th::yellow() : th::cyan()));
            if (isFire) o << "  " << th::bold() << th::accent() << "◀ firing order" << th::reset();
            o << "\n";
        }
    }
    return o.str();
}

} // namespace ss
