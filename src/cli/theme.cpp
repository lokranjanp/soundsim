#include "theme.hpp"
#include "app/simulator.hpp"
#include "core/constants.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <sys/ioctl.h>
#include <unistd.h>

namespace ss::theme {

namespace {
bool gColorOut = false;
bool gColorErr = false;
int gWidth = 96;

bool detectTtyColor(int fd) {
    return isatty(fd) != 0;
}

std::string repeatStr(const char* s, int n) {
    std::string out;
    if (n <= 0) return out;
    out.reserve(std::strlen(s) * (size_t)n);
    for (int i = 0; i < n; ++i) out += s;
    return out;
}

int utf8Cols(const std::string& s) {
    int n = 0;
    for (unsigned char c : s) if ((c & 0xC0) != 0x80) ++n;
    return n;
}
} // namespace

void init(ColorMode mode) {
    if (mode == ColorMode::Always) { gColorOut = true; gColorErr = true; }
    else if (mode == ColorMode::Never) { gColorOut = false; gColorErr = false; }
    else { gColorOut = detectTtyColor(STDOUT_FILENO); gColorErr = detectTtyColor(STDERR_FILENO); }

    winsize ws{};
    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col >= 60) {
        gWidth = std::clamp<int>(ws.ws_col, 72, 130);
    } else {
        gWidth = 96;
    }
}

bool colorEnabled() { return gColorOut; }
bool stderrColorEnabled() { return gColorErr; }
int termWidth() { return gWidth; }

const char* reset()   { return gColorOut ? "\x1b[0m" : ""; }
const char* bold()    { return gColorOut ? "\x1b[1m" : ""; }
const char* dim()     { return gColorOut ? "\x1b[2m" : ""; }
const char* bright()  { return gColorOut ? "\x1b[1;97m" : ""; }
const char* accent()  { return gColorOut ? "\x1b[38;5;208m" : ""; }
const char* cyan()    { return gColorOut ? "\x1b[38;5;45m" : ""; }
const char* green()   { return gColorOut ? "\x1b[38;5;77m" : ""; }
const char* yellow()  { return gColorOut ? "\x1b[38;5;220m" : ""; }
const char* red()     { return gColorOut ? "\x1b[38;5;196m" : ""; }
const char* magenta() { return gColorOut ? "\x1b[38;5;177m" : ""; }
const char* muted()   { return gColorOut ? "\x1b[38;5;244m" : ""; }

const char* errReset()  { return gColorErr ? "\x1b[0m" : ""; }
const char* errAccent() { return gColorErr ? "\x1b[38;5;208m" : ""; }
const char* errCyan()   { return gColorErr ? "\x1b[38;5;45m" : ""; }
const char* errGreen()  { return gColorErr ? "\x1b[38;5;77m" : ""; }
const char* errYellow() { return gColorErr ? "\x1b[38;5;220m" : ""; }
const char* errRed()    { return gColorErr ? "\x1b[38;5;196m" : ""; }
const char* errDim()    { return gColorErr ? "\x1b[2m" : ""; }
const char* errBold()   { return gColorErr ? "\x1b[1m" : ""; }

std::string hrule(int width) {
    std::ostringstream o;
    o << dim() << repeatStr("─", width) << reset();
    return o.str();
}

std::string banner(const std::string& title, const std::string& subtitle) {
    int inner = std::max<int>(56, std::min(gWidth - 2, 86));
    int textCols = utf8Cols(title) + (subtitle.empty() ? 0 : utf8Cols(subtitle) + 3);
    // Content inside │...│ is: " ◈ " (3 cols) + textCols + padRight
    if (textCols + 4 > inner) inner = textCols + 4;
    int padRight = std::max(1, inner - textCols - 3);
    std::ostringstream o;
    o << accent() << "╭" << repeatStr("─", inner) << "╮\n"
      << "│ " << bold() << accent() << "◈ " << bright() << title << reset();
    if (!subtitle.empty()) o << dim() << " · " << reset() << cyan() << subtitle << reset();
    o << std::string((size_t)padRight, ' ') << accent() << "│\n"
      << "╰" << repeatStr("─", inner) << "╯" << reset() << "\n";
    return o.str();
}

std::string section(const std::string& title, int width) {
    int rem = std::max(4, width - utf8Cols(title) - 4);
    std::ostringstream o;
    o << accent() << "── " << bold() << title << reset() << " " << dim() << repeatStr("─", rem) << reset();
    return o.str();
}

std::string badgeOk(const std::string& text) {
    return std::string(bold()) + green() + "● " + text + reset();
}

std::string badgeErr(const std::string& text) {
    return std::string(bold()) + red() + "✖ " + text + reset();
}

std::string badgeWarn(const std::string& text) {
    return std::string(bold()) + yellow() + "▲ " + text + reset();
}

std::string badgeCat(const std::string& cat) {
    if (cat == "bike") return std::string(yellow()) + "BIKE" + reset();
    return std::string(cyan()) + "CAR " + reset();
}

std::string bar(double frac, int width, const char* fillColor, bool forStderr) {
    static const char* kPart[8] = {" ", "▏", "▎", "▍", "▌", "▋", "▊", "▉"};
    frac = clampd(frac, 0.0, 1.0);
    double cells = frac * width;
    int full = (int)cells;
    int sub = std::clamp((int)((cells - full) * 8.0), 0, 7);
    const char* rst = forStderr ? errReset() : reset();
    const char* dm = forStderr ? errDim() : dim();
    std::ostringstream o;
    o << fillColor << repeatStr("█", full);
    if (full < width) {
        if (sub > 0) o << kPart[sub] << rst << dm << repeatStr("░", width - full - 1);
        else o << rst << dm << repeatStr("░", width - full);
    }
    o << rst;
    return o.str();
}

std::string tachBar(double rpm, double redline, double limiter, int width) {
    static const char* kPart[8] = {" ", "▏", "▎", "▍", "▌", "▋", "▊", "▉"};
    double maxScale = std::max(limiter * 1.04, redline * 1.08);
    double cells = clampd(rpm / maxScale, 0.0, 1.0) * width;
    int full = (int)cells;
    int sub = std::clamp((int)((cells - full) * 8.0), 0, 7);
    int redStart = (int)std::clamp(std::lround(redline / maxScale * width), 1L, (long)width);
    int warnStart = (int)std::clamp(std::lround(redline * 0.78 / maxScale * width), 1L, (long)redStart);
    auto colAt = [&](int i) { return i >= redStart ? red() : (i >= warnStart ? yellow() : green()); };
    std::ostringstream o;
    for (int i = 0; i < width; ++i) {
        if (i < full) {
            o << colAt(i) << "█";
        } else if (i == full && sub > 0) {
            o << colAt(i) << kPart[sub];
        } else {
            if (i == redStart) o << red() << "▏";
            else o << dim() << "░";
        }
    }
    o << reset();
    return o.str();
}

std::string gMeter(double g, int width) {
    int mid = width / 2;
    int n = (int)std::lround(clampd(g / 1.5, -1.0, 1.0) * mid);
    std::ostringstream o;
    for (int i = 0; i < width; ++i) {
        if (i == mid) o << dim() << "│" << reset();
        else if (n > 0 && i > mid && i <= mid + n) o << green() << "█" << reset();
        else if (n < 0 && i < mid && i >= mid + n) o << accent() << "█" << reset();
        else o << dim() << "░" << reset();
    }
    return o.str();
}

std::string splMeter(double splDb, int width) {
    // 60 dB (quiet idle) .. 135 dB (open race exhaust)
    double frac = clampd((splDb - 60.0) / 75.0, 0.0, 1.0);
    const char* col = splDb > 120.0 ? red() : (splDb > 105.0 ? yellow() : green());
    return bar(frac, width, col);
}

std::string firingTimeline(const EngineConfig& cfg, int width) {
    const double cyc = cfg.cycleDegrees();
    // Round to 4k+1 so quarter marks fall on exact integer columns.
    int seg = std::max(10, width / 4);
    width = seg * 4 + 1;
    std::vector<int> cylAt((size_t)width, -1);
    for (int i = 0; i < cfg.numCylinders(); ++i) {
        double a = std::fmod(cfg.cylinders[i].fireAngle, cyc);
        if (a < 0) a += cyc;
        int pos = (int)std::lround(a / cyc * (width - 1));
        pos = std::clamp(pos, 0, width - 1);
        cylAt[(size_t)pos] = i + 1;
    }
    std::ostringstream o;
    o << "  " << dim() << "cyl   " << reset();
    for (int i = 0; i < width; ++i) {
        if (cylAt[(size_t)i] > 0) {
            int c = cylAt[(size_t)i];
            if (c < 10) o << bold() << accent() << c << reset();
            else o << bold() << accent() << (char)('A' + (c - 10)) << reset();
        } else {
            o << " ";
        }
    }
    std::string cycStr = std::to_string((int)std::lround(cyc)) + "°";
    int cycPad = std::max(1, 6 - utf8Cols(cycStr));
    o << "\n  " << dim() << cycStr << std::string((size_t)cycPad, ' ') << reset();
    for (int i = 0; i < width; ++i) {
        if (cylAt[(size_t)i] > 0) o << bold() << cyan() << "◆" << reset();
        else if (i % seg == 0) o << dim() << "┼" << reset();
        else o << dim() << "─" << reset();
    }
    auto degLbl = [](double d) {
        char b[16]; std::snprintf(b, sizeof b, "%.0f°", d); return std::string(b);
    };
    std::string l1 = degLbl(cyc * 0.25), l2 = degLbl(cyc * 0.50), l3 = degLbl(cyc * 0.75), l4 = degLbl(cyc);
    o << "\n  " << dim() << "      0°"
      << std::string((size_t)std::max(1, seg - 2), ' ') << l1
      << std::string((size_t)std::max(1, seg - utf8Cols(l1)), ' ') << l2
      << std::string((size_t)std::max(1, seg - utf8Cols(l2)), ' ') << l3
      << std::string((size_t)std::max(1, seg - utf8Cols(l3)), ' ') << l4 << reset() << "\n";
    return o.str();
}

std::string dynoChart(const std::vector<DynoPoint>& pts, int width, int height) {
    if (pts.size() < 2) return "";
    double maxT = 1.0, maxHp = 1.0;
    double minRpm = pts.front().rpm, maxRpm = pts.back().rpm;
    for (auto& p : pts) {
        maxT = std::max(maxT, p.torqueNm);
        maxHp = std::max(maxHp, p.powerKw * 1.34102209);
    }
    // Round upper scale slightly for clean ticks
    double topT = std::ceil(maxT / 10.0) * 10.0;
    double topHp = std::ceil(maxHp / 10.0) * 10.0;
    if (topT < 10) topT = maxT * 1.1;
    if (topHp < 10) topHp = maxHp * 1.1;

    // 0 = empty, 1 = torque, 2 = hp, 3 = both
    std::vector<std::vector<int>> grid((size_t)height, std::vector<int>((size_t)width, 0));

    auto sampleAt = [&](double rpm, double& nm, double& hp) {
        if (rpm <= pts.front().rpm) { nm = pts.front().torqueNm; hp = pts.front().powerKw * 1.34102209; return; }
        for (size_t i = 0; i + 1 < pts.size(); ++i) {
            if (rpm <= pts[i + 1].rpm) {
                double u = (rpm - pts[i].rpm) / std::max(1e-6, pts[i + 1].rpm - pts[i].rpm);
                nm = lerp(pts[i].torqueNm, pts[i + 1].torqueNm, u);
                hp = lerp(pts[i].powerKw, pts[i + 1].powerKw, u) * 1.34102209;
                return;
            }
        }
        nm = pts.back().torqueNm; hp = pts.back().powerKw * 1.34102209;
    };

    for (int x = 0; x < width; ++x) {
        double r = lerp(minRpm, maxRpm, (double)x / (double)(width - 1));
        double nm = 0, hp = 0;
        sampleAt(r, nm, hp);
        int yt = height - 1 - (int)std::clamp(std::lround(nm / topT * (height - 1)), 0L, (long)(height - 1));
        int yh = height - 1 - (int)std::clamp(std::lround(hp / topHp * (height - 1)), 0L, (long)(height - 1));
        grid[(size_t)yt][(size_t)x] |= 1;
        grid[(size_t)yh][(size_t)x] |= 2;
    }

    std::ostringstream o;
    o << "  " << accent() << "● Torque (Nm)" << reset() << "   "
      << cyan() << "◆ Power (hp)" << reset() << "   "
      << bright() << "★ Overlap" << reset() << "\n";
    for (int y = 0; y < height; ++y) {
        double frac = 1.0 - (double)y / (double)(height - 1);
        double lblT = topT * frac;
        double lblH = topHp * frac;
        bool showTick = (y == 0 || y == height / 2 || y == height - 1);
        if (showTick) o << accent() << std::setw(6) << std::fixed << std::setprecision(0) << lblT << reset();
        else o << "      ";
        o << dim() << (showTick ? " ┤" : " │") << reset();
        for (int x = 0; x < width; ++x) {
            int v = grid[(size_t)y][(size_t)x];
            if (v == 3) o << bright() << "★" << reset();
            else if (v == 1) o << accent() << "●" << reset();
            else if (v == 2) o << cyan() << "◆" << reset();
            else if (y == height - 1) o << dim() << "·" << reset();
            else o << " ";
        }
        o << dim() << (showTick ? "├ " : "│ ") << reset();
        if (showTick) o << cyan() << std::setw(4) << std::fixed << std::setprecision(0) << lblH << " hp" << reset();
        o << "\n";
    }
    o << "       " << dim() << "└" << repeatStr("─", width) << "┘" << reset() << "\n";
    std::ostringstream r0, rm, r1;
    r0 << (int)std::lround(minRpm);
    rm << (int)std::lround(0.5 * (minRpm + maxRpm)) << " rpm";
    r1 << (int)std::lround(maxRpm);
    int leftPad = std::max(1, width / 2 - (int)r0.str().size() - (int)rm.str().size() / 2);
    int rightPad = std::max(1, width - (int)r0.str().size() - leftPad - (int)rm.str().size() - (int)r1.str().size());
    o << "        " << dim() << r0.str() << std::string((size_t)leftPad, ' ')
      << rm.str() << std::string((size_t)rightPad, ' ') << r1.str() << reset() << "\n";
    return o.str();
}

void printError(const std::string& msg) {
    std::cerr << errBold() << errRed() << "✖ Error: " << errReset() << msg << "\n";
}

void printWarn(const std::string& msg) {
    std::cerr << errBold() << errYellow() << "▲ Warning: " << errReset() << msg << "\n";
}

} // namespace ss::theme
