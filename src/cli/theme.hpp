#pragma once
#include <string>
#include <vector>
#include "core/config.hpp"

namespace ss {

struct DynoPoint;

enum class ColorMode { Auto, Always, Never };

namespace theme {

void init(ColorMode mode = ColorMode::Auto);
bool colorEnabled();
bool stderrColorEnabled();
int termWidth();

// Foreground & style escapes (empty when color is disabled)
const char* reset();
const char* bold();
const char* dim();
const char* bright();
const char* accent();    // motorsport amber/orange
const char* cyan();      // instrument cyan
const char* green();     // pit-lane green
const char* yellow();    // caution gold
const char* red();       // redline crimson
const char* magenta();   // intake / order violet
const char* muted();     // slate gray

// Stderr-aware versions (for progress bars / error output)
const char* errReset();
const char* errAccent();
const char* errCyan();
const char* errGreen();
const char* errYellow();
const char* errRed();
const char* errDim();
const char* errBold();

// Formatted UI helpers
std::string banner(const std::string& title, const std::string& subtitle = "");
std::string section(const std::string& title, int width = 76);
std::string hrule(int width = 76);
std::string badgeOk(const std::string& text);
std::string badgeErr(const std::string& text);
std::string badgeWarn(const std::string& text);
std::string badgeCat(const std::string& cat);

// Progress / meter / tachometer bars
std::string bar(double frac, int width, const char* fillColor, bool forStderr = false);
std::string tachBar(double rpm, double redline, double limiter, int width = 34);
std::string gMeter(double g, int width = 28);
std::string splMeter(double splDb, int width = 20);

// Visual 720-degree firing cycle timeline for an engine config
std::string firingTimeline(const EngineConfig& cfg, int width = 60);

// Terminal Torque (Nm) & Power (hp) dyno plot
std::string dynoChart(const std::vector<DynoPoint>& pts, int width = 66, int height = 13);

// Styled stderr diagnostics
void printError(const std::string& msg);
void printWarn(const std::string& msg);

} // namespace theme
} // namespace ss
