#pragma once
#include <string>
#include <vector>
#include <cstdint>

namespace ss {

// Write a 24-bit PCM stereo (or mono) WAV file. Samples are normalized floats in [-1, 1].
bool writeWav24(const std::string& path, const std::vector<float>& interleaved,
                int sampleRate, int channels, std::string& err);

// Optional simple CSV writer for telemetry / dyno curves.
struct WavData {
    int sampleRate = 0;
    int channels = 0;
    std::vector<float> samples; // interleaved [-1, 1]
};

bool readWav(const std::string& path, WavData& out, std::string& err);

// Read any supported audio file (16/24/32-bit PCM/float WAV everywhere, plus MP3/M4A/AAC/FLAC/AIFF/CAF via macOS AudioToolbox).
bool readAudioFile(const std::string& path, WavData& out, std::string& err);

} // namespace ss
