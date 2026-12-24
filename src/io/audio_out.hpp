#pragma once
#include <vector>
#include <string>
#include <functional>
#include <atomic>

namespace ss {

// Blocking live stereo playback helper using macOS AudioToolbox (AudioQueue).
// On non-Apple platforms returns an informative error.
class LiveAudioOut {
public:
    using RenderCallback = std::function<void(float* stereoOut, int frames)>;

    LiveAudioOut();
    ~LiveAudioOut();

    bool start(int sampleRate, int bufferFrames, RenderCallback cb, std::string& err);
    void stop();
    bool running() const { return running_.load(); }
    int sampleRate() const { return sr_; }

private:
    struct Impl;
    Impl* impl_ = nullptr;
    std::atomic<bool> running_{false};
    int sr_ = 48000;
};

} // namespace ss
