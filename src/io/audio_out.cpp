#include "audio_out.hpp"
#include "core/constants.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef __APPLE__
#include <AudioToolbox/AudioToolbox.h>

namespace ss {

struct LiveAudioOut::Impl {
    AudioQueueRef queue = nullptr;
    AudioQueueBufferRef bufs[3] = {nullptr, nullptr, nullptr};
    RenderCallback cb;
    int bufferFrames = 512;
    std::atomic<bool> stopping{false};

    static void aqCallback(void* userData, AudioQueueRef q, AudioQueueBufferRef buf) {
        auto* self = static_cast<Impl*>(userData);
        if (self->stopping.load()) return;
        flushDenormals();
        int frames = self->bufferFrames;
        float* out = reinterpret_cast<float*>(buf->mAudioData);
        if (self->cb) self->cb(out, frames);
        else std::memset(out, 0, (size_t)frames * 2 * sizeof(float));
        buf->mAudioDataByteSize = (UInt32)(frames * 2 * sizeof(float));
        AudioQueueEnqueueBuffer(q, buf, 0, nullptr);
    }
};

LiveAudioOut::LiveAudioOut() : impl_(new Impl()) {}
LiveAudioOut::~LiveAudioOut() { stop(); delete impl_; }

bool LiveAudioOut::start(int sampleRate, int bufferFrames, RenderCallback cb, std::string& err) {
    stop();
    sr_ = sampleRate;
    impl_->bufferFrames = std::max(128, bufferFrames);
    impl_->cb = std::move(cb);
    impl_->stopping.store(false);

    AudioStreamBasicDescription fmt{};
    fmt.mSampleRate = (Float64)sampleRate;
    fmt.mFormatID = kAudioFormatLinearPCM;
    fmt.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    fmt.mBytesPerPacket = 8;
    fmt.mFramesPerPacket = 1;
    fmt.mBytesPerFrame = 8;
    fmt.mChannelsPerFrame = 2;
    fmt.mBitsPerChannel = 32;

    OSStatus st = AudioQueueNewOutput(&fmt, &Impl::aqCallback, impl_, nullptr, nullptr, 0, &impl_->queue);
    if (st != noErr || !impl_->queue) {
        err = "AudioQueueNewOutput failed (OSStatus " + std::to_string(st) + ")";
        return false;
    }
    const UInt32 bytes = (UInt32)(impl_->bufferFrames * 2 * sizeof(float));
    for (int i = 0; i < 3; ++i) {
        st = AudioQueueAllocateBuffer(impl_->queue, bytes, &impl_->bufs[i]);
        if (st != noErr) {
            AudioQueueDispose(impl_->queue, true);
            impl_->queue = nullptr;
            err = "AudioQueueAllocateBuffer failed (OSStatus " + std::to_string(st) + ")";
            return false;
        }
        Impl::aqCallback(impl_, impl_->queue, impl_->bufs[i]);
    }
    st = AudioQueueStart(impl_->queue, nullptr);
    if (st != noErr) {
        AudioQueueDispose(impl_->queue, true);
        impl_->queue = nullptr;
        err = "AudioQueueStart failed (OSStatus " + std::to_string(st) + ")";
        return false;
    }
    running_.store(true);
    return true;
}

void LiveAudioOut::stop() {
    if (!impl_ || !impl_->queue) { running_.store(false); return; }
    impl_->stopping.store(true);
    AudioQueueStop(impl_->queue, true);
    AudioQueueDispose(impl_->queue, true);
    impl_->queue = nullptr;
    running_.store(false);
}

} // namespace ss

#else

namespace ss {
struct LiveAudioOut::Impl {};
LiveAudioOut::LiveAudioOut() : impl_(nullptr) {}
LiveAudioOut::~LiveAudioOut() = default;
bool LiveAudioOut::start(int, int, RenderCallback, std::string& err) {
    err = "live audio output is only implemented on macOS (use `render` to write a WAV file)";
    return false;
}
void LiveAudioOut::stop() { running_.store(false); }
} // namespace ss

#endif
