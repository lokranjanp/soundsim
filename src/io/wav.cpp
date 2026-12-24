#include "wav.hpp"
#include <fstream>
#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef __APPLE__
#include <AudioToolbox/ExtendedAudioFile.h>
#include <CoreFoundation/CoreFoundation.h>
#endif

namespace ss {

namespace {
void putU16(std::ostream& o, uint16_t v) {
    char b[2] = {(char)(v & 0xFF), (char)((v >> 8) & 0xFF)};
    o.write(b, 2);
}
void putU32(std::ostream& o, uint32_t v) {
    char b[4] = {(char)(v & 0xFF), (char)((v >> 8) & 0xFF), (char)((v >> 16) & 0xFF), (char)((v >> 24) & 0xFF)};
    o.write(b, 4);
}
uint16_t getU16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t getU32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
} // namespace

bool writeWav24(const std::string& path, const std::vector<float>& interleaved,
                int sampleRate, int channels, std::string& err) {
    if (sampleRate <= 0 || channels <= 0) { err = "invalid WAV format"; return false; }
    std::ofstream f(path, std::ios::binary);
    if (!f) { err = "cannot open output file: " + path; return false; }

    const uint32_t numSamples = (uint32_t)interleaved.size();
    const uint32_t blockAlign = (uint32_t)(channels * 3);
    const uint32_t byteRate = (uint32_t)sampleRate * blockAlign;
    const uint32_t dataBytes = numSamples * 3;
    const uint32_t riffSize = 36 + dataBytes;

    f.write("RIFF", 4); putU32(f, riffSize); f.write("WAVE", 4);
    f.write("fmt ", 4); putU32(f, 16);
    putU16(f, 1);                        // PCM
    putU16(f, (uint16_t)channels);
    putU32(f, (uint32_t)sampleRate);
    putU32(f, byteRate);
    putU16(f, (uint16_t)blockAlign);
    putU16(f, 24);                       // bits per sample
    f.write("data", 4); putU32(f, dataBytes);

    std::vector<uint8_t> buf;
    buf.reserve(std::min<size_t>(numSamples, 65536) * 3);
    for (size_t i = 0; i < interleaved.size(); ++i) {
        double s = std::clamp<double>(interleaved[i], -1.0, 1.0);
        int32_t q = (int32_t)std::llround(s * 8388607.0);
        q = std::clamp(q, -8388608, 8388607);
        buf.push_back((uint8_t)(q & 0xFF));
        buf.push_back((uint8_t)((q >> 8) & 0xFF));
        buf.push_back((uint8_t)((q >> 16) & 0xFF));
        if (buf.size() >= 65536 * 3) {
            f.write((const char*)buf.data(), (std::streamsize)buf.size());
            buf.clear();
        }
    }
    if (!buf.empty()) f.write((const char*)buf.data(), (std::streamsize)buf.size());
    if (!f) { err = "write failed: " + path; return false; }
    return true;
}

bool readWav(const std::string& path, WavData& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "cannot open WAV: " + path; return false; }
    char hdr[12];
    if (!f.read(hdr, 12) || std::memcmp(hdr, "RIFF", 4) != 0 || std::memcmp(hdr + 8, "WAVE", 4) != 0) {
        err = "not a RIFF/WAVE file: " + path;
        return false;
    }
    uint16_t audioFmt = 0, ch = 0, bits = 0;
    uint32_t sr = 0;
    bool gotFmt = false, gotData = false;
    std::vector<uint8_t> raw;
    while (f) {
        char cid[4]; uint8_t cszb[4];
        if (!f.read(cid, 4) || !f.read((char*)cszb, 4)) break;
        uint32_t csz = getU32(cszb);
        if (std::memcmp(cid, "fmt ", 4) == 0 && csz >= 16) {
            std::vector<uint8_t> fb(csz);
            if (!f.read((char*)fb.data(), csz)) break;
            audioFmt = getU16(fb.data());
            ch = getU16(fb.data() + 2);
            sr = getU32(fb.data() + 4);
            bits = getU16(fb.data() + 14);
            // WAVE_FORMAT_EXTENSIBLE (0xFFFE): real subformat is first 2 bytes of SubFormat GUID at offset 24
            if (audioFmt == 0xFFFE && csz >= 26) {
                audioFmt = getU16(fb.data() + 24);
            }
            gotFmt = true;
        } else if (std::memcmp(cid, "data", 4) == 0) {
            raw.resize(csz);
            if (!f.read((char*)raw.data(), csz)) break;
            gotData = true;
        } else {
            f.seekg(csz, std::ios::cur);
        }
        if (csz & 1) f.seekg(1, std::ios::cur);
    }
    if (!gotFmt || !gotData || ch == 0 || sr == 0) { err = "malformed WAV: " + path; return false; }
    out.sampleRate = (int)sr;
    out.channels = (int)ch;
    out.samples.clear();
    if (audioFmt == 1 && bits == 8) {
        out.samples.resize(raw.size());
        for (size_t i = 0; i < raw.size(); ++i) out.samples[i] = (float)(((int)raw[i] - 128) / 128.0);
    } else if (audioFmt == 1 && bits == 16) {
        size_t n = raw.size() / 2;
        out.samples.resize(n);
        for (size_t i = 0; i < n; ++i) {
            int16_t v = (int16_t)getU16(&raw[i * 2]);
            out.samples[i] = (float)(v / 32768.0);
        }
    } else if (audioFmt == 1 && bits == 24) {
        size_t n = raw.size() / 3;
        out.samples.resize(n);
        for (size_t i = 0; i < n; ++i) {
            int32_t v = (int32_t)(raw[i * 3] | (raw[i * 3 + 1] << 8) | (raw[i * 3 + 2] << 16));
            if (v & 0x800000) v |= ~0xFFFFFF;
            out.samples[i] = (float)(v / 8388608.0);
        }
    } else if (audioFmt == 1 && bits == 32) {
        size_t n = raw.size() / 4;
        out.samples.resize(n);
        for (size_t i = 0; i < n; ++i) {
            int32_t v = (int32_t)getU32(&raw[i * 4]);
            out.samples[i] = (float)((double)v / 2147483648.0);
        }
    } else if (audioFmt == 3 && bits == 32) {
        size_t n = raw.size() / 4;
        out.samples.resize(n);
        std::memcpy(out.samples.data(), raw.data(), n * 4);
    } else {
        err = "unsupported WAV format (fmt=" + std::to_string(audioFmt) + " bits=" + std::to_string(bits) + ")";
        return false;
    }
    return true;
}

bool readAudioFile(const std::string& path, WavData& out, std::string& err) {
    // Fast native RIFF/WAVE path first
    std::string wavErr;
    if (readWav(path, out, wavErr)) return true;

#ifdef __APPLE__
    // Fallback to macOS AudioToolbox ExtAudioFile for MP3, M4A/AAC, FLAC, AIFF, CAF, ALAC, etc.
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(
        kCFAllocatorDefault, reinterpret_cast<const UInt8*>(path.c_str()), (CFIndex)path.size(), false);
    if (!url) { err = "invalid audio file path: " + path; return false; }

    ExtAudioFileRef file = nullptr;
    OSStatus st = ExtAudioFileOpenURL(url, &file);
    CFRelease(url);
    if (st != noErr || !file) {
        err = "cannot decode audio file '" + path + "' (" + wavErr + "; AudioToolbox status " + std::to_string(st) + ")";
        return false;
    }

    AudioStreamBasicDescription fileFmt{};
    UInt32 propSize = sizeof(fileFmt);
    st = ExtAudioFileGetProperty(file, kExtAudioFileProperty_FileDataFormat, &propSize, &fileFmt);
    if (st != noErr || fileFmt.mSampleRate <= 0 || fileFmt.mChannelsPerFrame == 0) {
        ExtAudioFileDispose(file);
        err = "cannot read audio format for: " + path;
        return false;
    }

    const int outSr = (int)std::lround(fileFmt.mSampleRate);
    const int outCh = std::min<int>((int)fileFmt.mChannelsPerFrame, 2);

    AudioStreamBasicDescription clientFmt{};
    clientFmt.mSampleRate = (Float64)outSr;
    clientFmt.mFormatID = kAudioFormatLinearPCM;
    clientFmt.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    clientFmt.mFramesPerPacket = 1;
    clientFmt.mChannelsPerFrame = (UInt32)outCh;
    clientFmt.mBitsPerChannel = 32;
    clientFmt.mBytesPerFrame = (UInt32)(outCh * sizeof(float));
    clientFmt.mBytesPerPacket = clientFmt.mBytesPerFrame;

    st = ExtAudioFileSetProperty(file, kExtAudioFileProperty_ClientDataFormat, sizeof(clientFmt), &clientFmt);
    if (st != noErr) {
        ExtAudioFileDispose(file);
        err = "AudioToolbox format conversion failed for: " + path;
        return false;
    }

    out.sampleRate = outSr;
    out.channels = outCh;
    out.samples.clear();

    const UInt32 kChunkFrames = 16384;
    std::vector<float> tmp((size_t)kChunkFrames * (size_t)outCh);
    while (true) {
        AudioBufferList abl{};
        abl.mNumberBuffers = 1;
        abl.mBuffers[0].mNumberChannels = (UInt32)outCh;
        abl.mBuffers[0].mDataByteSize = (UInt32)(tmp.size() * sizeof(float));
        abl.mBuffers[0].mData = tmp.data();

        UInt32 nFrames = kChunkFrames;
        st = ExtAudioFileRead(file, &nFrames, &abl);
        if (st != noErr) {
            ExtAudioFileDispose(file);
            err = "AudioToolbox read failed for: " + path;
            return false;
        }
        if (nFrames == 0) break;
        out.samples.insert(out.samples.end(), tmp.begin(), tmp.begin() + (ptrdiff_t)(nFrames * (UInt32)outCh));
        // Safety cap: 15 minutes of audio (~170 MB)
        if (out.samples.size() > (size_t)outSr * (size_t)outCh * 900u) break;
    }
    ExtAudioFileDispose(file);
    if (out.samples.empty()) { err = "audio file contains no samples: " + path; return false; }
    return true;
#else
    err = wavErr;
    return false;
#endif
}

} // namespace ss
