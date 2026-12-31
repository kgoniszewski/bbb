#include "wav_io.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>

namespace ls {
namespace {

uint16_t ru16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}
uint32_t ru32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24));
}

}  // namespace

bool read_wav(const char* path, WavData& out, std::string& error) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        error = "cannot open file";
        return false;
    }
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (data.size() < 44 || std::memcmp(data.data(), "RIFF", 4) != 0 || std::memcmp(data.data() + 8, "WAVE", 4) != 0) {
        error = "not a RIFF/WAVE file";
        return false;
    }

    uint16_t format = 0, channels = 0, bits = 0;
    uint32_t rate = 0;
    const uint8_t* pcm = nullptr;
    uint32_t pcm_bytes = 0;

    size_t pos = 12;
    while (pos + 8 <= data.size()) {
        const uint8_t* tag = data.data() + pos;
        const uint32_t size = ru32(tag + 4);
        const uint8_t* body = tag + 8;
        if (pos + 8 + size > data.size()) break;
        if (std::memcmp(tag, "fmt ", 4) == 0 && size >= 16) {
            format = ru16(body);
            channels = ru16(body + 2);
            rate = ru32(body + 4);
            bits = ru16(body + 14);
            if (format == 0xFFFE && size >= 26) {
                format = ru16(body + 24);
            }
        } else if (std::memcmp(tag, "data", 4) == 0) {
            pcm = body;
            pcm_bytes = size;
        }
        pos += 8 + size + (size & 1);
    }

    if (!pcm || channels < 1 || rate < 8000) {
        error = "missing fmt or data chunk";
        return false;
    }

    const int bytes = bits / 8;
    if (bytes < 2 || bytes > 4) {
        error = "unsupported bit depth";
        return false;
    }
    const int frames = static_cast<int>(pcm_bytes / (bytes * channels));
    out.sample_rate = static_cast<int>(rate);
    out.channels = channels;
    out.samples.resize(static_cast<size_t>(frames * channels));

    for (int i = 0; i < frames * channels; ++i) {
        const uint8_t* s = pcm + i * bytes;
        float v = 0.0f;
        if (format == 3 && bits == 32) {
            std::memcpy(&v, s, 4);
        } else if (format == 1 && bits == 16) {
            const int16_t x = static_cast<int16_t>(ru16(s));
            v = static_cast<float>(x) / 32768.0f;
        } else if (format == 1 && bits == 24) {
            int32_t x = s[0] | (s[1] << 8) | (s[2] << 16);
            if (x & 0x800000) x |= ~0xFFFFFF;
            v = static_cast<float>(x) / 8388608.0f;
        } else if (format == 1 && bits == 32) {
            const int32_t x = static_cast<int32_t>(ru32(s));
            v = static_cast<float>(x) / 2147483648.0f;
        } else {
            error = "unsupported WAV format";
            return false;
        }
        out.samples[static_cast<size_t>(i)] = v;
    }
    return true;
}

bool write_wav_stereo(const char* path, int sample_rate, const float* left, const float* right, int frames) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const uint32_t data_bytes = static_cast<uint32_t>(frames * 2 * 2);
    auto w32 = [&](uint32_t v) {
        char b[4] = {char(v), char(v >> 8), char(v >> 16), char(v >> 24)};
        f.write(b, 4);
    };
    auto w16 = [&](uint16_t v) {
        char b[2] = {char(v), char(v >> 8)};
        f.write(b, 2);
    };
    f.write("RIFF", 4);
    w32(36 + data_bytes);
    f.write("WAVE", 4);
    f.write("fmt ", 4);
    w32(16);
    w16(1);
    w16(2);
    w32(static_cast<uint32_t>(sample_rate));
    w32(static_cast<uint32_t>(sample_rate * 4));
    w16(4);
    w16(16);
    f.write("data", 4);
    w32(data_bytes);
    for (int i = 0; i < frames; ++i) {
        auto clip = [](float x) {
            if (x > 1.0f) x = 1.0f;
            if (x < -1.0f) x = -1.0f;
            return static_cast<int16_t>(x * 32767.0f);
        };
        w16(static_cast<uint16_t>(clip(left[i])));
        w16(static_cast<uint16_t>(clip(right[i])));
    }
    return true;
}

}  // namespace ls
