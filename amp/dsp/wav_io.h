#pragma once

#include <string>
#include <vector>

namespace ls {

struct WavData {
    int sample_rate = 0;
    int channels = 0;
    std::vector<float> samples;  // interleaved
};

bool read_wav(const char* path, WavData& out, std::string& error);
bool write_wav_stereo(const char* path, int sample_rate, const float* left, const float* right, int frames);

}  // namespace ls
