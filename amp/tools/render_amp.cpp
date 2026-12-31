#include "demo_guitar.h"
#include "ls_api.h"
#include "wav_io.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    const char* out_path = "amp_demo.wav";
    const char* ir_path = nullptr;
    int lead = 1;
    float seconds = 4.0f;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
        else if (!std::strcmp(argv[i], "--ir") && i + 1 < argc) ir_path = argv[++i];
        else if (!std::strcmp(argv[i], "--rhythm")) lead = 0;
        else if (!std::strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = std::stof(argv[++i]);
    }

    const int sr = 48000;
    const int frames = static_cast<int>(seconds * sr);
    ls_amp* amp = ls_amp_create();
    ls_amp_prepare(amp, sr, 256);
    ls_amp_set_param(amp, LS_PARAM_CHANNEL, lead ? 1.0f : 0.0f);
    if (ir_path) {
        if (!ls_amp_load_ir_wav(amp, ir_path)) {
            std::fprintf(stderr, "failed to load IR %s\n", ir_path);
            return 1;
        }
    }

    ls::DemoGuitar guitar;
    guitar.prepare(sr);
    guitar.startRiff();

    std::vector<float> in(256), l(frames), r(frames), di(frames);
    int done = 0;
    float peak = 0;
    while (done < frames) {
        const int n = std::min(256, frames - done);
        for (int i = 0; i < n; ++i) {
            in[i] = guitar.process();
            di[done + i] = in[i];
        }
        ls_amp_process(amp, in.data(), l.data() + done, r.data() + done, n);
        for (int i = 0; i < n; ++i) peak = std::max(peak, std::fabs(l[done + i]));
        done += n;
    }

    if (!ls::write_wav_stereo(out_path, sr, l.data(), r.data(), frames)) {
        std::fprintf(stderr, "write failed\n");
        return 1;
    }
    std::printf("wrote %s  %.2fs  peak %.3f  IR %s  channel %s\n",
                out_path, seconds, peak, ls_amp_ir_name(amp), lead ? "lead" : "rhythm");
    ls_amp_destroy(amp);
    return peak > 0.01f ? 0 : 2;
}
