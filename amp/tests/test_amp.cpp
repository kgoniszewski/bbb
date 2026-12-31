#include "ls_api.h"
#include "wav_io.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

static int g_fails = 0;

static void expect(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_fails;
    } else {
        std::printf("ok: %s\n", msg);
    }
}

int main() {
    ls_amp* amp = ls_amp_create();
    expect(amp != nullptr, "create");
    expect(ls_amp_prepare(amp, 48000.0, 256) == 1, "prepare");

    std::vector<float> in(256), l(256), r(256);
    for (int i = 0; i < 256; ++i) in[i] = 0.1f * std::sin(2.0f * 3.14159265f * 220.0f * i / 48000.0f);

    ls_amp_set_param(amp, LS_PARAM_CAB, 0.0f);
    ls_amp_set_param(amp, LS_PARAM_GATE, 0.0f);
    ls_amp_process(amp, in.data(), l.data(), r.data(), 256);

    float peak = 0;
    bool finite = true;
    for (int i = 0; i < 256; ++i) {
        if (!std::isfinite(l[i]) || !std::isfinite(r[i])) finite = false;
        peak = std::max(peak, std::fabs(l[i]));
    }
    expect(finite, "output finite");
    expect(peak > 0.01f, "output not silent");
    expect(peak <= 1.01f, "output bounded");

    // Lead should be louder / more compressed than a quiet sine through rhythm? 
    // Compare lead vs rhythm energy on the same DI.
    auto run_channel = [&](float ch) {
        ls_amp_reset(amp);
        ls_amp_set_param(amp, LS_PARAM_CHANNEL, ch);
        ls_amp_set_param(amp, LS_PARAM_CAB, 0.0f);
        ls_amp_set_param(amp, LS_PARAM_GAIN, 0.8f);
        double e = 0;
        for (int b = 0; b < 20; ++b) {
            ls_amp_process(amp, in.data(), l.data(), r.data(), 256);
            for (int i = 0; i < 256; ++i) e += l[i] * l[i];
        }
        return e;
    };
    const double e_r = run_channel(0.0f);
    const double e_l = run_channel(1.0f);
    expect(e_l > e_r * 0.5, "lead channel produces energy");
    std::printf("rhythm energy %.4f lead energy %.4f\n", e_r, e_l);

    // IR path
    expect(ls_amp_load_factory_ir(amp, LS_IR_TIGHT_412) == 1, "factory IR");
    ls_amp_set_param(amp, LS_PARAM_CAB, 1.0f);
    ls_amp_reset(amp);
    ls_amp_process(amp, in.data(), l.data(), r.data(), 256);
    peak = 0;
    finite = true;
    for (int i = 0; i < 256; ++i) {
        if (!std::isfinite(l[i])) finite = false;
        peak = std::max(peak, std::fabs(l[i]));
    }
    expect(finite && peak > 0.001f, "cab IR produces finite output");
    expect(std::string(ls_amp_ir_name(amp)) == "Tight 4x12", "IR name");

    // Round-trip a WAV IR
    std::vector<float> ir(512, 0.0f);
    ir[0] = 1.0f;
    ir[40] = 0.25f;
    expect(ls::write_wav_stereo("/tmp/ls_ir.wav", 48000, ir.data(), ir.data(), 512), "write IR wav");
    expect(ls_amp_load_ir_wav(amp, "/tmp/ls_ir.wav") == 1, "load IR wav");

    // Tone stack should not blow up at extremes
    ls_amp_set_param(amp, LS_PARAM_BASS, 1.0f);
    ls_amp_set_param(amp, LS_PARAM_MID, 0.0f);
    ls_amp_set_param(amp, LS_PARAM_TREBLE, 1.0f);
    finite = true;
    for (int b = 0; b < 30; ++b) {
        ls_amp_process(amp, in.data(), l.data(), r.data(), 256);
        for (int i = 0; i < 256; ++i) if (!std::isfinite(l[i])) finite = false;
    }
    expect(finite, "tone stack extremes stay finite");

    // A swapped tone-stack bilinear map oscillates at Nyquist. A 110 Hz sine
    // through the amp must keep its energy well below 5 kHz.
    ls_amp_reset(amp);
    ls_amp_set_param(amp, LS_PARAM_CAB, 0.0f);
    ls_amp_set_param(amp, LS_PARAM_GATE, 0.0f);
    ls_amp_set_param(amp, LS_PARAM_CHANNEL, 1.0f);
    ls_amp_set_param(amp, LS_PARAM_GAIN, 0.72f);
    ls_amp_set_param(amp, LS_PARAM_BASS, 0.55f);
    ls_amp_set_param(amp, LS_PARAM_MID, 0.35f);
    ls_amp_set_param(amp, LS_PARAM_TREBLE, 0.62f);
    double lf_e = 0, hf_e = 0;
    float prev = 0;
    int zc = 0;
    const int ncheck = 4800;
    for (int i = 0; i < ncheck; ++i) {
        in[0] = 0.15f * std::sin(2.0f * 3.14159265f * 110.0f * i / 48000.0f);
        ls_amp_process(amp, in.data(), l.data(), r.data(), 1);
        if (i > 480) {
            lf_e += l[0] * l[0];
            const float d = l[0] - prev;
            hf_e += d * d;
            if (prev * l[0] < 0) ++zc;
        }
        prev = l[0];
    }
    expect(lf_e > 1.0e-4, "110 Hz sine produces energy");
    expect(zc < 80, "output is not Nyquist hash");
    expect(hf_e < lf_e * 8.0, "sample-to-sample energy stays guitar-like");
    std::printf("sine zc %d lf %.4f hf %.4f\n", zc, lf_e, hf_e);

    ls_amp_destroy(amp);
    if (g_fails) {
        std::fprintf(stderr, "%d checks failed\n", g_fails);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
