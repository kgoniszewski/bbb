#include "amp_engine.h"

#include "ls_api.h"
#include "wav_io.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ls {
namespace {

float knob01(float v) {
    return std::clamp(v, 0.0f, 1.0f);
}

float db_to_gain(float db) {
    return std::pow(10.0f, db / 20.0f);
}

}  // namespace

void AmpEngine::OnePole::setLp(float hz, float fs) {
    const float x = std::exp(-2.0f * 3.14159265f * hz / fs);
    a = x;
}

void AmpEngine::OnePole::setHp(float hz, float fs) {
    setLp(hz, fs);
}

float AmpEngine::OnePole::lp(float x) {
    z = (1.0f - a) * x + a * z;
    return z;
}

float AmpEngine::OnePole::hp(float x) {
    const float y = x - z;
    z = (1.0f - a) * x + a * z;
    return y;
}

AmpEngine::AmpEngine() {
    params_[LS_PARAM_INPUT] = 0.0f;
    params_[LS_PARAM_GAIN] = 0.72f;
    params_[LS_PARAM_BASS] = 0.55f;
    params_[LS_PARAM_MID] = 0.35f;
    params_[LS_PARAM_TREBLE] = 0.62f;
    params_[LS_PARAM_RESONANCE] = 0.45f;
    params_[LS_PARAM_PRESENCE] = 0.55f;
    params_[LS_PARAM_MASTER] = 0.45f;
    params_[LS_PARAM_GATE] = 0.18f;
    params_[LS_PARAM_CHANNEL] = 1.0f;
    params_[LS_PARAM_CAB] = 1.0f;
    params_[LS_PARAM_IR_LOWCUT] = 70.0f;
    params_[LS_PARAM_IR_HIGHCUT] = 6500.0f;
}

void AmpEngine::prepare(double sample_rate, int max_frames) {
    fs_ = sample_rate > 1000.0 ? sample_rate : 48000.0;
    max_frames_ = std::max(16, max_frames);
    const float fs = static_cast<float>(fs_);

    in_hp_.setHp(35.0f, fs);
    // Tight coupling: later stages lose more low end, a big part of the 6505 chug.
    const float hp_hz[6] = {40.0f, 55.0f, 70.0f, 85.0f, 95.0f, 110.0f};
    const float miller_hz[6] = {12000.0f, 10000.0f, 9000.0f, 8500.0f, 8000.0f, 7500.0f};
    const float cath_hz[6] = {180.0f, 220.0f, 260.0f, 300.0f, 340.0f, 380.0f};
    for (int i = 0; i < 6; ++i) {
        stage_hp_[i].setHp(hp_hz[i], fs);
        miller_[i].setLp(miller_hz[i], fs);
        cathode_[i].setLp(cath_hz[i], fs);
    }
    presence_lp_.setLp(1800.0f, fs);
    resonance_hp_.setHp(120.0f, fs);
    ir_hp_.setHp(params_[LS_PARAM_IR_LOWCUT], fs);
    ir_lp_.setLp(params_[LS_PARAM_IR_HIGHCUT], fs);
    dc_.setHp(20.0f, fs);
    tone_.prepare(fs_);
    cab_.prepare(fs_);
    mono_.assign(static_cast<size_t>(max_frames_), 0.0f);
    cab_out_.assign(static_cast<size_t>(max_frames_), 0.0f);
    loadFactoryIr(LS_IR_TIGHT_412);
    reset();
}

void AmpEngine::reset() {
    in_hp_.reset();
    for (int i = 0; i < 6; ++i) {
        stage_hp_[i].reset();
        miller_[i].reset();
        cathode_[i].reset();
    }
    presence_lp_.reset();
    resonance_hp_.reset();
    ir_hp_.reset();
    ir_lp_.reset();
    dc_.reset();
    tone_.reset();
    cab_.reset();
    gate_env_ = 0;
    sag_env_ = 0;
    hp_z_ = 0;
}

void AmpEngine::setParam(int id, float value) {
    if (id < 0 || id >= LS_PARAM_COUNT) return;
    params_[id] = value;
    if (id == LS_PARAM_BASS || id == LS_PARAM_MID || id == LS_PARAM_TREBLE) {
        tone_.set(knob01(params_[LS_PARAM_BASS]), knob01(params_[LS_PARAM_MID]), knob01(params_[LS_PARAM_TREBLE]));
    }
    if (id == LS_PARAM_IR_LOWCUT) ir_hp_.setHp(std::clamp(value, 20.0f, 400.0f), static_cast<float>(fs_));
    if (id == LS_PARAM_IR_HIGHCUT) ir_lp_.setLp(std::clamp(value, 2000.0f, 16000.0f), static_cast<float>(fs_));
}

float AmpEngine::getParam(int id) const {
    if (id < 0 || id >= LS_PARAM_COUNT) return 0.0f;
    return params_[id];
}

float AmpEngine::triode(float x, float drive, float bias) const {
    // Asymmetric 12AX7-style curve with soft grid conduction.
    float vg = x * drive + bias;
    if (vg > 0.35f) {
        vg = 0.35f + 0.18f * std::tanh((vg - 0.35f) / 0.18f);
    }
    const float pos = std::tanh(vg * 1.15f);
    const float neg = std::tanh(vg * 0.82f);
    float y = vg >= 0.0f ? pos : neg;
    // Plate saturation knee.
    y = y / (1.0f + 0.12f * y * y);
    return y;
}

float AmpEngine::powerAmp(float x) {
    const float presence = knob01(params_[LS_PARAM_PRESENCE]);
    const float resonance = knob01(params_[LS_PARAM_RESONANCE]);

    // Frequency-dependent negative feedback: presence is HF, resonance is LF.
    const float hf = x - presence_lp_.lp(x);
    const float lf = resonance_hp_.hp(x);
    float driven = x * (1.35f + 0.9f * knob01(params_[LS_PARAM_MASTER]));
    driven -= hf * (0.15f + 0.85f * presence);
    driven += lf * (0.55f * resonance);

    // Supply sag.
    sag_env_ = 0.995f * sag_env_ + 0.005f * std::fabs(driven);
    const float sag = 1.0f / (1.0f + 1.8f * sag_env_);
    driven *= sag;

    // 6L6-ish push-pull: mostly odd, slight even from imbalance.
    float y = std::tanh(driven * 1.25f);
    y += 0.06f * y * y * (y >= 0.0f ? 1.0f : -1.0f);
    y *= 0.92f;
    return y;
}

void AmpEngine::process(const float* in, float* out_l, float* out_r, int frames) {
    frames = std::min(frames, max_frames_);

    tone_.set(knob01(params_[LS_PARAM_BASS]), knob01(params_[LS_PARAM_MID]), knob01(params_[LS_PARAM_TREBLE]));

    const bool lead = params_[LS_PARAM_CHANNEL] >= 0.5f;
    const int stages = lead ? 6 : 3;
    const float input_g = db_to_gain(params_[LS_PARAM_INPUT]);
    const float gain = knob01(params_[LS_PARAM_GAIN]);
    const float master = knob01(params_[LS_PARAM_MASTER]);
    const float gate_amt = knob01(params_[LS_PARAM_GATE]);
    const float gate_thr = 0.002f + gate_amt * 0.06f;
    const bool cab_on = params_[LS_PARAM_CAB] >= 0.5f && cab_.loaded();

    float in_peak = 0.0f;
    float out_peak = 0.0f;

    for (int i = 0; i < frames; ++i) {
        float x = in[i] * input_g;
        in_peak = std::max(in_peak, std::fabs(x));

        // Downward gate with a slow release so palm mutes stay tight.
        const float ax = std::fabs(x);
        gate_env_ = ax > gate_env_ ? 0.2f * gate_env_ + 0.8f * ax : 0.9992f * gate_env_;
        float gate = 1.0f;
        if (gate_amt > 0.001f && gate_env_ < gate_thr) {
            gate = std::max(0.0f, gate_env_ / gate_thr);
            gate *= gate;
        }
        x *= gate;
        x = in_hp_.hp(x);

        // Preamp. Lead stacks more drive into later stages.
        float stage_drive = lead ? (6.5f + 22.0f * gain) : (1.3f + 3.6f * gain);
        for (int s = 0; s < stages; ++s) {
            x = stage_hp_[s].hp(x);
            const float cath = cathode_[s].lp(x);
            x = x - 0.35f * cath;
            const float drive = stage_drive * (s == 0 ? 0.55f : (lead ? 1.12f : 0.85f));
            const float bias = (s % 2 == 0) ? 0.04f : -0.03f;
            x = triode(x, drive, bias);
            x = miller_[s].lp(x);
            // Makeup so later stages stay in their nonlinear region.
            x *= lead ? 1.22f : 1.04f;
            stage_drive *= lead ? 0.93f : 0.86f;
        }

        x = tone_.process(x);
        // Passive stack insertion loss.
        x *= 2.4f;
        x = powerAmp(x);
        x *= 0.35f + 1.15f * master;
        x = dc_.hp(x);
        mono_[static_cast<size_t>(i)] = x;
    }

    if (cab_on) {
        cab_.process(mono_.data(), cab_out_.data(), frames);
        for (int i = 0; i < frames; ++i) {
            float y = ir_hp_.hp(cab_out_[static_cast<size_t>(i)]);
            y = ir_lp_.lp(y);
            // Soft safety clip.
            y = std::tanh(y * 1.05f);
            out_l[i] = y;
            out_r[i] = y;
            out_peak = std::max(out_peak, std::fabs(y));
        }
    } else {
        for (int i = 0; i < frames; ++i) {
            float y = std::tanh(mono_[static_cast<size_t>(i)]);
            out_l[i] = y;
            out_r[i] = y;
            out_peak = std::max(out_peak, std::fabs(y));
        }
    }

    in_peak_.store(in_peak, std::memory_order_relaxed);
    out_peak_.store(out_peak, std::memory_order_relaxed);
}

void AmpEngine::synthesizeFactoryIr(int factory_id, std::vector<float>& ir, double& rate) const {
    rate = 48000.0;
    const int n = 4096;
    ir.assign(static_cast<size_t>(n), 0.0f);

    struct Mode { float hz, tau, amp; };
    Mode modes[8];
    int nmodes = 0;
    float bright = 1.0f;
    float thump = 1.0f;
    if (factory_id == LS_IR_VINTAGE_412) {
        modes[nmodes++] = {85.0f, 0.018f, 0.55f};
        modes[nmodes++] = {140.0f, 0.012f, 0.28f};
        modes[nmodes++] = {420.0f, 0.008f, 0.18f};
        modes[nmodes++] = {1800.0f, 0.004f, 0.22f};
        modes[nmodes++] = {3200.0f, 0.003f, 0.16f};
        bright = 0.75f;
        thump = 1.15f;
    } else if (factory_id == LS_IR_OPEN_112) {
        modes[nmodes++] = {95.0f, 0.014f, 0.40f};
        modes[nmodes++] = {210.0f, 0.010f, 0.22f};
        modes[nmodes++] = {2400.0f, 0.0035f, 0.30f};
        modes[nmodes++] = {4100.0f, 0.0022f, 0.18f};
        bright = 1.15f;
        thump = 0.8f;
    } else {
        // Tight modern 4x12, SM57-ish: strong low resonance, presence peak, fast top roll-off.
        modes[nmodes++] = {78.0f, 0.016f, 0.62f};
        modes[nmodes++] = {118.0f, 0.011f, 0.30f};
        modes[nmodes++] = {390.0f, 0.007f, 0.14f};
        modes[nmodes++] = {2200.0f, 0.0038f, 0.28f};
        modes[nmodes++] = {3800.0f, 0.0024f, 0.20f};
        modes[nmodes++] = {5100.0f, 0.0016f, 0.08f};
        bright = 1.0f;
        thump = 1.0f;
    }

    ir[0] = 0.65f * bright;
    for (int i = 1; i < n; ++i) {
        const float t = static_cast<float>(i) / 48000.0f;
        float y = 0.0f;
        for (int m = 0; m < nmodes; ++m) {
            y += modes[m].amp * std::exp(-t / modes[m].tau) * std::sin(2.0f * 3.14159265f * modes[m].hz * t);
        }
        // Early cabinet reflection.
        if (i == 38) y += 0.18f * thump;
        if (i == 71) y -= 0.09f;
        // Gentle top loss.
        y *= std::exp(-t * (factory_id == LS_IR_VINTAGE_412 ? 900.0f : 700.0f));
        ir[static_cast<size_t>(i)] = y;
    }
}

bool AmpEngine::loadFactoryIr(int factory_id) {
    if (factory_id < 0 || factory_id >= LS_IR_FACTORY_COUNT) return false;
    std::vector<float> ir;
    double rate = 48000.0;
    synthesizeFactoryIr(factory_id, ir, rate);
    if (!cab_.load(ir.data(), static_cast<int>(ir.size()), rate)) return false;
    if (factory_id == LS_IR_VINTAGE_412) ir_name_ = "Vintage 4x12";
    else if (factory_id == LS_IR_OPEN_112) ir_name_ = "Open 1x12";
    else ir_name_ = "Tight 4x12";
    return true;
}

bool AmpEngine::loadIrWav(const char* path) {
    WavData wav;
    std::string error;
    if (!read_wav(path, wav, error) || wav.samples.empty()) return false;
    std::vector<float> mono(static_cast<size_t>(wav.samples.size() / wav.channels));
    for (size_t i = 0; i < mono.size(); ++i) {
        float s = 0.0f;
        for (int c = 0; c < wav.channels; ++c) s += wav.samples[i * wav.channels + c];
        mono[i] = s / static_cast<float>(wav.channels);
    }
    if (!cab_.load(mono.data(), static_cast<int>(mono.size()), wav.sample_rate)) return false;
    const char* slash = std::strrchr(path, '/');
    ir_name_ = slash ? slash + 1 : path;
    return true;
}

}  // namespace ls
