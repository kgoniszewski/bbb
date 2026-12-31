#include "ls_api.h"

#include "amp_engine.h"

struct ls_amp {
    ls::AmpEngine engine;
};

ls_amp* ls_amp_create(void) {
    return new ls_amp();
}

void ls_amp_destroy(ls_amp* amp) {
    delete amp;
}

int ls_amp_prepare(ls_amp* amp, double sample_rate, int max_frames) {
    if (!amp) return 0;
    amp->engine.prepare(sample_rate, max_frames);
    return 1;
}

void ls_amp_process(ls_amp* amp, const float* in, float* out_l, float* out_r, int frames) {
    if (!amp || !in || !out_l || !out_r || frames <= 0) return;
    amp->engine.process(in, out_l, out_r, frames);
}

void ls_amp_set_param(ls_amp* amp, int id, float value) {
    if (amp) amp->engine.setParam(id, value);
}

float ls_amp_get_param(const ls_amp* amp, int id) {
    return amp ? amp->engine.getParam(id) : 0.0f;
}

const char* ls_amp_param_name(int id) {
    switch (id) {
        case LS_PARAM_INPUT: return "Input";
        case LS_PARAM_GAIN: return "Gain";
        case LS_PARAM_BASS: return "Bass";
        case LS_PARAM_MID: return "Mid";
        case LS_PARAM_TREBLE: return "Treble";
        case LS_PARAM_RESONANCE: return "Resonance";
        case LS_PARAM_PRESENCE: return "Presence";
        case LS_PARAM_MASTER: return "Master";
        case LS_PARAM_GATE: return "Gate";
        case LS_PARAM_CHANNEL: return "Channel";
        case LS_PARAM_CAB: return "Cab";
        case LS_PARAM_IR_LOWCUT: return "IR Low Cut";
        case LS_PARAM_IR_HIGHCUT: return "IR High Cut";
        default: return "";
    }
}

int ls_amp_load_ir_wav(ls_amp* amp, const char* path) {
    return (amp && path && amp->engine.loadIrWav(path)) ? 1 : 0;
}

int ls_amp_load_factory_ir(ls_amp* amp, int factory_id) {
    return (amp && amp->engine.loadFactoryIr(factory_id)) ? 1 : 0;
}

const char* ls_amp_ir_name(const ls_amp* amp) {
    return amp ? amp->engine.irName() : "";
}

void ls_amp_reset(ls_amp* amp) {
    if (amp) amp->engine.reset();
}

float ls_amp_input_peak(const ls_amp* amp) {
    return amp ? amp->engine.inputPeak() : 0.0f;
}

float ls_amp_output_peak(const ls_amp* amp) {
    return amp ? amp->engine.outputPeak() : 0.0f;
}
