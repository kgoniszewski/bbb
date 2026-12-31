#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Original high-gain tube-amp model with a cabinet IR loader.
// C API used by the Mac app, the AUv3, and the offline renderer.

enum {
    LS_PARAM_INPUT = 0,
    LS_PARAM_GAIN,
    LS_PARAM_BASS,
    LS_PARAM_MID,
    LS_PARAM_TREBLE,
    LS_PARAM_RESONANCE,
    LS_PARAM_PRESENCE,
    LS_PARAM_MASTER,
    LS_PARAM_GATE,
    LS_PARAM_CHANNEL,     // 0 rhythm, 1 lead
    LS_PARAM_CAB,         // 0 bypass, 1 IR
    LS_PARAM_IR_LOWCUT,
    LS_PARAM_IR_HIGHCUT,
    LS_PARAM_COUNT
};

enum {
    LS_IR_TIGHT_412 = 0,
    LS_IR_VINTAGE_412,
    LS_IR_OPEN_112,
    LS_IR_FACTORY_COUNT
};

typedef struct ls_amp ls_amp;

ls_amp* ls_amp_create(void);
void ls_amp_destroy(ls_amp* amp);

// Allocates delay lines and the convolver. Safe to call again.
int ls_amp_prepare(ls_amp* amp, double sample_rate, int max_frames);

// Real-time: no allocation, lock, or I/O. Mono in, stereo out (cab is dual-mono).
void ls_amp_process(ls_amp* amp, const float* in, float* out_l, float* out_r, int frames);

void ls_amp_set_param(ls_amp* amp, int id, float value);
float ls_amp_get_param(const ls_amp* amp, int id);
const char* ls_amp_param_name(int id);

// Non-real-time. path is a WAV IR. Returns 1 on success.
int ls_amp_load_ir_wav(ls_amp* amp, const char* path);
int ls_amp_load_factory_ir(ls_amp* amp, int factory_id);
const char* ls_amp_ir_name(const ls_amp* amp);

void ls_amp_reset(ls_amp* amp);

// Peak meters, 0..1+, updated by process().
float ls_amp_input_peak(const ls_amp* amp);
float ls_amp_output_peak(const ls_amp* amp);

#ifdef __cplusplus
}
#endif
