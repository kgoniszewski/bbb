#pragma once

#include "ir_convolver.h"
#include "tone_stack.h"

#include <atomic>
#include <string>
#include <vector>

namespace ls {

class AmpEngine {
public:
    AmpEngine();

    void prepare(double sample_rate, int max_frames);
    void reset();
    void process(const float* in, float* out_l, float* out_r, int frames);

    void setParam(int id, float value);
    float getParam(int id) const;

    bool loadIrWav(const char* path);
    bool loadFactoryIr(int factory_id);
    const char* irName() const { return ir_name_.c_str(); }

    float inputPeak() const { return in_peak_.load(std::memory_order_relaxed); }
    float outputPeak() const { return out_peak_.load(std::memory_order_relaxed); }

private:
    struct OnePole {
        float z = 0;
        float a = 0;
        void setLp(float hz, float fs);
        void setHp(float hz, float fs);
        float lp(float x);
        float hp(float x);
        void reset() { z = 0; }
    };

    float triode(float x, float drive, float bias) const;
    float powerAmp(float x);
    void synthesizeFactoryIr(int factory_id, std::vector<float>& ir, double& rate) const;
    double fs_ = 48000.0;
    int max_frames_ = 512;
    float params_[16]{};

    OnePole in_hp_{};
    OnePole stage_hp_[6]{};
    OnePole miller_[6]{};
    OnePole cathode_[6]{};
    OnePole presence_lp_{};
    OnePole resonance_hp_{};
    OnePole ir_hp_{};
    OnePole ir_lp_{};
    OnePole dc_{};

    ToneStack tone_;
    IrConvolver cab_;

    float gate_env_ = 0;
    float sag_env_ = 0;
    float hp_z_ = 0;

    std::vector<float> mono_;
    std::vector<float> cab_out_;
    std::string ir_name_{"Tight 4x12"};

    std::atomic<float> in_peak_{0};
    std::atomic<float> out_peak_{0};
};

}  // namespace ls
