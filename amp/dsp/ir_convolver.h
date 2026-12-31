#pragma once

#include <vector>

namespace ls {

// Direct FIR cabinet convolver. prepare() allocates; process() does not.
class IrConvolver {
public:
    static constexpr int kMaxIr = 16384;

    void prepare(double sample_rate);
    void reset();
    bool load(const float* ir, int length, double ir_sample_rate);
    void process(const float* in, float* out, int frames);
    int irLength() const { return ir_length_; }
    bool loaded() const { return ir_length_ > 0; }

private:
    double fs_ = 48000.0;
    int ir_length_ = 0;
    int write_ = 0;
    std::vector<float> ir_;
    std::vector<float> delay_;
};

}  // namespace ls
