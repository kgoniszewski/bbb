#include "ir_convolver.h"

#include <Accelerate/Accelerate.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ls {

void IrConvolver::prepare(double sample_rate) {
    fs_ = sample_rate > 1000.0 ? sample_rate : 48000.0;
    delay_.assign(static_cast<size_t>(kMaxIr), 0.0f);
    write_ = 0;
}

void IrConvolver::reset() {
    std::fill(delay_.begin(), delay_.end(), 0.0f);
    write_ = 0;
}

bool IrConvolver::load(const float* ir, int length, double ir_sample_rate) {
    if (!ir || length <= 0) return false;
    length = std::min(length, kMaxIr);

    const double src_rate = ir_sample_rate > 1000.0 ? ir_sample_rate : fs_;
    const double ratio = src_rate / fs_;
    const int out_len = std::min(kMaxIr, std::max(8, static_cast<int>(std::lround(length / ratio))));
    ir_.assign(static_cast<size_t>(out_len), 0.0f);
    for (int i = 0; i < out_len; ++i) {
        const double src = i * ratio;
        const int i0 = std::min(length - 1, static_cast<int>(src));
        const int i1 = std::min(length - 1, i0 + 1);
        const float frac = static_cast<float>(src - i0);
        ir_[static_cast<size_t>(i)] = ir[i0] + (ir[i1] - ir[i0]) * frac;
    }

    // Match cab loudness by IR energy so a long resonant IR does not jump
    // or collapse when the cabinet is switched in. The spectral shape stays.
    float energy = 0.0f;
    vDSP_svesq(ir_.data(), 1, &energy, static_cast<vDSP_Length>(out_len));
    const float l2 = std::sqrt(std::max(energy, 0.0f));
    if (l2 > 1.0e-8f) {
        const float g = 0.55f / l2;
        vDSP_vsmul(ir_.data(), 1, &g, ir_.data(), 1, static_cast<vDSP_Length>(out_len));
    }
    ir_length_ = out_len;
    reset();
    return true;
}

void IrConvolver::process(const float* in, float* out, int frames) {
    if (ir_length_ <= 0) {
        if (in != out) std::memcpy(out, in, sizeof(float) * static_cast<size_t>(frames));
        return;
    }
    const int n = ir_length_;
    for (int i = 0; i < frames; ++i) {
        delay_[static_cast<size_t>(write_)] = in[i];
        float acc = 0.0f;
        int idx = write_;
        for (int k = 0; k < n; ++k) {
            acc += ir_[static_cast<size_t>(k)] * delay_[static_cast<size_t>(idx)];
            if (--idx < 0) idx = n - 1;
        }
        out[i] = acc;
        if (++write_ >= n) write_ = 0;
    }
}

}  // namespace ls
