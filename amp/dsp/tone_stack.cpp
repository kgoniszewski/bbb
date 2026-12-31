#include "tone_stack.h"

#include <algorithm>
#include <cmath>

namespace ls {
namespace {

// Yeh / Smith DAFx-06 FMV tone stack.
// R1 treble, R2 bass, R3 mid, R4 slope. H(s) = (b1 s + b2 s^2 + b3 s^3) / (a0 + ... + a3 s^3).
void analog_coeffs(float bass, float mid, float treble,
                   double& a0, double& a1, double& a2, double& a3,
                   double& b1, double& b2, double& b3) {
    const double R1 = 250.0e3;
    const double R2 = 1.0e6;
    const double R3 = 25.0e3;
    const double R4 = 56.0e3;
    const double C1 = 0.47e-9;
    const double C2 = 22.0e-9;
    const double C3 = 22.0e-9;

    auto clamp01 = [](float x) { return std::clamp(x, 0.0f, 1.0f); };
    // Treble and mid pots are linear; bass is audio/log taper.
    const double t = std::max(static_cast<double>(clamp01(treble)), 1.0e-4);
    const double m = std::max(static_cast<double>(clamp01(mid)), 1.0e-4);
    const double l = std::max(std::pow(static_cast<double>(clamp01(bass)), 1.7), 1.0e-4);

    b1 = t * C1 * R1 + m * C3 * R3 + l * (C1 * R2 + C2 * R2) + (C1 * R3 + C2 * R3);
    b2 = t * (C1 * C2 * R1 * R4 + C1 * C3 * R1 * R4)
       - m * m * (C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
       + m * (C1 * C3 * R1 * R3 + C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
       + l * (C1 * C2 * R1 * R2 + C1 * C2 * R2 * R4 + C1 * C3 * R2 * R4)
       + l * m * (C1 * C3 * R2 * R3 + C2 * C3 * R2 * R3)
       + (C1 * C2 * R1 * R3 + C1 * C2 * R3 * R4 + C1 * C3 * R3 * R4);
    b3 = l * m * (C1 * C2 * C3 * R1 * R2 * R3 + C1 * C2 * C3 * R2 * R3 * R4)
       - m * m * (C1 * C2 * C3 * R1 * R3 * R3 + C1 * C2 * C3 * R3 * R3 * R4)
       + m * (C1 * C2 * C3 * R1 * R3 * R3 + C1 * C2 * C3 * R3 * R3 * R4)
       + t * C1 * C2 * C3 * R1 * R3 * R4
       - t * m * C1 * C2 * C3 * R1 * R3 * R4
       + t * l * C1 * C2 * C3 * R1 * R2 * R4;

    a0 = 1.0;
    a1 = (C1 * R1 + C1 * R3 + C2 * R3 + C2 * R4 + C3 * R4)
       + m * C3 * R3 + l * (C1 * R2 + C2 * R2);
    a2 = m * (C1 * C3 * R1 * R3 - C2 * C3 * R3 * R4 + C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
       + l * m * (C1 * C3 * R2 * R3 + C2 * C3 * R2 * R3)
       - m * m * (C1 * C3 * R3 * R3 + C2 * C3 * R3 * R3)
       + l * (C1 * C2 * R2 * R4 + C1 * C2 * R1 * R2 + C1 * C3 * R2 * R4 + C2 * C3 * R2 * R4)
       + (C1 * C2 * R1 * R4 + C1 * C3 * R1 * R4 + C1 * C2 * R3 * R4
          + C1 * C2 * R1 * R3 + C1 * C3 * R3 * R4 + C2 * C3 * R3 * R4);
    a3 = l * m * (C1 * C2 * C3 * R1 * R2 * R3 + C1 * C2 * C3 * R2 * R3 * R4)
       - m * m * (C1 * C2 * C3 * R1 * R3 * R3 + C1 * C2 * C3 * R3 * R3 * R4)
       + m * (C1 * C2 * C3 * R3 * R3 * R4 + C1 * C2 * C3 * R1 * R3 * R3 - C1 * C2 * C3 * R1 * R3 * R4)
       + l * C1 * C2 * C3 * R1 * R2 * R4
       + C1 * C2 * C3 * R1 * R3 * R4;
}

}  // namespace

void ToneStack::prepare(double sample_rate) {
    fs_ = sample_rate > 1000.0 ? sample_rate : 48000.0;
    update();
    reset();
}

void ToneStack::set(float bass, float mid, float treble) {
    bass_ = bass;
    mid_ = mid;
    treble_ = treble;
    update();
}

void ToneStack::reset() {
    z1_ = z2_ = z3_ = 0.0;
}

void ToneStack::update() {
    double A0, A1, A2, A3, b1, b2, b3;
    analog_coeffs(bass_, mid_, treble_, A0, A1, A2, A3, b1, b2, b3);

    // Bilinear transform, c = 2 fs. Numerator has no constant term.
    const double c = 2.0 * fs_;
    const double c2 = c * c;
    const double c3 = c2 * c;

    const double nb0 = b1 * c + b2 * c2 + b3 * c3;
    const double nb1 = b1 * c - b2 * c2 - 3.0 * b3 * c3;
    const double nb2 = -b1 * c - b2 * c2 + 3.0 * b3 * c3;
    const double nb3 = -b1 * c + b2 * c2 - b3 * c3;
    const double na0 = A0 + A1 * c + A2 * c2 + A3 * c3;
    const double na1 = 3.0 * A0 + A1 * c - A2 * c2 - 3.0 * A3 * c3;
    const double na2 = 3.0 * A0 - A1 * c - A2 * c2 + 3.0 * A3 * c3;
    const double na3 = A0 - A1 * c + A2 * c2 - A3 * c3;

    const double inv = 1.0 / na0;
    b0_ = nb0 * inv;
    b1_ = nb1 * inv;
    b2_ = nb2 * inv;
    b3_ = nb3 * inv;
    a1_ = na1 * inv;
    a2_ = na2 * inv;
    a3_ = na3 * inv;
}

float ToneStack::process(float x) {
    const double in = static_cast<double>(x);
    const double y = b0_ * in + z1_;
    z1_ = b1_ * in - a1_ * y + z2_;
    z2_ = b2_ * in - a2_ * y + z3_;
    z3_ = b3_ * in - a3_ * y;
    if (!std::isfinite(y)) {
        reset();
        return 0.0f;
    }
    return static_cast<float>(y);
}

}  // namespace ls
