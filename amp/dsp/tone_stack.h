#pragma once

namespace ls {

// Passive 3-band tone stack, bilinear-transformed from the analog network.
// Yeh/Smith FMV stack with high-gain lead values: 250k / 1M / 25k pots,
// 470 pF / 22 nF / 22 nF, 56 k slope.
class ToneStack {
public:
    void prepare(double sample_rate);
    void set(float bass, float mid, float treble);  // 0..1
    void reset();
    float process(float x);

private:
    void update();

    double fs_ = 48000.0;
    float bass_ = 0.5f;
    float mid_ = 0.4f;
    float treble_ = 0.6f;
    // Direct-form II transposed, 3rd order.
    double b0_ = 1, b1_ = 0, b2_ = 0, b3_ = 0;
    double a1_ = 0, a2_ = 0, a3_ = 0;
    double z1_ = 0, z2_ = 0, z3_ = 0;
};

}  // namespace ls
