#include "demo_guitar.h"

#include <cmath>
#include <cstdlib>

namespace ls {

void DemoGuitar::prepare(double sample_rate) {
    fs_ = sample_rate > 1000.0 ? sample_rate : 48000.0;
    reset();
}

void DemoGuitar::reset() {
    for (float& s : delay_) s = 0;
    delay_i_ = 0;
    lp_ = 0;
    amp_ = 0;
    sample_ = 0;
    event_ = 0;
    next_event_ = 0;
}

void DemoGuitar::startRiff() {
    reset();
    playing_ = true;
}

void DemoGuitar::stop() {
    playing_ = false;
}

void DemoGuitar::pluck(float hz, float decay, float amp) {
    delay_n_ = static_cast<int>(fs_ / hz);
    if (delay_n_ < 2) delay_n_ = 2;
    if (delay_n_ > 2047) delay_n_ = 2047;
    for (int i = 0; i < delay_n_; ++i) {
        delay_[i] = amp * (2.0f * static_cast<float>(std::rand()) / static_cast<float>(RAND_MAX) - 1.0f);
    }
    delay_i_ = 0;
    decay_ = decay;
    amp_ = amp;
}

float DemoGuitar::process() {
    if (!playing_) return 0.0f;

    // Drop-C style chug riff, then a short lead phrase. Times in samples at any rate.
    const int step = static_cast<int>(fs_ * 0.18);
    if (sample_ >= next_event_) {
        static const float notes[] = {
            65.41f, 65.41f, 65.41f, 77.78f, 65.41f, 65.41f, 87.31f, 82.41f,
            65.41f, 65.41f, 98.00f, 87.31f, 77.78f, 65.41f, 0, 0,
            196.00f, 233.08f, 261.63f, 311.13f, 349.23f, 311.13f, 261.63f, 196.00f
        };
        const int nnotes = static_cast<int>(sizeof(notes) / sizeof(notes[0]));
        if (event_ >= nnotes) {
            event_ = 0;
        }
        const float hz = notes[event_];
        if (hz > 1.0f) {
            const bool lead = event_ >= 16;
            pluck(hz, lead ? 0.9975f : 0.985f, lead ? 0.22f : 0.35f);
        }
        ++event_;
        next_event_ = sample_ + (event_ > 16 ? static_cast<int>(fs_ * 0.22) : step);
        if (event_ >= nnotes) {
            // loop
        }
    }

    const int i0 = delay_i_;
    const int i1 = (delay_i_ + 1) % delay_n_;
    const float x = delay_[i0];
    lp_ = 0.5f * (delay_[i0] + delay_[i1]);
    delay_[i0] = lp_ * decay_;
    delay_i_ = i1;
    ++sample_;
    return x * 0.9f;
}

}  // namespace ls
