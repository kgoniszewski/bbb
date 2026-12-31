#pragma once

namespace ls {

// Cheap DI guitar: Karplus-Strong plus a palm-mute envelope. Used by the
// standalone app and the offline renderer so the amp can be heard without
// an interface.
class DemoGuitar {
public:
    void prepare(double sample_rate);
    void reset();
    void startRiff();
    void stop();
    bool playing() const { return playing_; }
    float process();

private:
    void pluck(float hz, float decay, float amp);

    double fs_ = 48000.0;
    bool playing_ = false;
    int sample_ = 0;
    int next_event_ = 0;
    int event_ = 0;
    float delay_[2048]{};
    int delay_n_ = 100;
    int delay_i_ = 0;
    float lp_ = 0;
    float amp_ = 0;
    float decay_ = 0.996f;
};

}  // namespace ls
