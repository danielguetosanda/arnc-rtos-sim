#include "rotor_sim.h"
#include "config.h"
#include <cmath>

constexpr double PI = 3.14159265358979323846;

RotorNoiseSimulator::RotorNoiseSimulator() 
    : time_sec(0.0), dt(1.0 / SAMPLE_RATE), gen(42), background_noise(0.0f, 0.15f) {
    std::uniform_real_distribution<float> phase_dist(0.0f, 2.0f * PI);
    for (int r = 0; r < 4; ++r) {
        for (int h = 0; h < 3; ++h) {
            phases[r][h] = phase_dist(gen);
        }
    }
}

float RotorNoiseSimulator::getNextMicrophoneSample() {
    float signal = 0.0f;
    const float harmonic_amps[3] = {1.0f, 0.5f, 0.25f};

    for (int r = 0; r < 4; ++r) {
        for (int h = 0; h < 3; ++h) {
            float freq = ROTOR_FREQS[r] * (h + 1);
            signal += harmonic_amps[h] * std::sin(2.0 * PI * freq * time_sec + phases[r][h]);
        }
    }

    signal += background_noise(gen);
    float mic_reading = 0.7f * signal;

    time_sec += dt;
    return mic_reading;
}
