#pragma once
#include <random>

class RotorNoiseSimulator {
public:
    RotorNoiseSimulator();
    float getNextMicrophoneSample();

private:
    double time_sec;
    double dt;
    float phases[4][3];
    
    std::mt19937 gen;
    std::normal_distribution<float> background_noise;
};
