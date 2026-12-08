#pragma once
#include "config.h"
#include <cstdint>

// Estrutura que simula o paquete de telemetría bidireccional DShot / DroneCAN dos 4 ESC
struct EscTelemetryFrame {
    float rotor_rpm[NUM_ROTORS];
    float bpf_hz[NUM_ROTORS]; // Blade Passing Frequency calculada polo ESC
};

class IAudioHardware {
public:
    virtual ~IAudioHardware() = default;
    virtual bool start() = 0;
    virtual void stop() = 0;
    virtual bool waitForNextDmaBlock(const int32_t*& rx_interleaved,
                                     int32_t*& tx_interleaved,
                                     EscTelemetryFrame& esc_data) = 0;
};
