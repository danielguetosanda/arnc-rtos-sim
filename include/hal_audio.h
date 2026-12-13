#pragma once
#include "config.h"
#include <cstdint>

// Simulated bidirectional ESC telemetry frame (e.g., DShot / DroneCAN)
struct EscTelemetryFrame {
    float rotor_rpm[NUM_ROTORS];
    float bpf_hz[NUM_ROTORS]; // Blade Passing Frequency
};

class IAudioHardware {
public:
    virtual ~IAudioHardware() = default;
    virtual bool start() = 0;
    virtual void stop() = 0;
    virtual uint32_t overruns() const = 0; // Blocks the DSP was too late for
    virtual bool waitForNextDmaBlock(const int32_t*& rx_interleaved,
                                     int32_t*& tx_interleaved,
                                     EscTelemetryFrame& esc_data) = 0;
};
