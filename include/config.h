#pragma once
#include <cstdint>

constexpr uint32_t SAMPLE_RATE       = 16000;
constexpr uint32_t NUM_ROTORS        = 4;
// Rx: 4 local error microphones + 2 far-field monitor microphones at 3 m (6 TDM channels)
// Reference signals are synthesized from ESC RPM telemetry rather than reference microphones
constexpr uint32_t NUM_RX_CHANNELS   = 6;
constexpr uint32_t NUM_TX_CHANNELS   = 4;
constexpr uint32_t BLOCK_SIZE        = 32; // 2 ms block period (< 5 ms latency target)

constexpr uint32_t DMA_RX_HALF_WORDS = BLOCK_SIZE * NUM_RX_CHANNELS;
constexpr uint32_t DMA_RX_TOTAL_WORDS= DMA_RX_HALF_WORDS * 2;
constexpr uint32_t DMA_TX_HALF_WORDS = BLOCK_SIZE * NUM_TX_CHANNELS;
constexpr uint32_t DMA_TX_TOTAL_WORDS= DMA_TX_HALF_WORDS * 2;

constexpr float    INT24_TO_FLOAT    = 1.0f / 8388608.0f;
constexpr float    FLOAT_TO_INT24    = 8388607.0f;

constexpr float SPEED_OF_SOUND       = 343.0f;
// Base Blade Passing Frequencies (Hz) for 4 rotors -> 195 Hz = 5850 RPM (2-blade props)
constexpr float ROTOR_BASE_FREQS[4]  = {195.0f, 200.0f, 203.0f, 208.0f};
constexpr float ROTOR_POS[4][3]      = {
    { 0.25f,  0.25f, 0.0f},
    { 0.25f, -0.25f, 0.0f},
    {-0.25f,  0.25f, 0.0f},
    {-0.25f, -0.25f, 0.0f}
};

// Block-MEFxLMS parameters
constexpr uint32_t FILTER_LEN        = 128;
constexpr uint32_t HIST_BUF_SIZE     = 256; // Power of 2 for bitmask circular indexing
constexpr uint32_t HIST_BUF_MASK     = HIST_BUF_SIZE - 1;

constexpr float    BLOCK_LMS_STEP    = 0.08f; // Step size per 32-sample block
constexpr uint32_t ANC_ENABLE_BLOCK  = 1000;  // t = 2.0 s: Enable ANC
constexpr uint32_t RPM_RAMP_BLOCK    = 2000;  // t = 4.0 s: Dynamic maneuver (+15 Hz across all rotors)

constexpr const char* TELEMETRY_IP   = "127.0.0.1";
constexpr uint16_t TELEMETRY_PORT    = 5005;
