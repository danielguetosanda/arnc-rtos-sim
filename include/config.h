#pragma once
#include <cstdint>

constexpr uint32_t SAMPLE_RATE       = 16000;
constexpr uint32_t NUM_ROTORS        = 4;
constexpr uint32_t NUM_RX_CHANNELS   = 10;
constexpr uint32_t NUM_TX_CHANNELS   = 4;
constexpr uint32_t BLOCK_SIZE        = 32;

constexpr uint32_t DMA_RX_HALF_WORDS = BLOCK_SIZE * NUM_RX_CHANNELS;
constexpr uint32_t DMA_RX_TOTAL_WORDS= DMA_RX_HALF_WORDS * 2;
constexpr uint32_t DMA_TX_HALF_WORDS = BLOCK_SIZE * NUM_TX_CHANNELS;
constexpr uint32_t DMA_TX_TOTAL_WORDS= DMA_TX_HALF_WORDS * 2;

constexpr int32_t  ADC_MAX_VAL       = 8388607;
constexpr float    INT24_TO_FLOAT    = 1.0f / 8388608.0f;
constexpr float    FLOAT_TO_INT24    = 8388607.0f;

constexpr float SPEED_OF_SOUND       = 343.0f;
constexpr float ROTOR_FREQS[4]       = {195.0f, 200.0f, 203.0f, 208.0f};
constexpr float ROTOR_POS[4][3]      = {
    { 0.25f,  0.25f, 0.0f},
    { 0.25f, -0.25f, 0.0f},
    {-0.25f,  0.25f, 0.0f},
    {-0.25f, -0.25f, 0.0f}
};

// 2 * BLOCK_SIZE (64 mostras de ciclo Ping-Pong) + retardo acústico -> 80 taps
constexpr uint32_t FILTER_LEN        = 64;
constexpr uint32_t SEC_PATH_LEN      = 80;
constexpr float    LMS_STEP_SIZE     = 0.005f;
constexpr uint32_t ANC_ENABLE_BLOCK  = 1000;

constexpr const char* TELEMETRY_IP   = "127.0.0.1";
constexpr uint16_t TELEMETRY_PORT    = 5005;
constexpr uint32_t TELEMETRY_STRIDE  = 5;
