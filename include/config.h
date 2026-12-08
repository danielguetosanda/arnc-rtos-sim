#pragma once
#include <cstdint>

constexpr uint32_t SAMPLE_RATE       = 16000;
constexpr uint32_t NUM_ROTORS        = 4;
// Rx: Agora só necesitamos os 4 Mics de Erro locais + 2 Mics a 3m (6 canais TDM!)
// A referencia xa non vén de micros, senón da telemetría dixital dos ESC (DShot/RPM)!
constexpr uint32_t NUM_RX_CHANNELS   = 6;
constexpr uint32_t NUM_TX_CHANNELS   = 4;
constexpr uint32_t BLOCK_SIZE        = 32; // 2 ms buffering (< 5 ms budget)

constexpr uint32_t DMA_RX_HALF_WORDS = BLOCK_SIZE * NUM_RX_CHANNELS;
constexpr uint32_t DMA_RX_TOTAL_WORDS= DMA_RX_HALF_WORDS * 2;
constexpr uint32_t DMA_TX_HALF_WORDS = BLOCK_SIZE * NUM_TX_CHANNELS;
constexpr uint32_t DMA_TX_TOTAL_WORDS= DMA_TX_HALF_WORDS * 2;

constexpr int32_t  ADC_MAX_VAL       = 8388607;
constexpr float    INT24_TO_FLOAT    = 1.0f / 8388608.0f;
constexpr float    FLOAT_TO_INT24    = 8388607.0f;

constexpr float SPEED_OF_SOUND       = 343.0f;
// Frecuencias base dos 4 rotores (Hz) -> 195 Hz = 5850 RPM (2 pas)
constexpr float ROTOR_BASE_FREQS[4]  = {195.0f, 200.0f, 203.0f, 208.0f};
constexpr float ROTOR_POS[4][3]      = {
    { 0.25f,  0.25f, 0.0f},
    { 0.25f, -0.25f, 0.0f},
    {-0.25f,  0.25f, 0.0f},
    {-0.25f, -0.25f, 0.0f}
};

// Configuración Block-MEFxLMS optimizada para MCU (Cortex-M7 / DSP)
constexpr uint32_t FILTER_LEN        = 128; // Máis resolución espectral grazas ao Block-LMS!
constexpr uint32_t SEC_PATH_LEN      = 80;
constexpr uint32_t HIST_BUF_SIZE     = 256; // Potencia de 2 para índice circular O(1) con máscara!
constexpr uint32_t HIST_BUF_MASK     = HIST_BUF_SIZE - 1;

constexpr float    BLOCK_LMS_STEP    = 0.08f; // Paso de aprendizaxe por bloque de 32 mostras
constexpr uint32_t ANC_ENABLE_BLOCK  = 1000;  // t = 2.0s: Acende ANC
constexpr uint32_t RPM_RAMP_BLOCK    = 2000;  // t = 4.0s: Manobra dinámica (+15 Hz en todos os motores)

constexpr const char* TELEMETRY_IP   = "127.0.0.1";
constexpr uint16_t TELEMETRY_PORT    = 5005;
