#pragma once
#include <cstdint>

// Configuración de Audio I2S Estéreo (Canal 0 = Referencia, Canal 1 = Erro)
constexpr uint32_t SAMPLE_RATE      = 16000;
constexpr uint32_t NUM_CHANNELS     = 2;
constexpr uint32_t BLOCK_SIZE       = 32; // Mostras por canal (2 ms de latencia)

// Tamaño dun medio-buffer DMA en palabras de 32 bits (32 mostras * 2 canais = 64 ints)
constexpr uint32_t DMA_HALF_WORDS   = BLOCK_SIZE * NUM_CHANNELS;
// Buffer Ping-Pong completo (128 palabras)
constexpr uint32_t DMA_TOTAL_WORDS  = DMA_HALF_WORDS * 2;

// Resolución real do ADC/DAC I2S (24 bits con signo: -8388608 a +8388607)
constexpr int32_t  ADC_MAX_VAL      = 8388607;
constexpr float    INT24_TO_FLOAT   = 1.0f / 8388608.0f;
constexpr float    FLOAT_TO_INT24   = 8388607.0f;

// Frecuencias fundamentais dos 4 rotores (sinal físico ideal para debug)
constexpr float ROTOR_FREQS[4] = {195.0f, 200.0f, 203.0f, 208.0f};
