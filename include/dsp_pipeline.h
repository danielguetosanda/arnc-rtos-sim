#pragma once
#include "config.h"
#include "hal_audio.h"
#include "telemetry_tx.h"
#include <cstdint>

class DspPipeline {
public:
    DspPipeline();
    bool processBlock(uint32_t block_id,
                      const int32_t* rx_interleaved,
                      int32_t* tx_interleaved,
                      const EscTelemetryFrame& esc_data,
                      TelemetryPacket& out_pkt);

private:
    float ch_buffers[NUM_RX_CHANNELS][BLOCK_SIZE];
    float dc_x_prev[NUM_RX_CHANNELS];
    float dc_y_prev[NUM_RX_CHANNELS];

    // Xerador de referencia sintético enganchado ás RPM do ESC (Order Tracking)
    double synth_phases[NUM_ROTORS][3];

    // Buffer circular O(1) sen desprazamentos de memoria (potencia de 2 con máscara)
    float ref_ring[NUM_ROTORS][HIST_BUF_SIZE];
    uint32_t ring_head;

    // Pesos dos 4 filtros adaptativos W_k
    float w_weights[NUM_ROTORS][FILTER_LEN];

    // Modelo do camiño secundario S_{m,k}: gardamos o retardo exacto (en mostras) e ganancia
    // para evitar multiplicar por ceros no bucle crítico (Optimización Cortex-M7)
    uint32_t sec_delay_samples[NUM_ROTORS][NUM_ROTORS];
    float    sec_gain[NUM_ROTORS][NUM_ROTORS];

    float telem_ring_below[160];
    float telem_ring_plane[160];
    uint32_t telem_ring_pos;
};
