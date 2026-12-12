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

    // Harmonic reference generator locked to ESC RPM telemetry (order tracking)
    double synth_phases[NUM_ROTORS][3];

    // Circular history buffer using power-of-2 bitmask indexing
    float ref_ring[NUM_ROTORS][HIST_BUF_SIZE];
    uint32_t ring_head;

    // Adaptive FIR filter weights W_k
    float w_weights[NUM_ROTORS][FILTER_LEN];

    // Simplified secondary path model S_{m,k}: pure acoustic + DMA delay and scalar gain
    uint32_t sec_delay_samples[NUM_ROTORS][NUM_ROTORS];
    float    sec_gain[NUM_ROTORS][NUM_ROTORS];

    float telem_ring_below[160];
    float telem_ring_plane[160];
    uint32_t telem_ring_pos;
};
