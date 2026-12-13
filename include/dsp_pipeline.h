#pragma once
#include "config.h"
#include "hal_audio.h"
#include "telemetry_tx.h"
#include <cstdint>
#include <random>

class DspPipeline {
public:
    // use_measured_path: false = trust the typed-in delay and gain (old behaviour)
    explicit DspPipeline(bool use_measured_path = true, bool online_id = false);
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

    // Measured secondary path: speaker k -> error mic m
    bool use_measured;
    bool online;
    float probe_ring[NUM_ROTORS][HIST_BUF_SIZE]; // Test noise sent to each speaker
    float tone_w[NUM_ROTORS][NUM_ROTORS][SEC_PATH_LEN]; // Predicts rotor tones at each mic
    void updatePathOnline(uint32_t i, float* y_out);
    float s_hat[NUM_ROTORS][NUM_ROTORS][SEC_PATH_LEN];  // [m][k]
    float id_ring[HIST_BUF_SIZE];                       // Recent test noise samples
    uint32_t id_head;
    std::mt19937 id_gen;
    // Reference filtered through each measured path (the "x" in FxLMS)
    float fx_ring[NUM_ROTORS][NUM_ROTORS][HIST_BUF_SIZE];

    void identifySample(uint32_t speaker, uint32_t i, int32_t* tx_interleaved);

    float telem_ring_below[160];
    float telem_ring_plane[160];
    uint32_t telem_ring_pos;
};
