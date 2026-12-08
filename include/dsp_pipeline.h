#pragma once
#include "config.h"
#include "telemetry_tx.h"
#include <cstdint>

class DspPipeline {
public:
    DspPipeline();
    bool processBlock(uint32_t block_id, const int32_t* rx_interleaved, int32_t* tx_interleaved, TelemetryPacket& out_pkt);

private:
    float ch_buffers[NUM_RX_CHANNELS][BLOCK_SIZE];
    float dc_x_prev[NUM_RX_CHANNELS];
    float dc_y_prev[NUM_RX_CHANNELS];

    float w_weights[NUM_ROTORS][FILTER_LEN];
    float ref_history[NUM_ROTORS][FILTER_LEN + SEC_PATH_LEN];
    float out_history[NUM_ROTORS][SEC_PATH_LEN]; // Historial de saídas para cancelar feedback!

    float sec_path_err[NUM_ROTORS][NUM_ROTORS][SEC_PATH_LEN]; // Altofalante -> Mic Erro
    float sec_path_ref[NUM_ROTORS][NUM_ROTORS][SEC_PATH_LEN]; // Altofalante -> Mic Ref (Feedback)

    float telem_ring_below[160];
    float telem_ring_plane[160];
    uint32_t telem_ring_pos;
};
