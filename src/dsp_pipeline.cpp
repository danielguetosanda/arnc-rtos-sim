#include "dsp_pipeline.h"
#include <cmath>
#include <algorithm>
#include <cstring>

DspPipeline::DspPipeline() : telem_ring_pos(0) {
    std::memset(ch_buffers, 0, sizeof(ch_buffers));
    std::memset(dc_x_prev, 0, sizeof(dc_x_prev));
    std::memset(dc_y_prev, 0, sizeof(dc_y_prev));
    std::memset(w_weights, 0, sizeof(w_weights));
    std::memset(ref_history, 0, sizeof(ref_history));
    std::memset(out_history, 0, sizeof(out_history));
    std::memset(sec_path_err, 0, sizeof(sec_path_err));
    std::memset(sec_path_ref, 0, sizeof(sec_path_ref));
    std::memset(telem_ring_below, 0, sizeof(telem_ring_below));
    std::memset(telem_ring_plane, 0, sizeof(telem_ring_plane));

    constexpr float spk_xy[4][2] = {{0.25f, 0.25f}, {0.25f, -0.25f}, {-0.25f, 0.25f}, {-0.25f, -0.25f}};
    // Retardo total de ida e volta do buffer Ping-Pong DMA: 2 * BLOCK_SIZE = 64 mostras
    constexpr uint32_t DMA_ROUNDTRIP_DELAY = 2 * BLOCK_SIZE;

    for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            float dx = spk_xy[m][0] - spk_xy[k][0];
            float dy = spk_xy[m][1] - spk_xy[k][1];

            // 1. Camiño Altofalante k -> Mic Erro m
            float dz_err = -0.14f - (-0.06f);
            float dist_err = std::sqrt(dx*dx + dy*dy + dz_err*dz_err);
            uint32_t d_err = DMA_ROUNDTRIP_DELAY + static_cast<uint32_t>((dist_err / SPEED_OF_SOUND) * SAMPLE_RATE);
            if (d_err < SEC_PATH_LEN) {
                sec_path_err[m][k][d_err] = 0.04f / dist_err;
            }

            // 2. Camiño Altofalante k -> Mic Ref m (Feedback)
            float dz_ref = -0.04f - (-0.06f);
            float dist_ref = std::max(0.04f, std::sqrt(dx*dx + dy*dy + dz_ref*dz_ref));
            uint32_t d_ref = DMA_ROUNDTRIP_DELAY + static_cast<uint32_t>((dist_ref / SPEED_OF_SOUND) * SAMPLE_RATE);
            if (d_ref < SEC_PATH_LEN) {
                sec_path_ref[m][k][d_ref] = 0.04f / dist_ref;
            }
        }
    }
}

bool DspPipeline::processBlock(uint32_t block_id, const int32_t* rx_interleaved, int32_t* tx_interleaved, TelemetryPacket& out_pkt) {
    constexpr float DC_ALPHA = 0.995f;
    float sum_sq[NUM_RX_CHANNELS] = {0.0f};
    bool anc_on = (block_id >= ANC_ENABLE_BLOCK);

    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        for (uint32_t ch = 0; ch < NUM_RX_CHANNELS; ++ch) {
            int32_t raw = rx_interleaved[i * NUM_RX_CHANNELS + ch];
            float x = static_cast<float>(raw) * INT24_TO_FLOAT;

            float clean = x - dc_x_prev[ch] + DC_ALPHA * dc_y_prev[ch];
            dc_x_prev[ch] = x;
            dc_y_prev[ch] = clean;

            ch_buffers[ch][i] = clean;
            sum_sq[ch] += clean * clean;
        }
    }

    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        // 1. Neutralización de Feedback nos 4 micros de referencia
        for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
            float feedback_est = 0.0f;
            for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
                for (uint32_t s = 0; s < SEC_PATH_LEN; ++s) {
                    feedback_est += sec_path_ref[m][k][s] * out_history[k][s];
                }
            }
            float pure_ref = ch_buffers[m][i] - feedback_est;

            for (uint32_t l = FILTER_LEN + SEC_PATH_LEN - 1; l > 0; --l) {
                ref_history[m][l] = ref_history[m][l - 1];
            }
            ref_history[m][0] = pure_ref;
        }

        float y_out[NUM_ROTORS] = {0.0f};

        if (anc_on) {
            for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
                float ref_power = 1e-4f;
                for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                    ref_power += ref_history[k][l] * ref_history[k][l];
                }
                float mu_norm = LMS_STEP_SIZE / ref_power;

                for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                    float grad = 0.0f;
                    for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                        float err_m = ch_buffers[4 + m][i];
                        float x_filtered = 0.0f;
                        for (uint32_t s = 0; s < SEC_PATH_LEN; ++s) {
                            x_filtered += sec_path_err[m][k][s] * ref_history[k][l + s];
                        }
                        grad += err_m * x_filtered;
                    }
                    w_weights[k][l] = 0.99998f * w_weights[k][l] - mu_norm * grad;
                }

                for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                    y_out[k] += w_weights[k][l] * ref_history[k][l];
                }
            }
        }

        for (uint32_t k = 0; k < NUM_TX_CHANNELS; ++k) {
            float safe_y = std::clamp(y_out[k], -0.95f, 0.95f);
            for (uint32_t s = SEC_PATH_LEN - 1; s > 0; --s) {
                out_history[k][s] = out_history[k][s - 1];
            }
            out_history[k][0] = safe_y;
            tx_interleaved[i * NUM_TX_CHANNELS + k] = static_cast<int32_t>(safe_y * FLOAT_TO_INT24);
        }
    }

    std::memcpy(&telem_ring_below[telem_ring_pos], ch_buffers[8], BLOCK_SIZE * sizeof(float));
    std::memcpy(&telem_ring_plane[telem_ring_pos], ch_buffers[9], BLOCK_SIZE * sizeof(float));
    telem_ring_pos += BLOCK_SIZE;

    if (telem_ring_pos >= 160) {
        telem_ring_pos = 0;
        out_pkt.block_id = block_id;
        out_pkt.anc_active = anc_on ? 1 : 0;

        float ref_avg = 0.0f, err_avg = 0.0f;
        for (int r = 0; r < 4; ++r) {
            ref_avg += std::sqrt(sum_sq[r] / BLOCK_SIZE);
            err_avg += std::sqrt(sum_sq[4 + r] / BLOCK_SIZE);
        }
        out_pkt.rms_ref_avg   = ref_avg / 4.0f;
        out_pkt.rms_err_avg   = err_avg / 4.0f;
        out_pkt.rms_far_below = std::sqrt(sum_sq[8] / BLOCK_SIZE);
        out_pkt.rms_far_plane = std::sqrt(sum_sq[9] / BLOCK_SIZE);

        std::memcpy(out_pkt.continuous_below, telem_ring_below, sizeof(out_pkt.continuous_below));
        std::memcpy(out_pkt.continuous_plane, telem_ring_plane, sizeof(out_pkt.continuous_plane));
        return true;
    }
    return false;
}
