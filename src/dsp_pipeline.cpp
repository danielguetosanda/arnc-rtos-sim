#include "dsp_pipeline.h"
#include <cmath>
#include <algorithm>
#include <cstring>

constexpr double PI = 3.14159265358979323846;

DspPipeline::DspPipeline() : ring_head(0), telem_ring_pos(0) {
    std::memset(ch_buffers, 0, sizeof(ch_buffers));
    std::memset(dc_x_prev, 0, sizeof(dc_x_prev));
    std::memset(dc_y_prev, 0, sizeof(dc_y_prev));
    std::memset(synth_phases, 0, sizeof(synth_phases));
    std::memset(ref_ring, 0, sizeof(ref_ring));
    std::memset(w_weights, 0, sizeof(w_weights));
    std::memset(telem_ring_below, 0, sizeof(telem_ring_below));
    std::memset(telem_ring_plane, 0, sizeof(telem_ring_plane));

    constexpr float spk_xy[4][2] = {{0.25f, 0.25f}, {0.25f, -0.25f}, {-0.25f, 0.25f}, {-0.25f, -0.25f}};
    constexpr uint32_t DMA_ROUNDTRIP_DELAY = 2 * BLOCK_SIZE;

    for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            float dx = spk_xy[m][0] - spk_xy[k][0];
            float dy = spk_xy[m][1] - spk_xy[k][1];
            float dz = -0.14f - (-0.06f);
            float dist = std::sqrt(dx*dx + dy*dy + dz*dz);

            sec_delay_samples[m][k] = DMA_ROUNDTRIP_DELAY + static_cast<uint32_t>((dist / SPEED_OF_SOUND) * SAMPLE_RATE);
            sec_gain[m][k] = 0.04f / dist;
        }
    }
}

bool DspPipeline::processBlock(uint32_t block_id,
                               const int32_t* rx_interleaved,
                               int32_t* tx_interleaved,
                               const EscTelemetryFrame& esc_data,
                               TelemetryPacket& out_pkt) {
    constexpr float DC_ALPHA = 0.995f;
    constexpr double dt = 1.0 / SAMPLE_RATE;
    float sum_sq[NUM_RX_CHANNELS] = {0.0f};
    bool anc_on = (block_id >= ANC_ENABLE_BLOCK);

    // 1. Desempaquetado TDM 24-bit + Filtro DC-Blocker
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

    // Acumulador de gradientes para Block-MEFxLMS (actualizamos pesos 1 vez por bloque!)
    float grad_accum[NUM_ROTORS][FILTER_LEN] = {{0.0f}};
    float ref_power_accum[NUM_ROTORS] = {1e-4f, 1e-4f, 1e-4f, 1e-4f};

    // 2. Bucle rápido de mostra con Buffer Circular O(1) e Xerador Harmónico ESC (Order Tracking)
    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        // Avanzamos o punteiro circular en O(1) sen desprazar memoria en RAM!
        ring_head = (ring_head - 1) & HIST_BUF_MASK;

        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            // Sintetizamos o sinal de referencia multiharmónico enganchado á telemetría RPM do ESC
            float synth_ref = 0.0f;
            const float harm_weights[3] = {1.0f, 0.5f, 0.25f};
            for (int h = 0; h < 3; ++h) {
                double f_harm = esc_data.bpf_hz[k] * (h + 1);
                synth_phases[k][h] += 2.0 * PI * f_harm * dt;
                if (synth_phases[k][h] > 2.0 * PI) synth_phases[k][h] -= 2.0 * PI;
                synth_ref += harm_weights[h] * static_cast<float>(std::sin(synth_phases[k][h]));
            }

            ref_ring[k][ring_head] = synth_ref;
            ref_power_accum[k] += synth_ref * synth_ref;
        }

        float y_out[NUM_ROTORS] = {0.0f};

        if (anc_on) {
            for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
                // A. Filtrado FIR (Produto escalar directo sobre o buffer circular)
                float acc = 0.0f;
                for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                    acc += w_weights[k][l] * ref_ring[k][(ring_head + l) & HIST_BUF_MASK];
                }
                y_out[k] = acc;

                // B. Acumulación do gradiente FxLMS (Indexando o retardo directo O(1) sen convolución de ceros!)
                for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                    float err_weighted = ch_buffers[m][i] * sec_gain[m][k];
                    uint32_t delay_base = ring_head + sec_delay_samples[m][k];

                    for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                        grad_accum[k][l] += err_weighted * ref_ring[k][(delay_base + l) & HIST_BUF_MASK];
                    }
                }
            }
        }

        // 3. Saída cara aos 4 altofalantes no buffer DMA Tx
        for (uint32_t k = 0; k < NUM_TX_CHANNELS; ++k) {
            float safe_y = std::clamp(y_out[k], -0.95f, 0.95f);
            tx_interleaved[i * NUM_TX_CHANNELS + k] = static_cast<int32_t>(safe_y * FLOAT_TO_INT24);
        }
    }

    // 4. Actualización dos pesos unha vez por bloque (Block-NLMS: aforra un 95% de CPU!)
    if (anc_on) {
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            float mu_block = BLOCK_LMS_STEP / (ref_power_accum[k] * FILTER_LEN);
            for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                w_weights[k][l] = 0.9995f * w_weights[k][l] - mu_block * grad_accum[k][l];
            }
        }
    }

    // 5. Telemetría continua para a Estación Base
    std::memcpy(&telem_ring_below[telem_ring_pos], ch_buffers[4], BLOCK_SIZE * sizeof(float));
    std::memcpy(&telem_ring_plane[telem_ring_pos], ch_buffers[5], BLOCK_SIZE * sizeof(float));
    telem_ring_pos += BLOCK_SIZE;

    if (telem_ring_pos >= 160) {
        telem_ring_pos = 0;
        out_pkt.block_id = block_id;
        out_pkt.anc_active = anc_on ? 1 : 0;

        float err_avg = 0.0f;
        for (int r = 0; r < 4; ++r) {
            err_avg += std::sqrt(sum_sq[r] / BLOCK_SIZE);
        }
        out_pkt.rms_ref_avg   = esc_data.bpf_hz[0]; // Enviamos a frecuencia BPF actual do ESC 1!
        out_pkt.rms_err_avg   = err_avg / 4.0f;
        out_pkt.rms_far_below = std::sqrt(sum_sq[4] / BLOCK_SIZE);
        out_pkt.rms_far_plane = std::sqrt(sum_sq[5] / BLOCK_SIZE);

        std::memcpy(out_pkt.continuous_below, telem_ring_below, sizeof(out_pkt.continuous_below));
        std::memcpy(out_pkt.continuous_plane, telem_ring_plane, sizeof(out_pkt.continuous_plane));
        return true;
    }
    return false;
}
