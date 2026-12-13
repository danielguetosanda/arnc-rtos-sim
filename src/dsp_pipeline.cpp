#include "dsp_pipeline.h"
#include <cmath>
#include <algorithm>
#include <cstring>

constexpr double PI = 3.14159265358979323846;

DspPipeline::DspPipeline(bool use_measured_path, bool online_id)
    : ring_head(0), use_measured(use_measured_path), online(online_id), id_head(0), id_gen(7), telem_ring_pos(0) {
    std::memset(probe_ring, 0, sizeof(probe_ring));
    std::memset(tone_w, 0, sizeof(tone_w));
    std::memset(s_hat, 0, sizeof(s_hat));
    std::memset(id_ring, 0, sizeof(id_ring));
    std::memset(fx_ring, 0, sizeof(fx_ring));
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

// One sample of identification: play noise on one speaker and let an LMS filter
// learn how that noise arrives at each error mic.
void DspPipeline::identifySample(uint32_t speaker, uint32_t i, int32_t* tx_interleaved) {
    std::uniform_real_distribution<float> noise(-ID_NOISE_LEVEL, ID_NOISE_LEVEL);

    // 1. New noise sample: remember it and send it to the chosen speaker only
    id_head = (id_head - 1) & HIST_BUF_MASK;
    id_ring[id_head] = noise(id_gen);
    for (uint32_t k = 0; k < NUM_TX_CHANNELS; ++k) {
        float v = (k == speaker) ? id_ring[id_head] : 0.0f;
        tx_interleaved[i * NUM_TX_CHANNELS + k] = static_cast<int32_t>(v * FLOAT_TO_INT24);
    }

    float power = 1e-4f;
    for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
        float v = id_ring[(id_head + l) & HIST_BUF_MASK];
        power += v * v;
    }

    for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
        float* s = s_hat[m][speaker];
        // 2. What does our model predict that mic m hears?
        float predicted = 0.0f;
        for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
            predicted += s[l] * id_ring[(id_head + l) & HIST_BUF_MASK];
        }
        // 3. Correct the model in proportion to how wrong it was
        float step = ID_LMS_STEP * (ch_buffers[m][i] - predicted) / power;
        for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
            s[l] += step * id_ring[(id_head + l) & HIST_BUF_MASK];
        }
    }
}

// Online identification: add a different quiet noise to every speaker and keep
// correcting s_hat. Rotor noise is unrelated to these probes, so on average it
// does not bias the estimate, but it is loud, so the learning must be slow.
void DspPipeline::updatePathOnline(uint32_t i, float* y_out) {
    std::uniform_real_distribution<float> noise(-ONLINE_NOISE_LEVEL, ONLINE_NOISE_LEVEL);

    float power = 1e-4f;
    for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
        probe_ring[k][ring_head] = noise(id_gen);
        y_out[k] += probe_ring[k][ring_head];
        for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
            float v = probe_ring[k][(ring_head + l) & HIST_BUF_MASK];
            power += v * v;
        }
    }

    for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
        float predicted = 0.0f;
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
                predicted += s_hat[m][k][l] * probe_ring[k][(ring_head + l) & HIST_BUF_MASK];
            }
        }
        // Also predict the rotor tones from the references and remove them, so
        // they disturb the path estimate much less
        float tones = 0.0f, ref_power = 1e-4f;
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
                float x = ref_ring[k][(ring_head + l) & HIST_BUF_MASK];
                tones += tone_w[m][k][l] * x;
                ref_power += x * x;
            }
        }
        float residual = ch_buffers[m][i] - predicted - tones;
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
                tone_w[m][k][l] += TONE_LMS_STEP * residual / ref_power * ref_ring[k][(ring_head + l) & HIST_BUF_MASK];
            }
        }
        float step = ONLINE_LMS_STEP * residual / power;
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
                s_hat[m][k][l] += step * probe_ring[k][(ring_head + l) & HIST_BUF_MASK];
            }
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

    // 1. De-interleave 24-bit TDM samples + DC-blocking high-pass filter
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

    // Gradient accumulators for Block-MEFxLMS (weights updated once per block)
    float grad_accum[NUM_ROTORS][FILTER_LEN] = {{0.0f}};
    float ref_power_accum[NUM_ROTORS] = {1e-4f, 1e-4f, 1e-4f, 1e-4f};

    // Identification phase (first 4 s): no noise cancelling yet
    const bool identifying = block_id < ID_BLOCKS;

    // 2. Sample loop with circular buffer and harmonic reference synthesis
    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        ring_head = (ring_head - 1) & HIST_BUF_MASK;

        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            // Synthesize multi-harmonic reference locked to ESC BPF telemetry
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

        if (identifying) {
            identifySample(block_id / ID_BLOCKS_PER_SPK, i, tx_interleaved);
            continue;
        }

        // Filtered reference: what each reference would sound like at each mic
        if (use_measured) {
            for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
                    float f = 0.0f;
                    for (uint32_t l = 0; l < SEC_PATH_LEN; ++l) {
                        f += s_hat[m][k][l] * ref_ring[k][(ring_head + l) & HIST_BUF_MASK];
                    }
                    fx_ring[m][k][ring_head] = f;
                }
            }
        }

        float y_out[NUM_ROTORS] = {0.0f};

        if (anc_on) {
            for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
                // A. FIR filtering over circular reference buffer
                float acc = 0.0f;
                for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                    acc += w_weights[k][l] * ref_ring[k][(ring_head + l) & HIST_BUF_MASK];
                }
                y_out[k] = acc;

                // B. FxLMS gradient accumulation using simplified pure-delay secondary path
                for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                    if (use_measured) {
                        float e = ch_buffers[m][i];
                        for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                            grad_accum[k][l] += e * fx_ring[m][k][(ring_head + l) & HIST_BUF_MASK];
                        }
                        continue;
                    }
                    // Old method: assumed delay and gain
                    float err_weighted = ch_buffers[m][i] * sec_gain[m][k];
                    uint32_t delay_base = ring_head + sec_delay_samples[m][k];

                    for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                        grad_accum[k][l] += err_weighted * ref_ring[k][(delay_base + l) & HIST_BUF_MASK];
                    }
                }
            }
        }

        if (online) updatePathOnline(i, y_out);

        // 3. Interleave anti-noise output into Tx DMA buffer
        for (uint32_t k = 0; k < NUM_TX_CHANNELS; ++k) {
            float safe_y = std::clamp(y_out[k], -0.95f, 0.95f);
            tx_interleaved[i * NUM_TX_CHANNELS + k] = static_cast<int32_t>(safe_y * FLOAT_TO_INT24);
        }
    }

    // 4. Block-NLMS weight update (once per 32-sample block)
    if (anc_on) {
        for (uint32_t k = 0; k < NUM_ROTORS; ++k) {
            float mu_block = BLOCK_LMS_STEP / (ref_power_accum[k] * FILTER_LEN);
            for (uint32_t l = 0; l < FILTER_LEN; ++l) {
                w_weights[k][l] = 0.9995f * w_weights[k][l] - mu_block * grad_accum[k][l];
            }
        }
    }

    // 5. Buffer far-field monitor channels for telemetry packet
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
        out_pkt.rms_ref_avg   = esc_data.bpf_hz[0];
        out_pkt.rms_err_avg   = err_avg / 4.0f;
        out_pkt.rms_far_below = std::sqrt(sum_sq[4] / BLOCK_SIZE);
        out_pkt.rms_far_plane = std::sqrt(sum_sq[5] / BLOCK_SIZE);

        std::memcpy(out_pkt.continuous_below, telem_ring_below, sizeof(out_pkt.continuous_below));
        std::memcpy(out_pkt.continuous_plane, telem_ring_plane, sizeof(out_pkt.continuous_plane));
        return true;
    }
    return false;
}
