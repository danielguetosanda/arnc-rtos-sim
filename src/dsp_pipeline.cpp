#include "dsp_pipeline.h"
#include <cmath>
#include <algorithm>

DspPipeline::DspPipeline()
    : dc_x_prev_ref(0.0f), dc_y_prev_ref(0.0f),
      dc_x_prev_err(0.0f), dc_y_prev_err(0.0f) {
    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        ref_float[i] = 0.0f;
        err_float[i] = 0.0f;
        antinoise_out[i] = 0.0f;
    }
}

BlockTelemetry DspPipeline::processBlock(const int32_t* rx_interleaved, int32_t* tx_interleaved) {
    BlockTelemetry stats{0.0f, 0.0f, false};
    constexpr float DC_ALPHA = 0.995f;

    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        int32_t raw_ref = rx_interleaved[i * NUM_CHANNELS];
        int32_t raw_err = rx_interleaved[i * NUM_CHANNELS + 1];

        if (std::abs(raw_ref) >= ADC_MAX_VAL - 10 || std::abs(raw_err) >= ADC_MAX_VAL - 10) {
            stats.adc_clipped = true;
        }

        float x_ref = static_cast<float>(raw_ref) * INT24_TO_FLOAT;
        float x_err = static_cast<float>(raw_err) * INT24_TO_FLOAT;

        float clean_ref = x_ref - dc_x_prev_ref + DC_ALPHA * dc_y_prev_ref;
        dc_x_prev_ref = x_ref;
        dc_y_prev_ref = clean_ref;

        float clean_err = x_err - dc_x_prev_err + DC_ALPHA * dc_y_prev_err;
        dc_x_prev_err = x_err;
        dc_y_prev_err = clean_err;

        ref_float[i] = clean_ref;
        err_float[i] = clean_err;

        stats.ref_rms += clean_ref * clean_ref;
        stats.err_rms += clean_err * clean_err;
    }

    stats.ref_rms = std::sqrt(stats.ref_rms / BLOCK_SIZE);
    stats.err_rms = std::sqrt(stats.err_rms / BLOCK_SIZE);

    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        antinoise_out[i] = 0.0f;
    }

    for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
        float safe_out = std::clamp(antinoise_out[i], -0.95f, 0.95f);
        int32_t dac_word = static_cast<int32_t>(safe_out * FLOAT_TO_INT24);

        tx_interleaved[i * NUM_CHANNELS]     = dac_word;
        tx_interleaved[i * NUM_CHANNELS + 1] = 0;
    }

    return stats;
}
