#pragma once
#include "config.h"
#include <cstdint>

struct BlockTelemetry {
    float ref_rms;
    float err_rms;
    bool adc_clipped;
};

class DspPipeline {
public:
    DspPipeline();
    BlockTelemetry processBlock(const int32_t* rx_interleaved, int32_t* tx_interleaved);

    const float* getCleanRefBuffer() const { return ref_float; }
    const float* getCleanErrBuffer() const { return err_float; }

private:
    float ref_float[BLOCK_SIZE];
    float err_float[BLOCK_SIZE];
    float antinoise_out[BLOCK_SIZE];

    float dc_x_prev_ref, dc_y_prev_ref;
    float dc_x_prev_err, dc_y_prev_err;
};
