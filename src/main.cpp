#include <iostream>
#include <fstream>
#include <chrono>
#include "config.h"
#include "hal_audio_sim.h"
#include "dsp_pipeline.h"

void runRtosDspLoop(IAudioHardware& audio_hal) {
    DspPipeline dsp;
    std::ofstream log_file("i2s_capture.csv");
    log_file << "sample_idx,ref_mic,err_mic\n";

    uint64_t sample_counter = 0;
    uint32_t blocks_processed = 0;

    std::cout << "[RTOS DSP] Iniciando fluxo I2S Estereo 24-bit @ " << SAMPLE_RATE << " Hz...\n";

    const int32_t* rx_dma = nullptr;
    int32_t* tx_dma = nullptr;

    while (blocks_processed < 1000 && audio_hal.waitForNextDmaBlock(rx_dma, tx_dma)) {
        auto t_start = std::chrono::high_resolution_clock::now();

        BlockTelemetry stats = dsp.processBlock(rx_dma, tx_dma);

        auto t_end = std::chrono::high_resolution_clock::now();
        auto proc_us = std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count();

        const float* ref_buf = dsp.getCleanRefBuffer();
        const float* err_buf = dsp.getCleanErrBuffer();
        for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
            log_file << sample_counter++ << "," << ref_buf[i] << "," << err_buf[i] << "\n";
        }

        if (blocks_processed % 250 == 0) {
            std::cout << "[Bloque " << blocks_processed << "] "
                      << "RMS Ref: " << stats.ref_rms << " | "
                      << "RMS Err: " << stats.err_rms << " | "
                      << "Clip: " << (stats.adc_clipped ? "SI!" : "No") << " | "
                      << "CPU: " << proc_us << " us / 2000 us\n";
        }

        blocks_processed++;
    }

    log_file.close();
    std::cout << "[RTOS DSP] Captura rematada. Gardado en i2s_capture.csv\n";
}

int main() {
    SimulatedI2SHardware hardware;

    if (!hardware.start()) {
        std::cerr << "Erro ao iniciar o hardware I2S\n";
        return 1;
    }

    runRtosDspLoop(hardware);

    hardware.stop();
    return 0;
}
