#include <iostream>
#include <chrono>
#include "config.h"
#include "rtos_utils.h"
#include "hal_audio_sim.h"
#include "dsp_pipeline.h"
#include "telemetry_tx.h"

void runRtosDspLoop(IAudioHardware& audio_hal) {
    configureRealTimeThread("RTOS_MIMO_DSP_Task", 99, 0);

    DspPipeline dsp;
    UdpTelemetrySender telemetry;
    TelemetryPacket pkt{};

    uint32_t blocks_processed = 0;
    const int32_t* rx_dma = nullptr;
    int32_t* tx_dma = nullptr;

    std::cout << "[RTOS DSP] Sistema MIMO 4x4 listo. ANC OFF os primeiros 2.0s (calibracion visual)...\n";

    // Simulamos 6 segundos (3000 bloques): 2s sen ANC + 4s con MEFxLMS activo
    while (blocks_processed < 3000 && audio_hal.waitForNextDmaBlock(rx_dma, tx_dma)) {
        if (blocks_processed == ANC_ENABLE_BLOCK) {
            std::cout << "\n>>> [t=2.0s] ACTIVANDO CANCELACION GLOBAL MEFxLMS (4 Altofalantes)! <<<\n\n";
        }

        auto t_start = std::chrono::high_resolution_clock::now();
        bool packet_ready = dsp.processBlock(blocks_processed, rx_dma, tx_dma, pkt);
        auto t_end = std::chrono::high_resolution_clock::now();

        uint32_t proc_us = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count()
        );

        if (packet_ready) {
            pkt.cpu_time_us = proc_us;
            telemetry.sendPacket(pkt);
        }

        if (blocks_processed % 500 == 0) {
            std::cout << "[t=" << (blocks_processed * 2) / 1000.0f << "s | ANC: "
                      << (blocks_processed >= ANC_ENABLE_BLOCK ? "ON " : "OFF") << "] "
                      << "RMS Err(Mics): " << pkt.rms_err_avg
                      << " | 3m Debaixo: " << pkt.rms_far_below
                      << " | 3m Plano: " << pkt.rms_far_plane
                      << " | CPU: " << proc_us << " us\n";
        }

        blocks_processed++;
    }
    std::cout << "[RTOS DSP] Simulación MIMO rematada.\n";
}

int main() {
    SimulatedI2SHardware hardware;
    if (!hardware.start()) return 1;
    runRtosDspLoop(hardware);
    hardware.stop();
    return 0;
}
