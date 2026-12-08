#include <iostream>
#include <chrono>
#include "config.h"
#include "rtos_utils.h"
#include "hal_audio_sim.h"
#include "dsp_pipeline.h"
#include "telemetry_tx.h"

void runRtosDspLoop(IAudioHardware& audio_hal) {
    configureRealTimeThread("RTOS_Block_MEFxLMS", 99, 0);

    DspPipeline dsp;
    UdpTelemetrySender telemetry;
    TelemetryPacket pkt{};
    EscTelemetryFrame esc_data{};

    uint32_t blocks_processed = 0;
    const int32_t* rx_dma = nullptr;
    int32_t* tx_dma = nullptr;

    std::cout << "[RTOS DSP] Sistema MIMO 4x4 con Telemetria ESC (Order Tracking) e Block-FxLMS O(1)...\n";

    // 6 segundos (3000 bloques): 0-2s ANC OFF | 2-4s ANC ON Estacionario | 4-6s Rampa de RPM (+15 Hz)
    while (blocks_processed < 3000 && audio_hal.waitForNextDmaBlock(rx_dma, tx_dma, esc_data)) {
        if (blocks_processed == ANC_ENABLE_BLOCK) {
            std::cout << "\n>>> [t=2.0s] ACTIVANDO CANCELACION GLOBAL Block-MEFxLMS (Referencia ESC RPM)! <<<\n\n";
        }
        if (blocks_processed == RPM_RAMP_BLOCK) {
            std::cout << "\n>>> [t=4.0s] MANOBRA EN VOO: Subindo RPM dos motores (+15 Hz)! <<<\n\n";
        }

        auto t_start = std::chrono::high_resolution_clock::now();
        bool packet_ready = dsp.processBlock(blocks_processed, rx_dma, tx_dma, esc_data, pkt);
        auto t_end = std::chrono::high_resolution_clock::now();

        uint32_t proc_us = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count()
        );

        if (packet_ready) {
            pkt.cpu_time_us = proc_us;
            telemetry.sendPacket(pkt);
        }

        if (blocks_processed % 500 == 0) {
            std::cout << "[t=" << (blocks_processed * 2) / 1000.0f << "s | BPF1:" << esc_data.bpf_hz[0] << "Hz | ANC:"
                      << (blocks_processed >= ANC_ENABLE_BLOCK ? "ON " : "OFF") << "] "
                      << "ErrLocal: " << pkt.rms_err_avg
                      << " | 3mDebaixo: " << pkt.rms_far_below
                      << " | CPU: " << proc_us << " us / 2000 us\n";
        }

        blocks_processed++;
    }
    std::cout << "[RTOS DSP] Simulación finalizada.\n";
}

int main() {
    SimulatedI2SHardware hardware;
    if (!hardware.start()) return 1;
    runRtosDspLoop(hardware);
    hardware.stop();
    return 0;
}
