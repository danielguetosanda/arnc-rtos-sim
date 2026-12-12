#include <iostream>
#include <chrono>
#include <thread>
#include <atomic>
#include "config.h"
#include "rtos_utils.h"
#include "hal_audio_sim.h"
#include "dsp_pipeline.h"
#include "telemetry_tx.h"

void telemetryWorkerThread(LockFreeRingBuffer<TelemetryPacket, 32>& queue,
                           std::atomic<bool>& running) {
    // Low-priority background thread pinned to CPU 2 (off the real-time DSP core)
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(2, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    UdpTelemetrySender telemetry;
    TelemetryPacket pkt{};

    while (running.load(std::memory_order_acquire)) {
        if (queue.pop(pkt)) {
            telemetry.sendPacket(pkt);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    while (queue.pop(pkt)) {
        telemetry.sendPacket(pkt);
    }
}

void runRtosDspLoop(IAudioHardware& audio_hal,
                    LockFreeRingBuffer<TelemetryPacket, 32>& telem_queue) {
    configureRealTimeThread("RTOS_Block_MEFxLMS", 99, 0);

    DspPipeline dsp;
    TelemetryPacket pkt{};
    EscTelemetryFrame esc_data{};

    uint32_t blocks_processed = 0;
    const int32_t* rx_dma = nullptr;
    int32_t* tx_dma = nullptr;

    std::cout << "[RTOS DSP] Starting 4x4 MIMO Block-MEFxLMS simulation (ESC order tracking)...\n";

    // 6 seconds (3000 blocks): 0-2s ANC OFF | 2-4s ANC ON Steady-State | 4-6s RPM Ramp (+15 Hz)
    while (blocks_processed < 3000 && audio_hal.waitForNextDmaBlock(rx_dma, tx_dma, esc_data)) {
        if (blocks_processed == ANC_ENABLE_BLOCK) {
            std::cout << "\n>>> [t=2.0s] ENABLING 4x4 MIMO Block-MEFxLMS ANC (ESC RPM reference) <<<\n\n";
        }
        if (blocks_processed == RPM_RAMP_BLOCK) {
            std::cout << "\n>>> [t=4.0s] FLIGHT MANEUVER: Ramping rotor speed (+15 Hz) <<<\n\n";
        }

        auto t_start = std::chrono::high_resolution_clock::now();
        bool packet_ready = dsp.processBlock(blocks_processed, rx_dma, tx_dma, esc_data, pkt);
        auto t_end = std::chrono::high_resolution_clock::now();

        uint32_t proc_us = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count()
        );

        if (packet_ready) {
            pkt.cpu_time_us = proc_us;
            telem_queue.push(pkt); // Non-blocking write to SPSC queue
        }

        if (blocks_processed % 500 == 0) {
            std::cout << "[t=" << (blocks_processed * 2) / 1000.0f << "s | BPF1:" << esc_data.bpf_hz[0] << "Hz | ANC:"
                      << (blocks_processed >= ANC_ENABLE_BLOCK ? "ON " : "OFF") << "] "
                      << "ErrLocal: " << pkt.rms_err_avg
                      << " | FarBelow3m: " << pkt.rms_far_below
                      << " | CPU: " << proc_us << " us / 2000 us\n";
        }

        blocks_processed++;
    }
    std::cout << "[RTOS DSP] Simulation finished.\n";
}

int main() {
    SimulatedI2SHardware hardware;
    if (!hardware.start()) return 1;

    LockFreeRingBuffer<TelemetryPacket, 32> telem_queue;
    std::atomic<bool> telem_running{true};
    std::thread telem_thread(telemetryWorkerThread, std::ref(telem_queue), std::ref(telem_running));

    runRtosDspLoop(hardware, telem_queue);

    telem_running.store(false, std::memory_order_release);
    if (telem_thread.joinable()) telem_thread.join();
    hardware.stop();
    return 0;
}
