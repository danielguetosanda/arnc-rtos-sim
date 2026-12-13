#include <iostream>
#include <cmath>
#include <string>
#include <cstdlib>
#include <sys/mman.h>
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
            if (pkt.block_id % 500 < 5) { // Printing happens here, never in the audio loop
                std::cout << "[t=" << pkt.block_id * 2 / 1000 << "s | ANC:" << (pkt.anc_active ? "ON " : "OFF")
                          << "] ErrLocal: " << pkt.rms_err_avg << " | FarBelow3m: " << pkt.rms_far_below
                          << " | CPU: " << pkt.cpu_time_us << " us / 2000 us\n";
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    while (queue.pop(pkt)) {
        telemetry.sendPacket(pkt);
    }
}

void runDspLoop(IAudioHardware& audio_hal,
                    LockFreeRingBuffer<TelemetryPacket, 32>& telem_queue,
                    bool use_measured, bool online, uint32_t total_blocks) {
    configureRealTimeThread("Block_MEFxLMS", 99, 0);

    DspPipeline dsp(use_measured, online);
    double power_end = 0.0;
    uint32_t slow_blocks = 0;
    double power_off = 0.0, power_on = 0.0; // Error mic energy, ANC off vs on
    TelemetryPacket pkt{};
    EscTelemetryFrame esc_data{};

    uint32_t blocks_processed = 0;
    const int32_t* rx_dma = nullptr;
    int32_t* tx_dma = nullptr;

    std::cout << "[DSP] 0-4s path identification | 6s ANC on | 8s RPM ramp\n";

    // 6 seconds (3000 blocks): 0-2s ANC OFF | 2-4s ANC ON Steady-State | 4-6s RPM Ramp (+15 Hz)
    while (blocks_processed < total_blocks && audio_hal.waitForNextDmaBlock(rx_dma, tx_dma, esc_data)) {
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

        if (proc_us > 2000) ++slow_blocks; // Missed the 2 ms processing deadline

        // Compare 1 s before ANC with the last 1 s before the RPM ramp
        double* acc = nullptr;
        if (blocks_processed >= ANC_ENABLE_BLOCK - 500 && blocks_processed < ANC_ENABLE_BLOCK) acc = &power_off;
        if (blocks_processed >= RPM_RAMP_BLOCK - 500 && blocks_processed < RPM_RAMP_BLOCK) acc = &power_on;
        if (blocks_processed >= total_blocks - 500) acc = &power_end;
        if (acc) {
            for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
                for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                    double v = rx_dma[i * NUM_RX_CHANNELS + m] * INT24_TO_FLOAT;
                    *acc += v * v;
                }
            }
        }

        blocks_processed++;
    }
    std::cout << "\nRESULT at error mics: " << 10.0 * std::log10(power_on / power_off)
              << " dB (negative = quieter)\n";
    std::cout << "Last second of the run: " << 10.0 * std::log10(power_end / power_off) << " dB\n"
              << "Overruns: " << audio_hal.overruns() << " | blocks over 2 ms: " << slow_blocks << "\n";
}

// Usage: ./arnc_sim [hidden_delay_samples] [--assumed] [--online] [--change N]
int main(int argc, char** argv) {
    uint32_t hidden_delay = 0;
    bool use_measured = true, online = false;
    uint32_t change = 0;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--assumed") use_measured = false;
        else if (std::string(argv[i]) == "--online") online = true;
        else if (std::string(argv[i]) == "--change" && i + 1 < argc)
            change = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        else hidden_delay = static_cast<uint32_t>(std::strtoul(argv[i], nullptr, 10));
    }
    SimulatedI2SHardware hardware(hidden_delay, change);
    // Keep memory in RAM so page faults do not stall the audio thread
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) std::cerr << "mlockall unavailable (needs privileges)\n";
    if (!hardware.start()) return 1;

    LockFreeRingBuffer<TelemetryPacket, 32> telem_queue;
    std::atomic<bool> telem_running{true};
    std::thread telem_thread(telemetryWorkerThread, std::ref(telem_queue), std::ref(telem_running));

    runDspLoop(hardware, telem_queue, use_measured, online,
                   change ? LONG_RUN_BLOCKS : TOTAL_BLOCKS);

    telem_running.store(false, std::memory_order_release);
    if (telem_thread.joinable()) telem_thread.join();
    hardware.stop();
    return 0;
}
