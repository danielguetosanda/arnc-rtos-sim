#pragma once
#include "hal_audio.h"
#include "config.h"
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <random>

class SimulatedI2SHardware : public IAudioHardware {
public:
    // extra_delay: samples of speaker delay that the controller is NOT told about
    explicit SimulatedI2SHardware(uint32_t extra_delay = 0, uint32_t change_delay = 0);
    ~SimulatedI2SHardware() override;

    bool start() override;
    void stop() override;
    // Simulates one 2 ms DMA half-buffer. Used by the Linux thread and by the FreeRTOS task.
    void simulateBlock(uint32_t half_index);
    const int32_t* rxHalf(uint32_t h) const { return &dma_rx_buffer[h * DMA_RX_HALF_WORDS]; }
    int32_t* txHalf(uint32_t h) { return &dma_tx_buffer[h * DMA_TX_HALF_WORDS]; }
    const EscTelemetryFrame& escFrame() const { return latest_esc_frame; }

    uint32_t overruns() const override { return overrun_count.load(); }
    bool waitForNextDmaBlock(const int32_t*& rx_interleaved,
                             int32_t*& tx_interleaved,
                             EscTelemetryFrame& esc_data) override;

private:
    void hardwareClockLoop();
    int32_t floatToInt24(float val);
    float computeAcousticFieldAtPoint(float mx, float my, float mz,
                                      const double rotor_angles[4][3],
                                      bool in_rotor_plane);

    int32_t dma_rx_buffer[DMA_RX_TOTAL_WORDS];
    int32_t dma_tx_buffer[DMA_TX_TOTAL_WORDS];

    std::atomic<bool> running;
    std::thread hw_thread;

    std::mutex mtx;
    std::condition_variable cv;
    bool block_ready;
    uint32_t ready_half_index;
    EscTelemetryFrame latest_esc_frame;

    double dt;
    uint64_t total_blocks;
    double current_freqs[4];
    double inst_phases[4][3];
    std::mt19937 gen;
    std::normal_distribution<float> bg_noise;
    uint32_t hidden_delay;
    uint32_t delay_change;               // Added at PATH_CHANGE_BLOCK, mid-run
    std::atomic<uint32_t> overrun_count{0};
};
