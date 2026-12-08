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
    SimulatedI2SHardware();
    ~SimulatedI2SHardware() override;

    bool start() override;
    void stop() override;
    bool waitForNextDmaBlock(const int32_t*& rx_interleaved, int32_t*& tx_interleaved) override;

private:
    void hardwareClockLoop();
    int32_t floatToInt24(float val);
    float computeAcousticFieldAtPoint(float mx, float my, float mz, double t_now, bool in_rotor_plane);

    int32_t dma_rx_buffer[DMA_RX_TOTAL_WORDS];
    int32_t dma_tx_buffer[DMA_TX_TOTAL_WORDS];

    std::atomic<bool> running;
    std::thread hw_thread;

    std::mutex mtx;
    std::condition_variable cv;
    bool block_ready;
    uint32_t ready_word_offset;

    double time_sec;
    double dt;
    float phases[4][3];
    std::mt19937 gen;
    std::normal_distribution<float> bg_noise;
};
