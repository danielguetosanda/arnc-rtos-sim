#include "hal_audio_sim.h"
#include <cmath>
#include <cstring>
#include <algorithm>
#include <chrono>

constexpr double PI = 3.14159265358979323846;

SimulatedI2SHardware::SimulatedI2SHardware()
    : running(false), block_ready(false), ready_word_offset(0),
      time_sec(0.0), dt(1.0 / SAMPLE_RATE), gen(42), bg_noise(0.0f, 0.02f) {
    std::memset(dma_rx_buffer, 0, sizeof(dma_rx_buffer));
    std::memset(dma_tx_buffer, 0, sizeof(dma_tx_buffer));

    std::uniform_real_distribution<float> phase_dist(0.0f, 2.0f * PI);
    for (int r = 0; r < 4; ++r) {
        for (int h = 0; h < 3; ++h) {
            phases[r][h] = phase_dist(gen);
        }
    }
}

SimulatedI2SHardware::~SimulatedI2SHardware() {
    stop();
}

bool SimulatedI2SHardware::start() {
    if (running) return false;
    running = true;
    hw_thread = std::thread(&SimulatedI2SHardware::hardwareClockLoop, this);
    return true;
}

void SimulatedI2SHardware::stop() {
    if (!running) return;
    running = false;
    cv.notify_all();
    if (hw_thread.joinable()) {
        hw_thread.join();
    }
}

int32_t SimulatedI2SHardware::floatToInt24(float val) {
    val = std::clamp(val, -1.0f, 1.0f);
    return static_cast<int32_t>(val * FLOAT_TO_INT24);
}

void SimulatedI2SHardware::hardwareClockLoop() {
    const auto block_period = std::chrono::microseconds(2000);
    auto next_wakeup = std::chrono::steady_clock::now();
    uint32_t half_index = 0;

    const float harmonic_amps[3] = {1.0f, 0.5f, 0.25f};

    while (running) {
        next_wakeup += block_period;
        uint32_t base_offset = half_index * DMA_HALF_WORDS;

        for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
            float rotor_raw = 0.0f;
            for (int r = 0; r < 4; ++r) {
                for (int h = 0; h < 3; ++h) {
                    float freq = ROTOR_FREQS[r] * (h + 1);
                    rotor_raw += harmonic_amps[h] * std::sin(2.0 * PI * freq * time_sec + phases[r][h]);
                }
            }
            float ref_signal = (rotor_raw * 0.1f) + bg_noise(gen);

            uint32_t word_idx = base_offset + (i * NUM_CHANNELS);
            float speaker_out = static_cast<float>(dma_tx_buffer[word_idx]) * INT24_TO_FLOAT;

            float err_signal = (0.7f * ref_signal) + speaker_out + 0.015f;

            dma_rx_buffer[word_idx]     = floatToInt24(ref_signal);
            dma_rx_buffer[word_idx + 1] = floatToInt24(err_signal);

            time_sec += dt;
        }

        {
            std::lock_guard<std::mutex> lock(mtx);
            ready_word_offset = base_offset;
            block_ready = true;
        }
        cv.notify_one();

        half_index = (half_index + 1) % 2;
        std::this_thread::sleep_until(next_wakeup);
    }
}

bool SimulatedI2SHardware::waitForNextDmaBlock(const int32_t*& rx_interleaved, int32_t*& tx_interleaved) {
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [this] { return block_ready || !running; });
    if (!running) return false;

    block_ready = false;
    rx_interleaved = &dma_rx_buffer[ready_word_offset];
    tx_interleaved = &dma_tx_buffer[ready_word_offset];
    return true;
}
