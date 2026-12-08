#include "hal_audio_sim.h"
#include "rtos_utils.h"
#include <cmath>
#include <cstring>
#include <algorithm>
#include <chrono>

constexpr double PI = 3.14159265358979323846;

// Gardamos un pequeno historial das saídas dos altofalantes para simular o retardo acústico
// exacto desde cada altofalante ata cada micrófono (incluídos os de 3 metros)
static constexpr uint32_t SPK_HISTORY_LEN = 2048;
static float spk_history[NUM_ROTORS][SPK_HISTORY_LEN] = {{0.0f}};
static uint32_t spk_hist_idx = 0;

// Posicións dos 4 altofalantes (0.06m xusto debaixo de cada motor)
static constexpr float SPK_POS[4][3] = {
    { 0.25f,  0.25f, -0.06f},
    { 0.25f, -0.25f, -0.06f},
    {-0.25f,  0.25f, -0.06f},
    {-0.25f, -0.25f, -0.06f}
};

// Posicións dos 4 micrófonos de erro (0.14m debaixo de cada motor)
static constexpr float ERR_MIC_POS[4][3] = {
    { 0.25f,  0.25f, -0.14f},
    { 0.25f, -0.25f, -0.14f},
    {-0.25f,  0.25f, -0.14f},
    {-0.25f, -0.25f, -0.14f}
};

SimulatedI2SHardware::SimulatedI2SHardware()
    : running(false), block_ready(false), ready_word_offset(0),
      time_sec(0.0), dt(1.0 / SAMPLE_RATE), gen(42), bg_noise(0.0f, 0.0008f) {
    std::memset(dma_rx_buffer, 0, sizeof(dma_rx_buffer));
    std::memset(dma_tx_buffer, 0, sizeof(dma_tx_buffer));
    std::memset(spk_history, 0, sizeof(spk_history));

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
    if (hw_thread.joinable()) hw_thread.join();
}

int32_t SimulatedI2SHardware::floatToInt24(float val) {
    val = std::clamp(val, -1.0f, 1.0f);
    return static_cast<int32_t>(val * FLOAT_TO_INT24);
}

// Suma o ruído dos 4 rotores + as ondas dos 4 altofalantes con retardo acústico real
float SimulatedI2SHardware::computeAcousticFieldAtPoint(float mx, float my, float mz, double t_now, bool in_rotor_plane) {
    float pressure = 0.0f;
    const float amps_below[3] = {1.0f, 0.45f, 0.20f};
    const float amps_plane[3] = {0.75f, 0.65f, 0.45f};
    const float* amps = in_rotor_plane ? amps_plane : amps_below;

    // 1. Contribución dos 4 rotores
    for (int r = 0; r < 4; ++r) {
        float dx = mx - ROTOR_POS[r][0];
        float dy = my - ROTOR_POS[r][1];
        float dz = mz - ROTOR_POS[r][2];
        float dist = std::max(0.04f, std::sqrt(dx*dx + dy*dy + dz*dz));

        double tau = dist / SPEED_OF_SOUND;
        double t_retarded = t_now - tau;
        float attenuation = 0.04f / dist; // Escala normalizada ao ADC

        for (int h = 0; h < 3; ++h) {
            float freq = ROTOR_FREQS[r] * (h + 1);
            pressure += attenuation * amps[h] * std::sin(2.0 * PI * freq * t_retarded + phases[r][h]);
        }
    }

    // 2. Contribución dos 4 altofalantes de cancelación (propagación 3D real!)
    for (int s = 0; s < 4; ++s) {
        float dx = mx - SPK_POS[s][0];
        float dy = my - SPK_POS[s][1];
        float dz = mz - SPK_POS[s][2];
        float dist = std::max(0.04f, std::sqrt(dx*dx + dy*dy + dz*dz));

        uint32_t delay_samples = static_cast<uint32_t>((dist / SPEED_OF_SOUND) * SAMPLE_RATE);
        if (delay_samples >= SPK_HISTORY_LEN) delay_samples = SPK_HISTORY_LEN - 1;

        uint32_t read_idx = (spk_hist_idx + SPK_HISTORY_LEN - delay_samples) % SPK_HISTORY_LEN;
        float spk_attenuation = 0.04f / dist;
        pressure += spk_attenuation * spk_history[s][read_idx];
    }

    return pressure + bg_noise(gen);
}

void SimulatedI2SHardware::hardwareClockLoop() {
    configureRealTimeThread("HW_TDM_DMA_Clock", 98, 1);

    const auto block_period = std::chrono::microseconds(2000);
    auto next_wakeup = std::chrono::steady_clock::now();
    uint32_t half_index = 0;

    while (running) {
        next_wakeup += block_period;
        uint32_t rx_base = half_index * DMA_RX_HALF_WORDS;
        uint32_t tx_base = half_index * DMA_TX_HALF_WORDS;

        for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
            // Gardamos a saída dos 4 altofalantes do DMA Tx no historial acústico
            for (uint32_t s = 0; s < NUM_TX_CHANNELS; ++s) {
                float spk_val = static_cast<float>(dma_tx_buffer[tx_base + i * NUM_TX_CHANNELS + s]) * INT24_TO_FLOAT;
                spk_history[s][spk_hist_idx] = spk_val;
            }

            uint32_t rx_idx = rx_base + (i * NUM_RX_CHANNELS);

            // Ch 0..3: Mics de referencia pegados a cada motor (0.04m)
            for (int r = 0; r < 4; ++r) {
                float ref = computeAcousticFieldAtPoint(ROTOR_POS[r][0], ROTOR_POS[r][1], -0.04f, time_sec, false);
                dma_rx_buffer[rx_idx + r] = floatToInt24(ref);
            }

            // Ch 4..7: Mics de erro baixo cada motor (0.14m)
            for (int m = 0; m < 4; ++m) {
                float err = computeAcousticFieldAtPoint(ERR_MIC_POS[m][0], ERR_MIC_POS[m][1], ERR_MIC_POS[m][2], time_sec, false);
                dma_rx_buffer[rx_idx + 4 + m] = floatToInt24(err);
            }

            // Ch 8: Campo afastado a 3m DEBAIXO (0, 0, -3.0m)
            float far_below = computeAcousticFieldAtPoint(0.0f, 0.0f, -3.0f, time_sec, false);
            dma_rx_buffer[rx_idx + 8] = floatToInt24(far_below);

            // Ch 9: Campo afastado a 3m PLANO DE ROTACIÓN (3.0m, 0, 0)
            float far_plane = computeAcousticFieldAtPoint(3.0f, 0.0f, 0.0f, time_sec, true);
            dma_rx_buffer[rx_idx + 9] = floatToInt24(far_plane);

            spk_hist_idx = (spk_hist_idx + 1) % SPK_HISTORY_LEN;
            time_sec += dt;
        }

        {
            std::lock_guard<std::mutex> lock(mtx);
            ready_word_offset = half_index; // Gardamos o índice de metade (0 ou 1)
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
    rx_interleaved = &dma_rx_buffer[ready_word_offset * DMA_RX_HALF_WORDS];
    tx_interleaved = &dma_tx_buffer[ready_word_offset * DMA_TX_HALF_WORDS];
    return true;
}
