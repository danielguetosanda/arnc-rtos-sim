#include "hal_audio_sim.h"
#include "rtos_utils.h"
#include <cmath>
#include <cstring>
#include <algorithm>
#include <chrono>

constexpr double PI = 3.14159265358979323846;
constexpr uint32_t SPK_HISTORY_LEN = 2048;
static float spk_history[NUM_ROTORS][SPK_HISTORY_LEN] = {{0.0f}};
static uint32_t spk_hist_idx = 0;

static constexpr float SPK_POS[4][3] = {
    { 0.25f,  0.25f, -0.06f},
    { 0.25f, -0.25f, -0.06f},
    {-0.25f,  0.25f, -0.06f},
    {-0.25f, -0.25f, -0.06f}
};

static constexpr float ERR_MIC_POS[4][3] = {
    { 0.25f,  0.25f, -0.14f},
    { 0.25f, -0.25f, -0.14f},
    {-0.25f,  0.25f, -0.14f},
    {-0.25f, -0.25f, -0.14f}
};

SimulatedI2SHardware::SimulatedI2SHardware()
    : running(false), block_ready(false), ready_half_index(0),
      dt(1.0 / SAMPLE_RATE), total_blocks(0), gen(42), bg_noise(0.0f, 0.0008f) {
    std::memset(dma_rx_buffer, 0, sizeof(dma_rx_buffer));
    std::memset(dma_tx_buffer, 0, sizeof(dma_tx_buffer));
    std::memset(spk_history, 0, sizeof(spk_history));

    std::uniform_real_distribution<double> phase_dist(0.0, 2.0 * PI);
    for (int r = 0; r < 4; ++r) {
        current_freqs[r] = ROTOR_BASE_FREQS[r];
        for (int h = 0; h < 3; ++h) {
            inst_phases[r][h] = phase_dist(gen);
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

float SimulatedI2SHardware::computeAcousticFieldAtPoint(float mx, float my, float mz,
                                                        const double rotor_angles[4][3],
                                                        bool in_rotor_plane) {
    float pressure = 0.0f;
    const float amps_below[3] = {1.0f, 0.45f, 0.20f};
    const float amps_plane[3] = {0.75f, 0.65f, 0.45f};
    const float* amps = in_rotor_plane ? amps_plane : amps_below;

    for (int r = 0; r < 4; ++r) {
        float dx = mx - ROTOR_POS[r][0];
        float dy = my - ROTOR_POS[r][1];
        float dz = mz - ROTOR_POS[r][2];
        float dist = std::max(0.04f, std::sqrt(dx*dx + dy*dy + dz*dz));

        double tau = dist / SPEED_OF_SOUND;
        float attenuation = 0.04f / dist;

        for (int h = 0; h < 3; ++h) {
            double freq = current_freqs[r] * (h + 1);
            // Fase retardada polo tempo de voo do son: phi(t - tau) = phi(t) - 2*pi*f*tau
            double retarded_phase = rotor_angles[r][h] - (2.0 * PI * freq * tau);
            pressure += attenuation * amps[h] * static_cast<float>(std::sin(retarded_phase));
        }
    }

    for (int s = 0; s < 4; ++s) {
        float dx = mx - SPK_POS[s][0];
        float dy = my - SPK_POS[s][1];
        float dz = mz - SPK_POS[s][2];
        float dist = std::max(0.04f, std::sqrt(dx*dx + dy*dy + dz*dz));

        uint32_t delay_samples = static_cast<uint32_t>((dist / SPEED_OF_SOUND) * SAMPLE_RATE);
        if (delay_samples >= SPK_HISTORY_LEN) delay_samples = SPK_HISTORY_LEN - 1;

        uint32_t read_idx = (spk_hist_idx + SPK_HISTORY_LEN - delay_samples) % SPK_HISTORY_LEN;
        pressure += (0.04f / dist) * spk_history[s][read_idx];
    }

    return pressure + bg_noise(gen);
}

void SimulatedI2SHardware::hardwareClockLoop() {
    configureRealTimeThread("HW_TDM_ESC_Clock", 98, 1);

    const auto block_period = std::chrono::microseconds(2000);
    auto next_wakeup = std::chrono::steady_clock::now();
    uint32_t half_index = 0;

    while (running) {
        next_wakeup += block_period;
        uint32_t rx_base = half_index * DMA_RX_HALF_WORDS;
        uint32_t tx_base = half_index * DMA_TX_HALF_WORDS;

        // En t = 4.0s (bloque 2000), simulamos unha subida progresiva de RPM (+15 Hz)
        if (total_blocks >= RPM_RAMP_BLOCK && total_blocks < RPM_RAMP_BLOCK + 500) {
            for (int r = 0; r < 4; ++r) {
                current_freqs[r] += 0.03; // +15 Hz en 1 segundo
            }
        }

        for (uint32_t i = 0; i < BLOCK_SIZE; ++i) {
            for (uint32_t s = 0; s < NUM_TX_CHANNELS; ++s) {
                float spk_val = static_cast<float>(dma_tx_buffer[tx_base + i * NUM_TX_CHANNELS + s]) * INT24_TO_FLOAT;
                spk_history[s][spk_hist_idx] = spk_val;
            }

            // Integramos a fase instantánea de cada rotor (necesario cando varían as RPM!)
            for (int r = 0; r < 4; ++r) {
                for (int h = 0; h < 3; ++h) {
                    inst_phases[r][h] += 2.0 * PI * (current_freqs[r] * (h + 1)) * dt;
                    if (inst_phases[r][h] > 2.0 * PI) inst_phases[r][h] -= 2.0 * PI;
                }
            }

            uint32_t rx_idx = rx_base + (i * NUM_RX_CHANNELS);

            // Ch 0..3: Mics de erro baixo cada rotor
            for (int m = 0; m < 4; ++m) {
                float err = computeAcousticFieldAtPoint(ERR_MIC_POS[m][0], ERR_MIC_POS[m][1], ERR_MIC_POS[m][2], inst_phases, false);
                dma_rx_buffer[rx_idx + m] = floatToInt24(err);
            }

            // Ch 4: Campo afastado 3m DEBAIXO
            dma_rx_buffer[rx_idx + 4] = floatToInt24(computeAcousticFieldAtPoint(0.0f, 0.0f, -3.0f, inst_phases, false));
            // Ch 5: Campo afastado 3m PLANO ROTOR
            dma_rx_buffer[rx_idx + 5] = floatToInt24(computeAcousticFieldAtPoint(3.0f, 0.0f,  0.0f, inst_phases, true));

            spk_hist_idx = (spk_hist_idx + 1) % SPK_HISTORY_LEN;
        }

        // Preparamos o paquete DShot/ESC coa velocidade actual dos 4 motores
        EscTelemetryFrame esc_pkt{};
        for (int r = 0; r < 4; ++r) {
            esc_pkt.bpf_hz[r] = static_cast<float>(current_freqs[r]);
            esc_pkt.rotor_rpm[r] = esc_pkt.bpf_hz[r] * 30.0f; // Hélice de 2 pas: RPM = (BPF / 2) * 60
        }

        {
            std::lock_guard<std::mutex> lock(mtx);
            ready_half_index = half_index;
            latest_esc_frame = esc_pkt;
            block_ready = true;
        }
        cv.notify_one();

        half_index = (half_index + 1) % 2;
        total_blocks++;
        std::this_thread::sleep_until(next_wakeup);
    }
}

bool SimulatedI2SHardware::waitForNextDmaBlock(const int32_t*& rx_interleaved,
                                               int32_t*& tx_interleaved,
                                               EscTelemetryFrame& esc_data) {
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [this] { return block_ready || !running; });
    if (!running) return false;

    block_ready = false;
    rx_interleaved = &dma_rx_buffer[ready_half_index * DMA_RX_HALF_WORDS];
    tx_interleaved = &dma_tx_buffer[ready_half_index * DMA_TX_HALF_WORDS];
    esc_data = latest_esc_frame;
    return true;
}
