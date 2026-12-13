// FreeRTOS (POSIX port) version of the simulator. Three tasks, highest priority first:
//   DMA  : plays the role of the hardware interrupt, every 2 ms
//   DSP  : wakes when a block is ready and runs the controller
//   TELEM: sends UDP packets and prints, only when nothing else needs the CPU
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "config.h"
#include "hal_audio_sim.h"
#include "dsp_pipeline.h"
#include "telemetry_tx.h"

struct Block { uint32_t half; EscTelemetryFrame esc; };

static SimulatedI2SHardware* hw;
static DspPipeline* dsp;
static QueueHandle_t block_queue, telem_queue;
static uint32_t total_blocks = TOTAL_BLOCKS;
static uint32_t overruns = 0;

static void dmaTask(void*) {
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t half = 0;; half ^= 1) {
        hw->simulateBlock(half);
        Block b{half, hw->escFrame()};
        if (uxQueueMessagesWaiting(block_queue) > 0) ++overruns; // DSP is late
        xQueueOverwrite(block_queue, &b);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    }
}

static void dspTask(void*) {
    static TelemetryPacket pkt; // static: too big for a small task stack
    Block b;
    double off = 0.0, on = 0.0, end = 0.0; // Error mic energy

    for (uint32_t n = 0; n < total_blocks; ++n) {
        xQueueReceive(block_queue, &b, portMAX_DELAY); // Sleep until a block arrives
        const int32_t* rx = hw->rxHalf(b.half);
        if (dsp->processBlock(n, rx, hw->txHalf(b.half), b.esc, pkt)) {
            xQueueSend(telem_queue, &pkt, 0); // Never wait: drop if full
        }

        double e = 0.0;
        for (uint32_t i = 0; i < BLOCK_SIZE; ++i)
            for (uint32_t m = 0; m < NUM_ROTORS; ++m) {
                double v = rx[i * NUM_RX_CHANNELS + m] * INT24_TO_FLOAT;
                e += v * v;
            }
        if (n >= ANC_ENABLE_BLOCK - 500 && n < ANC_ENABLE_BLOCK) off += e;
        if (n >= RPM_RAMP_BLOCK - 500 && n < RPM_RAMP_BLOCK) on += e;
        if (n >= total_blocks - 500) end += e;
    }

    taskENTER_CRITICAL();
    std::printf("\nRESULT at error mics: %.1f dB (negative = quieter)\n", 10.0 * std::log10(on / off));
    std::printf("Last second of the run: %.1f dB\nOverruns: %u\n", 10.0 * std::log10(end / off),
                static_cast<unsigned>(overruns));
    std::fflush(stdout);
    std::exit(0);
}

static void telemetryTask(void*) {
    static UdpTelemetrySender sender;
    static TelemetryPacket pkt;
    for (;;) {
        xQueueReceive(telem_queue, &pkt, portMAX_DELAY);
        sender.sendPacket(pkt);
        if (pkt.block_id % 500 < 5) {
            std::printf("[t=%us | ANC:%s] ErrLocal: %.4f\n", static_cast<unsigned>(pkt.block_id / 500),
                        pkt.anc_active ? "ON " : "OFF", pkt.rms_err_avg);
            std::fflush(stdout);
        }
    }
}

// Same options as the Linux version
int main(int argc, char** argv) {
    uint32_t hidden = 0, change = 0;
    bool measured = true, online = false;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--assumed")) measured = false;
        else if (!std::strcmp(argv[i], "--online")) online = true;
        else if (!std::strcmp(argv[i], "--change") && i + 1 < argc) change = std::strtoul(argv[++i], nullptr, 10);
        else hidden = std::strtoul(argv[i], nullptr, 10);
    }
    if (change) total_blocks = LONG_RUN_BLOCKS;

    static SimulatedI2SHardware hardware(hidden, change); // start() is not called: no std::thread
    static DspPipeline pipeline(measured, online);
    hw = &hardware;
    dsp = &pipeline;

    block_queue = xQueueCreate(1, sizeof(Block));
    telem_queue = xQueueCreate(32, sizeof(TelemetryPacket));

    xTaskCreate(dmaTask, "DMA", 4096, nullptr, 3, nullptr);
    xTaskCreate(dspTask, "DSP", 8192, nullptr, 2, nullptr);
    xTaskCreate(telemetryTask, "TELEM", 4096, nullptr, 1, nullptr);
    vTaskStartScheduler();
    return 1; // Only reached if the scheduler could not start
}
