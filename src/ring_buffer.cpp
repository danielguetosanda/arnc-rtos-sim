#include "ring_buffer.h"
#include <cstring>

SimulatedDMABuffer::SimulatedDMABuffer() 
    : write_index(0), half_ready(false), ready_offset(0) {
    std::memset(buffer, 0, sizeof(buffer));
}

void SimulatedDMABuffer::pushSampleFromHardware(float sample) {
    buffer[write_index] = sample;
    write_index++;

    if (write_index == BLOCK_SIZE) {
        std::lock_guard<std::mutex> lock(mtx);
        ready_offset = 0;
        half_ready = true;
        cv.notify_one();
    }
    else if (write_index >= DMA_BUFFER_SIZE) {
        write_index = 0;
        std::lock_guard<std::mutex> lock(mtx);
        ready_offset = BLOCK_SIZE;
        half_ready = true;
        cv.notify_one();
    }
}

const float* SimulatedDMABuffer::waitForHalfBuffer() {
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [this] { return half_ready; });
    half_ready = false;
    return &buffer[ready_offset];
}
