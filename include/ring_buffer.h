#pragma once
#include "config.h"
#include <mutex>
#include <condition_variable>

class SimulatedDMABuffer {
public:
    SimulatedDMABuffer();

    void pushSampleFromHardware(float sample);
    const float* waitForHalfBuffer();

private:
    float buffer[DMA_BUFFER_SIZE];
    uint32_t write_index;
    
    std::mutex mtx;
    std::condition_variable cv;
    bool half_ready;
    int ready_offset;
};
