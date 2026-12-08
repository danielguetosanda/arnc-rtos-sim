#pragma once
#include <cstdint>

class IAudioHardware {
public:
    virtual ~IAudioHardware() = default;
    virtual bool start() = 0;
    virtual void stop() = 0;
    virtual bool waitForNextDmaBlock(const int32_t*& rx_interleaved, int32_t*& tx_interleaved) = 0;
};
