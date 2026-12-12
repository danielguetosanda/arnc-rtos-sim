#pragma once
#include <pthread.h>
#include <sched.h>
#include <iostream>
#include <atomic>
#include <cstddef>

// Configure real-time scheduling (SCHED_FIFO) and CPU core affinity
inline void configureRealTimeThread(const char* task_name, int priority, int cpu_core) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu_core, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    struct sched_param param;
    param.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0) {
        std::cout << "[RTOS] Task '" << task_name << "' pinned to CPU " << cpu_core 
                  << " with SCHED_FIFO priority (" << priority << ")\n";
    } else {
        std::cout << "[RTOS] Task '" << task_name << "' running in standard user mode (run with 'sudo' for SCHED_FIFO)\n";
    }
}

// Lock-free Single-Producer Single-Consumer (SPSC) ring buffer
// Decouples telemetry transmission from the real-time audio loop without mutexes or syscalls
template <typename T, size_t Capacity>
class LockFreeRingBuffer {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of 2");
public:
    bool push(const T& item) {
        size_t head = head_.load(std::memory_order_relaxed);
        size_t next = (head + 1) & (Capacity - 1);
        if (next == tail_.load(std::memory_order_acquire)) {
            return false; // Drop telemetry packet rather than block the real-time loop
        }
        buffer_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& item) {
        size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false; // Empty
        }
        item = buffer_[tail];
        tail_.store((tail + 1) & (Capacity - 1), std::memory_order_release);
        return true;
    }

private:
    T buffer_[Capacity];
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
};
