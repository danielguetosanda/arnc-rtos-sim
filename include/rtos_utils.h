#pragma once
#include <pthread.h>
#include <sched.h>
#include <iostream>

// Configura prioridade RTOS estrita (SCHED_FIFO) e fixación a un núcleo CPU (Pinning)
inline void configureRealTimeThread(const char* task_name, int priority, int cpu_core) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu_core, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    struct sched_param param;
    param.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0) {
        std::cout << "[RTOS] Tarefa '" << task_name << "' fixada en CPU " << cpu_core 
                  << " con prioridade SCHED_FIFO (" << priority << ")\n";
    } else {
        std::cout << "[RTOS] Tarefa '" << task_name << "' en modo usuario (executa con 'sudo' para SCHED_FIFO estrito)\n";
    }
}
