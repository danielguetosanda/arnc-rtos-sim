#pragma once
#include <assert.h>
#define configUSE_PREEMPTION              1
#define configUSE_IDLE_HOOK               0
#define configUSE_TICK_HOOK               0
#define configTICK_RATE_HZ                1000
#define configMINIMAL_STACK_SIZE          4096
#define configTOTAL_HEAP_SIZE             (1024 * 1024)
#define configMAX_PRIORITIES              5
#define configMAX_TASK_NAME_LEN           16
#define configUSE_16_BIT_TICKS            0
#define configUSE_TIMERS                  0
#define configSUPPORT_DYNAMIC_ALLOCATION  1
#define INCLUDE_vTaskDelayUntil           1
#define INCLUDE_vTaskDelay                1
#define configASSERT(x)                   assert(x)
