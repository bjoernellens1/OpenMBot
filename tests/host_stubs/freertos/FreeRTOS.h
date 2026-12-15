#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define portDISABLE_INTERRUPTS()
#define pdMS_TO_TICKS(ms) ((ms) / 10 > 0 ? (ms) / 10 : 1)
#define pdTRUE 1
typedef uint32_t TickType_t;
typedef int StaticTask_t;
typedef int StackType_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
#define pdFALSE 0
#define portYIELD_FROM_ISR(x) ((void)(x))
