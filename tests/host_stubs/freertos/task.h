#pragma once
#include "FreeRTOS.h"
static inline TickType_t xTaskGetTickCount(void) { return 0; }
static inline int xTaskDelayUntil(TickType_t *a, TickType_t b) { (void)a; (void)b; return 1; }
static inline void vTaskSuspend(void *h) { (void)h; }
static inline void vTaskDelay(int t) { (void)t; }
static inline TaskHandle_t xTaskCreateStaticPinnedToCore(void (*f)(void *), const char *n, uint32_t s, void *a, int p,
        StackType_t *st, StaticTask_t *t, int c) { (void)f; (void)n; (void)s; (void)a; (void)p; (void)st; (void)t; (void)c; return 0; }
static inline uint32_t ulTaskNotifyTake(int a, int b) { (void)a; (void)b; return 0; }
static inline void vTaskNotifyGiveFromISR(TaskHandle_t h, BaseType_t *w) { (void)h; (void)w; }
