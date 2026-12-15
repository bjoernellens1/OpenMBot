// Worker task of the opt-in SLAM test release (docs/SLAM.md, "Firmware test release"). Passive: it never commands motion.
#include "slam_task.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "slam_feed.h"
#include "slam_svc.h"

enum {
    SLAM_CORE = 1,
    SLAM_PRIORITY = 1,                 // below estimation (4), the MAVLink and Link tasks (3, 4) and motion (6)
    SLAM_STACK_BYTES = 6144,           // the bench measured 2.7 kB used; the integrated high-water is reported in OPENMBOT_SLAM_STATE
    IDLE_TICKS = 5,
};

static StaticTask_t task_block;

static void slam_task(void *arg) {
    (void)arg;
    uint32_t busy_us = 0;
    for (;;) {
        const int64_t t0 = esp_timer_get_time();
        const int more = slam_svc_iter(t0, busy_us, (uint16_t)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
        const int64_t t1 = esp_timer_get_time();
        busy_us = (uint32_t)(t1 - t0);
        vTaskDelay(more ? 1 : IDLE_TICKS);   // bounded work per call; the delay keeps the idle task and the watchdog fed
    }
}

void openmbot_slam_start(void) {
    slam_feed_init();
    slam_svc_init();
    StackType_t *stack = heap_caps_malloc(SLAM_STACK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (stack != NULL) {
        xTaskCreateStaticPinnedToCore(slam_task, "slam", SLAM_STACK_BYTES / sizeof(StackType_t), NULL, SLAM_PRIORITY, stack, &task_block,
            SLAM_CORE);
    }
}
