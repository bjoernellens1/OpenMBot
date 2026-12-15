// Boot-time runner of the SLAM bench (OPENMBOT_SLAM_BENCH image only). One task, started from app_main, waits for the system to settle,
// replays the frozen sweeps once and keeps the result in RAM for the read-only OTA op 0x12 (docs/SLAM.md, "On-device bench").
// It runs only when this boot is pending verification (an image installed by OTA and never confirmed): any reset then rolls back to the
// previous slot, and a USB-flashed or confirmed image never runs it. It never touches motion, the Link or the SLAM runtime wiring.
#include <string.h>

#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

#include "slam_bench.h"
#include "slam_bench_task.h"

#define BENCH_STACK 6144
#define BENCH_DELAY_MS 20000       // after boot: Wi-Fi up, MicroPython main.py done; the numbers do not depend on it (timed calls run atomically)
#define BENCH_PRIORITY 3
#define BENCH_CORE 1

static slam_bench_result_t result;
// The pinned bench task fills `result` and then publishes DONE with a release store; the OTA reader (Link TCP task, other core) loads the state
// with acquire and copies the result only after seeing DONE. volatile alone does not order the struct writes against the flag.
static uint8_t state = OPENMBOT_SLAM_BENCH_WAITING;
#define STATE_PUBLISH(v) __atomic_store_n(&state, (uint8_t)(v), __ATOMIC_RELEASE)

static void bench_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(BENCH_DELAY_MS));
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state;
    if (running == NULL || esp_ota_get_state_partition(running, &ota_state) != ESP_OK || ota_state != ESP_OTA_IMG_PENDING_VERIFY) {
        STATE_PUBLISH(OPENMBOT_SLAM_BENCH_SKIPPED);
        vTaskDelete(NULL);
        return;
    }
    STATE_PUBLISH(OPENMBOT_SLAM_BENCH_RUNNING);
    slam_bench_run(1, &result);
    result.stack_total = BENCH_STACK;
    STATE_PUBLISH(OPENMBOT_SLAM_BENCH_DONE);   // after the last write to result
    vTaskDelete(NULL);
}

void openmbot_slam_bench_start(void) {
    memset(&result, 0, sizeof result);
    if (xTaskCreatePinnedToCore(bench_task, "slam_bench", BENCH_STACK, NULL, BENCH_PRIORITY, NULL, BENCH_CORE) != pdPASS) {
        STATE_PUBLISH(OPENMBOT_SLAM_BENCH_SKIPPED);
    }
}

uint8_t openmbot_slam_bench_state(void) { return __atomic_load_n(&state, __ATOMIC_ACQUIRE); }
const slam_bench_result_t *openmbot_slam_bench_result(void)   // call only after openmbot_slam_bench_state() returned DONE
 { return &result; }
