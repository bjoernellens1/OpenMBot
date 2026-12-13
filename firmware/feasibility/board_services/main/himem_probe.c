/* SPDX-License-Identifier: MIT */
#include "himem_probe.h"

#include <stdbool.h>
#include <stdint.h>
#include "esp32/himem.h"
#include "esp_psram.h"

static esp_err_t verify_bank(esp_himem_handle_t memory, esp_himem_rangehandle_t window,
        unsigned page, bool write) {
    void *base = NULL;
    esp_err_t error = esp_himem_map(memory, window, page * ESP_HIMEM_BLKSZ, 0,
        ESP_HIMEM_BLKSZ, 0, &base);
    if (error != ESP_OK) {
        return error;
    }

    uint32_t *array = base;
    const uint32_t tag = page ? UINT32_C(0xe197ae50) : UINT32_C(0x62d424ab);
    for (size_t i = 0; i < ESP_HIMEM_BLKSZ / sizeof(*array); ++i) {
        if (write) {
            array[i] = tag ^ (uint32_t)i;
        } else if (array[i] != (tag ^ (uint32_t)i)) {
            error = ESP_ERR_INVALID_CRC;
            break;
        }
    }
    esp_err_t unmapped = esp_himem_unmap(window, base, ESP_HIMEM_BLKSZ);
    return error == ESP_OK ? unmapped : error;
}

openmbot_himem_report_t openmbot_himem_probe(void) {
    openmbot_himem_report_t report = { .result = ESP_ERR_NOT_SUPPORTED };
    if (!esp_psram_is_initialized()) {
        return report;
    }
    report.psram_bytes = esp_psram_get_size();
    report.high_bytes = esp_himem_get_phys_size();
    report.free_bytes = esp_himem_get_free_size();
    report.free_after = report.free_bytes;
    report.window_bytes = esp_himem_reserved_area_size();
    if (report.free_bytes < ESP_HIMEM_BLKSZ || report.window_bytes < ESP_HIMEM_BLKSZ) {
        return report;
    }

    report.banks = report.free_bytes >= 2 * ESP_HIMEM_BLKSZ ? 2 : 1;
    esp_himem_handle_t memory;
    esp_himem_rangehandle_t window;
    report.result = esp_himem_alloc(report.banks * ESP_HIMEM_BLKSZ, &memory);
    if (report.result != ESP_OK) {
        return report;
    }
    report.result = esp_himem_alloc_map_range(ESP_HIMEM_BLKSZ, &window);
    if (report.result == ESP_OK) {
        for (unsigned step = 0; step < 2 * report.banks && report.result == ESP_OK; ++step) {
            report.result = verify_bank(memory, window, step % report.banks, step < report.banks);
        }
        esp_err_t released = esp_himem_free_map_range(window);
        if (report.result == ESP_OK) {
            report.result = released;
        }
    }
    esp_err_t released = esp_himem_free(memory);
    if (report.result == ESP_OK) {
        report.result = released;
    }
    report.free_after = esp_himem_get_free_size();
    return report;
}
