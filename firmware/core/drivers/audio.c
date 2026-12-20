/* SPDX-License-Identifier: MIT */
// Speaker TX and microphone RX, see docs/AUDIO.md.
//
// Default speaker: the CyberPi onboard amplifier. The ESP32 continuous DAC channel 0 (GPIO25, 16 kHz
// from the APLL) plays the mono mix converted to centred u8, and the amp enable (0x58 P1_3, active
// high) goes through the board I2C task (board_io_amp). Explicitly saved / runtime-configured data-out
// pins (5, 26, 27) still run the ESP-IDF 5.5 I2S TX channel; dout = -1 disables the speaker.
//
// One task (CPU1, priority 3) owns every audio handle. It creates the channels when sound or the
// microphone is wanted and deletes them after AUDIO_IDLE_US of silence, so a quiet robot has no
// wakeups and an idle amplifier. MicroPython and the speech stream only touch the lock-free PCM
// ring, the note queue and a few flags.

#include <string.h>

#include "driver/dac_continuous.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "py/mphal.h"
#include "py/objstr.h"
#include "py/runtime.h"

#include "audio.h"
#include "board_io.h"
#include "core_state.h"
#include "presentation.h"
#include "motion.h"
#include "audio_synth.h"

enum {
    AUDIO_CORE = 1,
    AUDIO_PRIORITY = 3,
    AUDIO_STACK_BYTES = 8192,
    PCM_RING_SAMPLES = 16384,    // 32 KiB: one second at 16 kHz
    MIC_RING_SAMPLES = 16384,
    DMA_DESCRIPTORS = 6,
    IO_TIMEOUT_MS = 100,
    RETRY_US = 1000000,
    PIN_NONE = -1,
    MIC_PDM_PORT = 0,
    STD_PORT = 1,
    DAC_PIN = 25,
    MIC_MCLK_PIN = 0,
    MIC_CODEC_ADDR = 0x10,
};

#define AUDIO_IDLE_US 5000000LL

typedef struct {
    int bck, ws, dout, din, mic_clk;
    bool mic_pdm;
    bool mic_right;
} pins_t;

// Everything below is allocated on first use so a robot that never makes a sound pays no static DRAM.
static audio_engine_t *E;
static audio_ring_t *mic_ring_p;
static audio_level_t *level_p;
static audio_mic_feat_state_t *mic_feat_p;
#define engine (*E)
#define mic_ring (*mic_ring_p)
#define level (*level_p)
#define mic_feat (*mic_feat_p)
static portMUX_TYPE mic_feat_mux = portMUX_INITIALIZER_UNLOCKED;
static int16_t *pcm_storage;
static int16_t *mic_storage;
static TaskHandle_t task;
static SemaphoreHandle_t producer_lock;
static StaticSemaphore_t producer_lock_buffer;
static volatile int init_state;  // 0 idle, 1 initialising, 2 ready, 3 failed

static portMUX_TYPE pins_mux = portMUX_INITIALIZER_UNLOCKED;
static pins_t pins = {.bck = 13, .ws = 14, .dout = DAC_PIN, .din = 35, .mic_clk = PIN_NONE, .mic_right = true};
static volatile uint32_t pins_gen = 1;
static volatile uint32_t applied_gen;
static volatile int64_t mic_use_us;      // last microphone API use, 0 = off
static volatile int64_t spk_hold_us;     // speaker stays up until this time
static volatile bool release_req;        // drop the hardware now (probe end, pin change)
static volatile bool power_blocked_tx, power_blocked_rx;  // peripheral power API: the I2S channels stay down
static volatile bool tx_up, rx_up, mic_ready;
static volatile int last_err;
static volatile uint32_t mic_overruns;
static portMUX_TYPE park_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t park_until_us;
static atomic_bool park_starting;
static volatile int test_state;  // 0 never run, 1 running, 2 finished

// Task-owned state.
static i2s_chan_handle_t tx_chan, rx_chan;
static dac_continuous_handle_t tx_dac;  // built-in speaker path (GPIO25), NULL when unused
static pins_t active_pins;
static int64_t retry_at_us;
static bool rx_stereo;

static i2c_master_dev_handle_t mic_codec;
static bool mic_codec_active;

static pins_t pins_get(void) {
    portENTER_CRITICAL(&pins_mux);
    pins_t copy = pins;
    portEXIT_CRITICAL(&pins_mux);
    return copy;
}

/* ---- hardware (playback task only) ---- */

static bool cyberpi_mic(const pins_t *p) {
    return !p->mic_pdm && p->din == 35 && p->bck == 13 && p->ws == 14;
}

static esp_err_t mic_codec_write(uint8_t reg, uint8_t value) {
    uint8_t payload[] = {reg, value};
    return i2c_master_transmit(mic_codec, payload, sizeof(payload), 10);
}

static esp_err_t mic_codec_start(void) {
    if (mic_codec == NULL) {
        i2c_master_bus_handle_t bus = board_io_bus();
        if (bus == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
        const i2c_device_config_t config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MIC_CODEC_ADDR,
            .scl_speed_hz = 100000,
        };
        esp_err_t err = i2c_master_bus_add_device(bus, &config, &mic_codec);
        if (err != ESP_OK) {
            return err;
        }
    }

    // ES8218E: reset, slave clocks for 256 fs with 16-bit Philips I2S,
    // power-up timing and the CyberPi analog microphone input.
    static const uint8_t setup[][2] = {
        {0x00, 0x3f}, {0x00, 0x00},
        {0x01, 0x10}, {0x01, 0x00}, {0x01, 0x0f},
        {0x02, 0x01}, {0x03, 0x20}, {0x07, 0x0c},
        {0x0d, 0x30}, {0x0e, 0x20},
        {0x0f, 0x32}, {0x10, 0x18}, {0x11, 0x00},
        {0x14, 0xa0}, {0x18, 0x04}, {0x19, 0x04},
        {0x08, 0x00}, {0x00, 0x80},
    };
    mic_codec_active = true;
    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); ++i) {
        esp_err_t err = mic_codec_write(setup[i][0], setup[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static void hw_down(void) {
    if (tx_dac != NULL) {
        board_io_amp(false);
        dac_continuous_disable(tx_dac);
        dac_continuous_del_channels(tx_dac);
        tx_dac = NULL;
    }
    if (mic_codec_active) {
        mic_codec_write(0x00, 0x00);
        mic_codec_active = false;
    }
    if (tx_chan != NULL) {
        i2s_channel_disable(tx_chan);
        i2s_del_channel(tx_chan);
        tx_chan = NULL;
        if (active_pins.dout >= 0) {
            gpio_reset_pin((gpio_num_t)active_pins.dout);
        }
    }
    if (rx_chan != NULL) {
        i2s_channel_disable(rx_chan);
        i2s_del_channel(rx_chan);
        rx_chan = NULL;
    }
    tx_up = rx_up = false;
}

static i2s_std_config_t std_config(const pins_t *p, bool transmit) {
    i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = !transmit && cyberpi_mic(p) ? MIC_MCLK_PIN : I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)p->bck,
            .ws = (gpio_num_t)p->ws,
            .dout = transmit ? (gpio_num_t)p->dout : I2S_GPIO_UNUSED,
            .din = transmit ? I2S_GPIO_UNUSED : (gpio_num_t)p->din,
        },
    };
    return cfg;
}

// ESP-IDF expands the 8-bit values to 16-bit DMA slots on ESP32.
static esp_err_t dac_up(void) {
    const dac_continuous_config_t cfg = {
        .chan_mask = DAC_CHANNEL_MASK_CH0,
        .desc_num = DMA_DESCRIPTORS,
        .buf_size = AUDIO_BLOCK * 2,
        .freq_hz = AUDIO_RATE,
        .clk_src = DAC_DIGI_CLK_SRC_APLL,
    };
    esp_err_t err = dac_continuous_new_channels(&cfg, &tx_dac);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_continuous_enable(tx_dac);
    if (err != ESP_OK) {
        dac_continuous_del_channels(tx_dac);
        tx_dac = NULL;
        return err;
    }
    uint8_t silence[AUDIO_BLOCK];
    memset(silence, 128, sizeof(silence));
    err = dac_continuous_write(tx_dac, silence, sizeof(silence), NULL, IO_TIMEOUT_MS);
    if (err == ESP_OK && !board_io_amp(true)) {
        return ESP_FAIL;
    }
    return err;
}

static esp_err_t hw_up(bool want_tx, bool want_rx, const pins_t *p) {
    if (want_tx && p->dout == DAC_PIN) {
        esp_err_t err = dac_up();
        if (err != ESP_OK) {
            return err;
        }
        want_tx = false;  // TX is served by the DAC; no I2S TX channel needed
    }
    esp_err_t err = ESP_OK;
    want_tx = want_tx && p->dout >= 0;
    bool rx_std = want_rx && !p->mic_pdm;
    bool rx_pdm = want_rx && p->mic_pdm;
    i2s_chan_config_t cfg = I2S_CHANNEL_DEFAULT_CONFIG(STD_PORT, I2S_ROLE_MASTER);
    cfg.dma_desc_num = DMA_DESCRIPTORS;
    cfg.dma_frame_num = AUDIO_BLOCK;
    cfg.auto_clear_after_cb = true;  // silence, not a repeated buffer, when the DMA runs dry
    if (want_tx || rx_std) {
        err = i2s_new_channel(&cfg, want_tx ? &tx_chan : NULL, rx_std ? &rx_chan : NULL);
        if (err != ESP_OK) {
            return err;
        }
        if (tx_chan != NULL) {
            i2s_std_config_t std = std_config(p, true);
            err = i2s_channel_init_std_mode(tx_chan, &std);
            if (err == ESP_OK) {
                err = i2s_channel_enable(tx_chan);
            }
            if (err != ESP_OK) {
                return err;
            }
        }
        if (rx_chan != NULL) {
            i2s_std_config_t std = std_config(p, false);
            err = i2s_channel_init_std_mode(rx_chan, &std);
            if (err == ESP_OK) {
                err = i2s_channel_enable(rx_chan);
            }
            if (err != ESP_OK) {
                return err;
            }
            if (cyberpi_mic(p) && (err = mic_codec_start()) != ESP_OK) {
                return err;
            }
            rx_stereo = true;
        }
    }
    if (rx_pdm) {
        i2s_chan_config_t pcfg = I2S_CHANNEL_DEFAULT_CONFIG(MIC_PDM_PORT, I2S_ROLE_MASTER);
        pcfg.dma_desc_num = DMA_DESCRIPTORS;
        pcfg.dma_frame_num = AUDIO_BLOCK;
        err = i2s_new_channel(&pcfg, NULL, &rx_chan);
        if (err != ESP_OK) {
            return err;
        }
        i2s_pdm_rx_config_t pdm = {
            .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(AUDIO_RATE),
            .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {
                .clk = (gpio_num_t)(p->mic_clk >= 0 ? p->mic_clk : p->ws),
                .din = (gpio_num_t)p->din,
            },
        };
        err = i2s_channel_init_pdm_rx_mode(rx_chan, &pdm);
        if (err == ESP_OK) {
            err = i2s_channel_enable(rx_chan);
        }
        if (err != ESP_OK) {
            return err;
        }
        rx_stereo = false;
    }
    tx_up = tx_chan != NULL || tx_dac != NULL;
    rx_up = rx_chan != NULL;
    return ESP_OK;
}

static void hw_apply(bool want_tx, bool want_rx, int64_t now) {
    pins_t p = pins_get();
    uint32_t gen = pins_gen;
    bool changed = gen != applied_gen || release_req;
    want_tx = want_tx && !power_blocked_tx;
    want_rx = want_rx && !power_blocked_rx;
    want_tx = want_tx && p.dout >= 0;
    want_rx = want_rx && !(want_tx && p.dout == DAC_PIN && p.mic_pdm);
    if (!changed && want_tx == (tx_chan != NULL || tx_dac != NULL) && want_rx == (rx_chan != NULL)) {
        return;
    }
    hw_down();
    active_pins = p;
    if (now >= retry_at_us && (want_tx || want_rx) && !release_req) {
        esp_err_t err = hw_up(want_tx, want_rx, &p);
        last_err = err;
        if (err != ESP_OK) {
            hw_down();
            retry_at_us = now + RETRY_US;
        }
    }
    if (changed) {
        release_req = false;
        applied_gen = gen;
    }
}

/* ---- task ---- */

static bool park_enabled(int64_t now) {
    portENTER_CRITICAL(&park_mux);
    int64_t until = park_until_us;
    portEXIT_CRITICAL(&park_mux);
    return now < until;
}

static void park_tick(int64_t now, bool enabled, bool *near, int64_t *last_beep) {
    uint32_t period_ms = 0;
    if (enabled && !power_blocked_tx && __atomic_load_n(&test_state, __ATOMIC_ACQUIRE) != 1 &&
            !openmbot_motion_status().maintenance) {
        core_sample_t sonar;
        openmbot_core_snapshot(MBUILD_SONAR, 1, &sonar);
        if (sonar.result == MBUILD_SAMPLE && sonar.receipt_us <= now && now - sonar.receipt_us <= 250000 &&
                openmbot_core_sample_current(MBUILD_SONAR, &sonar, now)) {
            period_ms = audio_park_period_ms(sonar.wire_value, *near);
        }
    }
    *near = period_ms != 0;
    if (!*near) {
        *last_beep = 0;
        return;
    }
    if ((*last_beep && now - *last_beep < 1000 * (int64_t)period_ms) || audio_engine_busy(&engine) ||
            xSemaphoreTake(producer_lock, 0) != pdTRUE) {
        return;
    }
    const audio_note_t note = {
        .hz0 = 1000, .ms = 85, .wave = AUDIO_WAVE_SINE, .amp = 28,
        .attack_ms = 8, .decay_ms = 24, .sustain = 70, .release_ms = 28,
    };
    bool queued = !audio_engine_busy(&engine) && audio_notes_push(&engine.notes, &note);
    xSemaphoreGive(producer_lock);
    if (queued) {
        *last_beep = now;
        openmbot_presentation_sound(1, note.hz0, note.ms);
    }
}

static void audio_task(void *arg) {
    (void)arg;
    int16_t mono[AUDIO_BLOCK];
    int16_t stereo[AUDIO_BLOCK * 2];
    int16_t capture[AUDIO_BLOCK * 2];
    uint8_t dac_out[AUDIO_BLOCK];
    bool dac_tail = false;
    bool park_near = false;
    int64_t last_park_beep = 0;
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (atomic_load(&engine.clear_req)) {
            audio_engine_clear(&engine);
        }
        bool parking = park_enabled(now);
        park_tick(now, parking, &park_near, &last_park_beep);
        bool busy = audio_engine_busy(&engine);
        if (busy) {
            spk_hold_us = now + AUDIO_IDLE_US;
        }
        if (release_req) {
            spk_hold_us = 0;
            mic_use_us = 0;
        }
        bool want_tx = busy || now < spk_hold_us;
        bool want_rx = mic_use_us != 0 && now - mic_use_us < AUDIO_IDLE_US;
        if (!want_rx) {
            mic_ready = false;
        }
        hw_apply(want_tx, want_rx, now);
        if (!busy && dac_tail) {
            dac_tail = false;
            if (tx_dac != NULL) {
                memset(dac_out, 128, sizeof(dac_out));
                dac_continuous_write(tx_dac, dac_out, sizeof(dac_out), NULL, IO_TIMEOUT_MS);
            }
        }
        if (!busy && !want_rx) {
            // Silent: the channel (if still up) outputs zeros by itself. Sleep until a request or the
            // end of the grace period; fully idle means no wakeups at all.
            TickType_t wait = portMAX_DELAY;
            if (tx_chan != NULL || tx_dac != NULL) {
                int64_t left_us = spk_hold_us - now;
                wait = left_us <= 0 ? 0 : pdMS_TO_TICKS(left_us / 1000 + 1);
            }
            if (parking && wait > pdMS_TO_TICKS(20)) {
                wait = pdMS_TO_TICKS(20);
            }
            ulTaskNotifyTake(pdTRUE, wait);
            continue;
        }
        if (busy) {
            audio_mix(&engine, mono, AUDIO_BLOCK);
            if (tx_dac != NULL) {
                for (int i = 0; i < AUDIO_BLOCK; ++i) {
                    dac_out[i] = (uint8_t)(((int32_t)mono[i] + 32768) / 256);
                }
                dac_tail = true;
                esp_err_t err = dac_continuous_write(tx_dac, dac_out, sizeof(dac_out), NULL, IO_TIMEOUT_MS);
                if (err != ESP_OK) {
                    last_err = err;
                }
            } else if (tx_chan != NULL) {
                for (int i = 0; i < AUDIO_BLOCK; ++i) {
                    stereo[2 * i] = stereo[2 * i + 1] = mono[i];
                }
                size_t written;
                i2s_channel_write(tx_chan, stereo, sizeof(stereo), &written, IO_TIMEOUT_MS);
            } else {
                vTaskDelay(1);  // no output hardware: keep the ring draining at roughly real time
                if (!want_rx) {
                    vTaskDelay(pdMS_TO_TICKS(AUDIO_BLOCK * 1000 / AUDIO_RATE));
                }
            }
        }
        if (want_rx) {
            if (rx_chan != NULL) {
                size_t frame_bytes = rx_stereo ? 4 : 2;
                // Drain up to 2 ready blocks when TX is also busy so RX never lags or overruns.
                int max_reads = busy ? 2 : 1;
                for (int r = 0; r < max_reads; ++r) {
                    size_t got = 0;
                    uint32_t timeout = (busy || r > 0) ? 0 : IO_TIMEOUT_MS;
                    i2s_channel_read(rx_chan, capture, AUDIO_BLOCK * frame_bytes, &got, timeout);
                    size_t frames = got / frame_bytes;
                    if (frames == 0) {
                        break;
                    }
                    int64_t rx_us = esp_timer_get_time();
                    if (rx_stereo) {
                        const size_t off = active_pins.mic_right ? 1 : 0;
                        for (size_t i = 0; i < frames; ++i) {
                            mono[i] = capture[2 * i + off];
                        }
                    } else {
                        memcpy(mono, capture, frames * sizeof(int16_t));
                    }
                    if (audio_ring_write(&mic_ring, mono, (uint32_t)frames) < frames) {
                        ++mic_overruns;
                    }
                    if (frames == AUDIO_BLOCK) {
                        portENTER_CRITICAL(&mic_feat_mux);
                        audio_level_push(&level, mono, AUDIO_BLOCK);
                        audio_mic_feat_push(&mic_feat, mono, AUDIO_BLOCK, rx_us);
                        mic_ready = true;  // valid on first 10 ms block (~15 ms cold-start vs 100+ ms)
                        portEXIT_CRITICAL(&mic_feat_mux);
                    }
                }
            } else if (!busy) {
                vTaskDelay(pdMS_TO_TICKS(100));  // hardware down (failed start): do not spin
            }
        }
    }
}

/* ---- saved speaker pin (NVS) and remote test (MAV_CMD_USER_4, hw_command.h) ---- */

static void sleep_ms(uint32_t ms) {  // usable from a non-VM task (mp_hal_delay_ms is not)
    TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

static bool dout_allowed(int pin) {  // the only pins the remote test and the saved setting accept
    return pin == 5 || pin == 25 || pin == 26 || pin == 27;
}

static int saved_pin_read(void) {
    nvs_handle_t handle;
    int8_t value = -1;
    if (nvs_open("openmbot", NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_i8(handle, "spkpin", &value) != ESP_OK) {
            value = -1;
        }
        nvs_close(handle);
    }
    return value;
}

static void saved_pin_write(int pin) {
    nvs_handle_t handle;
    if (nvs_open("openmbot", NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    if (pin < 0) {
        nvs_erase_key(handle, "spkpin");
    } else {
        nvs_set_i8(handle, "spkpin", (int8_t)pin);
    }
    nvs_commit(handle);
    nvs_close(handle);
}

// Applies the saved data-out pin once (first audio use or first query). An explicitly saved pin
// overrides the built-in DAC default (GPIO25); nothing saved keeps the default.
static void load_saved_pin(void) {
    static volatile bool loaded;
    if (loaded) {
        return;
    }
    loaded = true;
    int pin = saved_pin_read();
    if (dout_allowed(pin)) {
        portENTER_CRITICAL(&pins_mux);
        pins.dout = pin;
        ++pins_gen;
        portEXIT_CRITICAL(&pins_mux);
    }
}

/* ---- lifecycle (MicroPython or stream task context) ---- */

static bool ensure(void) {
    int expected = 0;
    if (!__atomic_compare_exchange_n(&init_state, &expected, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (init_state == 1) {
            vTaskDelay(1);
        }
        return init_state == 2;
    }
    audio_synth_init();
    load_saved_pin();
    pcm_storage = heap_caps_malloc(PCM_RING_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    mic_storage = heap_caps_malloc(MIC_RING_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    E = heap_caps_calloc(1, sizeof(*E), MALLOC_CAP_8BIT);
    mic_ring_p = heap_caps_calloc(1, sizeof(*mic_ring_p), MALLOC_CAP_8BIT);
    level_p = heap_caps_calloc(1, sizeof(*level_p), MALLOC_CAP_8BIT);
    mic_feat_p = heap_caps_calloc(1, sizeof(*mic_feat_p), MALLOC_CAP_8BIT);
    if (pcm_storage == NULL || mic_storage == NULL || E == NULL || mic_ring_p == NULL || level_p == NULL || mic_feat_p == NULL) {
        heap_caps_free(pcm_storage);
        heap_caps_free(mic_storage);
        heap_caps_free(E);
        heap_caps_free(mic_ring_p);
        heap_caps_free(level_p);
        heap_caps_free(mic_feat_p);
        pcm_storage = mic_storage = NULL;
        E = NULL;
        mic_ring_p = NULL;
        level_p = NULL;
        mic_feat_p = NULL;
        init_state = 3;
        return false;
    }
    audio_engine_init(&engine, pcm_storage, PCM_RING_SAMPLES);
    audio_ring_init(&mic_ring, mic_storage, MIC_RING_SAMPLES);
    audio_level_init(&level);
    audio_mic_feat_init(&mic_feat);
    producer_lock = xSemaphoreCreateMutexStatic(&producer_lock_buffer);
    task = NULL;
    xTaskCreatePinnedToCore(audio_task, "audio", AUDIO_STACK_BYTES, NULL, AUDIO_PRIORITY, &task, AUDIO_CORE);
    init_state = task != NULL ? 2 : 3;
    return init_state == 2;
}

static void ensure_raise(void) {
    if (!ensure()) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("audio unavailable"));
    }
}

static void wake(void) {
    if (task != NULL) {
        xTaskNotifyGive(task);
    }
}

static void park_start_task(void *arg) {
    (void)arg;
    if (ensure()) {
        wake();
    }
    atomic_store(&park_starting, false);
    vTaskDelete(NULL);
}

bool openmbot_audio_park_lease(uint32_t hold_ms) {
    int state = __atomic_load_n(&init_state, __ATOMIC_ACQUIRE);
    if (hold_ms > 2000 || (hold_ms && state == 3)) {
        return false;
    }
    int64_t until = hold_ms ? esp_timer_get_time() + 1000 * (int64_t)hold_ms : 0;
    portENTER_CRITICAL(&park_mux);
    park_until_us = until;
    portEXIT_CRITICAL(&park_mux);
    if (state == 2) {
        wake();
    } else if (hold_ms && !atomic_exchange(&park_starting, true)) {
        if (xTaskCreatePinnedToCore(park_start_task, "park_start", 4096, NULL, AUDIO_PRIORITY,
                NULL, AUDIO_CORE) != pdPASS) {
            atomic_store(&park_starting, false);
            return false;
        }
    }
    return true;
}

static void touch_mic(void) {
    int64_t now = esp_timer_get_time();
    bool was_off = mic_use_us == 0 || now - mic_use_us >= AUDIO_IDLE_US;
    mic_use_us = now;
    if (was_off) {
        audio_ring_discard(&mic_ring);
        portENTER_CRITICAL(&mic_feat_mux);
        audio_level_init(&level);
        audio_mic_feat_init(&mic_feat);
        mic_ready = false;
        portEXIT_CRITICAL(&mic_feat_mux);
        wake();
    }
}

bool openmbot_audio_mic_keepalive(uint32_t hold_ms) {
    if (hold_ms == 0 || power_blocked_rx || !ensure()) {
        return false;
    }
    int64_t now = esp_timer_get_time();
    int64_t cap_us = AUDIO_IDLE_US;
    int64_t req_us = (int64_t)hold_ms * 1000LL;
    if (req_us > cap_us) {
        req_us = cap_us;
    }
    // Store an adjusted mic_use_us so want_rx stays true for at least req_us.
    int64_t target_mark = now - (cap_us - req_us);
    bool was_off = mic_use_us == 0 || now - mic_use_us >= cap_us;
    if (was_off || target_mark > mic_use_us) {
        mic_use_us = target_mark;
    }
    if (was_off) {
        audio_ring_discard(&mic_ring);
        portENTER_CRITICAL(&mic_feat_mux);
        audio_level_init(&level);
        audio_mic_feat_init(&mic_feat);
        mic_ready = false;
        portEXIT_CRITICAL(&mic_feat_mux);
        wake();
    }
    return true;
}

bool openmbot_audio_mic_features(audio_mic_features_t *out) {
    if (out == NULL || __atomic_load_n(&init_state, __ATOMIC_ACQUIRE) != 2 || !mic_ready) {
        return false;
    }
    portENTER_CRITICAL(&mic_feat_mux);
    *out = mic_feat.latest;
    portEXIT_CRITICAL(&mic_feat_mux);
    return out->seq != 0u;
}

static void wait_applied(uint32_t timeout_ms) {
    for (uint32_t waited = 0; applied_gen != pins_gen && waited < timeout_ms; waited += 5) {
        sleep_ms(5);
    }
}

static void request_release(void) {
    release_req = true;
    ++pins_gen;
    wake();
}

// Peripheral power API (peripherals.c): drop the I2S channels now; `blocked` keeps them down until it is cleared.
void openmbot_audio_power(bool speaker, bool blocked) {
    if (speaker) {
        power_blocked_tx = blocked;
    } else {
        power_blocked_rx = blocked;
    }
    if (init_state == 2) {
        request_release();
    }
}

void openmbot_audio_release(void) {
    if (init_state == 2) {
        request_release();
        for (int waited = 0; applied_gen != pins_gen && waited < 300; waited += 10) {
            vTaskDelay(pdMS_TO_TICKS(10));  // not mp_hal_delay_ms: callable from a non-VM task
        }
    }
}

void openmbot_audio_hw_state(bool *tx, bool *rx, bool *tx_blocked, bool *rx_blocked) {
    *tx = tx_up;
    *rx = rx_up;
    *tx_blocked = power_blocked_tx;
    *rx_blocked = power_blocked_rx;
}

static bool producer_take(void) {
    return xSemaphoreTake(producer_lock, pdMS_TO_TICKS(100)) == pdTRUE;
}

void openmbot_audio_cue(uint16_t from_hz, uint16_t to_hz, uint16_t ms, uint8_t amp) {
    if (power_blocked_tx || !ensure() || xSemaphoreTake(producer_lock, 0) != pdTRUE) {
        return;
    }
    const audio_note_t note = {.hz0 = from_hz, .hz1 = to_hz, .ms = ms, .amp = amp};
    bool queued = audio_notes_push(&engine.notes, &note);
    xSemaphoreGive(producer_lock);
    if (queued) {
        openmbot_presentation_sound(1, note.hz0, note.ms);
        wake();
    }
}

/* ---- producers shared with the stream ---- */

// True between the first PCM chunk of a sound and its end; only the first chunk counts as a sound event
// for the presentation telemetry. Benign race between producers (a counter off by one at worst).
static volatile bool pcm_playing;

size_t openmbot_audio_space_bytes(void) {
    return ensure() ? (size_t)audio_ring_space(&engine.ring) * sizeof(int16_t) : 0;
}

size_t openmbot_audio_feed(const uint8_t *pcm, size_t bytes) {
    if (!ensure() || !producer_take()) {
        return 0;
    }
    int16_t block[128];
    size_t done = 0;
    atomic_store(&engine.ring.ended, false);
    while (done + 1 < bytes) {
        size_t n = (bytes - done) / 2;
        if (n > sizeof(block) / sizeof(block[0])) {
            n = sizeof(block) / sizeof(block[0]);
        }
        memcpy(block, pcm + done, n * 2);
        uint32_t wrote = audio_ring_write(&engine.ring, block, (uint32_t)n);
        done += wrote * 2;
        if (wrote < n) {
            break;
        }
    }
    xSemaphoreGive(producer_lock);
    if (done > 0 && !pcm_playing) {
        openmbot_presentation_sound(3, 0, 0);
        pcm_playing = true;
    }
    wake();
    return done;
}

void openmbot_audio_feed_end(void) {
    pcm_playing = false;
    if (init_state == 2) {
        atomic_store(&engine.ring.ended, true);
        wake();
    }
}

void openmbot_audio_clear_async(void) {
    if (init_state == 2) {
        atomic_store(&engine.clear_req, true);
        wake();
    }
}

bool openmbot_audio_idle(void) {
    return init_state != 2 || !audio_engine_busy(&engine);
}

/* ---- MicroPython bindings ---- */

static mp_obj_t pins_dict(void) {
    pins_t p = pins_get();
    mp_obj_t d = mp_obj_new_dict(0);
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_bck), mp_obj_new_int(p.bck));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_ws), mp_obj_new_int(p.ws));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_dout), mp_obj_new_int(p.dout));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_din), mp_obj_new_int(p.din));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_mic_clk), mp_obj_new_int(p.mic_clk));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_mic_mode), mp_obj_new_str(p.mic_pdm ? "pdm" : "i2s", 3));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_mic_slot), mp_obj_new_str(p.mic_right ? "right" : "left", p.mic_right ? 5 : 4));
    return d;
}

static int pin_arg(mp_obj_t obj, bool output, bool allow_none) {
    mp_int_t pin = mp_obj_get_int(obj);
    if (pin < 0) {
        if (!allow_none) {
            mp_raise_ValueError(MP_ERROR_TEXT("pin required"));
        }
        return PIN_NONE;
    }
    if (!GPIO_IS_VALID_GPIO(pin) || (output && !GPIO_IS_VALID_OUTPUT_GPIO(pin))) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid pin"));
    }
    return (int)pin;
}

// audio_pins(dout=, din=, mic_mode=, bck=, ws=, mic_clk=, mic_slot=) -> current settings.
// dout/mic_clk -1 clears them. Changing a pin releases the hardware; it is re-acquired on use.
static mp_obj_t audio_pins_fn(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { A_DOUT, A_DIN, A_MODE, A_BCK, A_WS, A_CLK, A_SLOT };
    static const mp_arg_t allowed[] = {
        {MP_QSTR_dout, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_din, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_mic_mode, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_bck, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_ws, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_mic_clk, MP_ARG_OBJ, {.u_obj = mp_const_none}},
        {MP_QSTR_mic_slot, MP_ARG_OBJ, {.u_obj = mp_const_none}},
    };
    mp_arg_val_t a[MP_ARRAY_SIZE(allowed)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed), allowed, a);
    ensure_raise();
    pins_t p = pins_get();
    if (a[A_DOUT].u_obj != mp_const_none) {
        p.dout = pin_arg(a[A_DOUT].u_obj, true, true);
    }
    if (a[A_DIN].u_obj != mp_const_none) {
        p.din = pin_arg(a[A_DIN].u_obj, false, false);
    }
    if (a[A_BCK].u_obj != mp_const_none) {
        p.bck = pin_arg(a[A_BCK].u_obj, true, false);
    }
    if (a[A_WS].u_obj != mp_const_none) {
        p.ws = pin_arg(a[A_WS].u_obj, true, false);
    }
    if (a[A_CLK].u_obj != mp_const_none) {
        p.mic_clk = pin_arg(a[A_CLK].u_obj, true, true);
    }
    if (a[A_MODE].u_obj != mp_const_none) {
        const char *mode = mp_obj_str_get_str(a[A_MODE].u_obj);
        if (strcmp(mode, "pdm") == 0) {
            p.mic_pdm = true;
        } else if (strcmp(mode, "i2s") == 0) {
            p.mic_pdm = false;
        } else {
            mp_raise_ValueError(MP_ERROR_TEXT("mic_mode is 'i2s' or 'pdm'"));
        }
    }
    if (a[A_SLOT].u_obj != mp_const_none) {
        const char *slot = mp_obj_str_get_str(a[A_SLOT].u_obj);
        if (strcmp(slot, "left") != 0 && strcmp(slot, "right") != 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("mic_slot is 'left' or 'right'"));
        }
        p.mic_right = slot[0] == 'r';
    }
    pins_t old = pins_get();
    if (memcmp(&old, &p, sizeof(p)) != 0) {
        portENTER_CRITICAL(&pins_mux);
        pins = p;
        ++pins_gen;
        portEXIT_CRITICAL(&pins_mux);
        wake();
        wait_applied(300);
    }
    return pins_dict();
}
MP_DEFINE_CONST_FUN_OBJ_KW(openmbot_audio_pins_obj, 0, audio_pins_fn);

// audio_tone(hz, ms, wave=0, hz_end=0, amp=100, attack_ms=0, decay_ms=0, sustain=0, release_ms=0) -> queued
static mp_obj_t audio_tone_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    audio_note_t note = {
        .hz0 = (uint16_t)mp_obj_get_int(args[0]),
        .ms = (uint16_t)mp_obj_get_int(args[1]),
        .amp = 100,
    };
    mp_int_t v[7] = {0, 0, 100, 0, 0, 0, 0};
    for (size_t i = 2; i < n_args && i < 9; ++i) {
        v[i - 2] = mp_obj_get_int(args[i]);
    }
    if (note.ms == 0 || v[0] < 0 || v[0] >= AUDIO_WAVE_COUNT || v[1] < 0 || v[1] > 8000 || (int)note.hz0 > 8000) {
        mp_raise_ValueError(MP_ERROR_TEXT("tone out of range"));
    }
    note.wave = (uint8_t)v[0];
    note.hz1 = (uint16_t)v[1];
    note.amp = (uint8_t)(v[2] > 100 ? 100 : (v[2] < 0 ? 0 : v[2]));
    note.attack_ms = (uint16_t)v[3];
    note.decay_ms = (uint16_t)v[4];
    note.sustain = (uint8_t)(v[5] > 100 ? 100 : (v[5] < 0 ? 0 : v[5]));
    note.release_ms = (uint16_t)v[6];
    if (!producer_take()) {
        return mp_const_false;
    }
    bool queued = audio_notes_push(&engine.notes, &note);
    xSemaphoreGive(producer_lock);
    if (queued) {
        openmbot_presentation_sound(1, note.hz0, note.ms);
    }
    wake();
    return mp_obj_new_bool(queued);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_audio_tone_obj, 2, 9, audio_tone_fn);

// audio_play(pcm, rate=16000, end=True) -> input samples consumed (less than len when the ring is full).
// pcm is little-endian signed 16-bit mono; other rates are linearly resampled to 16 kHz.
static mp_obj_t audio_play_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    mp_buffer_info_t buf;
    mp_get_buffer_raise(args[0], &buf, MP_BUFFER_READ);
    mp_int_t rate = n_args > 1 ? mp_obj_get_int(args[1]) : AUDIO_RATE;
    bool end = n_args > 2 ? mp_obj_is_true(args[2]) : true;
    if (rate < 4000 || rate > 48000) {
        mp_raise_ValueError(MP_ERROR_TEXT("rate 4000..48000"));
    }
    const uint8_t *src = buf.buf;
    uint32_t in_n = (uint32_t)(buf.len / 2);
    if (!producer_take()) {
        return mp_obj_new_int(0);
    }
    uint32_t space = audio_ring_space(&engine.ring);
    uint64_t fit = (uint64_t)space * (uint32_t)rate / AUDIO_RATE;
    uint32_t take = in_n < fit ? in_n : (uint32_t)fit;
    uint32_t out_n = (uint32_t)((uint64_t)take * AUDIO_RATE / (uint32_t)rate);
    atomic_store(&engine.ring.ended, false);
    if (rate == AUDIO_RATE) {
        // Fast path for native 16 kHz PCM: no per-sample 64-bit division or interpolation.
        if (((uintptr_t)src & 1u) == 0u) {
            audio_ring_write(&engine.ring, (const int16_t *)src, take);
        } else {
            int16_t block[128];
            uint32_t j = 0;
            while (j < take) {
                uint32_t m = take - j < 128 ? take - j : 128;
                memcpy(block, src + j * 2, m * 2);
                audio_ring_write(&engine.ring, block, m);
                j += m;
            }
        }
    } else {
        int16_t block[128];
        uint32_t j = 0;
        while (j < out_n) {
            uint32_t m = out_n - j < 128 ? out_n - j : 128;
            for (uint32_t k = 0; k < m; ++k) {
                uint64_t pos = (uint64_t)(j + k) * (uint32_t)rate * 65536u / AUDIO_RATE;
                uint32_t i0 = (uint32_t)(pos >> 16);
                uint32_t i1 = i0 + 1 < take ? i0 + 1 : i0;
                int16_t s0, s1;
                memcpy(&s0, src + i0 * 2, 2);
                memcpy(&s1, src + i1 * 2, 2);
                int32_t frac = (int32_t)(pos & 0xFFFF);
                block[k] = (int16_t)(s0 + (((int32_t)s1 - s0) * frac >> 16));
            }
            audio_ring_write(&engine.ring, block, m);
            j += m;
        }
    }
    if (end && take == in_n) {
        atomic_store(&engine.ring.ended, true);
    }
    xSemaphoreGive(producer_lock);
    if (take > 0 && !pcm_playing) {
        openmbot_presentation_sound(2, 0, 0);
    }
    pcm_playing = !(end && take == in_n);
    wake();
    return mp_obj_new_int_from_uint(take);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_audio_play_obj, 1, 3, audio_play_fn);

// Asks the task to drop queued sound and waits (briefly) until it did, so a following play or tone
// is not swallowed by the clear.
static void clear_sync(void) {
    atomic_store(&engine.clear_req, true);
    wake();
    for (int waited = 0; atomic_load(&engine.clear_req) && waited < 200; waited += 2) {
        sleep_ms(2);
    }
}

static mp_obj_t audio_stop_fn(void) {
    if (init_state == 2) {
        clear_sync();
    }
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_audio_stop_obj, audio_stop_fn);

// audio_volume([percent]) -> percent
static mp_obj_t audio_volume_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    if (n_args > 0) {
        mp_int_t v = mp_obj_get_int(args[0]);
        audio_engine_set_volume(&engine, v < 0 ? 0 : (uint32_t)v);
    }
    return mp_obj_new_int_from_uint(audio_engine_volume(&engine));
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_audio_volume_obj, 0, 1, audio_volume_fn);

static mp_obj_t audio_status_fn(void) {
    mp_obj_t d = mp_obj_new_dict(0);
    bool up = init_state == 2;
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_running), mp_obj_new_bool(up));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_busy), mp_obj_new_bool(up && audio_engine_busy(&engine)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_tx), mp_obj_new_bool(tx_up));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_rx), mp_obj_new_bool(rx_up));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_volume), mp_obj_new_int_from_uint(up ? audio_engine_volume(&engine) : 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_buffered), mp_obj_new_int_from_uint(up ? audio_ring_count(&engine.ring) : 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_notes), mp_obj_new_int_from_uint(up ? audio_notes_pending(&engine.notes) : 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_underruns), mp_obj_new_int_from_uint(up ? atomic_load(&engine.underruns) : 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_mic_overruns), mp_obj_new_int_from_uint(mic_overruns));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_error), mp_obj_new_int(last_err));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_pins), pins_dict());
    return d;
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_audio_status_obj, audio_status_fn);

static void wait_idle(uint32_t timeout_ms) {
    for (uint32_t waited = 0; !openmbot_audio_idle() && waited < timeout_ms; waited += 10) {
        sleep_ms(10);
    }
}

// Pins that firmware already uses; probing them needs force=True (26 is the LCD SPI MISO).
static bool pin_in_use(int pin) {
    static const uint8_t used[] = {0, 2, 4, 12, 15, 18, 19, 21, 26};
    for (size_t i = 0; i < sizeof(used); ++i) {
        if (used[i] == pin) {
            return true;
        }
    }
    return false;
}

// Plays one tone on `pin` (tone skipped when ms == 0). With `keep` the pin stays configured, otherwise the previous
// one is restored. Releases the hardware afterwards. Callable from a non-VM task. Assumes ensure() succeeded.
static void run_probe(int pin, int hz, int ms, bool keep) {
    pins_t saved = pins_get();
    portENTER_CRITICAL(&pins_mux);
    pins.dout = pin;
    ++pins_gen;
    portEXIT_CRITICAL(&pins_mux);
    if (ms > 0) {
        wake();
        wait_applied(300);
        clear_sync();
        audio_note_t note = {.hz0 = (uint16_t)hz, .ms = (uint16_t)ms, .amp = 100, .wave = AUDIO_WAVE_SINE};
        if (producer_take()) {
            audio_notes_push(&engine.notes, &note);
            xSemaphoreGive(producer_lock);
        }
        wake();
        sleep_ms(20);
        wait_idle((uint32_t)ms + 500);
        sleep_ms(120);  // DMA tail
    }
    if (!keep) {
        portENTER_CRITICAL(&pins_mux);
        pins = saved;
        portEXIT_CRITICAL(&pins_mux);
    }
    request_release();
    wait_applied(300);
}

// audio_probe_tone(dout_pin, hz=1000, ms=600, force=False): sound a tone on one candidate data-out
// pin, then release the hardware and restore the configured pin.
static mp_obj_t audio_probe_tone_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    int pin = pin_arg(args[0], true, false);
    mp_int_t hz = n_args > 1 ? mp_obj_get_int(args[1]) : 1000;
    mp_int_t ms = n_args > 2 ? mp_obj_get_int(args[2]) : 600;
    bool force = n_args > 3 && mp_obj_is_true(args[3]);
    if (hz < 50 || hz > 8000 || ms < 50 || ms > 5000) {
        mp_raise_ValueError(MP_ERROR_TEXT("hz 50..8000, ms 50..5000"));
    }
    if (pin_in_use(pin) && !force) {
        mp_raise_ValueError(MP_ERROR_TEXT("pin used by firmware: pass force=True"));
    }
    if (pin == pins_get().bck || pin == pins_get().ws) {
        mp_raise_ValueError(MP_ERROR_TEXT("pin is the I2S clock"));
    }
    run_probe(pin, (int)hz, (int)ms, false);
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_audio_probe_tone_obj, 1, 4, audio_probe_tone_fn);

// mic_level() -> RMS (0..32767) of the rolling window (valid after first 10 ms block). Starts the microphone on first use.
static mp_obj_t mic_level_fn(void) {
    ensure_raise();
    touch_mic();
    for (int waited = 0; !mic_ready && waited < 300; waited += 5) {
        mp_hal_delay_ms(5);
    }
    if (!mic_ready) {
        return MP_OBJ_NEW_SMALL_INT(0);
    }
    audio_level_t snap;
    portENTER_CRITICAL(&mic_feat_mux);
    snap = level;
    portEXIT_CRITICAL(&mic_feat_mux);
    return mp_obj_new_int_from_uint(audio_level_rms(&snap));
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_mic_level_obj, mic_level_fn);

// mic_features() -> (rms, peak, hf, b0, b1, b2, b3, seq, stamp_us) for the newest 10 ms DMA block.
static mp_obj_t mic_features_fn(void) {
    ensure_raise();
    touch_mic();
    for (int waited = 0; !mic_ready && waited < 100; waited += 5) {
        mp_hal_delay_ms(5);
    }
    audio_mic_features_t f = {0};
    openmbot_audio_mic_features(&f);
    mp_obj_t items[9] = {
        MP_OBJ_NEW_SMALL_INT(f.rms),
        MP_OBJ_NEW_SMALL_INT(f.peak),
        MP_OBJ_NEW_SMALL_INT(f.hf),
        MP_OBJ_NEW_SMALL_INT(f.band[0]),
        MP_OBJ_NEW_SMALL_INT(f.band[1]),
        MP_OBJ_NEW_SMALL_INT(f.band[2]),
        MP_OBJ_NEW_SMALL_INT(f.band[3]),
        mp_obj_new_int_from_uint(f.seq),
        mp_obj_new_int_from_ll(f.stamp_us),
    };
    return mp_obj_new_tuple(9, items);
}
MP_DEFINE_CONST_FUN_OBJ_0(openmbot_mic_features_obj, mic_features_fn);

// mic_read(n_samples, flush=False) -> bytes (s16le, 16 kHz); returns what is buffered, never blocks.
static mp_obj_t mic_read_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    mp_int_t want = mp_obj_get_int(args[0]);
    if (want < 0 || want > MIC_RING_SAMPLES) {
        mp_raise_ValueError(MP_ERROR_TEXT("n_samples out of range"));
    }
    touch_mic();
    if (n_args > 1 && mp_obj_is_true(args[1])) {
        audio_ring_discard(&mic_ring);
    }
    uint32_t n = audio_ring_count(&mic_ring);
    n = n < (uint32_t)want ? n : (uint32_t)want;
    vstr_t vstr;
    vstr_init_len(&vstr, n * 2);
    uint32_t done = 0;
    if (n > 0 && ((uintptr_t)vstr.buf & 1u) == 0u) {
        // Direct copy from PSRAM ring into Python bytes buffer (no intermediate stack bounce).
        done = audio_ring_read(&mic_ring, (int16_t *)vstr.buf, n);
    } else {
        int16_t block[128];
        while (done < n) {
            uint32_t m = n - done < 128 ? n - done : 128;
            m = audio_ring_read(&mic_ring, block, m);
            if (m == 0) {
                break;
            }
            memcpy(vstr.buf + done * 2, block, m * 2);
            done += m;
        }
    }
    vstr.len = done * 2;
    return mp_obj_new_bytes_from_vstr(&vstr);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_mic_read_obj, 1, 2, mic_read_fn);

// mic_probe(mode, windows=5, window_ms=200) -> tuple of RMS values. Speak or clap meanwhile; the
// right mode shows clearly larger values than silence, the wrong one stays near 0 or constant noise.
static mp_obj_t mic_probe_fn(size_t n_args, const mp_obj_t *args) {
    ensure_raise();
    const char *mode = mp_obj_str_get_str(args[0]);
    bool pdm = strcmp(mode, "pdm") == 0;
    if (!pdm && strcmp(mode, "i2s") != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("mode is 'i2s' or 'pdm'"));
    }
    mp_int_t windows = n_args > 1 ? mp_obj_get_int(args[1]) : 5;
    mp_int_t window_ms = n_args > 2 ? mp_obj_get_int(args[2]) : 200;
    if (windows < 1 || windows > 20 || window_ms < 100 || window_ms > 2000) {
        mp_raise_ValueError(MP_ERROR_TEXT("windows 1..20, window_ms 100..2000"));
    }
    pins_t saved = pins_get();
    portENTER_CRITICAL(&pins_mux);
    pins.mic_pdm = pdm;
    ++pins_gen;
    portEXIT_CRITICAL(&pins_mux);
    wake();
    wait_applied(300);
    touch_mic();
    mp_hal_delay_ms(150);  // first full 100 ms window
    mp_obj_t items[20];
    for (mp_int_t i = 0; i < windows; ++i) {
        mp_hal_delay_ms((uint32_t)window_ms);
        touch_mic();
        uint32_t rms = 0;
        if (mic_ready) {
            audio_level_t snap;
            portENTER_CRITICAL(&mic_feat_mux);
            snap = level;
            portEXIT_CRITICAL(&mic_feat_mux);
            rms = audio_level_rms(&snap);
        }
        items[i] = mp_obj_new_int_from_uint(rms);
    }
    portENTER_CRITICAL(&pins_mux);
    pins = saved;
    portEXIT_CRITICAL(&pins_mux);
    request_release();
    wait_applied(300);
    return mp_obj_new_tuple((size_t)windows, items);
}
MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(openmbot_mic_probe_obj, 1, 3, mic_probe_fn);

/* ---- remote speaker-pin test (MAV_CMD_USER_4) ---- */

static volatile int test_err;    // I2S error of the last finished test (0 = ok)
static struct {
    int pin, hz, ms;
    bool keep;
} test_args;

static void test_task(void *arg) {
    (void)arg;
    int pin = test_args.pin;
    if (pin < 0) {
        portENTER_CRITICAL(&pins_mux);
        pins.dout = PIN_NONE;
        ++pins_gen;
        portEXIT_CRITICAL(&pins_mux);
        request_release();
        saved_pin_write(-1);
        test_err = 0;
    } else {
        last_err = 0;
        run_probe(pin, test_args.hz, test_args.ms, test_args.keep);
        if (test_args.keep) {
            saved_pin_write(pin);
        }
        test_err = last_err;
    }
    __atomic_store_n(&test_state, 2, __ATOMIC_RELEASE);
    vTaskDelete(NULL);
}

int openmbot_audio_test_request(int pin, int hz, int ms, bool keep) {
    const bool clear = pin < 0;
    if ((!clear && !dout_allowed(pin)) || (clear && (!keep || ms != 0))
            || (ms != 0 && (hz < 50 || hz > 8000 || ms < 50 || ms > 5000))
            || (ms == 0 && !keep)) {
        return 3;
    }
    openmbot_motion_status_t motion = openmbot_motion_status();
    if (motion.owner != 0 || motion.driving) {
        return 1;
    }
    if (!ensure()) {
        return 2;
    }
    int expected = __atomic_load_n(&test_state, __ATOMIC_ACQUIRE);
    if (expected == 1 || !__atomic_compare_exchange_n(&test_state, &expected, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return 1;
    }
    test_args.pin = pin;
    test_args.hz = hz;
    test_args.ms = ms;
    test_args.keep = keep;
    if (xTaskCreate(test_task, "audio_test", 4096, NULL, 2, NULL) != pdPASS) {
        __atomic_store_n(&test_state, 2, __ATOMIC_RELEASE);
        return 2;
    }
    return 0;
}

int openmbot_audio_dout(void) {
    load_saved_pin();
    return pins_get().dout;
}

int openmbot_audio_last_error(void) {
    return last_err;
}

int openmbot_audio_test_result(void) {
    return __atomic_load_n(&test_state, __ATOMIC_ACQUIRE) == 1 ? -1 : test_err;
}
