# Internal RAM budget

Internal DRAM is the scarce resource of the ESP32 image: Wi-Fi/lwIP, FreeRTOS TCBs and stacks, DMA buffers and every
`_thread` need it, PSRAM (4 MB) is plentiful. On the robot, `idf_heap_info` after boot showed the largest free internal
block at 7288 B and `_thread.start_new_thread` failing with `can't create thread`. Target after boot with Wi-Fi + MAVLink +
Link TCP running: largest free internal block >= 40 KB.

Metric: `native_core.health()['mem']` / `native_core.mem()` = `internal_free`, `internal_largest`, `internal_min`,
`psram_free`, `psram_largest`, `bt_released`; MAVLink `NAMED_VALUE_INT` `om_iram` (largest block) and `om_ifree` at 1 Hz;
`python3 scripts/robot_log.py ROBOT_HOST` prints it and flags values below 40 KB.

## Audit (static `.dram0.bss` of `build-pwr`: 98,152 B; `build-integ2`: 90,872 B)

| Item | Where | Before | After |
|---|---|---|---|
| link_tcp stack | static, internal | 8192 | 8192 (OTA flash writes run on it) |
| board_io task stack | static, internal | 6144 | 6144 (I2C/LCD buffers) |
| mavlink stack | heap, internal | 6144 | 6144 (signature/commands) |
| audio task stack | heap, internal | 8192 | 8192 (I2S) |
| recording stack | static, internal | 4096 | PSRAM (task only copies snapshots into a PSRAM ring; no flash/DMA) |
| recording fault ring (32 x 64 B) | static | 2048 | PSRAM, with the record ring |
| history writer | static | 2216 | PSRAM (`heap_caps_calloc`) |
| imu 4096, estimation 3584, link 3072, power 3072, control 3072, acquisition 3072, odometry 3072 | static stacks | internal | internal (real-time, I2C/UART, or deep/light sleep with the cache off) |
| chassis_sense task (1 Hz ADC) | heap stack | 3072 | merged into the periph task (task gone) |
| periph 4096, hw_reset 4096 (deep sleep) | heap stacks | internal | internal; hw_reset must keep the cache-off sleep path internal |
| Bluetooth controller DRAM (BTDM data/bss, up to ~60 KB) | reserved by `CONFIG_BT_ENABLED` | reserved | returned to the heap at boot while gamepad mode is off (`esp_bt_controller_mem_release`); BTstack task not started |
| `SPIRAM_MALLOC_ALWAYSINTERNAL` | sdkconfig | 8192 | 512: lwIP/mbedTLS/pbuf allocations above 512 B go to PSRAM; explicit INTERNAL/DMA requests, stacks and Wi-Fi RX DMA buffers stay internal |
| Wi-Fi static RX / dynamic RX / dynamic TX buffers | sdkconfig | 10 / 32 / 32 | 8 / 16 / 16 |
| lwIP TCPIP mbox | sdkconfig | 32 | 16 |

Static DRAM saved: 7,280 B (build maps). The other levers act at runtime (BT release, malloc threshold, Wi-Fi caps); their
effect is read from `health()['mem']`/`om_iram` on the robot, not from the map.

Not moved, with the reason: tasks that run flash code (OTA on link/link_tcp, deep sleep in hw_reset, power) because a PSRAM stack
is unusable while the cache is off; real-time loops (control, acquisition, imu, estimation) because PSRAM stack access is slow
with the SPIRAM cache workaround; MicroPython `_thread` stacks (the port allocates them from internal RAM; Python threads write
the filesystem). Python therefore avoids permanent threads: the POST runs synchronously and re-runs use a one-shot thread.

## Guard

`tests/test_ram_budget.py` fails when a static array above 2 KB is added to `firmware/core` without an allow-list entry (each
entry states why it must stay internal); put new large buffers in PSRAM with `heap_caps_malloc(MALLOC_CAP_SPIRAM)`.
`CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY` is deliberately not enabled: it would also move the lwIP/Wi-Fi/BT library bss.

sdkconfig changed (`boards/sdkconfig.openmbot-ram` in the wifi-link patch): build in a fresh build directory.
