/* SPDX-License-Identifier: MIT */
/* BTstack configuration for the OpenMBot DualShock 4 host (docs/GAMEPAD.md). The stock ESP32
 * port sizes its HCI buffers for Ethernet-over-Bluetooth (20 x 1 KB ACL packets, 24 KB of static
 * DRAM) and enables Mesh and audio; a HID host needs none of that. DRAM is the scarce resource
 * next to Wi-Fi, so everything here is sized to the DS4 (input reports are under 100 bytes). */
#ifndef OPENMBOT_BTSTACK_CONFIG_H
#define OPENMBOT_BTSTACK_CONFIG_H

#define HAVE_ASSERT
#define HAVE_BTSTACK_STDIN
#define HAVE_EMBEDDED_TIME_MS
#define HAVE_FREERTOS_INCLUDE_PREFIX
#define HAVE_FREERTOS_TASK_NOTIFICATIONS
#define HAVE_HAL_UART_BUFFERS
#define HAVE_MALLOC

/* Enabling host flow control on the original ESP32 prevented L2CAP replies on the CyberPi.
 * Leave it disabled, matching the effective settings of the upstream ESP32 build. */

#define ENABLE_LOG_ERROR
#define ENABLE_PRINTF_HEXDUMP  /* hci_dump_embedded_stdout.c is compiled by the port and requires it */

#include "sdkconfig.h"
#include "esp_idf_version.h"

#define ENABLE_CLASSIC
#define ENABLE_BLE
#define ENABLE_CROSS_TRANSPORT_KEY_DERIVATION
#define NVM_NUM_LINK_KEYS 4

#define ENABLE_ATT_DELAYED_RESPONSE
#define ENABLE_LE_CENTRAL
#define ENABLE_LE_PERIPHERAL
#define ENABLE_LE_DATA_LENGTH_EXTENSION
#define ENABLE_LE_SECURE_CONNECTIONS
#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 2)) && defined(CONFIG_BT_SMP_CRYPTO_STACK_TINYCRYPT)
#define HAVE_ESP_IDF_TINYCRYPT_ECC_P256
#else
#define ENABLE_MICRO_ECC_FOR_LE_SECURE_CONNECTIONS
#endif
#define NVM_NUM_DEVICE_DB_ENTRIES 4

/* The port's CMake compiles src/mesh unconditionally, and those files need the Mesh switches to
 * build. Nothing references them, so the linker drops the code; they allocate no static memory. */
#define ENABLE_MESH
#define ENABLE_MESH_ADV_BEARER
#define ENABLE_MESH_GATT_BEARER
#define ENABLE_MESH_PB_ADV
#define ENABLE_MESH_PB_GATT
#define ENABLE_MESH_PROVISIONER
#define ENABLE_MESH_PROXY_SERVER
#define MAX_NR_MESH_SUBNETS 2
#define MAX_NR_MESH_TRANSPORT_KEYS 16
#define MAX_NR_MESH_VIRTUAL_ADDRESSES 16
#define MAX_NR_MESH_NETWORK_KEYS (MAX_NR_MESH_SUBNETS + 1)

#define HCI_ACL_PAYLOAD_SIZE 400
#define HCI_HOST_ACL_PACKET_LEN 400
#define HCI_HOST_ACL_PACKET_NUM 8
#define HCI_HOST_SCO_PACKET_LEN 0
#define HCI_HOST_SCO_PACKET_NUM 0

#endif
