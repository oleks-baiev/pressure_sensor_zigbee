#pragma once

#include "esp_zigbee.h"
#include "ezbee/nwk.h"

#define PRESSURE_ZIGBEE_PRIMARY_CHANNEL_MASK   (1U << 11)
#define PRESSURE_ZIGBEE_SECONDARY_CHANNEL_MASK 0U

#define PRESSURE_SENSOR_ENDPOINT 10

#define PRESSURE_MIN_VALUE 0
#define PRESSURE_MAX_VALUE 1000

#define PRESSURE_SENSOR_MANUFACTURER_NAME "PressureSensor"
#define PRESSURE_SENSOR_MODEL_IDENTIFIER  "ESP32C6_PRESSURE"

#define PRESSURE_ZIGBEE_DEFAULT_CONFIG() \
    { \
        .device_config = { \
            .device_type = EZB_NWK_DEVICE_TYPE_END_DEVICE, \
            .install_code_policy = false, \
            .zed_config = { \
                .ed_timeout = EZB_NWK_ED_TIMEOUT_64MIN, \
                .keep_alive = 4000, \
            }, \
        }, \
        .platform_config = { \
            .storage_partition_name = "nvs", \
            .radio_config = { \
                .radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE, \
            }, \
        }, \
    }
