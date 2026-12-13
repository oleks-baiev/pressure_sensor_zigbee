
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "esp_zigbee.h"
#include "ezbee/zha.h"

#include "main.h"

static const char *TAG = "PRESSURE_SENSOR";

static bool zigbee_app_signal_handler(const ezb_app_signal_t *app_signal);
static esp_err_t zigbee_setup_commissioning(void);
static esp_err_t zigbee_create_pressure_sensor_device(void);
static void pressure_sensor_update_value(int16_t pressure_value);
static void pressure_test_task(void *arg);


// --------------------------------------------------
// Zigbee application signal handler
// --------------------------------------------------

static bool zigbee_app_signal_handler(const ezb_app_signal_t *app_signal)
{
    ezb_app_signal_type_t signal_type =
        ezb_app_signal_get_type(app_signal);

    switch (signal_type) {

    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initializing Zigbee stack");

        ezb_bdb_start_top_level_commissioning(
            EZB_BDB_MODE_INITIALIZATION
        );
        break;

    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT: {

        ezb_bdb_comm_status_t status =
            *((ezb_bdb_comm_status_t *)
                ezb_app_signal_get_params(app_signal));

        if (status == EZB_BDB_STATUS_SUCCESS) {

            if (ezb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Starting network steering");

                ezb_bdb_start_top_level_commissioning(
                    EZB_BDB_MODE_NETWORK_STEERING
                );
            }

        } else {
            ESP_LOGW(TAG, "Zigbee startup failed: 0x%02x", status);
        }

        break;
    }

    case EZB_BDB_SIGNAL_STEERING: {

        ezb_bdb_comm_status_t status =
            *((ezb_bdb_comm_status_t *)
                ezb_app_signal_get_params(app_signal));

        if (status == EZB_BDB_STATUS_SUCCESS) {

            ezb_extpanid_t extended_pan_id;
            ezb_nwk_get_extended_panid(&extended_pan_id);

            ESP_LOGI(TAG,
                     "Joined network: PAN ID 0x%04hx, "
                     "channel %d, short address 0x%04hx",
                     ezb_nwk_get_panid(),
                     ezb_nwk_get_current_channel(),
                     ezb_nwk_get_short_address());

        } else {
            ESP_LOGW(TAG, "Network steering failed: 0x%02x", status);
        }

        break;
    }

    default:
        break;
    }

    return true;
}


// --------------------------------------------------
// Zigbee commissioning configuration
// --------------------------------------------------

static esp_err_t zigbee_setup_commissioning(void)
{
    ezb_aps_secur_enable_distributed_security(false);

    ESP_ERROR_CHECK(
        ezb_bdb_set_primary_channel_set(
            PRESSURE_ZIGBEE_PRIMARY_CHANNEL_MASK
        )
    );

    ESP_ERROR_CHECK(
        ezb_bdb_set_secondary_channel_set(
            PRESSURE_ZIGBEE_SECONDARY_CHANNEL_MASK
        )
    );

    return ESP_OK;
}


// --------------------------------------------------
// Create pressure sensor Zigbee device
// --------------------------------------------------

static esp_err_t zigbee_create_pressure_sensor_device(void)
{
    ezb_af_device_desc_t device_desc =
        ezb_af_create_device_desc();

    ezb_zcl_pressure_measurement_cluster_server_config_t
        pressure_config = {
            .measured_value = 0,
            .min_measured_value = PRESSURE_MIN_VALUE,
            .max_measured_value = PRESSURE_MAX_VALUE,
        };

    ezb_zcl_basic_cluster_server_config_t basic_config = {
        .zcl_version = EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_BATTERY,
    };

    ezb_af_ep_config_t endpoint_config = {
        .ep_id = PRESSURE_SENSOR_ENDPOINT,
        .app_profile_id = EZB_AF_HA_PROFILE_ID,
        .app_device_id = EZB_ZHA_PRESSURE_SENSOR_DEVICE_ID,
        .app_device_version = 1,
    };

    ezb_af_ep_desc_t endpoint_desc =
        ezb_af_create_endpoint_desc(&endpoint_config);

    ezb_zcl_cluster_desc_t pressure_cluster =
        ezb_zcl_pressure_measurement_create_cluster_desc(
            &pressure_config,
            EZB_ZCL_CLUSTER_SERVER
        );

    ezb_zcl_cluster_desc_t basic_cluster =
        ezb_zcl_basic_create_cluster_desc(
            &basic_config,
            EZB_ZCL_CLUSTER_SERVER
        );

    ESP_ERROR_CHECK(
        ezb_zcl_basic_cluster_desc_add_attr(
            basic_cluster,
            EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID,
            PRESSURE_SENSOR_MANUFACTURER_NAME
        )
    );

    ESP_ERROR_CHECK(
        ezb_zcl_basic_cluster_desc_add_attr(
            basic_cluster,
            EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,
            PRESSURE_SENSOR_MODEL_IDENTIFIER
        )
    );

    ESP_ERROR_CHECK(
        ezb_af_endpoint_add_cluster_desc(
            endpoint_desc,
            basic_cluster
        )
    );

    ESP_ERROR_CHECK(
        ezb_af_endpoint_add_cluster_desc(
            endpoint_desc,
            pressure_cluster
        )
    );

    ESP_ERROR_CHECK(
        ezb_af_device_add_endpoint_desc(
            device_desc,
            endpoint_desc
        )
    );

    ESP_ERROR_CHECK(
        ezb_af_device_desc_register(device_desc)
    );

    ESP_LOGI(TAG, "Pressure sensor endpoint created: %d",
             PRESSURE_SENSOR_ENDPOINT);

    return ESP_OK;
}


// --------------------------------------------------
// Update pressure attribute
// --------------------------------------------------

static void pressure_sensor_update_value(int16_t pressure_value)
{
    esp_zigbee_lock_acquire(portMAX_DELAY);

    ezb_zcl_status_t status = ezb_zcl_set_attr_value(
        PRESSURE_SENSOR_ENDPOINT,
        EZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT,
        EZB_ZCL_CLUSTER_SERVER,
        EZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MEASURED_VALUE_ID,
        EZB_ZCL_STD_MANUF_CODE,
        (uint8_t *)&pressure_value,
        false
    );

    esp_zigbee_lock_release();

    if (status != EZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "Failed to update pressure: 0x%02x", status);
    }
}


// --------------------------------------------------
// Pressure test task
// --------------------------------------------------

static void pressure_test_task(void *arg)
{
    int16_t pressure_value = PRESSURE_MIN_VALUE;

    while (true) {

        pressure_value++;

        if (pressure_value > PRESSURE_MAX_VALUE) {
            pressure_value = PRESSURE_MIN_VALUE;
        }

        pressure_sensor_update_value(pressure_value);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


// --------------------------------------------------
// Zigbee main task
// --------------------------------------------------

static void zigbee_task(void *arg)
{
    esp_zigbee_config_t config =
        PRESSURE_ZIGBEE_DEFAULT_CONFIG();

    ESP_ERROR_CHECK(esp_zigbee_init(&config));

    ESP_ERROR_CHECK(zigbee_create_pressure_sensor_device());

    ESP_ERROR_CHECK(zigbee_setup_commissioning());

    ESP_ERROR_CHECK(
        ezb_app_signal_add_handler(zigbee_app_signal_handler)
    );

    ESP_ERROR_CHECK(esp_zigbee_start(false));

    if (xTaskCreate(
            pressure_test_task,
            "Pressure_test",
            2048,
            NULL,
            4,
            NULL
        ) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create pressure test task");
    }

    ESP_LOGI(TAG, "Zigbee stack started");

    esp_zigbee_launch_mainloop();

    vTaskDelete(NULL);
}


// --------------------------------------------------
// Application entry point
// --------------------------------------------------

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());

    xTaskCreate(
        zigbee_task,
        "Zigbee_main",
        4096,
        NULL,
        5,
        NULL
    );
}
