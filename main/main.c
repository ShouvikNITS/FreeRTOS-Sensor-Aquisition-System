
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

#define SAMPLE_PERIOD_MS    1000
#define QUEUE_LENGTH         10

#define TEMP_CHANNEL         ADC_CHANNEL_6  // GPIO 34
#define PRESSURE_CHANNEL    ADC_CHANNEL_7  // GPIO 35
#define VIBRATION_CHANNEL   ADC_CHANNEL_4  // GPIO 32

static const char *TAG = "INDUSTRIAL_DAQ";

typedef struct {
    uint32_t sample_number;
    int temp_raw;
    int pressure_raw;
    int vibration_raw;
} sensor_data_t;

static QueueHandle_t sensor_queue;
static adc_oneshot_unit_handle_t adc_handle;

/* Initialize ADC */
static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&init_config, &adc_handle)
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, TEMP_CHANNEL, &channel_config)
    );

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, PRESSURE_CHANNEL, &channel_config)
    );

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, VIBRATION_CHANNEL, &channel_config)
    );

    ESP_LOGI(TAG, "ADC initialized successfully");
}

/* Task 1: Sensor Acquisition */
static void sensor_task(void *pvParameters)
{
    sensor_data_t data = {0};
    TickType_t last_wake_time = xTaskGetTickCount();

    ESP_LOGI(TAG, "Sensor acquisition task started");

    while (1) {

        static uint32_t sample_count = 0;

        data.sample_number = ++sample_count;

        esp_err_t err1 = adc_oneshot_read(
            adc_handle, TEMP_CHANNEL, &data.temp_raw);

        esp_err_t err2 = adc_oneshot_read(
            adc_handle, PRESSURE_CHANNEL, &data.pressure_raw);

        esp_err_t err3 = adc_oneshot_read(
            adc_handle, VIBRATION_CHANNEL, &data.vibration_raw);

        if (err1 == ESP_OK &&
            err2 == ESP_OK &&
            err3 == ESP_OK) {

            if (xQueueSend(sensor_queue, &data, 0) != pdPASS) {
                ESP_LOGW(TAG, "Sensor queue full! Sample dropped");
            }
        }
        else {
            ESP_LOGE(TAG, "ADC reading failed");
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }
}

/* Task 2: Data Processing and Fault Detection */
static void processing_task(void *pvParameters)
{
    sensor_data_t received_data;

    ESP_LOGI(TAG, "Processing task started");

    while (1) {

        if (xQueueReceive(
                sensor_queue,
                &received_data,
                portMAX_DELAY) == pdPASS) {

            /* Convert ADC readings into simulated engineering units.
               These are demonstration mappings, not calibrated values. */

            int temp_x10 =
                received_data.temp_raw * 1000 / 4095;

            int pressure_x10 =
                received_data.pressure_raw * 100 / 4095;

            int vibration_x10 =
                received_data.vibration_raw * 200 / 4095;

            ESP_LOGI(TAG,
                "SAMPLE #%lu | TEMP: %d.%d C | PRESSURE: %d.%d bar | VIBRATION: %d.%d mm/s",
                (unsigned long)received_data.sample_number,
                temp_x10 / 10, temp_x10 % 10,
                pressure_x10 / 10, pressure_x10 % 10,
                vibration_x10 / 10, vibration_x10 % 10
            );

            /* Fault detection */

            if (temp_x10 > 700) {
                ESP_LOGW(TAG, "ALARM: HIGH TEMPERATURE!");
            }

            if (pressure_x10 > 80) {
                ESP_LOGW(TAG, "ALARM: HIGH PRESSURE!");
            }

            if (vibration_x10 > 150) {
                ESP_LOGW(TAG, "ALARM: HIGH VIBRATION!");
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Industrial Data Acquisition System Starting");

    /* Initialize hardware */
    adc_init();

    /* Create queue */
    sensor_queue = xQueueCreate(
        QUEUE_LENGTH,
        sizeof(sensor_data_t)
    );

    if (sensor_queue == NULL) {
        ESP_LOGE(TAG, "Queue creation failed");
        abort();
    }

    /* Create FreeRTOS tasks */

    BaseType_t sensor_result = xTaskCreate(
        sensor_task,
        "Sensor_Task",
        4096,
        NULL,
        5,
        NULL
    );

    BaseType_t processing_result = xTaskCreate(
        processing_task,
        "Processing_Task",
        4096,
        NULL,
        4,
        NULL
    );

    if (sensor_result != pdPASS ||
        processing_result != pdPASS) {
        ESP_LOGE(TAG, "Task creation failed");
        abort();
    }

    ESP_LOGI(TAG, "All tasks created successfully");
}
