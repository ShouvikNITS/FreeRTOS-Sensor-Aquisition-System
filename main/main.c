
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

/* Configuration */

#define SAMPLE_PERIOD_MS  1000
#define QUEUE_LENGTH      10
#define FILTER_SIZE       5

#define TEMP_CHANNEL      ADC_CHANNEL_6
#define PRESSURE_CHANNEL  ADC_CHANNEL_7
#define VIBRATION_CHANNEL ADC_CHANNEL_4

/* Fault event bits */

#define TEMP_FAULT_BIT      (1 << 0)
#define PRESSURE_FAULT_BIT  (1 << 1)
#define VIBRATION_FAULT_BIT (1 << 2)

/* Thresholds */

#define TEMP_LIMIT       700
#define PRESSURE_LIMIT   80
#define VIBRATION_LIMIT  150

static const char *TAG = "INDUSTRIAL_DAQ";

/* Sensor data structure */

typedef struct {
    uint32_t sample_number;
    int temp_raw;
    int pressure_raw;
    int vibration_raw;
} sensor_data_t;

/* Moving average filter structure */

typedef struct {
    int samples[FILTER_SIZE];
    int index;
    int count;
    int sum;
} moving_average_t;

/* RTOS handles */

static QueueHandle_t sensor_queue;
static EventGroupHandle_t fault_events;
static SemaphoreHandle_t log_mutex;

static adc_oneshot_unit_handle_t adc_handle;

/* Shared logging protection */

static void log_lock(void)
{
    xSemaphoreTake(log_mutex, portMAX_DELAY);
}

static void log_unlock(void)
{
    xSemaphoreGive(log_mutex);
}

/* Moving average calculation */

static int moving_average_update(
    moving_average_t *filter,
    int new_sample)
{
    if (filter->count == FILTER_SIZE) {
        filter->sum -= filter->samples[filter->index];
    } else {
        filter->count++;
    }

    filter->samples[filter->index] = new_sample;
    filter->sum += new_sample;

    filter->index =
        (filter->index + 1) % FILTER_SIZE;

    return filter->sum / filter->count;
}

/* ADC initialization */

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&init_config, &adc_handle)
    );

    adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, TEMP_CHANNEL, &config)
    );

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, PRESSURE_CHANNEL, &config)
    );

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle, VIBRATION_CHANNEL, &config)
    );

    ESP_LOGI(TAG, "ADC initialized");
}

/* TASK 1: Sensor Acquisition */

static void sensor_task(void *pvParameters)
{
    sensor_data_t data = {0};

    TickType_t last_wake_time = xTaskGetTickCount();

    uint32_t sample_count = 0;

    while (1) {

        data.sample_number = ++sample_count;

        esp_err_t e1 = adc_oneshot_read(
            adc_handle,
            TEMP_CHANNEL,
            &data.temp_raw
        );

        esp_err_t e2 = adc_oneshot_read(
            adc_handle,
            PRESSURE_CHANNEL,
            &data.pressure_raw
        );

        esp_err_t e3 = adc_oneshot_read(
            adc_handle,
            VIBRATION_CHANNEL,
            &data.vibration_raw
        );

        if (e1 == ESP_OK &&
            e2 == ESP_OK &&
            e3 == ESP_OK) {

            if (xQueueSend(sensor_queue, &data, 0)
                != pdPASS) {

                log_lock();
                ESP_LOGW(TAG, "Queue full: sample dropped");
                log_unlock();
            }
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }
}

/* TASK 2: Data Processing */

static void processing_task(void *pvParameters)
{
    sensor_data_t data;

    moving_average_t temp_filter = {0};
    moving_average_t pressure_filter = {0};
    moving_average_t vibration_filter = {0};

    while (1) {

        if (xQueueReceive(
            sensor_queue,
            &data,
            portMAX_DELAY) == pdPASS) {

            /* Apply moving average filters */

            int temp_raw = moving_average_update(
                &temp_filter,
                data.temp_raw
            );

            int pressure_raw = moving_average_update(
                &pressure_filter,
                data.pressure_raw
            );

            int vibration_raw = moving_average_update(
                &vibration_filter,
                data.vibration_raw
            );

            /* Convert to engineering units (x10) */

            int temp_x10 = temp_raw * 1000 / 4095;

            int pressure_x10 =
                pressure_raw * 100 / 4095;

            int vibration_x10 =
                vibration_raw * 200 / 4095;

            /* Display processed data */

            log_lock();

            ESP_LOGI(TAG,
                "SAMPLE #%lu | TEMP: %d.%d C | "
                "PRESSURE: %d.%d bar | "
                "VIBRATION: %d.%d mm/s",

                (unsigned long)data.sample_number,

                temp_x10 / 10,
                temp_x10 % 10,

                pressure_x10 / 10,
                pressure_x10 % 10,

                vibration_x10 / 10,
                vibration_x10 % 10
            );

            log_unlock();

            /* Fault detection using Event Groups */

            if (temp_x10 > TEMP_LIMIT) {

                xEventGroupSetBits(
                    fault_events,
                    TEMP_FAULT_BIT
                );

            } else {

                xEventGroupClearBits(
                    fault_events,
                    TEMP_FAULT_BIT
                );
            }

            if (pressure_x10 > PRESSURE_LIMIT) {

                xEventGroupSetBits(
                    fault_events,
                    PRESSURE_FAULT_BIT
                );

            } else {

                xEventGroupClearBits(
                    fault_events,
                    PRESSURE_FAULT_BIT
                );
            }

            if (vibration_x10 > VIBRATION_LIMIT) {

                xEventGroupSetBits(
                    fault_events,
                    VIBRATION_FAULT_BIT
                );

            } else {

                xEventGroupClearBits(
                    fault_events,
                    VIBRATION_FAULT_BIT
                );
            }
        }
    }
}

/* TASK 3: Fault Monitoring */

static void alarm_task(void *pvParameters)
{
    EventBits_t current_faults = 0;
    EventBits_t previous_faults = 0;

    while (1) {

        current_faults = xEventGroupGetBits(fault_events);

        if (current_faults != previous_faults) {

            log_lock();

            ESP_LOGI(TAG, "FAULT STATUS CHANGED");

            if (current_faults & TEMP_FAULT_BIT) {
                ESP_LOGW(TAG, "HIGH TEMPERATURE ALARM");
            } else if (previous_faults & TEMP_FAULT_BIT) {
                ESP_LOGI(TAG, "Temperature NORMAL");
            }

            if (current_faults & PRESSURE_FAULT_BIT) {
                ESP_LOGW(TAG, "HIGH PRESSURE ALARM");
            } else if (previous_faults & PRESSURE_FAULT_BIT) {
                ESP_LOGI(TAG, "Pressure NORMAL");
            }

            if (current_faults & VIBRATION_FAULT_BIT) {
                ESP_LOGW(TAG, "HIGH VIBRATION ALARM");
            } else if (previous_faults & VIBRATION_FAULT_BIT) {
                ESP_LOGI(TAG, "Vibration NORMAL");
            }

            log_unlock();

            previous_faults = current_faults;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* MAIN APPLICATION */

void app_main(void)
{
    ESP_LOGI(TAG, "Industrial DAQ Starting");

    adc_init();

    /* Create RTOS objects */

    sensor_queue = xQueueCreate(
        QUEUE_LENGTH,
        sizeof(sensor_data_t)
    );

    fault_events = xEventGroupCreate();

    log_mutex = xSemaphoreCreateMutex();

    if (sensor_queue == NULL ||
        fault_events == NULL ||
        log_mutex == NULL) {

        ESP_LOGE(TAG, "RTOS object creation failed");
        abort();
    }

    /* Create tasks */

    if (xTaskCreate(
        sensor_task,
        "Sensor_Task",
        4096,
        NULL,
        5,
        NULL
    ) != pdPASS) {
        abort();
    }

    if (xTaskCreate(
        processing_task,
        "Processing_Task",
        4096,
        NULL,
        4,
        NULL
    ) != pdPASS) {
        abort();
    }

    if (xTaskCreate(
        alarm_task,
        "Alarm_Task",
        4096,
        NULL,
        3,
        NULL
    ) != pdPASS) {
        abort();
    }

    ESP_LOGI(TAG, "All RTOS tasks started");
}
