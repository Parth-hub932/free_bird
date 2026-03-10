/**
 * @file imu_task.c
 * @brief IMU sensor reading task with runtime health monitoring
 */
#include "cyhal.h"
#include "cybsp.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "imu_task.h"
#include "imu_wrapper.h"
#include "shared_data.h"
#include "init_manager.h"

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t s_task_handle    = NULL;
static float        s_gyro_bias[3]   = {0.0f, 0.0f, 0.0f};
static bool         s_gyro_calibrated = false;

/*******************************************************************************
 * TASK MAIN
 ******************************************************************************/
static void imu_task_main(void *pvParameters)
{
    (void)pvParameters;

    imu_error_t       result;
    imu_raw_reading_t reading;
    imu_data_packet_t packet;
    TickType_t        last_wake;

    SAFE_PRINTF("# IMU_TASK: Started, waiting for init_manager...\r\n");

    if (!init_manager_wait_for(INIT_EVT_IMU_CALIBRATED, 120000)) {
        printf("# ERROR: IMU task timeout waiting for init\r\n");
        vTaskSuspend(NULL);
        return;
    }

    printf("# IMU_TASK: Init complete, starting sensor loop\r\n");

    /* Get calibration data from init_manager */
    if (xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s_gyro_bias[0]    = g_system_status.gyro_bias[0];
        s_gyro_bias[1]    = g_system_status.gyro_bias[1];
        s_gyro_bias[2]    = g_system_status.gyro_bias[2];
        s_gyro_calibrated = g_system_status.gyro_calibrated;
        xSemaphoreGive(g_status_mutex);
    }

    printf("# IMU_READY\r\n");

    last_wake = xTaskGetTickCount();

    /* Main loop */
    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_SAMPLE_PERIOD_MS));

        /* Check if queuing is enabled */
        if (!status_get_imu_queue_enabled()) {
            continue;
        }

        /* Read sensor data */
        result = imu_read_all_sensors(&reading);

        if (result != IMU_OK || !reading.valid) {
            /* Track read failures for health monitor */
            HEALTH_INC_ERROR(imu_read_errors);
            if (result == IMU_OK && !reading.valid) {
                HEALTH_INC_ERROR(imu_invalid_count);
            }
            continue;
        }

        /* Successful read — reset error counters, update timestamp */
        HEALTH_RESET_ERROR(imu_read_errors);
        HEALTH_RESET_ERROR(imu_invalid_count);
        HEALTH_UPDATE_TIMESTAMP(imu_last_ok_ms);

        /* Build data packet */
        packet.timestamp_ms = imu_get_time_ms();
        packet.valid        = true;

        packet.quaternion[0] = reading.quaternion[0];
        packet.quaternion[1] = reading.quaternion[1];
        packet.quaternion[2] = reading.quaternion[2];
        packet.quaternion[3] = reading.quaternion[3];

        packet.accel[0] = reading.accel[0];
        packet.accel[1] = reading.accel[1];
        packet.accel[2] = reading.accel[2];

        /* Apply gyro bias correction */
        if (s_gyro_calibrated) {
            packet.gyro_rad[0] = (reading.gyro[0] - s_gyro_bias[0]) * DEG_TO_RAD;
            packet.gyro_rad[1] = (reading.gyro[1] - s_gyro_bias[1]) * DEG_TO_RAD;
            packet.gyro_rad[2] = (reading.gyro[2] - s_gyro_bias[2]) * DEG_TO_RAD;
        } else {
            packet.gyro_rad[0] = reading.gyro[0] * DEG_TO_RAD;
            packet.gyro_rad[1] = reading.gyro[1] * DEG_TO_RAD;
            packet.gyro_rad[2] = reading.gyro[2] * DEG_TO_RAD;
        }

        /* Send to queue (overwrite oldest if full) */
        if (xQueueSend(g_imu_data_queue, &packet, 0) != pdPASS) {
            imu_data_packet_t dummy;
            xQueueReceive(g_imu_data_queue, &dummy, 0);
            xQueueSend(g_imu_data_queue, &packet, 0);
        }

        STATUS_UPDATE(imu_sample_count, g_system_status.imu_sample_count + 1);
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t imu_task_create(void)
{
    return xTaskCreate(
        imu_task_main,
        IMU_TASK_NAME,
        IMU_TASK_STACK_SIZE,
        NULL,
        IMU_TASK_PRIORITY,
        &s_task_handle
    );
}

TaskHandle_t imu_task_get_handle(void)
{
    return s_task_handle;
}
