/**
 * @file usb_tx_task.c
 * @brief USB Serial transmit task - FIXED
 *
 * Fixes applied:
 * 1. All printf protected with mutex (already was, but verified)
 * 2. Startup message uses SAFE_PRINTF
 */

#include "cyhal.h"
#include "cybsp.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>

#include "usb_tx_task.h"
#include "shared_data.h"
#include "encoder_task.h"

/*******************************************************************************
 * DATA FORMAT
 * D,Qw,Qx,Qy,Qz,Ax,Ay,Az,Gx,Gy,Gz,E1,E2,E3,E4
 ******************************************************************************/

#define DATA_FORMAT "D,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%ld,%ld,%ld,%ld\r\n"

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/

static TaskHandle_t s_task_handle = NULL;

/*******************************************************************************
 * PRIVATE FUNCTION PROTOTYPES
 ******************************************************************************/

static void usb_tx_task_main(void *pvParameters);

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t usb_tx_task_create(void)
{
    return xTaskCreate(
        usb_tx_task_main,
        USB_TX_TASK_NAME,
        USB_TX_TASK_STACK_SIZE,
        NULL,
        USB_TX_TASK_PRIORITY,
        &s_task_handle
    );
}

TaskHandle_t usb_tx_task_get_handle(void)
{
    return s_task_handle;
}

/*******************************************************************************
 * TASK MAIN
 ******************************************************************************/

static void usb_tx_task_main(void *pvParameters)
{
    (void)pvParameters;
    imu_data_packet_t imu_packet;
    encoder_data_t enc_data;

    /* Use SAFE_PRINTF for startup message */
    SAFE_PRINTF("# USB_TX_TASK: Started\r\n");
    SAFE_PRINTF("# USB_TX_TASK: Waiting for system ready...\r\n");
    for (;;)
    {
        /* Wait for IMU data from queue */
        if (xQueueReceive(g_imu_data_queue, &imu_packet, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            /* Check if streaming is enabled */
            if (!status_get_streaming_enabled()) {
                continue;
            }

            /* Check if data is valid */
            if (!imu_packet.valid) {
                continue;
            }

            /* Get encoder data (use zeros if not available) */
            if (!encoder_get_data(&enc_data)) {
                memset(&enc_data, 0, sizeof(enc_data));
            }

            /* Send data packet with mutex protection */
            if (xSemaphoreTake(g_uart_mutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                printf(DATA_FORMAT,
                    imu_packet.quaternion[0],
                    imu_packet.quaternion[1],
                    imu_packet.quaternion[2],
                    imu_packet.quaternion[3],
                    imu_packet.accel[0],
                    imu_packet.accel[1],
                    imu_packet.accel[2],
                    imu_packet.gyro_rad[0],
                    imu_packet.gyro_rad[1],
                    imu_packet.gyro_rad[2],
                    (long)enc_data.counts[0],
                    (long)enc_data.counts[1],
                    (long)enc_data.counts[2],
                    (long)enc_data.counts[3]
                );
                xSemaphoreGive(g_uart_mutex);

                /* Update packet counter */
                STATUS_UPDATE(packets_sent, g_system_status.packets_sent + 1);
            }
        }
    }
}
