/**
 * @file usb_rx_task.c
 * @brief USB serial receive task - sends health status after START
 */
#include "cyhal.h"
#include "cybsp.h"
#include "cy_retarget_io.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "usb_rx_task.h"
#include "shared_data.h"
#include "motor_task.h"
#include "init_manager.h"
#include "health_monitor.h"

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t s_task_handle = NULL;
static char         s_rx_buffer[RX_BUFFER_SIZE];
static uint8_t      s_rx_index = 0;

/*******************************************************************************
 * PRIVATE FUNCTION PROTOTYPES
 ******************************************************************************/
static void usb_rx_task_main(void *pvParameters);
static void process_line(const char *line);
static bool parse_motor_command(const char *line, int8_t speeds[NUM_MOTORS]);

/*******************************************************************************
 * PRIVATE FUNCTIONS
 ******************************************************************************/
static bool parse_motor_command(const char *line, int8_t speeds[NUM_MOTORS])
{
    int m1, m2, m3, m4;

    if (sscanf(line, "M,%d,%d,%d,%d", &m1, &m2, &m3, &m4) != 4) {
        return false;
    }

    speeds[0] = (int8_t)CLAMP_SPEED(m1);
    speeds[1] = (int8_t)CLAMP_SPEED(m2);
    speeds[2] = (int8_t)CLAMP_SPEED(m3);
    speeds[3] = (int8_t)CLAMP_SPEED(m4);

    return true;
}

static void process_line(const char *line)
{
    if (line[0] == '\0') {
        return;
    }

    /* ---- START command ---- */
    if (strcmp(line, "START") == 0)
    {
        if (!init_manager_is_ready()) {
            SAFE_PRINTF("# NAK:SYSTEM_NOT_READY\r\n");
            return;
        }

        /*
         * Send full health status report BEFORE starting data stream.
         * This lets the app show the user what's working and what isn't.
         * All lines start with '#' so the app catches them as log messages.
         * Keywords ERROR/WARN/FATAL trigger appropriate UI alerts.
         */
        health_send_status_report();

        STATUS_UPDATE(imu_queue_enabled, true);
        STATUS_UPDATE(streaming_enabled, true);
        SAFE_PRINTF("# ACK:START\r\n");
        return;
    }

    /* ---- STOP command ---- */
    if (strcmp(line, "STOP") == 0)
    {
        STATUS_UPDATE(streaming_enabled, false);
        STATUS_UPDATE(imu_queue_enabled, false);
        SAFE_PRINTF("# ACK:STOP\r\n");
        return;
    }

    /* ---- Emergency stop ---- */
    if (strcmp(line, "ESTOP") == 0)
    {
        motor_emergency_stop();
        STATUS_UPDATE(streaming_enabled, false);
        STATUS_UPDATE(imu_queue_enabled, false);
        SAFE_PRINTF("# ACK:ESTOP\r\n");
        return;
    }

    /* ---- RESET command ---- */
    if (strcmp(line, "RESET") == 0)
    {
        SAFE_PRINTF("# ACK:RESET - Requesting re-initialization...\r\n");
        motor_emergency_stop();
        STATUS_UPDATE(streaming_enabled, false);
        STATUS_UPDATE(imu_queue_enabled, false);
        init_manager_request_reset();
        return;
    }

    /* ---- Status request ---- */
    if (strcmp(line, "STATUS") == 0 || strcmp(line, "?") == 0)
    {
        health_send_status_report();
        return;
    }

    /* ---- Motor command: M,m1,m2,m3,m4 ---- */
    if (line[0] == 'M' && line[1] == ',')
    {
        int8_t speeds[NUM_MOTORS];

        if (parse_motor_command(line, speeds))
        {
            if (!init_manager_is_ready())
            {
                SAFE_PRINTF("# NAK:SYSTEM_NOT_READY\r\n");
                return;
            }

            if (!motor_is_initialized())
            {
                SAFE_PRINTF("# NAK:MOTORS_NOT_READY\r\n");
                return;
            }

            if (!motor_send_speed_command(speeds))
            {
                SAFE_PRINTF("# NAK:MOTOR_QUEUE_FULL\r\n");
            }
        }
        else
        {
            SAFE_PRINTF("# NAK:PARSE_ERROR\r\n");
        }
        return;
    }

    /* Unknown command — silently ignore */
}

/*******************************************************************************
 * TASK MAIN
 ******************************************************************************/
static void usb_rx_task_main(void *pvParameters)
{
    (void)pvParameters;
    uint8_t  byte;
    uint32_t bytes_in_burst;

    SAFE_PRINTF("# USB_RX_TASK: Started\r\n");

    memset(s_rx_buffer, 0, sizeof(s_rx_buffer));
    s_rx_index = 0;

    for (;;)
    {
        bytes_in_burst = 0;

        while (cyhal_uart_readable(&cy_retarget_io_uart_obj) > 0)
        {
            if (cyhal_uart_getc(&cy_retarget_io_uart_obj, &byte, 0)
                == CY_RSLT_SUCCESS)
            {
                bytes_in_burst++;

                if (byte == '\n' || byte == '\r')
                {
                    if (s_rx_index > 0)
                    {
                        s_rx_buffer[s_rx_index] = '\0';
                        process_line(s_rx_buffer);
                        s_rx_index = 0;
                    }
                }
                else if (byte >= 0x20 && byte < 0x7F)
                {
                    if (s_rx_index < RX_BUFFER_SIZE - 1)
                    {
                        s_rx_buffer[s_rx_index++] = (char)byte;
                    }
                    else
                    {
                        s_rx_index = 0;
                    }
                }
            }

            if (bytes_in_burst >= 64)
            {
                taskYIELD();
                bytes_in_burst = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t usb_rx_task_create(void)
{
    return xTaskCreate(
        usb_rx_task_main,
        USB_RX_TASK_NAME,
        USB_RX_TASK_STACK_SIZE,
        NULL,
        USB_RX_TASK_PRIORITY,
        &s_task_handle
    );
}

TaskHandle_t usb_rx_task_get_handle(void)
{
    return s_task_handle;
}
