/**
 * @file health_monitor.c
 * @brief Runtime health monitoring - checks subsystem health periodically
 *        and sends fault notifications over UART when things go wrong.
 *
 * APP INTEGRATION:
 *   The app developer's pipeline works as follows:
 *   1. Any non-JSON text starting with '#' is caught by RosRepository.kt
 *   2. MainViewModel.kt scans for keywords:
 *      - "FATAL" or "ERROR" or "ERR:" → Red snackbar alert
 *      - "WARN"                        → Orange in log console
 *      - Everything else               → Info in log console
 *
 *   Therefore ALL messages from this module use '#' prefix and include
 *   the appropriate keyword for the severity level.
 *
 * MESSAGE EXAMPLES:
 *   # STATUS: i2c:OK mot:OK imu:OK enc:OK sys:OK
 *   # ERROR: Motor I2C communication lost
 *   # WARN: Encoder read errors detected (5/10)
 *   # INFO: Motor communication restored
 *   # FATAL: All subsystems failed
 */

#include "health_monitor.h"
#include "shared_data.h"
#include "init_manager.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t s_health_task_handle = NULL;

/* Previous fault states - to detect transitions */
static bool s_prev_motor_fault   = false;
static bool s_prev_encoder_fault = false;
static bool s_prev_imu_fault     = false;

/*******************************************************************************
 * HEALTH STATE NAME LOOKUP
 ******************************************************************************/
static const char* const s_health_names[] = {
    "UNKNOWN",
    "INIT",
    "OK",
    "DEGRADED",
    "FAIL"
};

const char* health_state_name(health_state_t state)
{
    if ((uint8_t)state > (uint8_t)HEALTH_FAIL) return "?";
    return s_health_names[(uint8_t)state];
}

/*******************************************************************************
 * OVERALL IMU HEALTH
 ******************************************************************************/
health_state_t health_get_imu_overall(void)
{
    health_state_t result = HEALTH_UNKNOWN;

    if (g_health_mutex == NULL) return result;
    if (xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(10)) != pdTRUE) return result;

    /* If any critical IMU subsystem failed, overall is FAIL */
    if (g_system_health.imu_hw      == HEALTH_FAIL ||
        g_system_health.imu_dmp     == HEALTH_FAIL ||
        g_system_health.imu_sensors == HEALTH_FAIL) {
        result = HEALTH_FAIL;
    }
    /* If calibration is degraded but rest is OK */
    else if (g_system_health.imu_cal == HEALTH_DEGRADED) {
        result = HEALTH_DEGRADED;
    }
    /* If all OK */
    else if (g_system_health.imu_hw      == HEALTH_OK &&
             g_system_health.imu_dmp     == HEALTH_OK &&
             g_system_health.imu_sensors == HEALTH_OK &&
             g_system_health.imu_cal     == HEALTH_OK) {
        result = HEALTH_OK;
    }
    /* Still initializing */
    else if (g_system_health.imu_hw      == HEALTH_INIT ||
             g_system_health.imu_dmp     == HEALTH_INIT ||
             g_system_health.imu_sensors == HEALTH_INIT ||
             g_system_health.imu_cal     == HEALTH_INIT) {
        result = HEALTH_INIT;
    }

    xSemaphoreGive(g_health_mutex);
    return result;
}

/*******************************************************************************
 * GET COMBINED MOTOR HEALTH
 ******************************************************************************/
static health_state_t get_motor_overall(void)
{
    health_state_t drv, cfg;

    if (g_health_mutex == NULL) return HEALTH_UNKNOWN;
    if (xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(10)) != pdTRUE)
        return HEALTH_UNKNOWN;

    drv = g_system_health.motor_driver;
    cfg = g_system_health.motor_config;
    xSemaphoreGive(g_health_mutex);

    if (drv == HEALTH_FAIL || cfg == HEALTH_FAIL) return HEALTH_FAIL;
    if (drv == HEALTH_DEGRADED || cfg == HEALTH_DEGRADED) return HEALTH_DEGRADED;
    if (drv == HEALTH_OK && cfg == HEALTH_OK) return HEALTH_OK;
    if (drv == HEALTH_INIT || cfg == HEALTH_INIT) return HEALTH_INIT;
    return HEALTH_UNKNOWN;
}

/*******************************************************************************
 * STATUS REPORT - Sent after START command
 *
 * Uses '#' prefix so the app's safety net catches every line.
 * Uses keywords (ERROR, WARN, FATAL) so the app can categorize severity.
 ******************************************************************************/
void health_send_status_report(void)
{
    if (g_health_mutex == NULL || g_uart_mutex == NULL) return;

    /* Snapshot all health states */
    health_state_t h_i2c, h_mot, h_enc, h_sys, h_imu;
    health_state_t imu_hw, imu_dmp, imu_sen, imu_cal;
    bool mot_fault, enc_fault, imu_fault;
    uint16_t mot_errs, enc_errs, imu_errs;

    if (xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(20)) != pdTRUE) return;

    h_i2c     = g_system_health.i2c;
    h_enc     = g_system_health.encoder;
    h_sys     = g_system_health.system;
    imu_hw    = g_system_health.imu_hw;
    imu_dmp   = g_system_health.imu_dmp;
    imu_sen   = g_system_health.imu_sensors;
    imu_cal   = g_system_health.imu_cal;
    mot_fault = g_system_health.motor_fault;
    enc_fault = g_system_health.encoder_fault;
    imu_fault = g_system_health.imu_fault;
    mot_errs  = g_system_health.motor_i2c_errors;
    enc_errs  = g_system_health.encoder_i2c_errors;
    imu_errs  = g_system_health.imu_read_errors;

    xSemaphoreGive(g_health_mutex);

    h_mot = get_motor_overall();
    h_imu = health_get_imu_overall();

    /* Get init info */
    init_status_t init_st;
    init_manager_get_status(&init_st);

    /* ---- Send report (all lines start with # for app detection) ---- */

    if (xSemaphoreTake(g_uart_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;

    /* Line 1: Overall subsystem summary */
    printf("# STATUS: i2c:%s mot:%s imu:%s enc:%s sys:%s\r\n",
           health_state_name(h_i2c),
           health_state_name(h_mot),
           health_state_name(h_imu),
           health_state_name(h_enc),
           health_state_name(h_sys));

    /* Line 2: IMU detail */
    printf("# STATUS: imu_hw:%s dmp:%s sensors:%s cal:%s\r\n",
           health_state_name(imu_hw),
           health_state_name(imu_dmp),
           health_state_name(imu_sen),
           health_state_name(imu_cal));

    /* Line 3: Init timing */
    printf("# STATUS: init_retries:%u init_time:%lums\r\n",
           (unsigned)init_st.total_retries,
           (unsigned long)(init_st.init_complete_time_ms -
                           init_st.init_start_time_ms));

    /* Line 4: Active faults - use ERROR keyword for app red snackbar */
    if (mot_fault) {
        printf("# ERROR: Motor fault active (i2c_errors:%u)\r\n",
               (unsigned)mot_errs);
    }
    if (enc_fault) {
        printf("# ERROR: Encoder fault active (i2c_errors:%u)\r\n",
               (unsigned)enc_errs);
    }
    if (imu_fault) {
        printf("# ERROR: IMU fault active (read_errors:%u)\r\n",
               (unsigned)imu_errs);
    }

    /* Line 5: Degraded warnings - use WARN keyword for app orange text */
    if (h_imu == HEALTH_DEGRADED) {
        printf("# WARN: IMU running in degraded mode (cal:%s)\r\n",
               health_state_name(imu_cal));
    }
    if (h_mot == HEALTH_DEGRADED) {
        printf("# WARN: Motor driver running in degraded mode\r\n");
    }

    /* Line 6: Failed subsystems - use FATAL for app red snackbar */
    if (h_i2c == HEALTH_FAIL) {
        printf("# FATAL: I2C bus failed - no motor/encoder communication\r\n");
    }
    if (h_mot == HEALTH_FAIL) {
        printf("# FATAL: Motor driver failed - motors non-functional\r\n");
    }
    if (h_imu == HEALTH_FAIL) {
        printf("# FATAL: IMU failed - no orientation data\r\n");
    }

    /* Line 7: Last error from init */
    if (init_st.last_error[0] != '\0') {
        printf("# WARN: Last init error: %s\r\n", init_st.last_error);
    }

    /* Line 8: All-clear if everything is fine */
    if (!mot_fault && !enc_fault && !imu_fault && h_sys == HEALTH_OK) {
        printf("# STATUS: All subsystems operational\r\n");
    }

    xSemaphoreGive(g_uart_mutex);
}

/*******************************************************************************
 * RUNTIME HEALTH CHECK - Called periodically
 ******************************************************************************/
static void check_runtime_health(void)
{
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    bool motor_fault_now   = false;
    bool encoder_fault_now = false;
    bool imu_fault_now     = false;

    if (g_health_mutex == NULL) return;
    if (xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(20)) != pdTRUE) return;

    /* ---- Check motor health ---- */
    if (g_system_health.motor_config == HEALTH_OK) {
        if (g_system_health.motor_i2c_errors >= HEALTH_ERROR_THRESHOLD) {
            motor_fault_now = true;
            g_system_health.motor_fault  = true;
            g_system_health.motor_config = HEALTH_FAIL;
            g_system_health.changed      = true;
        }
        else if (g_system_health.motor_last_ok_ms > 0 &&
                 (now_ms - g_system_health.motor_last_ok_ms) > HEALTH_TIMEOUT_MS) {
            motor_fault_now = true;
            g_system_health.motor_fault  = true;
            g_system_health.motor_config = HEALTH_DEGRADED;
            g_system_health.changed      = true;
        }
    }
    else if (g_system_health.motor_config == HEALTH_FAIL ||
             g_system_health.motor_config == HEALTH_DEGRADED) {
        /* Check for recovery */
        if (g_system_health.motor_i2c_errors == 0 &&
            g_system_health.motor_last_ok_ms > 0 &&
            (now_ms - g_system_health.motor_last_ok_ms) < 1000) {
            g_system_health.motor_config = HEALTH_OK;
            g_system_health.motor_fault  = false;
            g_system_health.changed      = true;
        } else {
            motor_fault_now = g_system_health.motor_fault;
        }
    }

    /* ---- Check encoder health ---- */
    if (g_system_health.encoder == HEALTH_OK) {
        if (g_system_health.encoder_i2c_errors >= HEALTH_ERROR_THRESHOLD) {
            encoder_fault_now = true;
            g_system_health.encoder_fault = true;
            g_system_health.encoder       = HEALTH_FAIL;
            g_system_health.changed       = true;
        }
        else if (g_system_health.encoder_last_ok_ms > 0 &&
                 (now_ms - g_system_health.encoder_last_ok_ms) > HEALTH_TIMEOUT_MS) {
            encoder_fault_now = true;
            g_system_health.encoder_fault = true;
            g_system_health.encoder       = HEALTH_DEGRADED;
            g_system_health.changed       = true;
        }
    }
    else if (g_system_health.encoder == HEALTH_FAIL ||
             g_system_health.encoder == HEALTH_DEGRADED) {
        if (g_system_health.encoder_i2c_errors == 0 &&
            g_system_health.encoder_last_ok_ms > 0 &&
            (now_ms - g_system_health.encoder_last_ok_ms) < 1000) {
            g_system_health.encoder       = HEALTH_OK;
            g_system_health.encoder_fault = false;
            g_system_health.changed       = true;
        } else {
            encoder_fault_now = g_system_health.encoder_fault;
        }
    }

    /* ---- Check IMU health ---- */
    if (g_system_health.imu_sensors == HEALTH_OK) {
        if (g_system_health.imu_read_errors >= HEALTH_ERROR_THRESHOLD) {
            imu_fault_now = true;
            g_system_health.imu_fault = true;
            g_system_health.changed   = true;
        }
        else if (g_system_health.imu_last_ok_ms > 0 &&
                 (now_ms - g_system_health.imu_last_ok_ms) > HEALTH_TIMEOUT_MS) {
            imu_fault_now = true;
            g_system_health.imu_fault = true;
            g_system_health.changed   = true;
        }
    }
    else if (g_system_health.imu_fault) {
        if (g_system_health.imu_read_errors == 0 &&
            g_system_health.imu_last_ok_ms > 0 &&
            (now_ms - g_system_health.imu_last_ok_ms) < 1000) {
            g_system_health.imu_fault = false;
            g_system_health.changed   = true;
        } else {
            imu_fault_now = g_system_health.imu_fault;
        }
    }

    /* ---- Update overall system health ---- */
    if (motor_fault_now && encoder_fault_now && imu_fault_now) {
        g_system_health.system = HEALTH_FAIL;
    } else if (motor_fault_now || encoder_fault_now || imu_fault_now) {
        g_system_health.system = HEALTH_DEGRADED;
    } else if (!g_system_health.motor_fault &&
               !g_system_health.encoder_fault &&
               !g_system_health.imu_fault) {
        if (g_system_health.system != HEALTH_OK) {
            g_system_health.system  = HEALTH_OK;
            g_system_health.changed = true;
        }
    }

    xSemaphoreGive(g_health_mutex);

    /* ---- Send fault notifications on state TRANSITIONS only ---- */
    /* Uses keywords that the app's MainViewModel.kt detects:
     *   "ERROR" / "FATAL" → Red snackbar
     *   "WARN"            → Orange log entry
     *   "INFO"            → Normal log entry
     */

    /* Motor fault transitions */
    if (motor_fault_now && !s_prev_motor_fault) {
        SAFE_PRINTF("# ERROR: Motor I2C communication lost\r\n");
    } else if (!motor_fault_now && s_prev_motor_fault) {
        SAFE_PRINTF("# INFO: Motor communication restored\r\n");
    }

    /* Encoder fault transitions */
    if (encoder_fault_now && !s_prev_encoder_fault) {
        SAFE_PRINTF("# ERROR: Encoder I2C communication lost\r\n");
    } else if (!encoder_fault_now && s_prev_encoder_fault) {
        SAFE_PRINTF("# INFO: Encoder communication restored\r\n");
    }

    /* IMU fault transitions */
    if (imu_fault_now && !s_prev_imu_fault) {
        SAFE_PRINTF("# ERROR: IMU sensor read failures exceeded threshold\r\n");
    } else if (!imu_fault_now && s_prev_imu_fault) {
        SAFE_PRINTF("# INFO: IMU sensor recovered\r\n");
    }

    /* All-dead scenario */
    if (motor_fault_now && encoder_fault_now && imu_fault_now &&
        !(s_prev_motor_fault && s_prev_encoder_fault && s_prev_imu_fault)) {
        SAFE_PRINTF("# FATAL: All subsystems failed - robot non-functional\r\n");
    }

    /* Update previous states for next cycle */
    s_prev_motor_fault   = motor_fault_now;
    s_prev_encoder_fault = encoder_fault_now;
    s_prev_imu_fault     = imu_fault_now;
}

/*******************************************************************************
 * TASK MAIN
 ******************************************************************************/
static void health_task_main(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_wake;

    SAFE_PRINTF("# INFO: Health monitor started\r\n");

    /* Wait for system to be ready before monitoring */
    if (!init_manager_wait_for(INIT_EVT_ALL_READY, 120000)) {
        SAFE_PRINTF("# WARN: Health monitor - system never fully ready\r\n");
    }

    last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEALTH_CHECK_PERIOD_MS));

        /* Only monitor runtime health if streaming is active */
        if (status_get_streaming_enabled()) {
            check_runtime_health();
        }
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t health_monitor_create(void)
{
    s_prev_motor_fault   = false;
    s_prev_encoder_fault = false;
    s_prev_imu_fault     = false;

    return xTaskCreate(
        health_task_main,
        HEALTH_TASK_NAME,
        HEALTH_TASK_STACK_SIZE,
        NULL,
        HEALTH_TASK_PRIORITY,
        &s_health_task_handle
    );
}
