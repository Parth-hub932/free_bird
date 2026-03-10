/**
 * @file motor_task.c
 * @brief Motor control task — Speed mode with runtime health monitoring
 */
#include "motor_task.h"
#include "shared_data.h"
#include "init_manager.h"

#include "cyhal.h"
#include "cyhal_i2c.h"
#include "cybsp.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/*******************************************************************************
 * CONSTANTS
 ******************************************************************************/
static const uint8_t s_motor_base[4] = {
    MOTOR_M1_BASE,
    MOTOR_M2_BASE,
    MOTOR_M3_BASE,
    MOTOR_M4_BASE
};

/*******************************************************************************
 * GLOBAL I2C HANDLE
 ******************************************************************************/
cyhal_i2c_t g_motor_i2c;

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t  s_motor_task_handle    = NULL;
static volatile bool s_emergency_stop_flag  = false;
static volatile bool s_motors_initialized   = false;

/*******************************************************************************
 * LOW-LEVEL I2C FUNCTIONS
 ******************************************************************************/
static bool i2c_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[33];
    if ((len + 1) > sizeof(buf)) return false;

    buf[0] = reg;
    memcpy(&buf[1], data, len);

    cy_rslt_t r = cyhal_i2c_master_write(&g_motor_i2c, MOTOR_I2C_ADDR, buf,
                                          (uint32_t)(len + 1), true,
                                          MOTOR_I2C_TIMEOUT_MS);
    return (r == CY_RSLT_SUCCESS);
}

static bool i2c_write_reg8(uint8_t reg, uint8_t v)
{
    return i2c_write_reg(reg, &v, 1);
}

/*******************************************************************************
 * MOTOR DRIVER FUNCTIONS
 ******************************************************************************/
static void motor_driver_set_mode(uint8_t motor, uint8_t mode)
{
    if (motor < 1 || motor > 4) return;
    uint8_t reg = s_motor_base[motor - 1] + OFF_MODE;
    i2c_write_reg8(reg, mode);
    cyhal_system_delay_ms(10);
}

static void motor_driver_set_pwm(uint8_t motor, int8_t pwm)
{
    if (motor < 1 || motor > 4) return;
    uint8_t reg = REG_MOTOR_PWM + (motor - 1);
    i2c_write_reg8(reg, (uint8_t)pwm);
}

static void motor_driver_set_speed_pid(uint8_t motor,
                                        int8_t P, int8_t I, int8_t D)
{
    if (motor < 1 || motor > 4) return;
    uint8_t base = s_motor_base[motor - 1];

    i2c_write_reg8(base + OFF_SPD_P, (uint8_t)P);
    cyhal_system_delay_ms(2);
    i2c_write_reg8(base + OFF_SPD_I, (uint8_t)I);
    cyhal_system_delay_ms(2);
    i2c_write_reg8(base + OFF_SPD_D, (uint8_t)D);
    cyhal_system_delay_ms(2);
}

static void motor_driver_set_speed_point(uint8_t motor, int8_t sp)
{
    if (motor < 1 || motor > 4) return;
    uint8_t reg = s_motor_base[motor - 1] + OFF_SPD_POINT;
    i2c_write_reg8(reg, (uint8_t)sp);
}

/*******************************************************************************
 * MOTOR CONTROL FUNCTIONS
 ******************************************************************************/
static bool configure_motors(void)
{
    printf("# MOTOR: Configuring motors (speed mode)...\r\n");

    if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        printf("# ERROR: Failed to get I2C mutex for motor config\r\n");
        return false;
    }

    for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
        motor_driver_set_mode(m, MOTOR_MODE_PWM_VAL);
        motor_driver_set_pwm(m, 0);
    }
    cyhal_system_delay_ms(50);

    for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
        motor_driver_set_speed_pid(m, MOTOR_DEFAULT_P_GAIN,
                                   MOTOR_DEFAULT_I_GAIN,
                                   MOTOR_DEFAULT_D_GAIN);
        vTaskDelay(pdMS_TO_TICKS(5));
        motor_driver_set_mode(m, MOTOR_MODE_SPEED_VAL);
        vTaskDelay(pdMS_TO_TICKS(5));
        motor_driver_set_speed_point(m, 0);
    }

    xSemaphoreGive(g_i2c_mutex);

    MOTOR_STATUS_UPDATE(initialized, true);
    MOTOR_STATUS_UPDATE(mode, MOTOR_MODE_SPEED);
    s_motors_initialized = true;

    printf("# MOTOR: Configuration complete (PID: P=%d I=%d D=%d)\r\n",
           (int)MOTOR_DEFAULT_P_GAIN,
           (int)MOTOR_DEFAULT_I_GAIN,
           (int)MOTOR_DEFAULT_D_GAIN);
    return true;
}

static void stop_all_motors(void)
{
    printf("# MOTOR: Stopping all motors\r\n");

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        g_current_motor_speeds[i] = 0;
    }

    if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
            motor_driver_set_speed_point(m, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
            motor_driver_set_mode(m, MOTOR_MODE_PWM_VAL);
            motor_driver_set_pwm(m, 0);
        }
        xSemaphoreGive(g_i2c_mutex);
    }

    MOTOR_STATUS_UPDATE(running, false);
}

static void apply_speed_command(const motor_speed_cmd_t *cmd)
{
    if (!s_motors_initialized) {
        return;
    }

    if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        bool write_ok = true;

        for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
            int8_t speed = CLAMP_SPEED(cmd->speeds[m - 1]);
            if (!i2c_write_reg8(s_motor_base[m - 1] + OFF_SPD_POINT,
                                (uint8_t)speed)) {
                write_ok = false;
            }
        }
        xSemaphoreGive(g_i2c_mutex);

        if (write_ok) {
            /* Success — update speeds and health */
            for (uint8_t i = 0; i < NUM_MOTORS; i++) {
                g_current_motor_speeds[i] = CLAMP_SPEED(cmd->speeds[i]);
            }

            HEALTH_RESET_ERROR(motor_i2c_errors);
            HEALTH_UPDATE_TIMESTAMP(motor_last_ok_ms);

            MOTOR_STATUS_UPDATE(running, true);
            if (xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                memcpy(g_system_status.motor.target_speeds,
                       cmd->speeds, sizeof(cmd->speeds));
                g_system_status.motor.command_count++;
                xSemaphoreGive(g_status_mutex);
            }
        } else {
            /* I2C write failed — increment error counter */
            HEALTH_INC_ERROR(motor_i2c_errors);
        }
    }
}

/*******************************************************************************
 * TASK MAIN
 ******************************************************************************/
static void motor_task_function(void *pvParameters)
{
    (void)pvParameters;
    motor_speed_cmd_t cmd;
    TickType_t        xLastWakeTime;
    const TickType_t  xFrequency = pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS);

    SAFE_PRINTF("# MOTOR_TASK: Started, waiting for init_manager...\r\n");

    if (!init_manager_wait_for(INIT_EVT_MOTOR_READY, 60000)) {
        printf("# ERROR: Motor task timeout waiting for init\r\n");
        vTaskSuspend(NULL);
        return;
    }

    if (!configure_motors()) {
        printf("# FATAL: Motor configuration failed\r\n");
        vTaskSuspend(NULL);
        return;
    }

    /* Phase shift: offset by half the period from encoder task */
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS / 2));
    xLastWakeTime = xTaskGetTickCount();

    printf("# MOTOR_READY - Phase Shifted Timing Active\r\n");

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        /* Handle emergency stop */
        if (s_emergency_stop_flag) {
            stop_all_motors();
            s_emergency_stop_flag = false;

            if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                for (uint8_t m = 1; m <= NUM_MOTORS; m++) {
                    motor_driver_set_mode(m, MOTOR_MODE_SPEED_VAL);
                }
                xSemaphoreGive(g_i2c_mutex);
            }
        }

        /* Non-blocking: apply latest command if available */
        if (xQueueReceive(g_motor_speed_queue, &cmd, 0) == pdTRUE) {
            if (cmd.valid) {
                apply_speed_command(&cmd);
            }
        }
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t motor_task_create(void)
{
    memset(&g_system_status.motor, 0, sizeof(motor_status_t));
    s_emergency_stop_flag = false;
    s_motors_initialized  = false;

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        g_current_motor_speeds[i] = 0;
    }

    return xTaskCreate(
        motor_task_function,
        MOTOR_TASK_NAME,
        MOTOR_TASK_STACK_SIZE,
        NULL,
        MOTOR_TASK_PRIORITY,
        &s_motor_task_handle
    );
}

bool motor_send_speed_command(const int8_t speeds[NUM_MOTORS])
{
    if (g_motor_speed_queue == NULL) {
        return false;
    }

    motor_speed_cmd_t cmd;
    cmd.timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    cmd.valid        = true;
    memcpy(cmd.speeds, speeds, sizeof(cmd.speeds));

    return (xQueueSend(g_motor_speed_queue, &cmd, pdMS_TO_TICKS(10)) == pdTRUE);
}

void motor_emergency_stop(void)
{
    s_emergency_stop_flag = true;
    printf("# WARN: EMERGENCY STOP triggered!\r\n");
}

bool motor_get_status(motor_status_t *status)
{
    if (status == NULL) return false;

    if (xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(status, &g_system_status.motor, sizeof(motor_status_t));
        xSemaphoreGive(g_status_mutex);
        return true;
    }
    return false;
}

bool motor_is_initialized(void)
{
    return s_motors_initialized;
}
