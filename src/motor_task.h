/**
 * @file motor_task.h
 * @brief Motor control task — speed mode with motor-driver PID
 */

#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include "FreeRTOS.h"
#include "task.h"
#include "shared_data.h"
#include "cyhal_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * TASK CONFIGURATION
 ******************************************************************************/

#define MOTOR_TASK_STACK_SIZE       (384)
#define MOTOR_TASK_PRIORITY         (tskIDLE_PRIORITY + 5)
#define MOTOR_TASK_NAME             "MotorTask"

/*******************************************************************************
 * I2C CONFIGURATION
 ******************************************************************************/

#define MOTOR_I2C_SDA_PIN           P10_1
#define MOTOR_I2C_SCL_PIN           P10_0
#define MOTOR_I2C_ADDR              0x24u
#define MOTOR_I2C_FREQ_HZ           400000u
#define MOTOR_I2C_TIMEOUT_MS        1000

/*******************************************************************************
 * MOTOR DRIVER REGISTERS
 ******************************************************************************/

#define REG_MOTOR_PWM               0x20u
#define REG_MOTOR_ENCODER           0x30u
#define REG_MOTOR_SPEED_RD          0x40u
#define REG_FW_VER                  0xFEu

#define MOTOR_M1_BASE               0x50u
#define MOTOR_M2_BASE               0x60u
#define MOTOR_M3_BASE               0x70u
#define MOTOR_M4_BASE               0x80u

#define OFF_MODE                    0x00u
#define OFF_SPD_P                   0x09u
#define OFF_SPD_I                   0x0Au
#define OFF_SPD_D                   0x0Bu
#define OFF_SPD_POINT               0x0Cu

/*******************************************************************************
 * GLOBAL I2C HANDLE (shared with encoder)
 ******************************************************************************/

extern cyhal_i2c_t g_motor_i2c;

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t motor_task_create(void);
bool       motor_send_speed_command(const int8_t speeds[NUM_MOTORS]);
void       motor_emergency_stop(void);
bool       motor_get_status(motor_status_t *status);
bool       motor_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TASK_H */
