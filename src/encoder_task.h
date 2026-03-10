/**
 * @file encoder_task.h
 * @brief Encoder reading task with speed-dependent compensation
 */

#ifndef ENCODER_TASK_H
#define ENCODER_TASK_H

#include "FreeRTOS.h"
#include "task.h"
#include "shared_data.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * CONFIGURATION
 ******************************************************************************/

#define ENCODER_TASK_STACK_SIZE     (384)    /* Increased from 256 for float math */
#define ENCODER_TASK_PRIORITY       (tskIDLE_PRIORITY + 4)
#define ENCODER_TASK_NAME           "EncoderTask"

#define ENCODER_REG_MOTOR_ENCODER   0x30u
#define ENCODER_I2C_ADDR            0x24u
#define ENCODER_I2C_TIMEOUT_MS      1000

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t encoder_task_create(void);
bool       encoder_get_data(encoder_data_t *data);
void       encoder_reset_initial(void);
uint32_t   encoder_get_delta(uint8_t motor);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_TASK_H */
