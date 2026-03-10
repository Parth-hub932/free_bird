/**
 * @file imu_task.h
 * @brief IMU sensor reading task
 */

#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "FreeRTOS.h"
#include "task.h"
#include "cyhal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * TASK CONFIGURATION
 ******************************************************************************/

#define IMU_TASK_PRIORITY           (configMAX_PRIORITIES - 1)
#define IMU_TASK_STACK_SIZE         (configMINIMAL_STACK_SIZE * 10)
#define IMU_TASK_NAME               "IMU_Task"

/* Timing */
#define IMU_SAMPLE_PERIOD_MS        (10)     /* 100 Hz sample rate */

/* Convergence thresholds */
#define GRAVITY_TARGET              (9.81f)
#define GRAVITY_TOLERANCE           (0.2f)
#define GRAVITY_STABLE_STDDEV       (0.05f)
#define MIN_CONVERGENCE_TIME_MS     (3000)
#define MAX_CONVERGENCE_TIME_MS     (25000)

/* Drift correction */
#define GYRO_STILLNESS_THRESHOLD    (0.3f)
#define QUAT_CHANGE_THRESHOLD       (0.001f)
#define DRIFT_LOCK_SAMPLES          (400)

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t imu_task_create(void);
TaskHandle_t imu_task_get_handle(void);
void imu_task_zero_angles(void);
void imu_task_reset(void);
void imu_task_set_streaming(bool enable);
void imu_task_calibrate(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_TASK_H */
