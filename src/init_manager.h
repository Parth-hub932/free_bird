/**
 * @file init_manager.h
 * @brief Event-driven initialization manager for robust startup
 */

#ifndef INIT_MANAGER_H
#define INIT_MANAGER_H

#include "FreeRTOS.h"
#include "task.h"
#include "event_groups.h"
#include "semphr.h"

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * INITIALIZATION STATES
 ******************************************************************************/

typedef enum {
    INIT_STATE_POWER_ON = 0,
    INIT_STATE_HARDWARE_SETTLE,
    INIT_STATE_I2C_INIT,
    INIT_STATE_MOTOR_DETECT,
    INIT_STATE_MOTOR_CONFIGURE,
    INIT_STATE_IMU_HARDWARE,
    INIT_STATE_IMU_WHOAMI,
    INIT_STATE_IMU_DMP_LOAD,
    INIT_STATE_IMU_SENSORS,
    INIT_STATE_IMU_CALIBRATE,
    INIT_STATE_COMPLETE,
    INIT_STATE_FAILED,
    INIT_STATE_COUNT
} init_state_t;

/*******************************************************************************
 * EVENT BITS
 ******************************************************************************/

#define INIT_EVT_I2C_READY          (1 << 0)
#define INIT_EVT_MOTOR_READY        (1 << 1)
#define INIT_EVT_IMU_HW_READY       (1 << 2)
#define INIT_EVT_IMU_DMP_READY      (1 << 3)
#define INIT_EVT_IMU_SENSORS_READY  (1 << 4)
#define INIT_EVT_IMU_CALIBRATED     (1 << 5)
#define INIT_EVT_ENCODER_READY      (1 << 6)
#define INIT_EVT_ALL_READY          (1 << 7)
#define INIT_EVT_FAILURE            (1 << 15)

#define INIT_EVT_SYSTEM_READY       (INIT_EVT_MOTOR_READY | \
                                     INIT_EVT_IMU_DMP_READY | \
                                     INIT_EVT_IMU_CALIBRATED | \
                                     INIT_EVT_ENCODER_READY)

/*******************************************************************************
 * CONFIGURATION - REDUCED STACK SIZE
 ******************************************************************************/

/* Timing configuration (milliseconds) */
#define INIT_POWER_ON_DELAY_MS          (500)
#define INIT_HARDWARE_SETTLE_MS         (200)
#define INIT_I2C_RETRY_DELAY_MS         (100)
#define INIT_MOTOR_DETECT_TIMEOUT_MS    (5000)
#define INIT_IMU_WHOAMI_TIMEOUT_MS      (2000)
#define INIT_IMU_DMP_TIMEOUT_MS         (30000)
#define INIT_IMU_SENSOR_TIMEOUT_MS      (5000)
#define INIT_IMU_CAL_TIMEOUT_MS         (10000)

/* Retry configuration */
#define INIT_MAX_I2C_RETRIES            (18)
#define INIT_MAX_MOTOR_RETRIES          (5)
#define INIT_MAX_IMU_HW_RETRIES         (5)
#define INIT_MAX_DMP_RETRIES            (3)
#define INIT_MAX_SENSOR_RETRIES         (3)
#define INIT_MAX_CAL_RETRIES            (3)

/* Task configuration - REDUCED STACK SIZE */
#define INIT_MANAGER_TASK_STACK         (512)   /* Was 2048, now 512 words = 2KB */
#define INIT_MANAGER_TASK_PRIORITY      (configMAX_PRIORITIES - 1)
#define INIT_MANAGER_TASK_NAME          "InitMgr"

/*******************************************************************************
 * STATUS STRUCTURE - REDUCED SIZE
 ******************************************************************************/

typedef struct {
    init_state_t current_state;
    init_state_t last_failed_state;
    uint16_t retry_count;           /* Changed from uint32_t */
    uint16_t total_retries;         /* Changed from uint32_t */
    uint32_t init_start_time_ms;
    uint32_t init_complete_time_ms;
    bool i2c_ready;
    bool motor_ready;
    bool imu_hw_ready;
    bool imu_dmp_ready;
    bool imu_sensors_ready;
    bool imu_calibrated;
    bool encoder_ready;
    bool system_ready;
    char last_error[32];            /* Reduced from 64 */
} init_status_t;

/*******************************************************************************
 * GLOBAL VARIABLES
 ******************************************************************************/

extern EventGroupHandle_t g_init_event_group;
extern init_status_t g_init_status;

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t init_manager_create(void);
bool init_manager_wait_for(EventBits_t events, uint32_t timeout_ms);
bool init_manager_is_ready(void);
void init_manager_get_status(init_status_t *status);
void init_manager_request_reset(void);
const char* init_manager_state_name(init_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* INIT_MANAGER_H */
