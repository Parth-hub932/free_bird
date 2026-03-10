/**
 * @file shared_data.h
 * @brief Shared data structures, queues, and mutexes for inter-task communication
 *
 * CHANGE LOG:
 *   - Added system_health_t for runtime health monitoring
 *   - Added health macros for thread-safe updates
 *   - Added g_health_mutex and g_system_health globals
 */
#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * CONFIGURATION
 ******************************************************************************/
#define IMU_DATA_QUEUE_LENGTH       (10)
#define COMMAND_QUEUE_LENGTH        (5)
#define MOTOR_SPEED_QUEUE_LENGTH    (5)
#define USB_SERIAL_BAUD_RATE        (115200)

#define NUM_MOTORS                  (4)

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
#define DEG_TO_RAD  (M_PI / 180.0f)

/*******************************************************************************
 * MOTOR CONFIGURATION
 ******************************************************************************/
#define MOTOR_TASK_PERIOD_MS        (40)
#define ENCODER_TASK_PERIOD_MS      (40)

#define MOTOR_MODE_PWM              (0)
#define MOTOR_MODE_SPEED            (2)
#define MOTOR_MODE_PWM_VAL          (0x00)
#define MOTOR_MODE_SPEED_VAL        (0x02)

#define MOTOR_DEFAULT_P_GAIN        (4.8)
#define MOTOR_DEFAULT_I_GAIN        (24.5)
#define MOTOR_DEFAULT_D_GAIN        (13.5)
#define MOTOR_DEFAULT_WHEEL_DIAMETER_M (0.065f)

#define MOTOR_SPEED_MIN             (-127)
#define MOTOR_SPEED_MAX             (127)
#define CLAMP_SPEED(x) ((x) < MOTOR_SPEED_MIN ? MOTOR_SPEED_MIN : \
                        ((x) > MOTOR_SPEED_MAX ? MOTOR_SPEED_MAX : (x)))

/*******************************************************************************
 * DATA STRUCTURES
 ******************************************************************************/

/* IMU data packet */
typedef struct {
    uint32_t timestamp_ms;
    float    quaternion[4];
    float    accel[3];
    float    gyro_rad[3];
    bool     valid;
} imu_data_packet_t;

/* Motor command from Pi: M,m1,m2,m3,m4 where values are -127 to +127 */
typedef struct {
    int8_t   motor1;
    int8_t   motor2;
    int8_t   motor3;
    int8_t   motor4;
    bool     valid;
    uint32_t timestamp_ms;
} motor_command_t;

/* Motor speed command for queue */
typedef struct {
    int8_t   speeds[NUM_MOTORS];
    uint32_t timestamp_ms;
    bool     valid;
} motor_speed_cmd_t;

/* Encoder data — counts[] will hold COMPENSATED values */
typedef struct {
    int32_t  counts[NUM_MOTORS];
    int32_t  initial_counts[NUM_MOTORS];
    int32_t  delta_counts[NUM_MOTORS];
    uint32_t timestamp_ms;
    bool     valid;
} encoder_data_t;

/* Motor status */
typedef struct {
    bool     initialized;
    bool     running;
    uint8_t  mode;
    int8_t   target_speeds[NUM_MOTORS];
    int8_t   actual_speeds[NUM_MOTORS];
    uint32_t command_count;
    uint32_t error_count;
    float    wheel_diameter_m;
} motor_status_t;

/* Command types */
typedef enum {
    CMD_NONE = 0,
    CMD_START_STREAM,
    CMD_STOP_STREAM,
    CMD_CALIBRATE_GYRO,
    CMD_EMERGENCY_STOP,
    CMD_RESET_INIT,
    CMD_MAX
} command_type_t;

typedef struct {
    command_type_t type;
} command_packet_t;

/* System status */
typedef struct {
    uint32_t       imu_sample_count;
    uint32_t       packets_sent;
    uint32_t       motor_cmds_received;
    bool           imu_initialized;
    bool           streaming_enabled;
    bool           imu_queue_enabled;
    float          gyro_bias[3];
    bool           gyro_calibrated;
    motor_status_t motor;
} system_status_t;

/* Combined TX packet (IMU + Encoders) */
typedef struct {
    float    quaternion[4];
    float    accel[3];
    float    gyro_rad[3];
    int32_t  encoder_counts[NUM_MOTORS];
    uint32_t timestamp_ms;
    bool     valid;
} tx_data_packet_t;

/*******************************************************************************
 * HEALTH MONITORING
 ******************************************************************************/

/* Subsystem health state */
typedef enum {
    HEALTH_UNKNOWN   = 0,   /* Not yet initialized */
    HEALTH_INIT      = 1,   /* Currently initializing */
    HEALTH_OK        = 2,   /* Running normally */
    HEALTH_DEGRADED  = 3,   /* Working but with issues */
    HEALTH_FAIL      = 4,   /* Failed */
} health_state_t;

/* Per-subsystem health info */
typedef struct {
    health_state_t i2c;
    health_state_t motor_driver;
    health_state_t motor_config;
    health_state_t imu_hw;
    health_state_t imu_dmp;
    health_state_t imu_sensors;
    health_state_t imu_cal;
    health_state_t encoder;
    health_state_t system;          /* Overall */

    /* Error counters for runtime monitoring */
    uint16_t motor_i2c_errors;      /* Consecutive I2C failures to motor driver */
    uint16_t encoder_i2c_errors;    /* Consecutive I2C failures reading encoders */
    uint16_t imu_read_errors;       /* Consecutive IMU read failures */
    uint16_t imu_invalid_count;     /* Consecutive invalid quaternion count */

    /* Timestamps of last successful operation (ms) */
    uint32_t motor_last_ok_ms;
    uint32_t encoder_last_ok_ms;
    uint32_t imu_last_ok_ms;

    /* Fault flags - set when error threshold exceeded */
    bool motor_fault;
    bool encoder_fault;
    bool imu_fault;

    /* Changed flag - set when any health state changes */
    volatile bool changed;
} system_health_t;

/* Error thresholds before declaring fault */
#define HEALTH_ERROR_THRESHOLD      (10)    /* consecutive errors */
#define HEALTH_TIMEOUT_MS           (5000)  /* no successful read for 5s */

/*******************************************************************************
 * GLOBAL VARIABLE DECLARATIONS (defined in main.c)
 ******************************************************************************/
extern QueueHandle_t      g_imu_data_queue;
extern QueueHandle_t      g_command_queue;
extern QueueHandle_t      g_motor_speed_queue;

extern SemaphoreHandle_t  g_uart_mutex;
extern SemaphoreHandle_t  g_status_mutex;
extern SemaphoreHandle_t  g_i2c_mutex;
extern SemaphoreHandle_t  g_encoder_mutex;
extern SemaphoreHandle_t  g_health_mutex;

extern system_status_t    g_system_status;
extern motor_command_t    g_latest_motor_cmd;
extern encoder_data_t     g_encoder_data;
extern system_health_t    g_system_health;

/*
 * Current motor speed for each wheel — written by motor_task,
 * read by encoder_task for per-delta compensation.
 * Volatile int8_t reads are atomic on Cortex-M, no mutex required.
 */
extern volatile int8_t g_current_motor_speeds[NUM_MOTORS];

/*******************************************************************************
 * THREAD-SAFE MACROS
 ******************************************************************************/
#define SAFE_PRINTF(fmt, ...)                                               \
    do {                                                                     \
        if (g_uart_mutex != NULL &&                                          \
            xSemaphoreTake(g_uart_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {    \
            printf(fmt, ##__VA_ARGS__);                                      \
            xSemaphoreGive(g_uart_mutex);                                    \
        }                                                                    \
    } while(0)

#define STATUS_UPDATE(field, value)                                          \
    do {                                                                     \
        if (g_status_mutex != NULL &&                                        \
            xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {   \
            g_system_status.field = (value);                                 \
            xSemaphoreGive(g_status_mutex);                                  \
        }                                                                    \
    } while(0)

#define MOTOR_STATUS_UPDATE(field, value)                                     \
    do {                                                                      \
        if (g_status_mutex != NULL &&                                         \
            xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {    \
            g_system_status.motor.field = (value);                            \
            xSemaphoreGive(g_status_mutex);                                   \
        }                                                                     \
    } while(0)

/* Health monitoring macros */
#define HEALTH_UPDATE(field, value)                                           \
    do {                                                                      \
        if (g_health_mutex != NULL &&                                         \
            xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {    \
            health_state_t _old = g_system_health.field;                      \
            g_system_health.field = (value);                                  \
            if (_old != (value)) g_system_health.changed = true;             \
            xSemaphoreGive(g_health_mutex);                                   \
        }                                                                     \
    } while(0)

#define HEALTH_INC_ERROR(field)                                               \
    do {                                                                      \
        if (g_health_mutex != NULL &&                                         \
            xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {    \
            g_system_health.field++;                                          \
            if (g_system_health.field >= HEALTH_ERROR_THRESHOLD) {           \
                g_system_health.changed = true;                               \
            }                                                                 \
            xSemaphoreGive(g_health_mutex);                                   \
        }                                                                     \
    } while(0)

#define HEALTH_RESET_ERROR(field)                                             \
    do {                                                                      \
        if (g_health_mutex != NULL &&                                         \
            xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {    \
            g_system_health.field = 0;                                        \
            xSemaphoreGive(g_health_mutex);                                   \
        }                                                                     \
    } while(0)

#define HEALTH_UPDATE_TIMESTAMP(field)                                        \
    do {                                                                      \
        if (g_health_mutex != NULL &&                                         \
            xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {    \
            g_system_health.field =                                           \
                xTaskGetTickCount() * portTICK_PERIOD_MS;                     \
            xSemaphoreGive(g_health_mutex);                                   \
        }                                                                     \
    } while(0)

/*******************************************************************************
 * HELPER FUNCTIONS
 ******************************************************************************/
static inline bool status_get_streaming_enabled(void)
{
    bool result = false;
    if (g_status_mutex != NULL &&
        xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        result = g_system_status.streaming_enabled;
        xSemaphoreGive(g_status_mutex);
    }
    return result;
}

static inline bool status_get_imu_queue_enabled(void)
{
    bool result = false;
    if (g_status_mutex != NULL &&
        xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        result = g_system_status.imu_queue_enabled;
        xSemaphoreGive(g_status_mutex);
    }
    return result;
}

#ifdef __cplusplus
}
#endif

#endif /* SHARED_DATA_H */
