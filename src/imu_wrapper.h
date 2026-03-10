/**
 * @file imu_wrapper.h
 * @brief C interface for IMU driver - Updated with reset
 */

#ifndef IMU_WRAPPER_H
#define IMU_WRAPPER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * TYPES
 ******************************************************************************/

typedef enum {
    IMU_OK = 0,
    IMU_ERR_INIT_HW,
    IMU_ERR_INIT_SW,
    IMU_ERR_NOT_READY,
    IMU_ERR_INVALID_DATA,
    IMU_ERR_CALIBRATION
} imu_error_t;

typedef struct {
    float quaternion[4];    /* W, X, Y, Z */
    float accel[3];         /* m/s² */
    float gyro[3];          /* deg/s (will convert to rad/s in task) */
    bool valid;
} imu_raw_reading_t;

typedef struct {
    float bias[3];          /* deg/s */
    bool valid;
} imu_gyro_cal_t;

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

imu_error_t imu_init_hardware(void);
imu_error_t imu_reset_hardware(void);      /* NEW - Reset for retry */
imu_error_t imu_init_software(void);
imu_error_t imu_enable_sensors(void);
imu_error_t imu_calibrate_gyro(imu_gyro_cal_t *cal);
void imu_set_high_speed_mode(void);
imu_error_t imu_read_all_sensors(imu_raw_reading_t *reading);
uint32_t imu_get_time_ms(void);
bool imu_validate_quaternion(const float q[4]);
bool imu_is_initialized(void);             /* NEW - Check if DMP loaded */

#ifdef __cplusplus
}
#endif

#endif /* IMU_WRAPPER_H */
