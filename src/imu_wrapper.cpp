/**
 * @file imu_wrapper.cpp
 * @brief C++ wrapper for ICM20948 - Fixed for DMP retry
 */

#define __HAL_USE_ICM20948__
#define __HAL_USE_ICM20948_DMP__

extern "C" {
    #include "cyhal.h"
    #include "cybsp.h"
    #include <stdio.h>
    #include <string.h>
    #include <math.h>
    #include "Invn/Devices/Drivers/Icm20948/Icm20948Setup.h"
    #include "hal.h"
    #include "imu_wrapper.h"
}

#include "icm20948.h"

cyhal_spi_t spi;
cyhal_timer_t timer;

/*******************************************************************************
 * CONSTANTS
 ******************************************************************************/

#define IMU_MOSI    P9_0
#define IMU_MISO    P9_1
#define IMU_CLK     P9_2
#define IMU_CS      P9_3

#define SPI_FREQ_INIT   (1000000)
#define SPI_FREQ_RUN    (7000000)

/*******************************************************************************
 * MODULE VARIABLES
 ******************************************************************************/

static cyhal_gpio_t s_cs_pin;
static bool s_hw_initialized = false;
static bool s_sw_initialized = false;

/*******************************************************************************
 * C INTERFACE
 ******************************************************************************/

extern "C" {

imu_error_t imu_init_hardware(void)
{
    cy_rslt_t result;

    /* If already initialized, just return OK */
    if (s_hw_initialized) {
        return IMU_OK;
    }

    result = cyhal_spi_init(&spi, IMU_MOSI, IMU_MISO, IMU_CLK, NC, NULL, 8,
                           CYHAL_SPI_MODE_00_MSB, false);
    if (result != CY_RSLT_SUCCESS) {
        return IMU_ERR_INIT_HW;
    }

    s_cs_pin = IMU_CS;
    result = cyhal_gpio_init(s_cs_pin, CYHAL_GPIO_DIR_OUTPUT,
                            CYHAL_GPIO_DRIVE_STRONG, true);
    if (result != CY_RSLT_SUCCESS) {
        cyhal_spi_free(&spi);
        return IMU_ERR_INIT_HW;
    }

    cyhal_spi_set_frequency(&spi, SPI_FREQ_INIT);

    /* Timer for timestamps - only init once */
    static bool timer_initialized = false;
    if (!timer_initialized) {
        cyhal_timer_cfg_t timer_cfg;
        timer_cfg.compare_value = 0;
        timer_cfg.period = 0xFFFFFFFF;
        timer_cfg.direction = CYHAL_TIMER_DIR_UP;
        timer_cfg.is_compare = false;
        timer_cfg.is_continuous = true;
        timer_cfg.value = 0;

        result = cyhal_timer_init(&timer, NC, NULL);
        if (result != CY_RSLT_SUCCESS) {
            cyhal_gpio_free(s_cs_pin);
            cyhal_spi_free(&spi);
            return IMU_ERR_INIT_HW;
        }

        cyhal_timer_configure(&timer, &timer_cfg);
        cyhal_timer_set_frequency(&timer, 1000000);
        cyhal_timer_start(&timer);
        timer_initialized = true;
    }

    s_hw_initialized = true;
    return IMU_OK;
}

/**
 * @brief Reset IMU hardware for retry
 * This performs a hard reset of the IMU chip
 */
imu_error_t imu_reset_hardware(void)
{
    if (!s_hw_initialized) {
        return IMU_ERR_NOT_READY;
    }

    /* Toggle CS to reset SPI state */
    cyhal_gpio_write(s_cs_pin, 0);
    cyhal_system_delay_ms(1);
    cyhal_gpio_write(s_cs_pin, 1);
    cyhal_system_delay_ms(10);

    /* Write to PWR_MGMT_1 register to reset the chip */
    /* Bank 0, Register 0x06, Value 0x80 (DEVICE_RESET) */
    uint8_t bank_sel[2] = {0x7F, 0x00};  /* Select bank 0 */
    uint8_t reset_cmd[2] = {0x06, 0x80}; /* PWR_MGMT_1 = DEVICE_RESET */

    cyhal_gpio_write(s_cs_pin, 0);
    cyhal_spi_transfer(&spi, bank_sel, 2, NULL, 0, 0);
    cyhal_gpio_write(s_cs_pin, 1);

    cyhal_system_delay_ms(1);

    cyhal_gpio_write(s_cs_pin, 0);
    cyhal_spi_transfer(&spi, reset_cmd, 2, NULL, 0, 0);
    cyhal_gpio_write(s_cs_pin, 1);

    /* Wait for reset to complete */
    cyhal_system_delay_ms(100);

    /* Clear software initialized flag */
    s_sw_initialized = false;

    return IMU_OK;
}

imu_error_t imu_init_software(void)
{
    if (!s_hw_initialized) {
        return IMU_ERR_NOT_READY;
    }

    /* If DMP already loaded, skip */
    if (s_sw_initialized) {
        printf("# IMU: DMP already initialized\r\n");
        return IMU_OK;
    }

    ICM20948& icm = ICM20948::GetI();

    /* Reset the driver's internal state */
    icm.InitHW();

    int8_t init_result = icm.InitSW();
    if (init_result != 0) {
        printf("# IMU: InitSW failed with code %d\r\n", init_result);
        return IMU_ERR_INIT_SW;
    }

    s_sw_initialized = true;
    return IMU_OK;
}

imu_error_t imu_enable_sensors(void)
{
    if (!s_sw_initialized) {
        return IMU_ERR_NOT_READY;
    }

    ICM20948& icm = ICM20948::GetI();

    /* Enable only what we need */
    icm.EnableSensor(INV_ICM20948_SENSOR_ACCELEROMETER, 5000);
    cyhal_system_delay_ms(50);

    icm.EnableSensor(INV_ICM20948_SENSOR_GYROSCOPE, 5000);
    cyhal_system_delay_ms(50);

    icm.EnableSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR, 5000);
    cyhal_system_delay_ms(50);

    /* Brief stabilization */
    for (int i = 3; i > 0; i--) {
        cyhal_system_delay_ms(1000);
    }

    return IMU_OK;
}

imu_error_t imu_calibrate_gyro(imu_gyro_cal_t *cal)
{
    if (!s_sw_initialized || cal == NULL) {
        return IMU_ERR_NOT_READY;
    }

    ICM20948& icm = ICM20948::GetI();

    cyhal_system_delay_ms(500);

    double gyro_sum[3] = {0.0, 0.0, 0.0};
    int valid_samples = 0;
    const int SAMPLES = 200;

    for (int i = 0; i < SAMPLES; i++) {
        icm.ReadSensorData(0.0f);

        float temp_gyro[3];
        if (icm.GetGyroscope(temp_gyro) == 0) {
            if (!isnan(temp_gyro[0]) && !isnan(temp_gyro[1]) && !isnan(temp_gyro[2])) {
                gyro_sum[0] += temp_gyro[0];
                gyro_sum[1] += temp_gyro[1];
                gyro_sum[2] += temp_gyro[2];
                valid_samples++;
            }
        }
        cyhal_system_delay_ms(5);
    }

    if (valid_samples > 100) {
        cal->bias[0] = (float)(gyro_sum[0] / valid_samples);
        cal->bias[1] = (float)(gyro_sum[1] / valid_samples);
        cal->bias[2] = (float)(gyro_sum[2] / valid_samples);
        cal->valid = true;
        return IMU_OK;
    }

    cal->valid = false;
    return IMU_ERR_CALIBRATION;
}

void imu_set_high_speed_mode(void)
{
    cyhal_spi_set_frequency(&spi, SPI_FREQ_RUN);
}

imu_error_t imu_read_all_sensors(imu_raw_reading_t *reading)
{
    if (!s_sw_initialized || reading == NULL) {
        return IMU_ERR_NOT_READY;
    }

    ICM20948& icm = ICM20948::GetI();

    icm.ReadSensorData(0.0f);

    /* Get quaternion */
    icm.GetOrientationQuat(Orientation6DOF, reading->quaternion);

    /* Validate quaternion */
    if (!imu_validate_quaternion(reading->quaternion)) {
        reading->valid = false;
        return IMU_ERR_INVALID_DATA;
    }

    /* Get accelerometer */
    icm.GetAccelerometer(reading->accel);

    /* Get gyroscope */
    icm.GetGyroscope(reading->gyro);

    reading->valid = true;
    return IMU_OK;
}

uint32_t imu_get_time_ms(void)
{
    return cyhal_timer_read(&timer) / 1000;
}

bool imu_validate_quaternion(const float q[4])
{
    for (int i = 0; i < 4; i++) {
        if (isnan(q[i]) || isinf(q[i])) {
            return false;
        }
    }

    float mag = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (mag < 0.9f || mag > 1.1f) {
        return false;
    }

    return true;
}

bool imu_is_initialized(void)
{
    return s_sw_initialized;
}

} /* extern "C" */
