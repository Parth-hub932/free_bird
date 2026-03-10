/**
 * icm20948_dmp.cpp
 *
 * Created on: 25. 3. 2015.
 * Author: Vedran
 */
#define __HAL_USE_ICM20948__
#define __HAL_USE_ICM20948_DMP__

#include "icm20948.h"

#if defined(__HAL_USE_ICM20948_DMP__)       //  Compile only if module is enabled

#include "hal.h"

// C headers
extern "C" {
    #include "libs/myLib.h"
    #include "libs/helper_3dmath.h"
    #include "Invn/Devices/Drivers/Icm20948/Icm20948.h"
    #include "Invn/Devices/Drivers/Icm20948/Icm20948MPUFifoControl.h"
    #include "Invn/Devices/Drivers/Ak0991x/Ak0991x.h"
    #include "Invn/Devices/SensorTypes.h"
    #include "Invn/Devices/SensorConfig.h"
//    #include "Invn/Devices/Drivers/Icm20948/Icm20948Cal.h"
    #include "Invn/Devices/Drivers/Icm20948/Icm20948DataBaseControl.h"
}
// C++ headers
#include "libs/linkedlist.hpp"
#include <cstdio>
#include <cstring>
#include <cmath>


//  Enable debug information printed on serial port
//#define __DEBUG_SESSION__


#ifdef __DEBUG_SESSION__
#include "serialPort/uartHW.h"
#endif

#define USE_SPI_NOT_I2C             1       /* Default configuration - SPI */

#define AK0991x_DEFAULT_I2C_ADDR    0x0C    /* The default I2C address for AK0991x Magnetometers */
#define AK0991x_SECONDARY_I2C_ADDR  0x0E    /* The secondary I2C address for AK0991x Magnetometers */

#define EXTERNAL_SENSOR             0       /* Default configuration is on-board sensor and this flag need not have to be changed */

#if (EXTERNAL_SENSOR == 1)
#define CHIP_SELECT                 0
#else
#define CHIP_SELECT                 1
#endif

#define ICM_I2C_ADDR_REVA           0x68    /* I2C slave address for INV device on Rev A board */
#define ICM_I2C_ADDR_REVB           0x69    /* I2C slave address for INV device on Rev B board */

/*
* Select communication between Atmel and INV device by setting 0/1 to one of the following defines
*/
#define SERIF_TYPE_SPI (USE_SPI_NOT_I2C)
#define SERIF_TYPE_I2C !(USE_SPI_NOT_I2C)

#ifndef GRAVITY_CONST
#define GRAVITY_CONST 9.80665f  // Standard gravity in m/s²
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Verify it's defined
#ifdef GRAVITY_CONST
    // Good - it's defined
#else
    #error "GRAVITY_CONST is not defined!"
#endif

// Define min macro if not already defined
#ifndef min
#define min(a,b) ((a)<(b)?(a):(b))
#endif

///-----------------------------------------------------------------------------
///         DMP related functions --  Start
///-----------------------------------------------------------------------------

//  DMP image
static const uint8_t dmp3_image[] = {
#include "Invn/icm20948_img.dmp3a.h"
};

/*
* Just a handy variable to handle the icm20948 object
*/
inv_icm20948_t icm_device;

static const uint8_t EXPECTED_WHOAMI[] = { 0xEA }; /* WHOAMI value for ICM20948 or derivative */

/* FSR configurations */
int32_t cfg_acc_fsr = 2; // Default = +/- 2g. Valid ranges: 2, 4, 8, 16
int32_t cfg_gyr_fsr = 250; // Default = +/- 250dps. Valid ranges: 250, 500, 1000, 2000

//  Magnetometer bias
int biasq16[3] = {0};

/*
 * Mounting matrix configuration applied for Accel, Gyro and Mag
 */

static float cfg_mounting_matrix[9]= {
    1.f, 0, 0,
    0, 1.f, 0,
    0, 0, 1.f
};


static uint8_t convert_to_generic_ids[INV_ICM20948_SENSOR_MAX] = {
    INV_SENSOR_TYPE_ACCELEROMETER,
    INV_SENSOR_TYPE_GYROSCOPE,
    INV_SENSOR_TYPE_RAW_ACCELEROMETER,
    INV_SENSOR_TYPE_RAW_GYROSCOPE,
    INV_SENSOR_TYPE_UNCAL_MAGNETOMETER,
    INV_SENSOR_TYPE_UNCAL_GYROSCOPE,
    INV_SENSOR_TYPE_BAC,
    INV_SENSOR_TYPE_STEP_DETECTOR,
    INV_SENSOR_TYPE_STEP_COUNTER,
    INV_SENSOR_TYPE_GAME_ROTATION_VECTOR,
    INV_SENSOR_TYPE_ROTATION_VECTOR,
    INV_SENSOR_TYPE_GEOMAG_ROTATION_VECTOR,
    INV_SENSOR_TYPE_MAGNETOMETER,
    INV_SENSOR_TYPE_SMD,
    INV_SENSOR_TYPE_PICK_UP_GESTURE,
    INV_SENSOR_TYPE_TILT_DETECTOR,
    INV_SENSOR_TYPE_GRAVITY,
    INV_SENSOR_TYPE_LINEAR_ACCELERATION,
    INV_SENSOR_TYPE_ORIENTATION,
    INV_SENSOR_TYPE_B2S
};

static uint8_t icm20948_get_grv_accuracy(void)
{
    uint8_t accel_accuracy;
    uint8_t gyro_accuracy;

    accel_accuracy = (uint8_t)inv_icm20948_get_accel_accuracy();
    gyro_accuracy = (uint8_t)inv_icm20948_get_gyro_accuracy();
    return (min(accel_accuracy, gyro_accuracy));
}


inv_bool_t interface_is_SPI(void)
{
    // Fixed to use the actual macro we have defined
    return (inv_bool_t)(USE_SPI_NOT_I2C ? true : false);
}


void switch_I2C_to_revA(void)
{
#if SERIF_TYPE_I2C
    // This would need an I2C address variable to be defined
    // Since we're using SPI, this code won't be compiled
    // uint8_t I2C_Address = ICM_I2C_ADDR_REVA;
#endif
    return;
}

/* Extra functions from i2cdevlib from github:
 * https://github.com/jrowberg/i2cdevlib/tree/master/Arduino/MPU9150
 */
uint8_t dmp_GetGravity(VectorFloat *v, Quaternion *q) {
    v -> x = 2 * (q -> x*q -> z - q -> w*q -> y);
    v -> y = 2 * (q -> w*q -> x + q -> y*q -> z);
    v -> z = q -> w*q -> w - q -> x*q -> x - q -> y*q -> y + q -> z*q -> z;
    return 0;
}
uint8_t dmp_GetEuler(float *data, Quaternion *q) {
    data[0] = atan2(2*q -> x*q -> y - 2*q -> w*q -> z, 2*q -> w*q -> w + 2*q -> x*q -> x - 1);   // psi
    data[1] = -asin(2*q -> x*q -> z + 2*q -> w*q -> y);                              // theta
    data[2] = atan2(2*q -> y*q -> z - 2*q -> w*q -> x, 2*q -> w*q -> w + 2*q -> z*q -> z - 1);   // phi
    return 0;
}
uint8_t dmp_GetYawPitchRoll(float *data, Quaternion *q, VectorFloat *gravity) {
    // yaw: (about Z axis)
    data[0] = atan2(2*q -> x*q -> y - 2*q -> w*q -> z, 2*q -> w*q -> w + 2*q -> x*q -> x - 1);
    // pitch: (nose up/down, about Y axis)
    data[1] = atan(gravity -> x / sqrt(gravity -> y*gravity -> y + gravity -> z*gravity -> z));
    // roll: (tilt left/right, about X axis)
    data[2] = atan(gravity -> y / sqrt(gravity -> x*gravity -> x + gravity -> z*gravity -> z));
    return 0;
}

/**
 * Process received data from the IMU an save it into appropriate buffers
 * @param context
 * @param sensortype
 * @param timestamp
 * @param data
 * @param arg
 */
void build_sensor_event_data(void * context, inv_icm20948_sensor sensortype, uint64_t timestamp, const void * data, const void *arg)
{
    float raw_bias_data[6];
    inv_sensor_event_t event;
    (void)context;
    uint8_t sensor_id = convert_to_generic_ids[sensortype];

    memset((void *)&event, 0, sizeof(event));
    event.sensor = sensor_id;
    event.timestamp = timestamp;

    switch(sensor_id)
    {
        case INV_SENSOR_TYPE_UNCAL_GYROSCOPE:
            memcpy(raw_bias_data, data, sizeof(raw_bias_data));
            memcpy(event.data.gyr.vect, &raw_bias_data[0], sizeof(event.data.gyr.vect));
            memcpy(event.data.gyr.bias, &raw_bias_data[3], sizeof(event.data.gyr.bias));
            memcpy(&(event.data.gyr.accuracy_flag), arg, sizeof(event.data.gyr.accuracy_flag));
            break;

        case INV_SENSOR_TYPE_UNCAL_MAGNETOMETER:
            memcpy(raw_bias_data, data, sizeof(raw_bias_data));
            memcpy(event.data.mag.vect, &raw_bias_data[0], sizeof(event.data.mag.vect));
            memcpy(event.data.mag.bias, &raw_bias_data[3], sizeof(event.data.mag.bias));
            memcpy(&(event.data.gyr.accuracy_flag), arg, sizeof(event.data.gyr.accuracy_flag));
            break;

        case INV_SENSOR_TYPE_GYROSCOPE:
            memcpy(event.data.gyr.vect, data, sizeof(event.data.gyr.vect));
            memcpy(&(event.data.gyr.accuracy_flag), arg, sizeof(event.data.gyr.accuracy_flag));
            // Store in _gyro buffer (already in deg/s)
            memcpy((void*)&ICM20948::GetI()._gyro, event.data.gyr.vect, sizeof(event.data.gyr.vect));
            break;

        case INV_SENSOR_TYPE_GRAVITY:
            memcpy(event.data.acc.vect, data, sizeof(event.data.acc.vect));
            event.data.acc.accuracy_flag = inv_icm20948_get_accel_accuracy();
            // Convert from G to m/s²
            float gv_converted[3];
            gv_converted[0] = event.data.acc.vect[0] * GRAVITY_CONST;
            gv_converted[1] = event.data.acc.vect[1] * GRAVITY_CONST;
            gv_converted[2] = event.data.acc.vect[2] * GRAVITY_CONST;
            memcpy((void*)ICM20948::GetI()._gv, gv_converted, sizeof(gv_converted));
            break;

        case INV_SENSOR_TYPE_ACCELEROMETER:
            memcpy(event.data.acc.vect, data, sizeof(event.data.acc.vect));
            memcpy(&(event.data.acc.accuracy_flag), arg, sizeof(event.data.acc.accuracy_flag));
            // Convert from G to m/s² and store in _acc
            float acc_converted[3];
            acc_converted[0] = event.data.acc.vect[0] * GRAVITY_CONST;
            acc_converted[1] = event.data.acc.vect[1] * GRAVITY_CONST;
            acc_converted[2] = event.data.acc.vect[2] * GRAVITY_CONST;
            memcpy((void*)&ICM20948::GetI()._acc, acc_converted, sizeof(acc_converted));
            break;

        case INV_SENSOR_TYPE_LINEAR_ACCELERATION:
            // LINEAR_ACCELERATION should NOT write to _acc - ignore it or use separate buffer
            // For now, we'll ignore this case since we calculate linear accel manually
            break;

        case INV_SENSOR_TYPE_MAGNETOMETER:
            memcpy(event.data.mag.vect, data, sizeof(event.data.mag.vect));
            memcpy(&(event.data.mag.accuracy_flag), arg, sizeof(event.data.mag.accuracy_flag));
            memcpy((void*)ICM20948::GetI()._mag, event.data.mag.vect, sizeof(event.data.mag.vect));
            break;

        case INV_SENSOR_TYPE_GEOMAG_ROTATION_VECTOR:
            break;

        case INV_SENSOR_TYPE_ROTATION_VECTOR:
            memcpy(&(event.data.quaternion.accuracy), arg, sizeof(event.data.quaternion.accuracy));
            memcpy(event.data.quaternion.quat, data, sizeof(event.data.quaternion.quat));
            memcpy((void*)ICM20948::GetI()._quat9DOF, event.data.quaternion.quat, sizeof(event.data.quaternion.quat));
            memcpy((void*)&ICM20948::GetI()._quat9DOFaccuracy, (void*)&(event.data.quaternion.accuracy), sizeof(event.data.quaternion.accuracy));
            break;

        case INV_SENSOR_TYPE_GAME_ROTATION_VECTOR:
        {
            memcpy(event.data.quaternion.quat, data, sizeof(event.data.quaternion.quat));
            event.data.quaternion.accuracy_flag = icm20948_get_grv_accuracy();
            memcpy((void*)ICM20948::GetI()._quat6DOF, event.data.quaternion.quat, sizeof(event.data.quaternion.quat));
            float tmpAccuracy = (float)event.data.quaternion.accuracy;
            memcpy((void*)&ICM20948::GetI()._quat6DOFaccuracy, (void*)&tmpAccuracy, sizeof(tmpAccuracy));
            break;
        }

        case INV_SENSOR_TYPE_BAC:
            memcpy(&(event.data.bac.event), data, sizeof(event.data.bac.event));
            break;

        case INV_SENSOR_TYPE_PICK_UP_GESTURE:
        case INV_SENSOR_TYPE_TILT_DETECTOR:
        case INV_SENSOR_TYPE_STEP_DETECTOR:
        case INV_SENSOR_TYPE_SMD:
            event.data.event = true;
            break;

        case INV_SENSOR_TYPE_B2S:
            event.data.event = true;
            memcpy(&(event.data.b2s.direction), data, sizeof(event.data.b2s.direction));
            break;

        case INV_SENSOR_TYPE_STEP_COUNTER:
            memcpy(&(event.data.step.count), data, sizeof(event.data.step.count));
            break;

        case INV_SENSOR_TYPE_ORIENTATION:
            memcpy(&(event.data.orientation), data, 3*sizeof(float));
            break;

        case INV_SENSOR_TYPE_RAW_ACCELEROMETER:
        {
            memcpy(event.data.raw3d.vect, data, sizeof(event.data.raw3d.vect));

            // Debug print first few times - FIX THE FORMAT
            static int raw_acc_count = 0;
            if (raw_acc_count < 5) {
                printf("RAW_ACC data: [%ld, %ld, %ld]\r\n",
                       (long)event.data.raw3d.vect[0],
                       (long)event.data.raw3d.vect[1],
                       (long)event.data.raw3d.vect[2]);
                raw_acc_count++;
            }

                    // The data is already in G's from the DMP
                    float raw_acc_converted[3];
                    raw_acc_converted[0] = event.data.raw3d.vect[0] * GRAVITY_CONST;
                    raw_acc_converted[1] = event.data.raw3d.vect[1] * GRAVITY_CONST;
                    raw_acc_converted[2] = event.data.raw3d.vect[2] * GRAVITY_CONST;

                    memcpy((void*)&ICM20948::GetI()._raw_acc, raw_acc_converted, sizeof(raw_acc_converted));
                    break;
                }


        case INV_SENSOR_TYPE_RAW_GYROSCOPE:
        {
            memcpy(event.data.raw3d.vect, data, sizeof(event.data.raw3d.vect));

            // Debug print first few times - FIX THE FORMAT
            static int raw_gyro_count = 0;
            if (raw_gyro_count < 5) {
                printf("RAW_GYRO data: [%ld, %ld, %ld]\r\n",
                       (long)event.data.raw3d.vect[0],
                       (long)event.data.raw3d.vect[1],
                       (long)event.data.raw3d.vect[2]);
                raw_gyro_count++;
            }

                   // The data is already in deg/s from the DMP
                   memcpy((void*)&ICM20948::GetI()._raw_gyro, event.data.raw3d.vect, sizeof(event.data.raw3d.vect));
                   break;
               }
        default:
            return;
    }
}



///-----------------------------------------------------------------------------
///         DMP related functions --  End
///-----------------------------------------------------------------------------


///-----------------------------------------------------------------------------
///         Functions for returning static instance                     [PUBLIC]
///-----------------------------------------------------------------------------

/**
 * Return reference to a singleton
 * @return reference to an internal static instance
 */
ICM20948& ICM20948::GetI()
{
    static ICM20948 singletonInstance;
    return singletonInstance;
}

/**
 * Return pointer to a singleton
 * @return pointer to a internal static instance
 */
ICM20948* ICM20948::GetP()
{
    return &(ICM20948::GetI());
}

///-----------------------------------------------------------------------------
///         Public functions used for configuring ICM20948               [PUBLIC]
///-----------------------------------------------------------------------------

/**
 * Initialize hardware used by ICM20948
 * Initializes I2C bus for communication with MPU (SDA - PN4, SCL - PN5), bus
 * frequency 1MHz, connection timeout: 100ms. Initializes pin(PA5)
 * to be toggled by ICM20948 when it has data available for reading (PA5 is
 * push-pull pin with weak pull down and 10mA strength).
 * @return One of MPU_* error codes
 */
int8_t ICM20948::InitHW()
{
    HAL_MPU_Init();
    HAL_MPU_PowerSwitch(true);

    return MPU_SUCCESS;
}

int8_t ICM20948::SetAccelerationFSR(AccelerometerFSR aFsr)
{
    //  Can't be set if the IMU has already been initialized and DMP loaded
    if (_initialized)
        return MPU_NOT_ALLOWED;

    cfg_acc_fsr = aFsr;

    return MPU_SUCCESS;
}
int8_t ICM20948::SetGyroscopeFSR(GyroscopeFSR gFsr)
{
    //  Can't be set if the IMU has already been initialized and DMP loaded
    if (_initialized)
        return MPU_NOT_ALLOWED;

    cfg_gyr_fsr = gFsr;

    return MPU_SUCCESS;
}
int8_t ICM20948::SetMagnetometerBias(float biasX, float biasY, float biasZ)
{
    //  Can't be set if the IMU has already been initialized and DMP loaded
    if (_initialized)
        return MPU_NOT_ALLOWED;

    //  Apply compass bias
    biasq16[0] = (int)(biasX*(float)(1L<<16));
    biasq16[1] = (int)(biasY*(float)(1L<<16));
    biasq16[2] = (int)(biasZ*(float)(1L<<16));

    return MPU_SUCCESS;
}

int8_t ICM20948::SetMountingMatrix(float *mountMatrix)
{
    //  Can't be set if the IMU has already been initialized and DMP loaded
    if (_initialized)
        return MPU_NOT_ALLOWED;

    memcpy((void*)mountMatrix, (void*)cfg_mounting_matrix, sizeof(cfg_mounting_matrix));

    return MPU_SUCCESS;
}

/**
 * Initialize MPU sensor, load DMP firmware and configure DMP output. Prior to
 * any software initialization, this function power-cycles the board
 * @return One of MPU_* error codes
 */
int8_t ICM20948::InitSW()
{
    printf("=== ICM20948::InitSW() START ===\r\n");

    //  Power cycle MPU chip on every SW initialization
    printf("Power cycling IMU...\r\n");
    HAL_MPU_PowerSwitch(false);
    HAL_DelayUS(50000);  // Increased from 20000
    HAL_MPU_PowerSwitch(true);
    HAL_DelayUS(100000); // Increased from 30000
    printf("  Done.\r\n");

    /*
    * Initialize icm20948 serif structure
    */
    printf("Setting up serial interface...\r\n");
    struct inv_icm20948_serif icm20948_serif;
    icm20948_serif.context   = 0;
    icm20948_serif.read_reg  = HAL_MPU_ReadBytes;
    icm20948_serif.write_reg = HAL_MPU_WriteBytes;
    icm20948_serif.max_read  = 1024*16;
    icm20948_serif.max_write = 1024*16;
    icm20948_serif.is_spi = interface_is_SPI();
    printf("  SPI mode: %d\r\n", icm20948_serif.is_spi);

    /*
     * Reset icm20948 driver states
     */
    printf("Resetting driver states...\r\n");
    inv_icm20948_reset_states(&icm_device, &icm20948_serif);
    printf("  Done.\r\n");

    printf("Registering compass...\r\n");
    inv_icm20948_register_aux_compass(&icm_device, INV_ICM20948_COMPASS_ID_AK09916, AK0991x_DEFAULT_I2C_ADDR);
    printf("  Done.\r\n");

    uint8_t i, whoami = 0xff;
    int rc;

    // =======================================================
    // --- MANUAL WAKE-UP BLOCK ---
    // =======================================================
    printf("\r\n--- Manual Wake-Up Sequence ---\r\n");
    uint8_t val;

    #define REG_BANK_SEL 0x7F
    #define PWR_MGMT_1   0x06
    #define PWR_MGMT_2   0x07

    // Select Bank 0
    printf("Selecting Bank 0...\r\n");
    val = 0x00;
    rc = HAL_MPU_WriteBytes(NULL, REG_BANK_SEL, &val, 1);
    printf("  Write result: %d\r\n", rc);
    HAL_DelayUS(1000);

    // Wake up: Auto clock
    printf("Setting auto clock...\r\n");
    val = 0x01;
    rc = HAL_MPU_WriteBytes(NULL, PWR_MGMT_1, &val, 1);
    printf("  Write result: %d\r\n", rc);
    HAL_DelayUS(100000);

    // Enable all sensors
    printf("Enabling all sensors...\r\n");
    val = 0x00;
    rc = HAL_MPU_WriteBytes(NULL, PWR_MGMT_2, &val, 1);
    printf("  Write result: %d\r\n", rc);
    HAL_DelayUS(10000);

    printf("--- Wake-Up Complete ---\r\n\r\n");

    /*
    * Get WHO_AM_I
    */
    printf("Reading WHO_AM_I register...\r\n");
    rc = inv_icm20948_get_whoami(&icm_device, &whoami);
    printf("  Read result: %d\r\n", rc);
    printf("  WHO_AM_I value: 0x%02X (expected: 0xEA)\r\n", whoami);

    if (interface_is_SPI() == 0)
    {
        if (whoami == 0xff)
        {
            printf("  WHO_AM_I failed, trying alternate I2C address...\r\n");
            switch_I2C_to_revA();
            rc = inv_icm20948_get_whoami(&icm_device, &whoami);
            printf("  Read result: %d\r\n", rc);
            printf("  WHO_AM_I value: 0x%02X\r\n", whoami);
        }
    }

    /*
    * Check WHO_AM_I value
    */
    printf("\r\nValidating WHO_AM_I...\r\n");
    for(i = 0; i < sizeof(EXPECTED_WHOAMI)/sizeof(EXPECTED_WHOAMI[0]); ++i)
    {
        printf("  Checking against expected[%d]: 0x%02X\r\n", i, EXPECTED_WHOAMI[i]);
        if(whoami == EXPECTED_WHOAMI[i])
        {
            printf("  ✓ WHO_AM_I MATCH!\r\n");
            break;
        }
    }

    if(i == sizeof(EXPECTED_WHOAMI)/sizeof(EXPECTED_WHOAMI[0]))
    {
        printf("  ✗ WHO_AM_I MISMATCH! Got 0x%02X, expected 0xEA\r\n", whoami);
        printf("  This usually means:\r\n");
        printf("    1. SPI wiring issue\r\n");
        printf("    2. Wrong chip select polarity\r\n");
        printf("    3. Chip not powered\r\n");
        printf("    4. Wrong SPI mode\r\n");
        return MPU_ERROR;
    }

    /* Setup matrices */
    printf("\r\nInitializing matrices...\r\n");
    inv_icm20948_init_matrix(&icm_device);
    printf("  Done.\r\n");

    /* Initialize DMP */
    printf("\r\nInitializing DMP (this takes a moment)...\r\n");
    rc = inv_icm20948_initialize(&icm_device, dmp3_image, sizeof(dmp3_image));
    printf("  Result: %d\r\n", rc);
    if (rc != 0)
    {
        printf("  ✗ DMP initialization FAILED!\r\n");
        return MPU_ERROR;
    }
    printf("  ✓ DMP initialized\r\n");

    /* Initialize auxiliary sensors */
    printf("\r\nInitializing auxiliary compass...\r\n");
    inv_icm20948_register_aux_compass(&icm_device, INV_ICM20948_COMPASS_ID_AK09916, AK0991x_DEFAULT_I2C_ADDR);
    rc = inv_icm20948_initialize_auxiliary(&icm_device);
    printf("  Result: %d\r\n", rc);
    if (rc == -1)
    {
        printf("  ⚠ Compass not detected (this is OK if not using magnetometer)\r\n");
    }
    else
    {
        printf("  ✓ Compass initialized\r\n");
    }

    /*
     * Set full-scale ranges
     */
    printf("\r\nSetting full-scale ranges...\r\n");
    printf("  Accel FSR: %d g\r\n", (int)cfg_acc_fsr);
    printf("  Gyro FSR: %d dps\r\n", (int)cfg_gyr_fsr);

    for (int ii = 0; ii < INV_ICM20948_SENSOR_MAX; ii++)
    {
        inv_icm20948_set_matrix(&icm_device, cfg_mounting_matrix, (inv_icm20948_sensor)ii);
    }

    icm_device.base_state.accel_averaging = 5;
    inv_icm20948_set_fsr(&icm_device, INV_ICM20948_SENSOR_RAW_ACCELEROMETER, (const void *)&cfg_acc_fsr);
    inv_icm20948_set_fsr(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, (const void *)&cfg_acc_fsr);
    inv_icm20948_set_fsr(&icm_device, INV_ICM20948_SENSOR_RAW_GYROSCOPE, (const void *)&cfg_gyr_fsr);
    inv_icm20948_set_fsr(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, (const void *)&cfg_gyr_fsr);
    inv_icm20948_set_fsr(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE_UNCALIBRATED, (const void *)&cfg_gyr_fsr);
    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_GEOMAGNETIC_FIELD, biasq16);
    printf("  Done.\r\n");

    /* Re-initialize base state */
    printf("\r\nRe-initializing base state...\r\n");
    inv_icm20948_init_structure(&icm_device);
    printf("  Done.\r\n");

    /* Load DMP firmware */
    printf("\r\nLoading DMP firmware (%zu bytes)...\r\n", sizeof(dmp3_image));
    rc = inv_icm20948_load(&icm_device, dmp3_image, sizeof(dmp3_image));
    printf("  Result: %d\r\n", rc);

    if(rc < 0)
    {
        printf("  ✗ Firmware loading FAILED!\r\n");
        return MPU_ERROR;
    }
    printf("  ✓ Firmware loaded successfully\r\n");

    _initialized = true;

    printf("\r\n=== ICM20948::InitSW() COMPLETE ===\r\n\r\n");
    return MPU_SUCCESS;
}

/**
 * Control power supply of the ICM20948
 * Enable or disable power supply of the ICM20948 using external MOSFET
 * @param en Power state
 * @return One of MPU_* error codes
 */
int8_t ICM20948::Enabled(bool en)
{
    HAL_MPU_PowerSwitch(en);

    return MPU_SUCCESS;
}

/**
 * Check if new sensor data has been received
 * @return true if new sensor data is available
 * false otherwise
 */
bool ICM20948::IsDataReady()
{
    return HAL_MPU_DataAvail();
}

/**
 * Enable sensors and set its sampling rate
 * @param sensor Sensor to enable
 * @param period Sampling period in milliseconds
 * @return
 */
int8_t ICM20948::EnableSensor(inv_icm20948_sensor sensor, uint32_t period)
{
    uint8_t retVal = 0;

    retVal = inv_icm20948_enable_sensor(&icm_device, sensor, 1);
    retVal |= inv_icm20948_set_sensor_period(&icm_device, sensor, period);

    return retVal;
}

/**
 * Disable sensor
 * @param sensor Sensor to disable
 * @return
 */
int8_t ICM20948::DisableSensor(inv_icm20948_sensor sensor)
{
    uint8_t retVal = 0;

    retVal = inv_icm20948_enable_sensor(&icm_device, sensor, 0);

    return retVal;
}

/**
 * Trigger reading data from ICM20948
 * Read data from MPU9250s' FIFO and extract quaternions, acceleration, gravity
 * vector & roll-pitch-yaw
 * @param timestamp Reference to the current time in seconds
 * @return One of MPU_* error codes
 */
int8_t ICM20948::ReadSensorData(const float &timestamp)
{
    int8_t retVal = MPU_ERROR;
    retVal = inv_icm20948_poll_sensor(&icm_device, (void *)0, build_sensor_event_data);

    // Scaling is now done in build_sensor_event_data()
    // DO NOT scale here anymore!

    return retVal;
}
///-----------------------------------------------------------------------------
///                      Data getters                                [PROTECTED]
///-----------------------------------------------------------------------------

/**
 * Return orientation as RPY angles
 * @param type One of OrientationDOF enums, describing which data to return
 * @param orientationRPY pointer to float buffer of size 3 to hold roll-pitch-yaw
 * @param inDeg if true RPY returned in degrees, if false in radians
 * @return One of MPU_* error codes
 */
int8_t ICM20948::GetOrientationRPY(OrientationDOF type, float* orientationRPY, bool inDeg)
{
    Quaternion qt;
    float _ypr[3];

    if (type == Orientation6DOF)
    {
        qt.w = _quat6DOF[0];
        qt.x = _quat6DOF[1];
        qt.y = _quat6DOF[2];
        qt.z = _quat6DOF[3];
    }
    else if (type == Orientation9DOF)
    {
        qt.w = _quat9DOF[0];
        qt.x = _quat9DOF[1];
        qt.y = _quat9DOF[2];
        qt.z = _quat9DOF[3];

    }


    // roll (x-axis rotation)
    float sinr_cosp = 2 * (qt.w * qt.x + qt.y * qt.z);
    float cosr_cosp = 1 - 2 * (qt.x * qt.x + qt.y * qt.y);
    _ypr[2] = atan2f(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    float sinp = 2 * (qt.w * qt.y - qt.z * qt.x);
    if (fabsf(sinp) >= 1)
        _ypr[1] = copysignf(M_PI / 2, sinp); // use 90 degrees if out of range
    else
        _ypr[1] = asinf(sinp);

    // yaw (z-axis rotation)
    float siny_cosp = 2 * (qt.w * qt.z + qt.x * qt.y);
    float cosy_cosp = 1 - 2 * (qt.y * qt.y + qt.z * qt.z);
    _ypr[0] = atan2f(siny_cosp, cosy_cosp);

    for (uint8_t i = 0; i < 3; i++)
        if (inDeg)
            orientationRPY[2-i] = _ypr[i]*180.0/M_PI;
        else
            orientationRPY[2-i] = _ypr[i];

    return MPU_SUCCESS;
}

// --- START OF FIXED FUNCTIONS ---

/**
 * @brief Get orientation quaternion
 */
int8_t ICM20948::GetOrientationQuat(OrientationDOF type, float* data)
{
    if (type == Orientation6DOF)
        memcpy(data, (const void*)_quat6DOF, sizeof(float)*4);
    else
        memcpy(data, (const void*)_quat9DOF, sizeof(float)*4);

    return 0;
}
/**
 * @brief Get linear acceleration
 */
int8_t ICM20948::GetLinearAcceleration(float* data)
{
    memcpy(data, (const void*)_acc, sizeof(float)*3);
    return 0;
}
/**
 * Copy angular rotation from internal buffer to user-provided one
 * @param gyro Pointer a float array of min. size 3 to store 3-axis rotation
 * data in degrees-per-second
 * @return One of MPU_* error codes
 */
int8_t ICM20948::GetGyroscope(float* data)
{
    memcpy(data, (const void*)_gyro, sizeof(float)*3);
    return 0;
}
/**
 * @brief Get acceleration data
 */
int8_t ICM20948::GetAccelerometer(float* data)
{
    memcpy(data, (const void*)_acc, sizeof(float)*3);
    return 0;
}

int8_t ICM20948::GetRawAccelerometer(float* data)
{
    memcpy(data, (const void*)_raw_acc, sizeof(float)*3);
    return 0;
}

int8_t ICM20948::GetRawGyroscope(float* data)
{
    memcpy(data, (const void*)_raw_gyro, sizeof(float)*3);
    return 0;
}

//int8_t ICM20948::SetAccelerometerBias(float biasX, float biasY, float biasZ)
//{
//    // Convert bias to Q16 format expected by DMP
//    int32_t bias[3];
//    bias[0] = (int32_t)(biasX * 2147483648.0f / 16.0f);  // Convert m/s² to Q16
//    bias[1] = (int32_t)(biasY * 2147483648.0f / 16.0f);
//    bias[2] = (int32_t)(biasZ * 2147483648.0f / 16.0f);
//
//    int rc = inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, bias);
//    return (rc == 0) ? MPU_SUCCESS : MPU_ERROR;
//}
//
//int8_t ICM20948::SetGyroscopeBias(float biasX, float biasY, float biasZ)
//{
//    // Convert bias to Q16 format expected by DMP
//    int32_t bias[3];
//    bias[0] = (int32_t)(biasX * 2147483648.0f / 2000.0f);  // Convert deg/s to Q16
//    bias[1] = (int32_t)(biasY * 2147483648.0f / 2000.0f);
//    bias[2] = (int32_t)(biasZ * 2147483648.0f / 2000.0f);
//
//    int rc = inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, bias);
//    return (rc == 0) ? MPU_SUCCESS : MPU_ERROR;
//}


//reset DMP

/**
 * Reset and restart DMP with calibration
 */
//int8_t ICM20948::ResetDMP()
//{
//    printf("Resetting DMP...\r\n");
//
//    // Disable all sensors first
//    for (int i = 0; i < INV_ICM20948_SENSOR_MAX; i++) {
//        inv_icm20948_enable_sensor(&icm_device, (inv_icm20948_sensor)i, 0);
//    }
//
//    // Small delay to let sensors stop
//    HAL_DelayUS(50000);
//
//    return MPU_SUCCESS;
//}
///**
// * Apply calibration values to the DMP
// */
//int8_t ICM20948::ApplyCalibration(float accel_bias[3], float gyro_bias[3])
//{
//    printf("Applying calibration to DMP...\r\n");
//
//    // Convert to DMP format (Q16 for accel in g, Q16 for gyro in dps)
//    int32_t accel_bias_q16[3];
//    int32_t gyro_bias_q16[3];
//
//    // Convert m/s² to g, then to Q16
//    for (int i = 0; i < 3; i++) {
//        float bias_g = accel_bias[i] / GRAVITY_CONST;
//        accel_bias_q16[i] = (int32_t)(bias_g * 65536.0f);
//
//        // Gyro bias in dps to Q16
//        gyro_bias_q16[i] = (int32_t)(gyro_bias[i] * 46850.8254f); // 2^30 / 2^15 for 250dps
//    }
//
//    // Apply biases
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, accel_bias_q16);
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, gyro_bias_q16);
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_RAW_ACCELEROMETER, accel_bias_q16);
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_RAW_GYROSCOPE, gyro_bias_q16);
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE_UNCALIBRATED, gyro_bias_q16);
//
//    printf("Calibration applied.\r\n");
//    return MPU_SUCCESS;
//}

/**
 * Fast convergence sequence - helps DMP converge faster
 */
//int8_t ICM20948::FastConvergence()
//{
//    printf("Running fast convergence sequence...\r\n");
//
//    // Temporarily enable sensors at high rate
//    inv_icm20948_enable_sensor(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, 1);
//    inv_icm20948_enable_sensor(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, 1);
//    inv_icm20948_enable_sensor(&icm_device, INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR, 1);
//
//    // Set very high sample rate temporarily (helps convergence)
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, 1000);
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, 1000);
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR, 1000);
//
//    // Feed DMP rapidly for 10 seconds with better progress indication
//    printf("  Pre-feeding DMP (10 seconds)...\r\n");
//    const int total_iterations = 1000;
//    const int update_interval = 50; // Update every 0.5 seconds
//
//    for(int i = 0; i < total_iterations; i++) {
//        // Poll sensor
//        inv_icm20948_poll_sensor(&icm_device, NULL, NULL);
//
//        // Show progress every update_interval iterations
//        if(i % update_interval == 0) {
//            int percentage = (i * 100) / total_iterations;
//            int seconds_elapsed = i / 100;
//            int seconds_remaining = (total_iterations - i) / 100;
//
//            printf("\r  Progress: [");
//
//            // Draw progress bar
//            int bar_width = 30;
//            int filled = (percentage * bar_width) / 100;
//            for(int j = 0; j < bar_width; j++) {
//                if(j < filled) printf("█");
//                else printf("░");
//            }
//
//            printf("] %d%% - %d sec elapsed, %d sec remaining",
//                   percentage, seconds_elapsed, seconds_remaining);
//            fflush(stdout);
//        }
//
//        HAL_DelayUS(10000); // 10ms
//    }
//
//    printf("\r  Progress: [");
//    for(int j = 0; j < 30; j++) printf("█");
//    printf("] 100%% - Complete!                    \r\n");
//
//    // Return to normal rates
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, 5000);
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, 5000);
//    inv_icm20948_set_sensor_period(&icm_device, INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR, 5000);
//
//    printf("  Fast convergence complete!\r\n");
//
//    return MPU_SUCCESS;
//}

/**
 * Enable DMP sensors with proper configuration
 */
//int8_t ICM20948::EnableDMPSensors()
//{
//    // This function is now handled in main.cpp with individual EnableSensor calls
//
//    return MPU_SUCCESS;
//}
//
///**
// * Restore previously converged state (for future use with flash/EEPROM)
// */
//int8_t ICM20948::RestoreConvergedState(float accel_bias[3], float gyro_bias[3])
//{
//    printf("Restoring saved DMP state...\r\n");
//
//    // Convert to DMP format
//    int32_t accel_bias_q16[3];
//    int32_t gyro_bias_q16[3];
//
//    for(int i = 0; i < 3; i++) {
//        float bias_g = accel_bias[i] / GRAVITY_CONST;
//        accel_bias_q16[i] = (int32_t)(bias_g * 65536.0f);
//
//        float bias_rads = gyro_bias[i] * 0.017453293f;
//        gyro_bias_q16[i] = (int32_t)(bias_rads * 32768.0f * 250.0f);
//    }
//
//    // Apply to DMP
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_ACCELEROMETER, accel_bias_q16);
//    inv_icm20948_set_bias(&icm_device, INV_ICM20948_SENSOR_GYROSCOPE, gyro_bias_q16);
//
//    // Note: The base_state structure doesn't have accel_accuracy and gyro_accuracy members
//    // Instead, we'll use the DMP's internal accuracy tracking which is automatic
//
//    return MPU_SUCCESS;
//}
//
///**
// * Get current DMP convergence status
// */
//bool ICM20948::IsConverged()
//{
//    // Check accuracy using the API functions
//    return (inv_icm20948_get_accel_accuracy() >= 2 &&
//            inv_icm20948_get_gyro_accuracy() >= 2);
//}
/**
 * Enable DMP sensors with proper configuration
 */

// --- END OF FIXED FUNCTIONS ---


/**
 * Copy mag. field strength from internal buffer to user-provided one
 * @param mag Pointer a float array of min. size 3 to store 3-axis mag. field
 * strength data
 * @return One of MPU_* error codes
 */
int8_t ICM20948::GetMagnetometer(float *mag)
{
    memcpy((void*)mag, (void*)_mag, sizeof(float)*3);

    return MPU_SUCCESS;
}

/**
 * Copy gravity vector from internal buffer to user-provided one
 * @param gv Pointer a float array of min. size 3 to store 3D vector data
 * @return One of MPU_* error codes
 */
int8_t ICM20948::GetGravity(float *gv)
{
    memcpy((void*)gv, (void*)_gv, sizeof(float)*3);

    return MPU_SUCCESS;
}

void ICM20948::_SetAcceleration(float *acc)
{
    //  Median filter with windows 3 on acceleration
    static const uint8_t windowSize = 23;
    static LinkedList buffer;
    static uint8_t counter = 0;

    //  Insert the element on the list, in a sorted manner
    if (buffer.Size() == windowSize)
        buffer.DeleteWhereIndex(counter);
    buffer.addS(acc[0], counter);

    //  Take a middle element from the sorted list
    if (buffer.Size() == windowSize)
        _acc[0] = buffer.at((windowSize-1)/2);

    //  Increment counter for the next step
    counter = (counter + 1) % windowSize;
}

/**
 * Update gyroscope data
 * Updates raw gyroscope data by passing it through a median filter (window=3)
 * @param gyro New gyro data sample [x,y,z]
 */
void  ICM20948::_SetGyroscope(float *gyro)
{
    //  Median filter with windows 3 on gyro
     static int8_t counter = 0;
     static float buffer[3][3];

     memcpy((void*)&buffer[counter], (void*)gyro, sizeof(float)*3);

     //  For each axis, go through all 3 members and find median then save
     //  median into a variable that will be returned as final gyro value
     for (int8_t axis = 0; axis < 3; axis++)
         for (int8_t i = counter; i < 6; i++)
             if ( ((buffer[i%3][axis] >= buffer[(i-1+3)%3][axis]) &&
                   (buffer[i%3][axis] <= buffer[(i+1)%3][axis])) ||
                  ((buffer[i%3][axis] <= buffer[(i-1+3)%3][axis]) &&
                   (buffer[i%3][axis] >= buffer[(i+1)%3][axis])) )
             {
                 _gyro[axis] = buffer[i%3][axis];
                 break;
             }

     counter = (counter + 1) % 3;
}


ICM20948::ICM20948(): _initialized(false), _quat9DOFaccuracy(0.0), _quat6DOFaccuracy(0.0)
{
    //  Initialize arrays
    memset((void*)_acc, 0, sizeof(_acc));
    memset((void*)_gyro, 0, sizeof(_gyro));
    memset((void*)_mag, 0, sizeof(_mag));
    memset((void*)_gv, 0, sizeof(_gv));
    memset((void*)_quat9DOF, 0, sizeof(_quat9DOF));
    memset((void*)_quat6DOF, 0, sizeof(_quat6DOF));
    // ADD THESE:
    memset((void*)_raw_acc, 0, sizeof(_raw_acc));
    memset((void*)_raw_gyro, 0, sizeof(_raw_gyro));
}

ICM20948::~ICM20948()
{}

#endif  /* __HAL_USE_MPU9250_DMP__ */
