#if !defined(ICM20948_H_) && defined(__HAL_USE_ICM20948__)
#define ICM20948_H_

enum OrientationDOF
{
    Orientation6DOF,
    Orientation9DOF
};

enum AccelerometerFSR
{
    AccelFSR2g = 2,
    AccelFSR4g = 4,
    AccelFSR8g = 8,
    AccelFSR16g = 16
};

enum GyroscopeFSR
{
    GyroFSR250dps = 250,
    GyroFSR500dps = 500,
    GyroFSR1000dps = 1000,
    GyroFSR2000dps = 2000
};

//  Custom error codes for the library
#define MPU_SUCCESS             0
#define MPU_ERROR               2
#define MPU_NOT_ALLOWED         3

extern "C" {
    #include "Invn/Devices/Drivers/Icm20948/Icm20948Setup.h"
}

/**
 * Class object for ICM20948 sensor
 */
class ICM20948
{
    friend void build_sensor_event_data(void * context, inv_icm20948_sensor sensortype,
                                       uint64_t timestamp, const void * data, const void *arg);
    public:
        static ICM20948& GetI();
        static ICM20948* GetP();

        // Configuration (must be called BEFORE InitSW)
        int8_t SetAccelerationFSR(AccelerometerFSR aFsr);
        int8_t SetGyroscopeFSR(GyroscopeFSR gFsr);
        int8_t SetMagnetometerBias(float biasX, float biasY, float biasZ);
        int8_t SetMountingMatrix(float *mountMatrix);

        // Initialization
        int8_t InitHW();
        int8_t InitSW();
        int8_t Enabled(bool en);

        // Sensor control
        int8_t EnableSensor(inv_icm20948_sensor sensor, uint32_t period);
        int8_t DisableSensor(inv_icm20948_sensor sensor);

        // Data polling
        bool   IsDataReady();
        int8_t ReadSensorData(const float &timestamp);

        // Data getters
        int8_t GetAccelerometer(float *data);       // Accelerometer (with gravity)
        int8_t GetLinearAcceleration(float *data);  // Linear accel (gravity removed by DMP)
        int8_t GetGyroscope(float* data);           // Gyroscope data
        int8_t GetMagnetometer(float *mag);         // Magnetometer data
        int8_t GetGravity(float *gv);               // Gravity vector
        int8_t GetOrientationRPY(OrientationDOF type, float* orientationRPY, bool inDeg);
        int8_t GetOrientationQuat(OrientationDOF type, float* orientationQuat);

        // RAW data getters (for calibration)
        int8_t GetRawAccelerometer(float *data);    // RAW accel (no DMP processing)
        int8_t GetRawGyroscope(float *data);        // RAW gyro (no DMP processing)

    protected:
        ICM20948();
        ~ICM20948();

    private:
        // Delete copy constructor and assignment operator
        ICM20948(const ICM20948&) = delete;
        ICM20948& operator=(const ICM20948&) = delete;

        /**
         * Data setters using averaging windows (optional internal filtering)
         */
        void _SetAcceleration(float *acc);
        void _SetGyroscope(float *gyro);

        bool _initialized;

        // Sensor data buffers
        volatile float _acc[3];      // Accelerometer
        volatile float _gyro[3];     // Gyroscope [x,y,z] in deg/s
        volatile float _mag[3];      // Magnetometer [x,y,z]
        volatile float _gv[3];       // Gravity vector [x,y,z] in m/s²

        // RAW sensor buffers (added for calibration)
        volatile float _raw_acc[3];  // Raw accelerometer data
        volatile float _raw_gyro[3]; // Raw gyroscope data

        // Quaternions and accuracy
        volatile float _quat9DOF[4];
        volatile float _quat9DOFaccuracy;
        volatile float _quat6DOF[4];
        volatile float _quat6DOFaccuracy;
};

#endif /* ICM20948_H_ */
