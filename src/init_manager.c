/**
 * @file init_manager.c
 * @brief Event-driven initialization manager - with health monitoring
 */
#include "init_manager.h"
#include "shared_data.h"
#include "motor_task.h"
#include "imu_wrapper.h"

#include "cyhal.h"
#include "cybsp.h"

#include <stdio.h>
#include <string.h>

/*******************************************************************************
 * GLOBAL VARIABLES
 ******************************************************************************/
EventGroupHandle_t g_init_event_group = NULL;
init_status_t      g_init_status      = {0};

/*******************************************************************************
 * EXTERNAL REFERENCES
 ******************************************************************************/
extern cyhal_i2c_t g_motor_i2c;

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t  s_init_task_handle = NULL;
static volatile bool s_reset_requested  = false;

/* State names for debugging - stored in flash (const) */
static const char* const s_state_names[] = {
    "POWER_ON",
    "HW_SETTLE",
    "I2C_INIT",
    "MTR_DETECT",
    "MTR_CONFIG",
    "IMU_HW",
    "IMU_WHOAMI",
    "IMU_DMP",
    "IMU_SENSOR",
    "IMU_CAL",
    "COMPLETE",
    "FAILED"
};

/*******************************************************************************
 * I2C CONFIGURATION
 ******************************************************************************/
#define INIT_I2C_SDA_PIN        P10_1
#define INIT_I2C_SCL_PIN        P10_0
#define INIT_I2C_FREQ_HZ        400000u
#define INIT_MOTOR_I2C_ADDR     0x24u
#define INIT_REG_FW_VER         0xFEu

/*******************************************************************************
 * HELPER FUNCTIONS
 ******************************************************************************/
static void set_state(init_state_t new_state)
{
    if (new_state != g_init_status.current_state) {
        printf("# INIT: %s -> %s\r\n",
               s_state_names[g_init_status.current_state],
               s_state_names[new_state]);
        g_init_status.current_state = new_state;
    }
}

static void set_error(const char *error)
{
    strncpy(g_init_status.last_error, error,
            sizeof(g_init_status.last_error) - 1);
    g_init_status.last_error[sizeof(g_init_status.last_error) - 1] = '\0';
    printf("# ERR: INIT %s\r\n", error);
}

static void signal_event(EventBits_t event)
{
    if (g_init_event_group != NULL) {
        xEventGroupSetBits(g_init_event_group, event);
    }
}

static uint32_t get_backoff_delay(uint32_t retry_count, uint32_t base_delay)
{
    uint32_t delay = base_delay * (1 << retry_count);
    if (delay > 3000) delay = 3000;
    return delay;
}

/*******************************************************************************
 * I2C FUNCTIONS
 ******************************************************************************/
static bool init_i2c_bus(void)
{
    cy_rslt_t result;

    result = cyhal_i2c_init(&g_motor_i2c, INIT_I2C_SDA_PIN,
                             INIT_I2C_SCL_PIN, NULL);
    if (result != CY_RSLT_SUCCESS) {
        return false;
    }

    cyhal_i2c_cfg_t cfg = {
        .is_slave       = false,
        .address        = 0,
        .frequencyhal_hz = INIT_I2C_FREQ_HZ
    };

    result = cyhal_i2c_configure(&g_motor_i2c, &cfg);
    if (result != CY_RSLT_SUCCESS) {
        cyhal_i2c_free(&g_motor_i2c);
        return false;
    }

    return true;
}

static bool verify_i2c_bus(void)
{
    uint8_t   dummy = 0;
    cy_rslt_t result;

    result = cyhal_i2c_master_write(&g_motor_i2c, INIT_MOTOR_I2C_ADDR,
                                     &dummy, 0, true, 50);
    return (result == CY_RSLT_SUCCESS);
}

static bool read_motor_fw_version(uint8_t *fw_version)
{
    uint8_t   reg = INIT_REG_FW_VER;
    cy_rslt_t result;

    result = cyhal_i2c_master_write(&g_motor_i2c, INIT_MOTOR_I2C_ADDR,
                                     &reg, 1, true, 100);
    if (result != CY_RSLT_SUCCESS) return false;

    cyhal_system_delay_ms(2);

    result = cyhal_i2c_master_read(&g_motor_i2c, INIT_MOTOR_I2C_ADDR,
                                    fw_version, 1, 0, 100);
    return (result == CY_RSLT_SUCCESS);
}

/*******************************************************************************
 * STATE HANDLERS
 ******************************************************************************/
static bool do_power_on(void)
{
    printf("# INIT: Power-on delay...\r\n");
    g_init_status.init_start_time_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    vTaskDelay(pdMS_TO_TICKS(INIT_POWER_ON_DELAY_MS));
    return true;
}

static bool do_hardware_settle(void)
{
    printf("# INIT: Hardware settle...\r\n");
    vTaskDelay(pdMS_TO_TICKS(INIT_HARDWARE_SETTLE_MS));
    return true;
}

static bool do_i2c_init(void)
{
    uint16_t retry;

    HEALTH_UPDATE(i2c, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_I2C_RETRIES; retry++) {
        printf("# INIT: I2C init (%d/%d)...\r\n",
               retry + 1, INIT_MAX_I2C_RETRIES);

        if (init_i2c_bus()) {
            vTaskDelay(pdMS_TO_TICKS(50));

            if (verify_i2c_bus()) {
                printf("# INIT: I2C OK\r\n");
                g_init_status.i2c_ready = true;
                signal_event(INIT_EVT_I2C_READY);
                HEALTH_UPDATE(i2c, HEALTH_OK);
                return true;
            }
            cyhal_i2c_free(&g_motor_i2c);
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        uint32_t delay = get_backoff_delay(retry, INIT_I2C_RETRY_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(delay));
    }

    set_error("I2C init failed");
    HEALTH_UPDATE(i2c, HEALTH_FAIL);
    printf("# FATAL: I2C bus initialization failed after %d retries\r\n",
           INIT_MAX_I2C_RETRIES);
    return false;
}

static bool do_motor_detect(void)
{
    uint16_t retry;
    uint8_t  fw_version = 0;

    HEALTH_UPDATE(motor_driver, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_MOTOR_RETRIES; retry++) {
        printf("# INIT: Motor detect (%d/%d)...\r\n",
               retry + 1, INIT_MAX_MOTOR_RETRIES);

        if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            bool ok = read_motor_fw_version(&fw_version);
            xSemaphoreGive(g_i2c_mutex);

            if (ok) {
                printf("# INIT: Motor FW=0x%02X\r\n", fw_version);
                HEALTH_UPDATE(motor_driver, HEALTH_OK);
                return true;
            }
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        uint32_t delay = get_backoff_delay(retry, 200);
        vTaskDelay(pdMS_TO_TICKS(delay));
    }

    set_error("Motor not found");
    HEALTH_UPDATE(motor_driver, HEALTH_FAIL);
    printf("# ERROR: Motor driver not detected on I2C bus\r\n");
    return false;
}

static bool do_motor_configure(void)
{
    printf("# INIT: Motor ready\r\n");
    g_init_status.motor_ready = true;
    signal_event(INIT_EVT_MOTOR_READY);
    HEALTH_UPDATE(motor_config, HEALTH_OK);
    return true;
}

static bool do_imu_hardware(void)
{
    uint16_t retry;

    HEALTH_UPDATE(imu_hw, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_IMU_HW_RETRIES; retry++) {
        printf("# INIT: IMU HW (%d/%d)...\r\n",
               retry + 1, INIT_MAX_IMU_HW_RETRIES);

        if (imu_init_hardware() == IMU_OK) {
            printf("# INIT: IMU HW OK\r\n");
            g_init_status.imu_hw_ready = true;
            signal_event(INIT_EVT_IMU_HW_READY);
            HEALTH_UPDATE(imu_hw, HEALTH_OK);
            return true;
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        vTaskDelay(pdMS_TO_TICKS(get_backoff_delay(retry, 200)));
    }

    set_error("IMU HW failed");
    HEALTH_UPDATE(imu_hw, HEALTH_FAIL);
    printf("# ERROR: IMU hardware initialization failed\r\n");
    return false;
}

static bool do_imu_whoami(void)
{
    printf("# INIT: IMU stabilize...\r\n");
    vTaskDelay(pdMS_TO_TICKS(100));
    return true;
}

static bool do_imu_dmp_load(void)
{
    uint16_t retry;

    HEALTH_UPDATE(imu_dmp, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_DMP_RETRIES; retry++) {
        printf("# INIT: DMP load (%d/%d)...\r\n",
               retry + 1, INIT_MAX_DMP_RETRIES);
        printf("# INIT: Please wait 10-15s...\r\n");

        imu_error_t result = imu_init_software();

        if (result == IMU_OK) {
            printf("# INIT: DMP OK!\r\n");
            g_init_status.imu_dmp_ready = true;
            signal_event(INIT_EVT_IMU_DMP_READY);
            HEALTH_UPDATE(imu_dmp, HEALTH_OK);
            return true;
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        printf("# WARN: DMP load failed attempt %d, resetting IMU...\r\n",
               retry + 1);

        imu_reset_hardware();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    set_error("DMP load failed");
    HEALTH_UPDATE(imu_dmp, HEALTH_FAIL);
    printf("# FATAL: DMP firmware load failed after %d retries\r\n",
           INIT_MAX_DMP_RETRIES);
    return false;
}

static bool do_imu_sensors(void)
{
    uint16_t retry;

    HEALTH_UPDATE(imu_sensors, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_SENSOR_RETRIES; retry++) {
        printf("# INIT: IMU sensors (%d/%d)...\r\n",
               retry + 1, INIT_MAX_SENSOR_RETRIES);

        if (imu_enable_sensors() == IMU_OK) {
            printf("# INIT: Sensors OK\r\n");
            g_init_status.imu_sensors_ready = true;
            signal_event(INIT_EVT_IMU_SENSORS_READY);
            HEALTH_UPDATE(imu_sensors, HEALTH_OK);
            return true;
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    set_error("Sensor enable failed");
    HEALTH_UPDATE(imu_sensors, HEALTH_FAIL);
    printf("# ERROR: IMU sensor enable failed\r\n");
    return false;
}

static bool do_imu_calibrate(void)
{
    uint16_t      retry;
    imu_gyro_cal_t cal;

    HEALTH_UPDATE(imu_cal, HEALTH_INIT);

    for (retry = 0; retry < INIT_MAX_CAL_RETRIES; retry++) {
        printf("# INIT: Gyro cal (%d/%d)...\r\n",
               retry + 1, INIT_MAX_CAL_RETRIES);
        printf("# INIT: Keep still!\r\n");

        if (imu_calibrate_gyro(&cal) == IMU_OK && cal.valid) {
            printf("# INIT: Gyro bias: [%.3f,%.3f,%.3f]\r\n",
                   cal.bias[0], cal.bias[1], cal.bias[2]);

            if (xSemaphoreTake(g_status_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_system_status.gyro_bias[0]    = cal.bias[0];
                g_system_status.gyro_bias[1]    = cal.bias[1];
                g_system_status.gyro_bias[2]    = cal.bias[2];
                g_system_status.gyro_calibrated = true;
                xSemaphoreGive(g_status_mutex);
            }

            g_init_status.imu_calibrated = true;
            signal_event(INIT_EVT_IMU_CALIBRATED);
            HEALTH_UPDATE(imu_cal, HEALTH_OK);
            return true;
        }

        g_init_status.retry_count = retry + 1;
        g_init_status.total_retries++;

        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    /* Calibration failure is not fatal - use zero bias */
    printf("# WARN: Gyro calibration failed, using zero bias\r\n");
    g_init_status.imu_calibrated = true;
    signal_event(INIT_EVT_IMU_CALIBRATED);
    HEALTH_UPDATE(imu_cal, HEALTH_DEGRADED);
    return true;
}

/*******************************************************************************
 * RESET STATUS
 ******************************************************************************/
static void reset_init_status(void)
{
    g_init_status.current_state     = INIT_STATE_POWER_ON;
    g_init_status.last_failed_state = INIT_STATE_POWER_ON;
    g_init_status.retry_count       = 0;
    g_init_status.total_retries     = 0;
    g_init_status.i2c_ready         = false;
    g_init_status.motor_ready       = false;
    g_init_status.imu_hw_ready      = false;
    g_init_status.imu_dmp_ready     = false;
    g_init_status.imu_sensors_ready = false;
    g_init_status.imu_calibrated    = false;
    g_init_status.encoder_ready     = false;
    g_init_status.system_ready      = false;
    g_init_status.last_error[0]     = '\0';

    if (g_init_event_group) {
        xEventGroupClearBits(g_init_event_group, 0xFFFF);
    }

    /* Reset health states */
    if (g_health_mutex != NULL &&
        xSemaphoreTake(g_health_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        memset(&g_system_health, 0, sizeof(g_system_health));
        xSemaphoreGive(g_health_mutex);
    }
}

/*******************************************************************************
 * RUN INITIALIZATION SEQUENCE
 ******************************************************************************/
static bool run_init_sequence(void)
{
    /* Step 1: Power on */
    set_state(INIT_STATE_POWER_ON);
    if (!do_power_on()) return false;

    /* Step 2: Hardware settle */
    set_state(INIT_STATE_HARDWARE_SETTLE);
    if (!do_hardware_settle()) return false;

    /* Step 3: I2C init */
    set_state(INIT_STATE_I2C_INIT);
    if (!do_i2c_init()) {
        g_init_status.last_failed_state = INIT_STATE_I2C_INIT;
        return false;
    }

    /* Step 4: Motor detect */
    set_state(INIT_STATE_MOTOR_DETECT);
    if (!do_motor_detect()) {
        g_init_status.last_failed_state = INIT_STATE_MOTOR_DETECT;
        return false;
    }

    /* Step 5: Motor configure */
    set_state(INIT_STATE_MOTOR_CONFIGURE);
    if (!do_motor_configure()) {
        g_init_status.last_failed_state = INIT_STATE_MOTOR_CONFIGURE;
        return false;
    }

    /* Step 6: IMU hardware */
    set_state(INIT_STATE_IMU_HARDWARE);
    if (!do_imu_hardware()) {
        g_init_status.last_failed_state = INIT_STATE_IMU_HARDWARE;
        return false;
    }

    /* Step 7: IMU WHO_AM_I / stabilize */
    set_state(INIT_STATE_IMU_WHOAMI);
    if (!do_imu_whoami()) {
        g_init_status.last_failed_state = INIT_STATE_IMU_WHOAMI;
        return false;
    }

    /* Step 8: DMP load */
    set_state(INIT_STATE_IMU_DMP_LOAD);
    if (!do_imu_dmp_load()) {
        g_init_status.last_failed_state = INIT_STATE_IMU_DMP_LOAD;
        return false;
    }

    /* Step 9: Enable sensors */
    set_state(INIT_STATE_IMU_SENSORS);
    if (!do_imu_sensors()) {
        g_init_status.last_failed_state = INIT_STATE_IMU_SENSORS;
        return false;
    }

    /* Step 10: Calibrate */
    set_state(INIT_STATE_IMU_CALIBRATE);
    if (!do_imu_calibrate()) {
        g_init_status.last_failed_state = INIT_STATE_IMU_CALIBRATE;
        return false;
    }

    /* Switch SPI to high speed for runtime */
    imu_set_high_speed_mode();

    /* Complete! */
    set_state(INIT_STATE_COMPLETE);
    g_init_status.init_complete_time_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    g_init_status.system_ready          = true;
    g_init_status.encoder_ready         = true;

    signal_event(INIT_EVT_ENCODER_READY);
    signal_event(INIT_EVT_ALL_READY);

    HEALTH_UPDATE(encoder, HEALTH_OK);
    HEALTH_UPDATE(system,  HEALTH_OK);

    uint32_t elapsed = g_init_status.init_complete_time_ms -
                       g_init_status.init_start_time_ms;
    printf("# INIT: Complete in %lu ms (%u retries)\r\n",
           (unsigned long)elapsed,
           (unsigned)g_init_status.total_retries);

    return true;
}

/*******************************************************************************
 * INIT MANAGER TASK
 ******************************************************************************/
static void init_manager_task(void *pvParameters)
{
    (void)pvParameters;

    printf("# INIT: Manager started\r\n");

    for (;;) {
        reset_init_status();

        if (run_init_sequence()) {
            printf("# INIT: System ready\r\n");
        } else {
            set_state(INIT_STATE_FAILED);
            HEALTH_UPDATE(system, HEALTH_FAIL);
            printf("# FATAL: Initialization failed at %s\r\n",
                   s_state_names[g_init_status.last_failed_state]);
            signal_event(INIT_EVT_FAILURE);
        }

        /* Wait for reset request */
        while (!s_reset_requested) {
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        s_reset_requested = false;
        printf("# INIT: Re-initializing...\r\n");
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t init_manager_create(void)
{
    g_init_event_group = xEventGroupCreate();
    if (g_init_event_group == NULL) {
        return pdFAIL;
    }

    memset(&g_init_status, 0, sizeof(g_init_status));

    return xTaskCreate(
        init_manager_task,
        INIT_MANAGER_TASK_NAME,
        INIT_MANAGER_TASK_STACK,
        NULL,
        INIT_MANAGER_TASK_PRIORITY,
        &s_init_task_handle
    );
}

bool init_manager_wait_for(EventBits_t events, uint32_t timeout_ms)
{
    if (g_init_event_group == NULL) return false;

    EventBits_t bits = xEventGroupWaitBits(
        g_init_event_group,
        events,
        pdFALSE,       /* Don't clear */
        pdTRUE,        /* Wait for all */
        pdMS_TO_TICKS(timeout_ms)
    );

    return ((bits & events) == events);
}

bool init_manager_is_ready(void)
{
    return g_init_status.system_ready;
}

void init_manager_get_status(init_status_t *status)
{
    if (status != NULL) {
        memcpy(status, &g_init_status, sizeof(init_status_t));
    }
}

void init_manager_request_reset(void)
{
    s_reset_requested = true;
}

const char* init_manager_state_name(init_state_t state)
{
    if ((uint8_t)state >= INIT_STATE_COUNT) return "UNKNOWN";
    return s_state_names[(uint8_t)state];
}
