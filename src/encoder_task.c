/**
 * @file encoder_task.c
 * @brief Encoder reading task with per-delta speed-dependent compensation
 *        and runtime health monitoring
 */
#include "encoder_task.h"
#include "motor_task.h"
#include "shared_data.h"
#include "init_manager.h"

#include "cyhal.h"
#include "cyhal_i2c.h"
#include "cybsp.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*******************************************************************************
 * COMPENSATION TABLE
 ******************************************************************************/
typedef struct {
    int8_t speed;
    float  factor;
} comp_point_t;

static const comp_point_t COMP_TABLE[] = {
    {  0, 1.0000f },
    { 10, 1.0010f },
    { 15, 1.0025f },
    { 20, 1.0058f },
    { 25, 1.0115f },
    { 30, 1.01435f },
    { 40, 1.50f },
};
#define COMP_TABLE_SIZE (sizeof(COMP_TABLE) / sizeof(COMP_TABLE[0]))

static float get_compensation(int8_t speed)
{
    float s = (float)((speed < 0) ? -speed : speed);

    for (uint8_t i = 0; i < (uint8_t)(COMP_TABLE_SIZE - 1); i++) {
        float s_lo = (float)COMP_TABLE[i].speed;
        float s_hi = (float)COMP_TABLE[i + 1].speed;

        if (s >= s_lo && s <= s_hi) {
            float span = s_hi - s_lo;
            if (span < 0.001f) return COMP_TABLE[i].factor;
            float frac = (s - s_lo) / span;
            return COMP_TABLE[i].factor +
                   frac * (COMP_TABLE[i + 1].factor - COMP_TABLE[i].factor);
        }
    }

    return COMP_TABLE[COMP_TABLE_SIZE - 1].factor;
}

/*******************************************************************************
 * PRIVATE VARIABLES
 ******************************************************************************/
static TaskHandle_t s_encoder_task_handle = NULL;
static bool         s_initial_captured    = false;

static float   s_comp_accum[NUM_MOTORS];
static int32_t s_prev_raw[NUM_MOTORS];
static bool    s_comp_initialized = false;

/*******************************************************************************
 * OPTIMIZED ENCODER READ
 ******************************************************************************/
static bool encoder_read_all_counts(int32_t counts[NUM_MOTORS])
{
    uint8_t   reg = ENCODER_REG_MOTOR_ENCODER;
    uint8_t   buf[16];
    cy_rslt_t r;

    r = cyhal_i2c_master_write(&g_motor_i2c, ENCODER_I2C_ADDR,
                                &reg, 1, true, ENCODER_I2C_TIMEOUT_MS);
    if (r != CY_RSLT_SUCCESS) return false;

    cyhal_system_delay_ms(2);

    r = cyhal_i2c_master_read(&g_motor_i2c, ENCODER_I2C_ADDR,
                               buf, 16u, 0, ENCODER_I2C_TIMEOUT_MS);
    if (r != CY_RSLT_SUCCESS) return false;

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        uint32_t v = ((uint32_t)buf[i * 4 + 0] << 24) |
                     ((uint32_t)buf[i * 4 + 1] << 16) |
                     ((uint32_t)buf[i * 4 + 2] <<  8) |
                     ((uint32_t)buf[i * 4 + 3]);
        counts[i] = (int32_t)v;
    }

    return true;
}

/*******************************************************************************
 * ROUNDING HELPER
 ******************************************************************************/
static inline int32_t float_to_int32(float x)
{
    return (int32_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

/*******************************************************************************
 * CORE: read encoders, compensate, health track, update shared data
 ******************************************************************************/
static void read_all_encoders(void)
{
    int32_t  raw_counts[NUM_MOTORS];
    uint32_t timestamp = xTaskGetTickCount() * portTICK_PERIOD_MS;
    bool     read_ok   = false;

    /* ---- Step 1: I2C read (mutex protected) ---- */
    if (xSemaphoreTake(g_i2c_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        read_ok = encoder_read_all_counts(raw_counts);
        xSemaphoreGive(g_i2c_mutex);
    }

    if (!read_ok) {
        /* I2C failure — increment error counter for health monitor */
        HEALTH_INC_ERROR(encoder_i2c_errors);

        if (xSemaphoreTake(g_encoder_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            g_encoder_data.valid = false;
            xSemaphoreGive(g_encoder_mutex);
        }
        return;
    }

    /* Successful read — reset error counter and update timestamp */
    HEALTH_RESET_ERROR(encoder_i2c_errors);
    HEALTH_UPDATE_TIMESTAMP(encoder_last_ok_ms);

    /* ---- Step 2: Per-delta compensation ---- */
    if (!s_comp_initialized) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            s_prev_raw[i]   = raw_counts[i];
            s_comp_accum[i] = (float)raw_counts[i];
        }
        s_comp_initialized = true;
    } else {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            int32_t delta_raw = raw_counts[i] - s_prev_raw[i];
            int8_t  spd       = g_current_motor_speeds[i];
            float   comp      = get_compensation(spd);

            s_comp_accum[i] += (float)delta_raw * comp;
            s_prev_raw[i]    = raw_counts[i];
        }
    }

    /* ---- Step 3: Publish compensated counts ---- */
    if (xSemaphoreTake(g_encoder_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {

        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            g_encoder_data.counts[i] = float_to_int32(s_comp_accum[i]);
        }
        g_encoder_data.timestamp_ms = timestamp;
        g_encoder_data.valid        = true;

        if (!s_initial_captured) {
            memcpy(g_encoder_data.initial_counts, g_encoder_data.counts,
                   sizeof(g_encoder_data.counts));
            s_initial_captured = true;
        }

        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            g_encoder_data.delta_counts[i] =
                abs(g_encoder_data.counts[i] - g_encoder_data.initial_counts[i]);
        }

        xSemaphoreGive(g_encoder_mutex);
    }
}

/*******************************************************************************
 * TASK ENTRY
 ******************************************************************************/
static void encoder_task_function(void *pvParameters)
{
    (void)pvParameters;

    TickType_t       last_wake_time;
    const TickType_t period = pdMS_TO_TICKS(ENCODER_TASK_PERIOD_MS);

    SAFE_PRINTF("# ENCODER_TASK: Started, waiting for init_manager...\r\n");

    if (!init_manager_wait_for(INIT_EVT_ENCODER_READY, 120000)) {
        printf("# ERROR: Encoder task timeout waiting for init\r\n");
        vTaskSuspend(NULL);
        return;
    }

    printf("# ENCODER_TASK: Init complete — compensation active\r\n");
    printf("# ENCODER_READY\r\n");

    last_wake_time = xTaskGetTickCount();

    for (;;) {
        read_all_encoders();
        vTaskDelayUntil(&last_wake_time, period);
    }
}

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/
BaseType_t encoder_task_create(void)
{
    memset(&g_encoder_data, 0, sizeof(g_encoder_data));
    g_encoder_data.valid = false;
    s_initial_captured   = false;
    s_comp_initialized   = false;
    memset(s_comp_accum, 0, sizeof(s_comp_accum));
    memset(s_prev_raw,   0, sizeof(s_prev_raw));

    return xTaskCreate(
        encoder_task_function,
        ENCODER_TASK_NAME,
        ENCODER_TASK_STACK_SIZE,
        NULL,
        ENCODER_TASK_PRIORITY,
        &s_encoder_task_handle
    );
}

bool encoder_get_data(encoder_data_t *data)
{
    if (data == NULL) return false;

    if (xSemaphoreTake(g_encoder_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(data, &g_encoder_data, sizeof(encoder_data_t));
        bool result = g_encoder_data.valid;
        xSemaphoreGive(g_encoder_mutex);
        return result;
    }
    return false;
}

void encoder_reset_initial(void)
{
    if (xSemaphoreTake(g_encoder_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(g_encoder_data.initial_counts, g_encoder_data.counts,
               sizeof(g_encoder_data.counts));
        memset(g_encoder_data.delta_counts, 0,
               sizeof(g_encoder_data.delta_counts));
        xSemaphoreGive(g_encoder_mutex);
    }
}

uint32_t encoder_get_delta(uint8_t motor)
{
    uint32_t delta = 0;

    if (motor < 1 || motor > NUM_MOTORS) return 0;

    if (xSemaphoreTake(g_encoder_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        delta = (uint32_t)g_encoder_data.delta_counts[motor - 1];
        xSemaphoreGive(g_encoder_mutex);
    }
    return delta;
}
