/**
 * @file health_monitor.h
 * @brief Runtime health monitoring and status reporting
 *
 * Message formats sent over UART:
 *   Status:  # STATUS: i2c:OK mot:OK imu:OK enc:OK sys:READY
 *   Error:   # ERROR: Motor I2C communication lost
 *   Warn:    # WARN: IMU calibration degraded, using zero bias
 *   Recovery:# INFO: Motor communication restored
 */
#ifndef HEALTH_MONITOR_H
#define HEALTH_MONITOR_H

#include "FreeRTOS.h"
#include "task.h"
#include "shared_data.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * CONFIGURATION
 ******************************************************************************/
#define HEALTH_TASK_STACK_SIZE   (384)
#define HEALTH_TASK_PRIORITY    (tskIDLE_PRIORITY + 2)
#define HEALTH_TASK_NAME        "Health"
#define HEALTH_CHECK_PERIOD_MS  (1000)   /* Check every 1 second */

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

/**
 * @brief Create the health monitor task
 */
BaseType_t health_monitor_create(void);

/**
 * @brief Send full status report over UART
 *        Called after START command is received.
 *        All lines start with # so app catches them as log messages.
 *        Keywords ERROR/WARN/FATAL trigger app alerts.
 */
void health_send_status_report(void);

/**
 * @brief Get health state as short string
 */
const char* health_state_name(health_state_t state);

/**
 * @brief Get overall IMU health (combines hw + dmp + sensors + cal)
 */
health_state_t health_get_imu_overall(void);

#ifdef __cplusplus
}
#endif

#endif /* HEALTH_MONITOR_H */
