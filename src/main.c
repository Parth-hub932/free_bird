/**
 * @file main.c
 * @brief Robot Interface Controller - Main Entry Point
 *        Added health monitoring task and health mutex
 */
#include "cyhal.h"
#include "cybsp.h"
#include "cy_retarget_io.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>

#include "shared_data.h"
#include "init_manager.h"
#include "imu_task.h"
#include "usb_tx_task.h"
#include "usb_rx_task.h"
#include "motor_task.h"
#include "encoder_task.h"
#include "health_monitor.h"

/*******************************************************************************
 * GLOBAL VARIABLE DEFINITIONS
 ******************************************************************************/
QueueHandle_t      g_imu_data_queue    = NULL;
QueueHandle_t      g_command_queue     = NULL;
QueueHandle_t      g_motor_speed_queue = NULL;

SemaphoreHandle_t  g_uart_mutex    = NULL;
SemaphoreHandle_t  g_status_mutex  = NULL;
SemaphoreHandle_t  g_i2c_mutex     = NULL;
SemaphoreHandle_t  g_encoder_mutex = NULL;
SemaphoreHandle_t  g_health_mutex  = NULL;

system_status_t    g_system_status    = {0};
motor_command_t    g_latest_motor_cmd = {0};
encoder_data_t     g_encoder_data     = {0};
system_health_t    g_system_health    = {0};

volatile int8_t g_current_motor_speeds[NUM_MOTORS] = {0};

/*******************************************************************************
 * HEAP CHECK FUNCTION
 ******************************************************************************/
static void print_heap_info(void)
{
    size_t free_heap = xPortGetFreeHeapSize();
    size_t min_heap  = xPortGetMinimumEverFreeHeapSize();

    printf("# Heap: Free=%u, MinEver=%u\r\n",
           (unsigned int)free_heap,
           (unsigned int)min_heap);
}

/*******************************************************************************
 * PRIVATE FUNCTIONS
 ******************************************************************************/
static bool create_rtos_objects(void)
{
    printf("# Creating queues...\r\n");

    g_imu_data_queue = xQueueCreate(IMU_DATA_QUEUE_LENGTH,
                                     sizeof(imu_data_packet_t));
    if (g_imu_data_queue == NULL) {
        printf("# ERROR: IMU queue failed!\r\n");
        print_heap_info();
        return false;
    }

    g_command_queue = xQueueCreate(COMMAND_QUEUE_LENGTH,
                                    sizeof(command_packet_t));
    if (g_command_queue == NULL) {
        printf("# ERROR: Command queue failed!\r\n");
        print_heap_info();
        return false;
    }

    g_motor_speed_queue = xQueueCreate(MOTOR_SPEED_QUEUE_LENGTH,
                                        sizeof(motor_speed_cmd_t));
    if (g_motor_speed_queue == NULL) {
        printf("# ERROR: Motor queue failed!\r\n");
        print_heap_info();
        return false;
    }

    printf("# Creating mutexes...\r\n");

    g_uart_mutex = xSemaphoreCreateMutex();
    if (g_uart_mutex == NULL) {
        printf("# ERROR: UART mutex failed!\r\n");
        print_heap_info();
        return false;
    }

    g_status_mutex = xSemaphoreCreateMutex();
    if (g_status_mutex == NULL) {
        printf("# ERROR: Status mutex failed!\r\n");
        print_heap_info();
        return false;
    }

    g_i2c_mutex = xSemaphoreCreateMutex();
    if (g_i2c_mutex == NULL) {
        printf("# ERROR: I2C mutex failed!\r\n");
        print_heap_info();
        return false;
    }

    g_encoder_mutex = xSemaphoreCreateMutex();
    if (g_encoder_mutex == NULL) {
        printf("# ERROR: Encoder mutex failed!\r\n");
        print_heap_info();
        return false;
    }

    g_health_mutex = xSemaphoreCreateMutex();
    if (g_health_mutex == NULL) {
        printf("# ERROR: Health mutex failed!\r\n");
        print_heap_info();
        return false;
    }

    printf("# RTOS objects created\r\n");
    print_heap_info();
    return true;
}

static bool create_all_tasks(void)
{
    BaseType_t result;

    printf("# Creating tasks...\r\n");
    print_heap_info();

    /* 1. Init Manager (highest priority) */
    result = init_manager_create();
    if (result != pdPASS) {
        printf("# ERROR: Init manager failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - Init manager OK\r\n");
    print_heap_info();

    /* 2. USB RX task */
    result = usb_rx_task_create();
    if (result != pdPASS) {
        printf("# ERROR: USB RX failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - USB RX OK\r\n");
    print_heap_info();

    /* 3. USB TX task */
    result = usb_tx_task_create();
    if (result != pdPASS) {
        printf("# ERROR: USB TX failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - USB TX OK\r\n");
    print_heap_info();

    /* 4. Motor task */
    result = motor_task_create();
    if (result != pdPASS) {
        printf("# ERROR: Motor failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - Motor OK\r\n");
    print_heap_info();

    /* 5. Encoder task */
    result = encoder_task_create();
    if (result != pdPASS) {
        printf("# ERROR: Encoder failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - Encoder OK\r\n");
    print_heap_info();

    /* 6. IMU task */
    result = imu_task_create();
    if (result != pdPASS) {
        printf("# ERROR: IMU failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - IMU OK\r\n");
    print_heap_info();

    /* 7. Health monitor task */
    result = health_monitor_create();
    if (result != pdPASS) {
        printf("# ERROR: Health monitor failed!\r\n");
        print_heap_info();
        return false;
    }
    printf("# - Health monitor OK\r\n");
    print_heap_info();

    return true;
}

/*******************************************************************************
 * MAIN
 ******************************************************************************/
int main(void)
{
    cy_rslt_t result;

    result = cybsp_init();
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }

    __enable_irq();

    result = cy_retarget_io_init(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX,
                                  USB_SERIAL_BAUD_RATE);
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }

    printf("\r\n\r\n");
    printf("########################################\r\n");
    printf("# Robot Interface Controller v2.2\r\n");
    printf("# Encoder compensation + Health monitor\r\n");
    printf("########################################\r\n\r\n");

    print_heap_info();

    memset(&g_system_status,    0, sizeof(g_system_status));
    memset(&g_latest_motor_cmd, 0, sizeof(g_latest_motor_cmd));
    memset(&g_encoder_data,     0, sizeof(g_encoder_data));
    memset(&g_system_health,    0, sizeof(g_system_health));
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        g_current_motor_speeds[i] = 0;
    }

    if (!create_rtos_objects()) {
        printf("# FATAL: RTOS objects failed!\r\n");
        CY_ASSERT(0);
    }

    if (!create_all_tasks()) {
        printf("# FATAL: Task creation failed!\r\n");
        CY_ASSERT(0);
    }

    printf("# Starting scheduler...\r\n");
    printf("########################################\r\n\r\n");

    vTaskStartScheduler();

    printf("# FATAL: Scheduler exited!\r\n");
    for (;;) {
        __WFI();
    }
}

/*******************************************************************************
 * FreeRTOS HOOKS
 ******************************************************************************/
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    printf("\r\n# FATAL: STACK OVERFLOW in '%s'!\r\n", pcTaskName);
    CY_ASSERT(0);
}

void vApplicationMallocFailedHook(void)
{
    printf("\r\n# FATAL: MALLOC FAILED!\r\n");
    print_heap_info();
    CY_ASSERT(0);
}

void vApplicationIdleHook(void)
{
}

void vApplicationTickHook(void)
{
}

void vAssertCalled(const char *file, unsigned long line)
{
    taskDISABLE_INTERRUPTS();
    printf("# FATAL: ASSERT at %s:%lu\r\n", file, line);
    for (;;) {}
}
