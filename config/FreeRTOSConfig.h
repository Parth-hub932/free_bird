#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "cy_utils.h"
#include "cycfg_system.h"

/* FORCE DISABLE LOW POWER FOR DEBUGGING */
#undef  CY_CFG_PWR_SYS_IDLE_MODE
#define CY_CFG_PWR_SYS_IDLE_MODE CY_CFG_PWR_MODE_ACTIVE

/*-----------------------------------------------------------
 * Basic kernel config
 *----------------------------------------------------------*/
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0

extern uint32_t SystemCoreClock;
#define configCPU_CLOCK_HZ                      SystemCoreClock

#define configTICK_RATE_HZ                      1000u
#define configMAX_PRIORITIES                    7
#define configMINIMAL_STACK_SIZE                128
#define configMAX_TASK_NAME_LEN                 16
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               10
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIME_SLICING                  1
#define configENABLE_BACKWARD_COMPATIBILITY     0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 5

/*-----------------------------------------------------------
 * Memory allocation
 *----------------------------------------------------------*/
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configTOTAL_HEAP_SIZE                   ((size_t)(40 * 1024))
#define configAPPLICATION_ALLOCATED_HEAP        0

/*-----------------------------------------------------------
 * Hook functions
 *----------------------------------------------------------*/
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/*-----------------------------------------------------------
 * Stats / trace
 *----------------------------------------------------------*/
#define configGENERATE_RUN_TIME_STATS           0
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    0

/*-----------------------------------------------------------
 * Co-routines
 *----------------------------------------------------------*/
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         1

/*-----------------------------------------------------------
 * Software timers
 *----------------------------------------------------------*/
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               3
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            (configMINIMAL_STACK_SIZE * 2)

/*-----------------------------------------------------------
 * Interrupt priorities  (STANDARD FreeRTOS style)
 *----------------------------------------------------------*/
/* Cortex-M4 on PSoC 6 has 3 priority bits */
#define configPRIO_BITS                         3

/* Library-style priorities (0 = highest, 7 = lowest) */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        7
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   5  /* ISR using FreeRTOS API must be >= 5 */

/* Shift into the top bits of the 8-bit priority field */
#define configKERNEL_INTERRUPT_PRIORITY   ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY      << (8 - configPRIO_BITS) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
                                           ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

#define configMAX_API_CALL_INTERRUPT_PRIORITY   configMAX_SYSCALL_INTERRUPT_PRIORITY

/*-----------------------------------------------------------
 * API include options
 *----------------------------------------------------------*/
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xResumeFromISR                  1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          0
#define INCLUDE_eTaskGetState                   0
#define INCLUDE_xEventGroupSetBitFromISR        1
#define INCLUDE_xTimerPendFunctionCall          1
#define INCLUDE_xTaskAbortDelay                 0
#define INCLUDE_xTaskGetHandle                  0
#define INCLUDE_xTaskResumeFromISR              1

/*-----------------------------------------------------------
 * Assert → routes to vAssertCalled() in main.c
 *----------------------------------------------------------*/
void vAssertCalled(const char *file, unsigned long line);

#if defined(NDEBUG)
    #define configASSERT(x) CY_UNUSED_PARAMETER(x)
#else
    #define configASSERT(x)                           \
        do {                                          \
            if ((x) == 0)                             \
            {                                         \
                vAssertCalled(__FILE__, __LINE__);    \
            }                                         \
        } while (0)
#endif

/*-----------------------------------------------------------
 * Handler names
 *----------------------------------------------------------*/
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/*-----------------------------------------------------------
 * Heap scheme (not very important for now)
 *----------------------------------------------------------*/
#define HEAP_ALLOCATION_TYPE1                   (1)
#define HEAP_ALLOCATION_TYPE2                   (2)
#define HEAP_ALLOCATION_TYPE3                   (3)
#define HEAP_ALLOCATION_TYPE4                   (4)
#define HEAP_ALLOCATION_TYPE5                   (5)
#define NO_HEAP_ALLOCATION                      (0)

#define configHEAP_ALLOCATION_SCHEME            (HEAP_ALLOCATION_TYPE4)

/*-----------------------------------------------------------
 * Tickless idle + newlib
 *----------------------------------------------------------*/
#define configUSE_TICKLESS_IDLE                 0
#define configUSE_NEWLIB_REENTRANT              0

#endif /* FREERTOS_CONFIG_H */
