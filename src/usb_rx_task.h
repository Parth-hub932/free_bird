/**
 * @file usb_rx_task.h
 * @brief USB serial receive task
 */

#ifndef USB_RX_TASK_H
#define USB_RX_TASK_H

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * CONFIGURATION - REDUCED STACK
 ******************************************************************************/

#define USB_RX_TASK_NAME            "USB_RX"
#define USB_RX_TASK_STACK_SIZE      (384)       /* Was 1024, now 384 words = 1.5KB */
#define USB_RX_TASK_PRIORITY        (tskIDLE_PRIORITY + 3)
#define RX_BUFFER_SIZE              (128)

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t usb_rx_task_create(void);
TaskHandle_t usb_rx_task_get_handle(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_RX_TASK_H */
