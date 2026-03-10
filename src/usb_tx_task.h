/**
 * @file usb_tx_task.h
 * @brief USB Serial transmit task
 */

#ifndef USB_TX_TASK_H
#define USB_TX_TASK_H

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * CONFIGURATION - REDUCED STACK
 ******************************************************************************/

#define USB_TX_TASK_PRIORITY        (tskIDLE_PRIORITY + 3)
#define USB_TX_TASK_STACK_SIZE      (384)       /* Was configMINIMAL*6, now 384 words = 1.5KB */
#define USB_TX_TASK_NAME            "USB_TX"

/*******************************************************************************
 * PUBLIC FUNCTIONS
 ******************************************************************************/

BaseType_t usb_tx_task_create(void);
TaskHandle_t usb_tx_task_get_handle(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_TX_TASK_H */
