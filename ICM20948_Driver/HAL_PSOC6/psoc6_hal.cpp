/**
 * psoc6_hal.cpp - HAL for PSoC 6
 */

#include "cyhal.h"
#include "cybsp.h"
#include <stdio.h>
#include <string.h>

// Declare external variables from main.cpp
extern cyhal_spi_t spi;
extern cyhal_gpio_t CS_PIN;
extern cyhal_timer_t timer;
#define CS_PIN P9_3

// ============================================================================
// C linkage for HAL functions
// ============================================================================
extern "C" {

// ============================================================================
// TIMING FUNCTIONS (required by InvenSense driver)
// ============================================================================

void inv_icm20948_sleep_us(int us)
{
    cyhal_system_delay_us(us);
}

uint64_t inv_icm20948_get_time_us(void)
{
    return (uint64_t)cyhal_timer_read(&timer);
}

void HAL_DelayUS(uint32_t us)
{
    cyhal_system_delay_us(us);
}

// ============================================================================
// POWER MANAGEMENT
// ============================================================================

void HAL_MPU_Init(void)
{
    // Already initialized in main.cpp
}

void HAL_MPU_PowerSwitch(bool powerState)
{
    // No external power switch - do nothing
    (void)powerState;
}

bool HAL_MPU_DataAvail(void)
{
    // Polling mode - always return true
    return true;
}

// ============================================================================
// SPI COMMUNICATION
// ============================================================================

void HAL_MPU_WriteByte(uint8_t I2Caddress, uint8_t regAddress, uint8_t data)
{
    (void)I2Caddress;

    uint8_t tx[2];
    tx[0] = regAddress & 0x7F;
    tx[1] = data;

    cyhal_gpio_write(CS_PIN, 0);
    cyhal_spi_transfer(&spi, tx, 2, NULL, 0, 0);
    cyhal_gpio_write(CS_PIN, 1);
}

int HAL_MPU_WriteBytes(void *context, uint8_t regAddress,
                       const uint8_t *data, uint32_t length)
{
    (void)context;

    uint8_t tx_buf[256];
    if (length > 255) return -1;

    tx_buf[0] = regAddress & 0x7F;
    memcpy(&tx_buf[1], data, length);

    cyhal_gpio_write(CS_PIN, 0);
    cyhal_spi_transfer(&spi, tx_buf, length + 1, NULL, 0, 0);
    cyhal_gpio_write(CS_PIN, 1);

    return 0;
}

uint8_t HAL_MPU_ReadByte(uint8_t I2Caddress, uint8_t regAddress)
{
    (void)I2Caddress;

    uint8_t tx[2] = {0};
    uint8_t rx[2] = {0};

    tx[0] = regAddress | 0x80;
    tx[1] = 0x00;

    cyhal_gpio_write(CS_PIN, 0);
    cyhal_spi_transfer(&spi, tx, 2, rx, 2, 0);
    cyhal_gpio_write(CS_PIN, 1);

    return rx[1];
}

int HAL_MPU_ReadBytes(void *context, uint8_t regAddress,
                      uint8_t *data, uint32_t length)
{
    (void)context;

    uint8_t tx_buf[256] = {0};
    uint8_t rx_buf[256] = {0};

    if (length > 255) return -1;

    tx_buf[0] = regAddress | 0x80;

    cyhal_gpio_write(CS_PIN, 0);
    cy_rslt_t result = cyhal_spi_transfer(&spi, tx_buf, length + 1, rx_buf, length + 1, 0);
    cyhal_gpio_write(CS_PIN, 1);

    if (result != CY_RSLT_SUCCESS) {
        return -1;
    }

    memcpy(data, &rx_buf[1], length);

    return 0;
}

// ============================================================================
// BOARD FUNCTIONS (stubs for compatibility)
// ============================================================================

void HAL_BOARD_CLOCK_Init(void)
{
    // Already done by cybsp_init()
}

void HAL_BOARD_Reset(void)
{
    NVIC_SystemReset();
}

} // extern "C"
