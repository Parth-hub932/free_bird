#ifndef __HAL_H__
#define __HAL_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Timing functions
void inv_icm20948_sleep_us(int us);
uint64_t inv_icm20948_get_time_us(void);
void HAL_DelayUS(uint32_t us);

// Power management
void HAL_MPU_Init(void);
void HAL_MPU_PowerSwitch(bool powerState);
bool HAL_MPU_DataAvail(void);

// SPI communication
void HAL_MPU_WriteByte(uint8_t I2Caddress, uint8_t regAddress, uint8_t data);
int HAL_MPU_WriteBytes(void *context, uint8_t regAddress, const uint8_t *data, uint32_t length);
uint8_t HAL_MPU_ReadByte(uint8_t I2Caddress, uint8_t regAddress);
int HAL_MPU_ReadBytes(void *context, uint8_t regAddress, uint8_t *data, uint32_t length);

// Board functions
void HAL_BOARD_CLOCK_Init(void);
void HAL_BOARD_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __HAL_H__ */
