/**
  ******************************************************************************
  * @file           : oximeterp.h
  * @author         : Marc Anthony Huizar
  * @brief          : MAX30102 pulse oximeter driver interface
  ******************************************************************************
  *
  * Module Overview:
  *   Declares the public interface for MAX30102 register access and
  *   sensor configuration over I2C
  *
  * Responsibilities:
  *   - Bind HAL I2C handle to the driver
  *   - Provide single and multi-register read/write access
  *   - Configure operating mode, sample settings, and LED slots
  *
  ******************************************************************************
*/

#ifndef OXIMETERP_H
#define OXIMETERP_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* MAX30102 Register Map */
#define MODE_CONFIG   0x09 	// Mode configuration register
#define SPO2_CONFIG   0x0A 	// SpO2 configuration register
#define LED_1         0x0C 	// LED1 pulse amplitude
#define LED_2         0x0D 	// LED2 pulse amplitude

/* I2C Address */
#define OXIMETERP_I2C_ADDR_7BIT   0x57									// MAX30102 7-bit address
#define OXIMETERP_I2C_ADDR_8BIT   (OXIMETERP_I2C_ADDR_7BIT << 1)		// HAL 8-bit address

/* Bind HAL i2C handle once during system startup */
void oximeterp_bind_i2c(I2C_HandleTypeDef *hi2c);

/* Basic Register Access */
HAL_StatusTypeDef oximeterp_write_reg(uint8_t reg, uint8_t val);
HAL_StatusTypeDef oximeterp_read_reg(uint8_t reg, uint8_t *val);

/* Bit manipulation helpers */
HAL_StatusTypeDef oximeterp_set_bits(uint8_t reg, uint8_t mask);
HAL_StatusTypeDef oximeterp_clear_bits(uint8_t reg, uint8_t mask);

/* Device Control */
HAL_StatusTypeDef oximeterp_reset(void);
HAL_StatusTypeDef oximeterp_wait_reset(void);
HAL_StatusTypeDef oximeterp_wake(void);

/* Sensor Configuration */
HAL_StatusTypeDef oximeterp_set_mode(void);
HAL_StatusTypeDef oximeterp_set_sample(void);
HAL_StatusTypeDef oximeterp_set_slots(void);
HAL_StatusTypeDef oximeterp_LED_ON(void);

HAL_StatusTypeDef oximeterp_read_multi(uint8_t start_reg, uint8_t *buf, uint16_t len);

#endif
