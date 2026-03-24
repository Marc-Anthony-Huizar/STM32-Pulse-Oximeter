/**
  ******************************************************************************
  * @file           : fifo.h
  * @author         : Marc Anthony Huizar
  * @brief          : MAX30102 FIFO interface and sample parsing
  ******************************************************************************
  *
  * Module Overview:
  *   Provides access to MAX30102 FIFO data and converts raw bytes into
  *   RED/IR sample pairs for signal processing.
  *
  * Responsibilities:
  *   - Query available samples in FIFO
  *   - Read raw FIFO data over I2C
  *   - Parse 6-byte records into structured samples
  *   - Provide integration point for signal processing pipeline
  *
  ******************************************************************************
*/

#ifndef FIFO_H
#define FIFO_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "oximeterp.h"   // MAX30102 driver interface

// MAX30102 FIFO Registers
#define FIFO_WR_PTR 0x04	// Write pointer
#define FIFO_RD_PTR 0x06	// Read pointer
#define FIFO_DATA   0x07	// FIFO data register

/* Sample container */
typedef struct
{
    uint32_t red;
    uint32_t ir;
} sample_t;

/* Get number of available samples in FIFO */
HAL_StatusTypeDef fifo_samples_available(uint8_t *samples);

/* Read raw samples from FIFO */
HAL_StatusTypeDef fifo_read_samples(uint8_t samples, uint8_t *buf);

/* Parse raw FIFO data into sample structures */
void fifo_parse_many(const uint8_t *buf, uint8_t samples, sample_t *out);

/* Clear FIFO pointers */
HAL_StatusTypeDef fifo_flush(void);

/* Test routine (reads, processes, and updates pipeline) */
void fifo_test(void);

#endif
