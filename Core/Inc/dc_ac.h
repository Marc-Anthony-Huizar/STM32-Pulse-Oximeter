/**
  ******************************************************************************
  * @file           : dc_ac.h
  * @author         : Marc Anthony Huizar
  * @brief          : DC removal and AC extraction filter (moving average)
  ******************************************************************************
  *
  * Module Overview:
  *   Computes DC and AC components of a PPG signal using a moving average.
  *
  * Responsibilities:
  *   - Estimate DC component via sliding window average
  *   - Extract AC component (signal - DC)
  *
  * Notes:
  *   - Input should be raw sensor data
  *   - Output is used for downstream filtering and peak detection
  ******************************************************************************
*/

#ifndef DC_AC_H
#define DC_AC_H

#include <stdbool.h>
#include <stdint.h>

// Filter State
typedef struct
{
	uint16_t N;	// Window Length

	uint32_t *buf;	// Circular buffer (Size N)
	uint16_t idx;	// Current index
	uint64_t sum;	// Running sum (prevents overflow)
	uint16_t filled;	// Number of valid samples

	uint32_t dc;	// DC component (moving average)
    int32_t ac;		// AC component (raw - DC)
}	dc_ac_filter;

/* Initialize DC/AC filter */
void dc_ac_init(dc_ac_filter *f, uint32_t *buffer, uint16_t N);

/* Update filter with new sample */
void dc_ac_update(dc_ac_filter *f, uint32_t raw);

/* Check if filter is fully initialized
 * Use before relying on output values
*/
bool dc_ac_ready(const dc_ac_filter *f);

#endif
