/**
  ******************************************************************************
  * @file           : ac_smooth.h
  * @author         : Marc Anthony Huizar
  * @brief          : Fixed-point IIR low-pass filter for AC signal smoothing
  ******************************************************************************
  *
  * Module Overview:
  *   Provides smoothing of AC PPG signals using a first-order IIR filter.
  *
  * Filter:
  *      y[n] = y[n-1] + ((x[n] - y[n-1]) >> k)
  *
  * Notes:
  *   - Uses bit shifting instead of division for efficiency
  *   - No floating-point operations
  *
  ******************************************************************************
*/

#ifndef AC_SMOOTH_H
#define AC_SMOOTH_H

#include <stdint.h>
#include <stdbool.h>

// Filter State
typedef struct
{
	uint8_t k;	// Smoothing Factor (2^k divisor)

	int32_t y;	// Current filtered output
	bool inited;	// Initialization flag
} ac_smoother;

/* Initialize AC smoothing filter */
void ac_smooth_init(ac_smoother *s, uint8_t k);


/* Update filter with new AC sample */
int32_t ac_smooth_update(ac_smoother *s, int32_t x);

#endif
