/**
  ******************************************************************************
  * @file           : ac_smooth.c
  * @brief          : AC smoothing filter
  ******************************************************************************
  * Module Overview:
  *   Implements a lightweight IIR low-pass filter used to smooth the
  *   AC component of the MAX30102 PPG waveform.
  *
  * Filter Applied:
  *   y[n] = y[n-1] + (x[n] - y[n-1]) / (2^k)
  *
  * Division is implemented using a right shift for computational efficiency:
  *   (x - y) >> k
  *
  * Avoids floating-point operations and is suitable for embedded systems.
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
*/

#include "ac_smooth.h"
/* Initialize AC smoothing filter
 *
 * s : filter structure
 * k : smoothing factor (shift amount)
 */
void ac_smooth_init(ac_smoother *s, uint8_t k)
{
	s->k = k;
	s->y = 0;
	s->inited = false;
}

/* Update filter with a new AC sample
 * Returns the smoothed signal value.
 */
int32_t ac_smooth_update(ac_smoother *s, int32_t x)
{
	if(!s->inited)
	{
		// Initializes filter with the first sample
		s->y = x;
		s->inited = true;
		return s->y;
	}

	// IIR smoothing filter
	s->y = s->y + ((x - s->y) >> s->k);
	return s->y;
}
