/**
  ******************************************************************************
  * @file           : dc_ac.c
  * @brief          : DC removal and AC extraction filter for PPG signals
  ******************************************************************************
  * Module Overview:
  *   Implements a moving-average filter used to estimate the DC component of the PPG signal.
  *   The AC component is computed by subtracting the DC estimate from the raw sample.
  *
  * Algorithm:
  *   - Maintain a sliding window of N samples
  *   - Compute DC = average of window
  *   - AC = raw sample - DC
  *
  * Used in the signal processing pipeline before peak detection.
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
*/

#include "dc_ac.h"

/* Initialize DC/AC filter
 *
 * f	   : filter structure
 * buffer  : circular buffer used for moving average window
 * N       : window length (number of samples)
 */
void dc_ac_init(dc_ac_filter *f, uint32_t *buffer, uint16_t N)
{
	f->N = N;
	f->buf = buffer;
	f->idx = 0;
	f->sum = 0;
	f->filled = 0;
	f->dc = 0;
	f->ac = 0;

	// Initialize circular buffer to zero
	for(uint16_t i = 0; i < N; i++)
	{
		f->buf[i] = 0;
	}
}

/* Update filter with a new raw sample
 *
 * Computes:
 *   DC = moving average of last N samples
 *   AC = raw sample - DC
 */
void dc_ac_update(dc_ac_filter *f, uint32_t raw)
{
	// Fill buffer until the moving-average window is full
	if(f->filled < f->N)
	{
		f->sum += raw;
		f->buf[f->idx] = raw;
		f->idx++;
		f->filled++;


		if(f->idx >= f->N)
		{
			f->idx = 0;
		}

	f->dc = (uint32_t)(f->sum / f->filled);
	}

	// Sliding window update once buffer is full
	else
	{
		uint32_t old = f->buf[f->idx];
		f->sum -= old;
		f->sum += raw;
		f->buf[f->idx] = raw;
		f->idx++;

		if(f->idx >= f->N)
		{
			f->idx = 0;
		}

		f->dc = (uint32_t)(f->sum / f->N);
	}

	// AC component = raw sample - DC estimate
	f->ac = (int32_t)raw - (int32_t)f->dc;
}

/* Returns true when the moving-average window is fully populated */
bool dc_ac_ready(const dc_ac_filter *f)
{
	return (f->filled >= f->N);
}
