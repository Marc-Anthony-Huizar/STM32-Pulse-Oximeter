/**
  ******************************************************************************
  * @file           : peak_detect.c
  * @brief          : Heartbeat peak detection and BPM estimation
  ******************************************************************************
  * Module Overview:
  *   Implements hysteresis-based peak detection for PPG signals obtained from the MAX30102 sensor.
  *   Detects valid heartbeats and computes BPM from the inter-beat interval (IBI).
  *
  * Algorithm:
  *   1. Arm detection when signal crosses upper threshold
  *   2. Track maximum value during pulse
  *   3. Detect pulse end when signal falls below lower threshold
  *   4. Apply refractory and amplitude filtering
  *   5. Compute BPM from inter-beat interval
  *
  * Features:
  *   - Hysteresis threshold detection
  *   - Refractory period filtering
  *   - Minimum amplitude filtering
  *   - BPM estimation
  *   - Inter-beat interval smoothing
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
 */

#include "peak_detect.h"
#include <stdbool.h>

/* Debug variables used to inspect inter-beat interval behavior */
volatile uint32_t dbg_dist_used = 0;	// Distance after filtering
volatile uint32_t dbg_dist_raw  = 0;	// Raw peak-to-peak distance

/* Initializes the peak detector
 *
 * fs_hz	  : Sampling frequency of the input signal
 * thresh_hi  : Upper threshold used to arm detection
 * thresh_lo  : Lower threshold used to detect the pulse end
*/

void peak_init(peak_det_t *p, uint16_t fs_hz, int32_t thresh_hi, int32_t thresh_lo)
{
    p->fs_hz = fs_hz;

    // Default refractory period = 600ms
    // Prevents detecting multiple peaks within a single heartbeat
    p->min_peak_dist = (uint16_t)((fs_hz * 600U) / 1000U);
    if (p->min_peak_dist < 20) p->min_peak_dist = 20;

    // Sample counters used for inter-beat interval calculation
    p->sample_index = 0;
    p->last_peak_index = 0;

    // Hysteresis thresholds for pulse detection
    p->thresh_hi = thresh_hi;
    p->thresh_lo = thresh_lo;

    p->armed = false;
    p->peak_val = 0;

    p->last_peak_val = 0;
    p->min_peak_val  = 80;   // Minimum accepted pulse amplitude (varies per user)

    p->ibi_est = 0;
    p->have_ibi = 0;

    p->bpm = 0;
}

/* Process new filtered sample and detect heartbeat
 *
 * Returns true when a valid heartbeat (peak) is detected.
 *
 */
bool peak_update(peak_det_t *p, int32_t x)
{
    p->sample_index++;

    // Ignore very small signals (noise / no finger contact)
    if (x < 20) return false;

    // Arm peak detection when signal crosses upper threshold
    if (!p->armed)
    {
        if (x >= p->thresh_hi)
        {
            p->armed = true;
            p->peak_val = x;
        }
        return false;
    }

    // Track maximum signal value during the pulse
    if (x > p->peak_val)
        p->peak_val = x;

    // Stay inside pulse until signal drops below lower threshold
    if (x > p->thresh_lo)
        return false;

    // Pulse ended when signal drops below lower threshold
    p->armed = false;

    uint32_t dist = p->sample_index - p->last_peak_index;
    dbg_dist_raw = dist;

    // Refractory (only after first accepted peak)
    if (p->last_peak_index != 0 && dist < p->min_peak_dist)
    {
        p->peak_val = 0;
        return false;
    }

    // Minimum amplitude (set by calibration in fifo.c)
    if (p->min_peak_val != 0 && p->peak_val < p->min_peak_val)
    {
        p->peak_val = 0;
        return false;
    }

    // Accept peak
    dbg_dist_used = dist;

    // BPM from IBI (needs a previous peak)
    if (p->last_peak_index != 0 && dist != 0)
    {
    	// BPM = (60 * sampling_frequency) / inter-beat interval
        uint32_t bpm = (60U * (uint32_t)p->fs_hz) / dist;

        if (bpm >= 30 && bpm <= 220)
            p->bpm = (uint16_t)bpm;
        else
            p->bpm = 0;
    }

    p->last_peak_index = p->sample_index;

    // Exponential smoothing of inter-beat interval (reduces BPM jitter)
    if (!p->have_ibi)
    {
        p->ibi_est = dist;
        p->have_ibi = 1;
    }
    else
    {
        p->ibi_est = (p->ibi_est * 3U + dist) / 4U;
    }

    p->last_peak_val = p->peak_val;
    p->peak_val = 0;

    return true;
}
