/**
  ******************************************************************************
  * @file           : peak_detect.h
  * @author         : Marc Anthony Huizar
  * @brief          : Hysteresis-based peak detection for PPG signals
  ******************************************************************************
  *
  * Module Overview:
  *   Provides peak detection and BPM estimation from filtered PPG signals.
  *
  * Responsibilities:
  *   - Detect valid heartbeats using threshold + hysteresis
  *   - Enforce refractory period between peaks
  *   - Estimate BPM from inter-beat interval (IBI)
  *
  ******************************************************************************
*/

#ifndef PEAK_DETECT_H
#define PEAK_DETECT_H

#include <stdint.h>
#include <stdbool.h>

/* Peak Detector State */
typedef struct
{
    uint16_t fs_hz;				// Sampling Frequency
    uint16_t min_peak_dist;		// Minimum samples between peaks

    uint32_t sample_index;
    uint32_t last_peak_index;

    int32_t  thresh_hi;		// Upper threshold (arm)
    int32_t  thresh_lo;		// Lower threshold (release


    bool armed;
    int32_t  peak_val;
    int32_t last_peak_val;
    int32_t min_peak_val;

    uint32_t ibi_est;	// Smoothed inter-beat interval
    uint8_t have_ibi;

    uint16_t bpm;		// Computed heart rate

} peak_det_t;

/* Initializes Peak Detector */
void peak_init(peak_det_t *p, uint16_t fs_hz, int32_t thresh_hi, int32_t thresh_lo);

/* Process New Sample
 * Returns true if valid heartbeat detected
*/
bool peak_update(peak_det_t *p, int32_t x);

#endif
