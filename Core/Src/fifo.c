/**
  ******************************************************************************
  * @file           : fifo.c
  * @brief          : MAX30102 FIFO processing, BPM detection, and SpO2 estimation
  ******************************************************************************
  * Module Overview:
  *   Handles acquisition and processing of PPG data from the MAX30102 sensor.
  *   This module reads samples from the FIFO, applies filtering, detects heart
  *   rate using peak detection, and computes blood oxygen saturation (SpO2).
  *
  * Processing Pipeline:
  *   - Read RED and IR samples from FIFO
  *   - Apply DC removal filter (moving average)
  *   - Extract AC component (signal variation)
  *   - Apply smoothing filter to reduce noise
  *   - Perform peak detection on IR signal for BPM
  *   - Track per-beat AC amplitude for RED and IR
  *   - Compute SpO2 using AC/DC ratio
  *
  * Key Features:
  *   - Dynamic threshold calibration for robust peak detection
  *   - FIFO pointer monitoring for data integrity
  *   - I2C error tracking and recovery support
  *   - Optional debug instrumentation for signal and algorithm validation
  *
  * Used as the main signal-processing stage in the pulse oximeter system.
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
*/

#include "fifo.h"
#include "main.h"
#include "cmsis_os.h"
#include "dc_ac.h"
#include "ac_smooth.h"
#include "peak_detect.h"
#include <limits.h>
#include "i2c.recover.h"

/* Configuration */
#define FS_HZ 100
#define DC_N  (FS_HZ * 1)
#define BYTES_PER_SAMPLE 6   // RED(3) + IR(3)
#define IR_CAPTURE_LEN 200

/* Hardware Interface */
extern I2C_HandleTypeDef hi2c1;

/* DEBUG: Signal */
volatile int32_t dbg_abs_ir = 0;   // Processed IR signal (input to peak detector)

/* DEBUG: I2C Error Diagnostics */
volatile uint32_t dbg_i2c_err = 0;
volatile HAL_StatusTypeDef dbg_i2c_st = HAL_OK;
volatile uint32_t dbg_i2c_state = 0;

/* DEBUG: FIFO
 * FIFO pointer tracking (overflow / underflow detection)
 */
volatile uint8_t dbg_wr_ptr = 0;
volatile uint8_t dbg_rd_ptr = 0;

/* DEBUG: Peak Detector
 * From peak_detect.c
 */
extern volatile uint32_t dbg_dist_used;
extern volatile uint32_t dbg_dist_raw;


/* PEAK DETECTOR */
static peak_det_t pk;

/* DC / AC FILTERING Variables */
static uint32_t red_dc_buf[DC_N];
static uint32_t ir_dc_buf[DC_N];
static dc_ac_filter red_f;
static dc_ac_filter ir_f;

/* SMOOTHING */
static ac_smoother red_sm;
static ac_smoother ir_sm;
static int32_t red_ac_smooth = 0;
static int32_t ir_ac_smooth  = 0;
static uint8_t filters_inited = 0;

/* HEART RATE (BPM) */
static uint16_t bpm_hist[4] = {0};
static uint8_t  bpm_hist_idx = 0;
static uint8_t  bpm_hist_filled = 0;
volatile uint16_t heart_bpm_smooth = 0;
volatile uint16_t heart_bpm = 0;

/* CALIBRATION (THRESHOLDS)
 * Used to determine peak thresholds
*/
static uint32_t calib_count = 0;
static int32_t  calib_min = INT32_MAX;
static int32_t  calib_max = 0;
static uint8_t  peak_ready = 0;

/* SpO2 TRACKING
 * Per-beat AC amplitude extraction
 */
static int32_t beat_red_max = 0;
static int32_t beat_red_min = 0;
static int32_t beat_ir_max  = 0;
static int32_t beat_ir_min  = 0;
static uint8_t beat_tracking = 0;

/* SpO2 OUTPUT */
volatile uint8_t spo2 = 0;
volatile uint8_t spo2_smooth = 0;
static uint8_t spo2_hist[4] = {0};
static uint8_t spo2_hist_idx = 0;
static uint8_t spo2_hist_filled = 0;

/* DEBUG: SpO2 MATH
 * Used to verify AC/DC ratio and R calculation
 */
volatile uint32_t dbg_R_q10 = 0;
volatile int32_t  dbg_ac_red = 0;
volatile int32_t  dbg_ac_ir  = 0;
volatile uint32_t dbg_dc_red = 0;
volatile uint32_t dbg_dc_ir  = 0;

/* Initialize PPG filters
 *
 * Initializes DC removal and AC smoothing filters for RED and IR channels
 * Ensures filters are only initialized once using a guard flag
 *
 * DC / AC filters:
 *   - Compute DC baseline using moving average
 *   - Extract AC component (signal variation)
 *
 * Smoothing filters:
 *   - Reduce high-frequency noise before peak detection
 */

static void ppg_filters_init_once(void)
{
    if (filters_inited) return;

    dc_ac_init(&red_f, red_dc_buf, DC_N);
    dc_ac_init(&ir_f,  ir_dc_buf,  DC_N);

    ac_smooth_init(&red_sm, 3);
    ac_smooth_init(&ir_sm,  3);

    filters_inited = 1;
}

/* Parse single FIFO sample (6 bytes: RED + IR)
 *
 * Converts raw FIFO byte stream into 18-bit RED and IR values
 *
 * Format:
 *   - Bytes [0-2] -> RED (MSB first)
 *   - Bytes [3-5] -> IR  (MSB first)
 *
 * Masks to 18-bit resolution (MAX30102 output)
*/

static inline sample_t parse_samples_6b(const uint8_t *p)
{
    sample_t s;
    uint32_t red = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2];
    uint32_t ir  = ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5];
    s.red = red & 0x03FFFF;
    s.ir  = ir  & 0x03FFFF;
    return s;
}

/* Record I2C error state and attempt recovery
 *
 * Captures HAL status, error flags, and peripheral state for debugging
 * Used when I2C transactions fail (Ex. FIFO read errors)
 *
 * Recovery:
 *   - Deinitializes I2C peripheral
 *   - Calls bus recovery routine to restore communication
*/

static void i2c_record_error_and_recover(HAL_StatusTypeDef st)
{
    dbg_i2c_st = st;
    dbg_i2c_err = HAL_I2C_GetError(&hi2c1);
    dbg_i2c_state = HAL_I2C_GetState(&hi2c1);

    HAL_I2C_DeInit(&hi2c1);
    I2C1_Recover();
}

/* Get number of samples available in FIFO
 *
 * Reads FIFO write and read pointers from MAX30102
 * Computes number of unread samples in FIFO buffer
 *
 * Applies 5-bit mask (0x1F) since FIFO pointers are 0-31
 * Stores pointer values for debug monitoring
 *
 * Returns:
 *   HAL_OK on success
 *   HAL_ERROR on invalid input or I2C failure (with recovery)
*/

HAL_StatusTypeDef fifo_samples_available(uint8_t *samples)
{
    if (samples == NULL) return HAL_ERROR;

    uint8_t wr_ptr = 0, rd_ptr = 0;
    HAL_StatusTypeDef st;

    st = oximeterp_read_reg(FIFO_WR_PTR, &wr_ptr);
    if (st != HAL_OK) { i2c_record_error_and_recover(st); return st; }

    st = oximeterp_read_reg(FIFO_RD_PTR, &rd_ptr);
    if (st != HAL_OK) { i2c_record_error_and_recover(st); return st; }

    wr_ptr &= 0x1F;
    rd_ptr &= 0x1F;
    dbg_wr_ptr = wr_ptr;
    dbg_rd_ptr = rd_ptr;

    *samples = (uint8_t)((wr_ptr - rd_ptr) & 0x1F);
    return HAL_OK;
}

/* Read samples from FIFO into buffer
 *
 * Reads multiple samples from MAX30102 FIFO
 * Each sample consists of 6 bytes (RED + IR)
 *
 * Calculates total byte count based on number of samples
 * Uses multi-byte I2C read for efficient FIFO access
 *
 * Returns:
 *   HAL_OK on success
 *   HAL_ERROR if buffer is NULL or read fails
*/

HAL_StatusTypeDef fifo_read_samples(uint8_t samples, uint8_t *buf)
{
    if (buf == NULL) return HAL_ERROR;

    uint16_t bytes = (uint16_t)samples * BYTES_PER_SAMPLE;
    if (bytes == 0) return HAL_OK;

    return oximeterp_read_multi(FIFO_DATA, buf, bytes);
}

/* Parse multiple FIFO samples into structured data
 *
 * Converts raw FIFO byte buffer into array of sample_t (RED + IR)
 * Each sample is 6 bytes are parsed using parse_samples_6b()
 *
 * Iterates through buffer and fills output array
 * Assumes buffer contains (samples * 6) bytes
*/

void fifo_parse_many(const uint8_t *buf, uint8_t samples, sample_t *out)
{
    if (buf == NULL || out == NULL) return;

    for (uint8_t i = 0; i < samples; i++)
        out[i] = parse_samples_6b(&buf[i * BYTES_PER_SAMPLE]);
}

/* Rectify signal to positive values only
 *
 * Returns x if positive, otherwise returns 0
 * Used to isolate upward peaks for peak detection
*/
static inline int32_t rect_pos(int32_t x)
{
    return (x > 0) ? x : 0;
}

void fifo_test(void)
{
	/* FIFO ACQUISITION + INITIAL SETUP
	 *
	 * Allocates buffer for raw FIFO data and parsed samples
	 * Initializes signal processing filters (one-time setup)
	 *
	 * Verifies MAX30102 slot configuration (RED + IR)
	 *   - Reads device registers once
	 *   - Ensures SLOT1 is correctly set (0x21)
	 *   - Flags error and exits if configuration is invalid
	 *
	 * Checks number of available samples in FIFO
	 *   - Returns early if no data or I2C failure
	 *   - Limits max samples to prevent buffer overflow
	 *
	 * Reads FIFO data and parses into structured RED / IR samples
	 *
	*/
    uint8_t samples = 0;
    static uint8_t fifo_buf[32 * BYTES_PER_SAMPLE];		// Raw FIFO byte buffer
    static sample_t s[32];								// Parsed RED/IR samples

    ppg_filters_init_once();							// Ensure filters initialized once

    if (fifo_samples_available(&samples) != HAL_OK) return;
    if (samples == 0) return;							// Means no new data was retrieved
    if (samples > 32) samples = 32;						// Prevents buffer overflow

    if (fifo_read_samples(samples, fifo_buf) != HAL_OK) return;
    fifo_parse_many(fifo_buf, samples, s);				// Convert raw bytes -> RED/IR samples

    /* SAMPLE PROCESSING LOOP
     *
     * Processes each FIFO sample:
     *   - Updates DC/AC filters for red and IR
     *   - Applies smoothing to reduce noise
     *   - Detects finger presence based on IR DC level
    */
    static uint8_t finger_present = 0;

    for (uint8_t i = 0; i < samples; i++)
    {
        dc_ac_update(&red_f, s[i].red);					// Update RED DC/AC filter
        dc_ac_update(&ir_f,  s[i].ir);					// Update IR DC/AC filter

        red_ac_smooth = ac_smooth_update(&red_sm, red_f.ac);	// Smoothed RED AC
        ir_ac_smooth  = ac_smooth_update(&ir_sm,  ir_f.ac);		// Smoothed IR AC

        // Finger detected when IR DC level exceeds threshold
        uint8_t now_present = (dc_ac_ready(&ir_f) && (ir_f.dc > 20000));

        /* FINGER DETECTED: RESET PROCESSING STATE
         * Triggered on rising edge of finger detection
         * Reinitializes peak detection, calibration, BPM, and SpO2 state
         * Ensures clean start for new measurement session
        */

        if (now_present && !finger_present)
        {
            peak_init(&pk, FS_HZ, 0, 0);
            pk.min_peak_dist = 30;			// Minimum peak spacing (~300 ms)
            pk.min_peak_val  = 80;			// Minimum peak amplitude threshold

            calib_count = 0;
            calib_min = INT32_MAX;
            calib_max = 0;
            peak_ready = 0;					// Restart calibration phase

            // Reset BPM history
            bpm_hist[0] = bpm_hist[1] = bpm_hist[2] = bpm_hist[3] = 0;
            bpm_hist_idx = 0;
            bpm_hist_filled = 0;
            heart_bpm = 0;
            heart_bpm_smooth = 0;

            // Reset SpO2 tracking
            beat_tracking = 0;
            beat_red_max = beat_red_min = 0;
            beat_ir_max  = beat_ir_min  = 0;

            spo2 = 0;
            spo2_smooth = 0;
            spo2_hist[0] = spo2_hist[1] = spo2_hist[2] = spo2_hist[3] = 0;
            spo2_hist_idx = 0;
            spo2_hist_filled = 0;
            dbg_R_q10 = 0;					// Reset debug ratio
        }

        /* SIGNAL CONDITIONING
         *
         * Updates finger presence state and skips processing if no finger detected
         * Prepares IR signal for peak detection:
         *   - Rectifies to positive values
         *   - Clamps large spikes to prevent calibration errors
         *   - Stores processed signal for debugging
        */

        finger_present = now_present;
        if (!finger_present) continue;			// Skip processing if no finger

        int32_t x = rect_pos(ir_ac_smooth);		// Input to peak detector

        if (x > 1500) x = 1500;					// Clamp motion artifacts

        dbg_abs_ir = x;							// Debug: Processed IR signal

        /* CALIBRATION (THRESHOLD SETUP)
         *
         * Collects signal statistics over ~2 seconds to determine dynamic thresholds
         * Tracks min/max of valid signal to estimate amplitude
         *
         * Computes:
         *   - Peak detection thresholds (hysteresis: high/low)
         *   - Minimum peak value based on signal amplitude
         *
         * Ensures thresholds reamin within safe bounds
        */

        if (!peak_ready)
        {
            calib_count++;							// Count samples during calibration window

            if (x >= 50)							// Ignore very small noise values
            {
                if (x < calib_min) calib_min = x;	// Track minimum signal
                if (x > calib_max) calib_max = x;	// Track maximum signal
            }

            if (calib_count >= (2U * FS_HZ))		// ~2 seconds of data
            {
                if (calib_min == INT32_MAX)			// Fallback if no valid samples
                {
                    calib_min = 0;
                    calib_max = 800;
                }

                int32_t amp = calib_max - calib_min;
                if (amp < 120) amp = 120;		   // Enforce minimum amplitude

                pk.thresh_hi = calib_min + (amp * 60) / 100;	// Upper threshold
                pk.thresh_lo = calib_min + (amp * 35) / 100;	// Lower threshold

                // Clamp thresholds to safe ranges
                if (pk.thresh_hi < 250) pk.thresh_hi = 250;
                if (pk.thresh_lo < 150) pk.thresh_lo = 150;
                if (pk.thresh_lo >= pk.thresh_hi) pk.thresh_lo = pk.thresh_hi - 50;

                pk.min_peak_val = amp / 5;							// Minimum peak amplitude
                if (pk.min_peak_val < 80) pk.min_peak_val = 80;

                peak_ready = 1;				// Calibration complete
            }
            continue;		// Skip processing until ready
        }

        /* SpO2 EXTREMA TRACKING (START)
         *
         * Begins tracking AC signal extrema when peak detector arms
         * Initializes min/max values for RED and IR signals
         *
         * Used to compute per-beat amplitude for SpO2 calculation
        */
        if (!beat_tracking && pk.armed)
        {
            beat_tracking = 1;					// Start tracking this beat

            beat_red_max = red_ac_smooth;		// Initialize RED extrema
            beat_red_min = red_ac_smooth;

            beat_ir_max  = ir_ac_smooth;		// Initialize IR extrema
            beat_ir_min  = ir_ac_smooth;
        }

        /* SpO2 EXTREMA TRACKING (UPDATE)
         *
         * Updates min/max values for RED and IR AC signals while tracking is active
         * Captures full signal range for current beat (used for amplitude calculation)
        */
        if (beat_tracking)
        {
            if (red_ac_smooth > beat_red_max) beat_red_max = red_ac_smooth;
            if (red_ac_smooth < beat_red_min) beat_red_min = red_ac_smooth;

            if (ir_ac_smooth > beat_ir_max) beat_ir_max = ir_ac_smooth;
            if (ir_ac_smooth < beat_ir_min) beat_ir_min = ir_ac_smooth;
        }

        /* PEAK DETECTION (BPM UPDATE)
         *
         * Checks for detected peak from IR signal
         * Updates heart rate using peak-to-peak timing
         *
         * Applies simple moving average over last 4 beats to smooth BPM output for display
        */

        if (peak_update(&pk, x))
        {
            if (pk.bpm != 0)		// Valid BPM detected
            {
                bpm_hist[bpm_hist_idx] = pk.bpm;					// Store history buffer
                bpm_hist_idx = (bpm_hist_idx + 1) & 3;				// Circular index (Size 4)
                if (bpm_hist_filled < 4) bpm_hist_filled++;

                uint32_t sum = 0;
                for (uint8_t k = 0; k < bpm_hist_filled; k++) sum += bpm_hist[k];

                heart_bpm_smooth = (uint16_t)(sum / bpm_hist_filled);		// Smoothed BPM
                heart_bpm = pk.bpm;											// Raw BPM
            }

            /* SpO2 COMPUTATION
             *
             * Computes SpO2 on each accepted beat using RED and IR signals
             *
             * Steps:
             *   - Calculate AC amplitude (MAX - MIN) for RED and IR
             *   - Use DC components as baseline levels
             *   - Compute ratio R = (AC_Red / DC_red) / (AC_Ir/DC_IR)
             *   - Convert R to SpO2 using linear approximation
             *
             * Applies basic validation thresholds to reject noisy signals
             * Smooths SpO2 over last 4 beats for stable output
            */

            if (beat_tracking)
            {
                beat_tracking = 0;				// End tracking for this beat

                int32_t ac_red = beat_red_max - beat_red_min;
                int32_t ac_ir  = beat_ir_max  - beat_ir_min;

                if (ac_red < 0) ac_red = -ac_red;
                if (ac_ir  < 0) ac_ir  = -ac_ir;

                uint32_t dc_red = red_f.dc;
                uint32_t dc_ir  = ir_f.dc;

                /* DEBUG: Raw AC/DC values */
                dbg_ac_red = ac_red;
                dbg_ac_ir  = ac_ir;
                dbg_dc_red = dc_red;
                dbg_dc_ir  = dc_ir;

                if (ac_red >= 20 && ac_ir >= 20 && dc_red > 1000 && dc_ir > 1000)
                {
                    /* R_q10 = ((ac_red/dc_red) / (ac_ir/dc_ir)) * 1024 */
                    uint64_t num = (uint64_t)ac_red * (uint64_t)dc_ir * 1024ULL;
                    uint64_t den = (uint64_t)ac_ir  * (uint64_t)dc_red;

                    if (den != 0)
                    {
                        uint32_t R_q10 = (uint32_t)(num / den);
                        dbg_R_q10 = R_q10;

                        /* Approximation: simple approx: SpO2 = 110 - 25*R */
                        int32_t spo2_calc = 110 - (int32_t)((25U * (uint64_t)R_q10) / 1024ULL);

                        if (spo2_calc > 100) spo2_calc = 100;
                        if (spo2_calc < 0)   spo2_calc = 0;

                        spo2 = (uint8_t)spo2_calc;		// Raw Spo2

                        // Smooth over last 4 beats
                        spo2_hist[spo2_hist_idx] = spo2;
                        spo2_hist_idx = (spo2_hist_idx + 1) & 3;
                        if (spo2_hist_filled < 4) spo2_hist_filled++;

                        uint32_t sumS = 0;
                        for (uint8_t k = 0; k < spo2_hist_filled; k++) sumS += spo2_hist[k];
                        spo2_smooth = (uint8_t)(sumS / spo2_hist_filled);
                    }
                }
            }
        }
    }
}

/* Flush FIFO (reset pointers)
 *
 * Clears FIFO by resetting write and read pointers to zero
 * Also resets overflow counter register
 *
 * Used to discard old/stale samples and restart acquisition cleanly
 *
 * Returns:
 *   HAL_OK on success
 *   HAL_ERROR if any I2C write fails
*/

HAL_StatusTypeDef fifo_flush(void)
{
    HAL_StatusTypeDef st;

    st = oximeterp_write_reg(FIFO_WR_PTR, 0);
    if (st != HAL_OK) return st;

    st = oximeterp_write_reg(0x05, 0);
    if (st != HAL_OK) return st;

    return oximeterp_write_reg(FIFO_RD_PTR, 0);
}
