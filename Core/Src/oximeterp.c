/**
  ******************************************************************************
  * @file           : oximeterp.c
  * @brief          : MAX30102 Pulse Oximeter Driver (I2C)
  ******************************************************************************
  * Module Overview:
  *   Low-level driver providing register access and configuration routines for the MAX30102 pulse oximeter sensor.
  *
  * Responsibilities:
  *   - Register read/write operations over I2C
  *   - Sensor configuration (mode, sampling parameters, LED current)
  *   - FIFO slot configuration
  *   - Device reset and wake control
  *
  * Architecture:
  *   - Uses STM32 HAL I2C interface (HAL LIBRARY)
  *   - I2C handle is bound at runtime via oximeterp_bind_i2c()
  *   - Designed to remain independent of application layer logic
  *
  * Hardware:
  *   - MAX30102 pulse sensor
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
*/

#include "oximeterp.h"
#include "main.h"

/* Used to debug I2C Communication */
volatile HAL_StatusTypeDef dbg_last_st = HAL_OK;	// Last HAL return status
volatile uint32_t dbg_last_err = 0;					// Last HAL I2C error flags
volatile uint32_t dbg_last_state = 0;				// Last HAL I2C state

/* I2C HANDLE used by the driver, set by oximeterp_bind_i2c */
static I2C_HandleTypeDef *g_hi2c = NULL;

/* Bind HAL I2C handle to driver (must be called before use) */
void oximeterp_bind_i2c(I2C_HandleTypeDef *hi2c)
{
    g_hi2c = hi2c;
}

/* Ensures I2C handle is valid before performing transactions */
static inline HAL_StatusTypeDef oximeterp_need_i2c(void)
{
    return (g_hi2c == NULL) ? HAL_ERROR : HAL_OK;
}

/* Write single 8-bit value to a MAX30102 register using HAL I2C memory write
 * Performs basic driver-level I2C handle validation before transaction
 */
HAL_StatusTypeDef oximeterp_write_reg(uint8_t reg, uint8_t val)
{
    if (oximeterp_need_i2c() != HAL_OK) return HAL_ERROR;

    return HAL_I2C_Mem_Write(g_hi2c,
                             OXIMETERP_I2C_ADDR_8BIT,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &val,
                             1,
                             100);
}

/* Read single 8-bit value from MAX30102 register
 *
 *   Validates I2C handle and output pointer before transaction
 *   Checks HAL I2C state and attempts bus recovery if not READY
 *   Captures last transaction status and error flags for debugging
 */
HAL_StatusTypeDef oximeterp_read_reg(uint8_t reg, uint8_t *val)
{
    if (val == NULL) return HAL_ERROR;
    if (oximeterp_need_i2c() != HAL_OK) return HAL_ERROR;

    if (HAL_I2C_GetState(g_hi2c) != HAL_I2C_STATE_READY)
    {
        I2C1_Recover();
    }

    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(g_hi2c,
                                           OXIMETERP_I2C_ADDR_8BIT,
                                           reg,
                                           I2C_MEMADD_SIZE_8BIT,
                                           val,
                                           1,
                                           1000);

    dbg_last_st = st;
    dbg_last_err = HAL_I2C_GetError(g_hi2c);
    dbg_last_state = HAL_I2C_GetState(g_hi2c);
    return st;
}

/* Set specified bits in a register
 * Reads current register value, ORs with mask, and writes back
 */
HAL_StatusTypeDef oximeterp_set_bits(uint8_t reg, uint8_t mask)
{
    uint8_t value;
    if (oximeterp_read_reg(reg, &value) != HAL_OK) return HAL_ERROR;

    value |= mask;
    return oximeterp_write_reg(reg, value);
}

/* Clear specified bits in a register
 * Reads current register value, ANDs with inverted mask, and writes back
 */
HAL_StatusTypeDef oximeterp_clear_bits(uint8_t reg, uint8_t mask)
{
    uint8_t value;
    if (oximeterp_read_reg(reg, &value) != HAL_OK) return HAL_ERROR;

    value &= (uint8_t)~mask;
    return oximeterp_write_reg(reg, value);
}

/* Trigger device reset by setting MODE_CONFIG[6] - Reset bit in the MAX30102 register map */
HAL_StatusTypeDef oximeterp_reset(void)
{
    return oximeterp_set_bits(MODE_CONFIG, (1u << 6)); // reset bit
}

/* Poll MODE_CONFIG reset bit until it is cleared
 * Waits up to 100 ms for internal reset sequence to complete
 * Returns HAL_TIMEOUT if reset bit does not clear
 */
HAL_StatusTypeDef oximeterp_wait_reset(void)
{
    uint8_t v = 0;

    for (int i = 0; i < 100; i++) // ~100ms total
    {
        if (oximeterp_read_reg(MODE_CONFIG, &v) != HAL_OK) return HAL_ERROR;
        if ((v & (1u << 6)) == 0) return HAL_OK; // reset bit cleared
        HAL_Delay(1);
    }

    return HAL_TIMEOUT;
}


/* Exit shutdown mode by clearing MODE_CONFIG[7] shutdown bit */
HAL_StatusTypeDef oximeterp_wake(void)
{
    return oximeterp_clear_bits(MODE_CONFIG, (1u << 7)); // clear shutdown
}

/* Configure device operating mode
 * Clears MODE_CONFIG[2:0] and sets SpO2 mode (0x03) - MAX30102 documentation
 */
HAL_StatusTypeDef oximeterp_set_mode(void)
{
    HAL_StatusTypeDef st = oximeterp_clear_bits(MODE_CONFIG, 0x07); // clear mode bits
    if (st != HAL_OK) return st;

    return oximeterp_write_reg(MODE_CONFIG, 0x03); // SpO2 mode
}

/* Configure SpO2 sampling parameters
 *
 * Writes 0x27 to SpO2_CONFIG:
 *   - Sets ADC RANGE
 *   - Sets sample rate
 *   - Sets LED pulse width
 *
 *  Must match FS_HZ used in the signal processing
 */
HAL_StatusTypeDef oximeterp_set_sample(void)
{
    HAL_StatusTypeDef st = oximeterp_clear_bits(SPO2_CONFIG, 0x7F);
    if (st != HAL_OK) return st;

    return oximeterp_write_reg(SPO2_CONFIG, 0x27);
}

/* Read multiple consecutive registers starting at start_reg
 *
 * Validates buffer and I2C handle
 * Attempts bus recovery if I2C peripheral is not READY
 * Uses HAL memory read for burst FIFO or block register access
 */
HAL_StatusTypeDef oximeterp_read_multi(uint8_t start_reg, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0) return HAL_ERROR;
    if (oximeterp_need_i2c() != HAL_OK) return HAL_ERROR;

    if (HAL_I2C_GetState(g_hi2c) != HAL_I2C_STATE_READY)
    {
        I2C1_Recover();
    }

    return HAL_I2C_Mem_Read(g_hi2c,
                            OXIMETERP_I2C_ADDR_8BIT,
                            start_reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            1000);
}

/* Configure LED drive current for RED (LED1) and IR (LED2)
 * 0x1F sets LED current to a moderate level for signal acquisition
 */
HAL_StatusTypeDef oximeterp_LED_ON(void)
{
    if (oximeterp_write_reg(LED_1, 0x1F) != HAL_OK) return HAL_ERROR; // RED
    return oximeterp_write_reg(LED_2, 0x1F);                         // IR
}

/* Configure FIFO slot mapping
 *
 * 	SLOT 1 = LED1 (RED)
 * 	SLOT 2 = LED2 (IR)
 * 	SLOT 3/4 Disabled
 */
HAL_StatusTypeDef oximeterp_set_slots(void)
{
    // Multi-LED FIFO: SLOT1=LED1, SLOT2=LED2
    // 0x11 encodes SLOT2 in upper nibble and SLOT1 in lower nibble -> 0x21 is correct
    if (oximeterp_write_reg(0x11, 0x21) != HAL_OK) return HAL_ERROR;
    // Disable SLOT3/SLOT4
    if (oximeterp_write_reg(0x12, 0x00) != HAL_OK) return HAL_ERROR;
    return HAL_OK;
}
