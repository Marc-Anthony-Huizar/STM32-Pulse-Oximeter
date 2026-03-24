/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F407 Pulse Oximeter Firmware (FreeRTOS-Based)
  ******************************************************************************
  * System Overview:
  *   Real-Time pulse Oximeter implemented on STM32F407G-DISC1
  *   Acquires PPG data from MAX30102 over I2C1, processes the signal
  *   Applied DC removal, AC smoothing, and hysteresis-based peak detection
  *   Displays heart rate and SpO2 on an SSD1306 OLED over I2C2
  *
  * Architecture:
  *   - Sensor_Task: MAX30102 configuration + FIFO acquisition
  *   - Processing Pipeline (fifo.c): Sample parsing + BPM/Sp02 computation
  *   - OLED_Task: UI rendering of smoothed vitals
  *   - DefaultTask: USB host initialization
  *
  * RTOS:
  *   CMSIS-V2 (FreeRTOS Backend)
  *
  * Hardware:
  *   - STM32F407 (Cortex-M4F @ 168 MHz)
  *   - MAX30102 pulse sensor
  *   - SSD1306 OLED display
  *
  * Author: Marc Anthony Huizar
  * Year: 2026
  ******************************************************************************
*/

/* Includes */
#include "main.h"

/*  CMSIS_RTOS V2 API (FreeRTOS backend) */
#include "cmsis_os2.h"

/* Application - specific modules */
#include "oximeterp.h"	// MAX30102 driver (I2C1)
#include "fifo.h"		// Signal Processing (PPG parsing, BPM, Sp02)

/* Standard C Libraries */
#include <string.h>		// memcpy, memset
#include <stdio.h>		// snprintf (OLED formatting)

/* HAL Peripheral Handles */
I2C_HandleTypeDef hi2c1; 	// MAX30102 pulse sensor module interface
I2C_HandleTypeDef hi2c2; 	// SSD1306 OLED display interface
UART_HandleTypeDef huart2;  // Debug / Serial Output

/* Diagnostic flags used to verify I2C OLED initialization and bus state */
volatile uint32_t oled_ready_3c = 0;
volatile uint32_t oled_ready_3d = 0;
volatile uint32_t oled_err = 0;
volatile uint32_t oled_state = 0;

/* Smoothed output values produced by signal processing pipeline */
/* Both variables updated asynchronously by Sensor_Task */
extern volatile uint16_t heart_bpm_smooth;	// Read by OLED task for display
extern volatile uint8_t  spo2_smooth;		// Read by OLED task for display

/** RTOS Task Definition
 *
 * Sensor_Task:e
 *   - Handles MAX30102 configuration and FIFO acquisition
 *   - Triggers signal processing pipeline at 10 ms intervals
 *   - Assigned AboveNormal priority to preserve sampling regularity
 *   - Stack sized to support I2C transactions and processing calls
 */

osThreadId_t sensorTaskHandle;
const osThreadAttr_t sensorTask_attributes = {
  .name = "sensorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/**	OLED_Task:
 *   - Periodically renders smoother HR and SpO2 values
 *   - Lower priority since UI updates are non-critical
 *   - Larger stack allocation due to snprintf usage and page buffers
 */

osThreadId_t oledTaskHandle;
const osThreadAttr_t oledTask_attributes = {
  .name = "oledTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};


void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);

/** RTOS Task Entry Points
 *
 *  Sensor_Task:
 *  Initializes and polls MAX30102 sensor
 *  Drives FIFO parsing and signal processing pipeline
 *
 * 	OLED_Task:
 * 	Periodically renders smoother vitals (HR, Sp02) to SSD1306 to display over I2C2
 */

static void Sensor_Task(void *argument);
static void Start_OLED_Task(void *argument);


/** Minimal SSD1306 I2C Driver (I2C2 @ 0x3C)
 *  Implements command / data transmission and basic page addressing
 *  Lightweight implementation for Text-only UI
 */
static void oled_cmd2(uint8_t c);
static void oled_data2(const uint8_t *data, uint16_t len);
static void oled_set_page_col2(uint8_t page, uint8_t col);
static void oled_clear_all2(void);

/** Font for OLED Display
 *  5 x 7 bitmap font
 *  Used for minimal UI rendering
 */
static const uint8_t* glyph(char c);
static void draw_char_to_page(uint8_t *pagebuf, uint8_t x, char c);
static void draw_str_to_page(uint8_t *pagebuf, uint8_t x, const char *s);

/** Sensor_Task
 *  Initializes MAX30102 over I2C1 and periodically services the FIFO
 *  Drives the signal processing pipeline (fifo_test) at 100 Hz
 *  Runs at AboveNormal priority to preserve acquisition timing
 */
static void Sensor_Task(void *argument)
{
  (void)argument;

  oximeterp_bind_i2c(&hi2c1);

  oximeterp_reset();
  oximeterp_wait_reset();	// Block until device reset completes

  oximeterp_wake();
  oximeterp_set_mode();
  oximeterp_set_sample();
  oximeterp_set_slots();
  oximeterp_LED_ON();
  osDelay(200);			    // Allows sensor to stabilize after configuration

  for (;;)
  {

    fifo_test();
    HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12); // Hearbeat Indicator (System running)

    osDelay(10);
  }
}

/*  Send single command byte to SSD1306 over I2C2
 *  Control byte 0x00 indicates command mode
 */
static void oled_cmd2(uint8_t c)
{
  uint8_t pkt[2] = {0x00, c}; // Command control byte
  HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)(0x3C << 1), pkt, 2, 100);
}

/*  Sends display data to SSD1306 over I2C2
 *  Control byte 0x40 indicates data mode
 *  Data is transmitted in 16-byte chunks to limit stack usage
 *  Avoids large I2C transactions
 */
static void oled_data2(const uint8_t *data, uint16_t len)
{
  uint8_t buf[17];
  buf[0] = 0x40;	// Data control byte
  while (len)
  {
    uint16_t chunk = (len > 16) ? 16 : len;
    memcpy(&buf[1], data, chunk);
    HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)(0x3C << 1), buf, (uint16_t)(chunk + 1), 100);
    data += chunk;
    len  -= chunk;
  }
}

/*  Sets SSD1306 page and column address
 *  Page 0-7 (Each page = 8 vertical pixels)
 *  Column split into lower and upper nibble commands
 */
static void oled_set_page_col2(uint8_t page, uint8_t col)
{
  oled_cmd2((uint8_t)(0xB0 | (page & 7)));				// Set page address
  oled_cmd2((uint8_t)(0x00 | (col & 0x0F)));			// Lower column nibble
  oled_cmd2((uint8_t)(0x10 | ((col >> 4) & 0x0F)));		// Upper column nibble
}


/*  Clear entire Display (all 8 pages * 128 columns) */
static void oled_clear_all2(void)
{
  uint8_t zeros[128];
  memset(zeros, 0, sizeof(zeros));
  for (uint8_t p = 0; p < 8; p++)
  {
    oled_set_page_col2(p, 0);
    oled_data2(zeros, 128);
  }
}

/* Minimal 5*7 bitmap font (subset)
 * Each glyph is 5 columns wide (1 byte per column, LSB = top pixel)
 * Only characters required for UI rendering are included to reduce memory usage
 *
 * Index Mapping:
 *  0 ' '
 *  1 '&'
 *  2 ':'
 *  3-12 '0'-'9'
 *  13 'H'
 *  14 'R'
 *  15 'S'
 *  16 'p'
 *  17 'O'
 *  18 'b'
 *  19 'm'
*/
static const uint8_t mini_font[][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // ' '
  {0x62,0x64,0x08,0x13,0x23}, // '%'
  {0x00,0x36,0x36,0x00,0x00}, // ':'
  {0x3E,0x51,0x49,0x45,0x3E}, // '0'
  {0x00,0x42,0x7F,0x40,0x00}, // '1'
  {0x42,0x61,0x51,0x49,0x46}, // '2'
  {0x21,0x41,0x45,0x4B,0x31}, // '3'
  {0x18,0x14,0x12,0x7F,0x10}, // '4'
  {0x27,0x45,0x45,0x45,0x39}, // '5'
  {0x3C,0x4A,0x49,0x49,0x30}, // '6'
  {0x01,0x71,0x09,0x05,0x03}, // '7'
  {0x36,0x49,0x49,0x49,0x36}, // '8'
  {0x06,0x49,0x49,0x29,0x1E}, // '9'
  {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
  {0x7F,0x09,0x19,0x29,0x46}, // 'R'
  {0x46,0x49,0x49,0x49,0x31}, // 'S'
  {0x7C,0x14,0x14,0x14,0x08}, // 'p'
  {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
  {0x7F,0x48,0x44,0x44,0x38}, // 'b'
  {0x7C,0x04,0x18,0x04,0x78}, // 'm'
};

/* Return pointer to 5*7 glyph bitmap for given character.
 * Unsupported characters default to space
 */
static const uint8_t* glyph(char c)
{
  if (c == ' ') return mini_font[0];
  if (c == '%') return mini_font[1];
  if (c == ':') return mini_font[2];
  if (c >= '0' && c <= '9') return mini_font[3 + (c - '0')];
  if (c == 'H') return mini_font[13];
  if (c == 'R') return mini_font[14];
  if (c == 'S') return mini_font[15];
  if (c == 'p') return mini_font[16];
  if (c == 'O') return mini_font[17];
  if (c == 'b') return mini_font[18];
  if (c == 'm') return mini_font[19];
  return mini_font[0];
}

/* Render single 5*7 character into page buffer at column x
 * Adds 1-column spacing after glyph
 * Assumes x <= 122 (caller ensures bounds).
 */
static void draw_char_to_page(uint8_t *pagebuf, uint8_t x, char c)
{
  const uint8_t *g = glyph(c);
  for (uint8_t i = 0; i < 5; i++) pagebuf[x + i] = g[i];
  pagebuf[x + 5] = 0x00;
}

/* Render null-terminated string into page buffer
 * Advances 6 columns per character (5 glyph + 1 spacing)
 * Stops if remaining space would overflow pag (max 128 colums)
 */
static void draw_str_to_page(uint8_t *pagebuf, uint8_t x, const char *s)
{
  while (*s && x <= 122)
  {
    draw_char_to_page(pagebuf, x, *s++);
    x += 6;
  }
}

/* OLED_Task:
 * Initializes SSD1306 display over I2C2 and periodically renders smoothed HR and Sp02 values from the signal processing pipeline
 * Runs at lower priority since UI updates are non time-critical
 * Updates display at ~5 Hz
 */
static void Start_OLED_Task(void *argument)
{
  (void)argument;

  /* Confirm device */
  HAL_StatusTypeDef st;

  /* Verify OLED presence at common SSD1306 I2C addresses (0x3C / 0x3D) */
  st = HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(0x3C << 1), 3, 100);
  oled_ready_3c = (st == HAL_OK);

  st = HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(0x3D << 1), 3, 100);
  oled_ready_3d = (st == HAL_OK);

  /* Capture bus error/state for debugger inspection */
  oled_err = HAL_I2C_GetError(&hi2c2);
  oled_state = HAL_I2C_GetState(&hi2c2);

  /* Halt task if display not detected */
  if (!oled_ready_3c)
  {
    for(;;) { osDelay(1000); }
  }

  /* Minimal SSD1306 initialization sequence */
  oled_cmd2(0xAE);						// Display OFF
  oled_cmd2(0x20); oled_cmd2(0x00); 	// Horizontal Addressing Mode
  oled_cmd2(0xA6);						// Normal (non-inverted) display
  oled_cmd2(0xA1); 						// Segment re-map
  oled_cmd2(0xC8); 						// COM scan direction

  oled_cmd2(0xAF);						// Display ON

  oled_clear_all2();					// Clear Screen

  uint8_t page0[128];					// Initializes Pages
  uint8_t page2[128];					// Initializes pages

  /* Used to deal with columns of snow */
  page0[126] = 0x00;
  page0[127] = 0x00;
  page2[126] = 0x00;
  page2[127] = 0x00;

  char hr_str[16];
  char sp_str[16];

  for (;;)
  {
	/* Clear local page buffers before rendering */
    memset(page0, 0, sizeof(page0));
    memset(page2, 0, sizeof(page2));

    /* Read latest processed vitals (Updated by the Sensor_Task) */
    uint16_t hr = heart_bpm_smooth;
    if (hr > 999) hr = 999;		// Clamp for display formatting
    snprintf(hr_str, sizeof(hr_str), "HR:%3u bpm", (unsigned)hr);

    uint8_t sp = spo2_smooth;
    if (sp > 100) sp = 100;		// Clamp to valid Sp02 Range
    snprintf(sp_str, sizeof(sp_str), "SpO2:%3u %%", (unsigned)sp);

    /* Render strings into page buffers */
    draw_str_to_page(page0, 0, hr_str);
    draw_str_to_page(page2, 0, sp_str);

    /* Write pages to display with 2-column left margin */
    oled_set_page_col2(0, 2);
    oled_data2(page0, 126);

    oled_set_page_col2(2, 2);
    oled_data2(page2, 126);

    osDelay(200);	// Update display at ~5 Hz
  }
}


int main(void)
{

  /* HAL + Clock Configuration */
  HAL_Init();
  SystemClock_Config();

  /* Peripheral initialization */
  MX_GPIO_Init();
  MX_I2C1_Init();			// MAX30102 Sensor
  MX_I2C2_Init();			// SSD1306 Display

  /* Initialize RTOS kernel */
  osKernelInitialize();

  /* Create application tasks */
  sensorTaskHandle = osThreadNew(Sensor_Task, NULL, &sensorTask_attributes);
  oledTaskHandle   = osThreadNew(Start_OLED_Task, NULL, &oledTask_attributes);

  /* Start Scheduler - control transfers solely to the RTOS */
  osKernelStart();

  /* Should never reach here */
  while (1) {}
}


/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) { Error_Handler(); }
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) { Error_Handler(); }
}

static void MX_I2C2_Init(void)
{
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) { Error_Handler(); }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOD, LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin|Audio_RST_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = I2S3_WS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(I2S3_WS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin|Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = I2S3_MCK_Pin|I2S3_SD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
