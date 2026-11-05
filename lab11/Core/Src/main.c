/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f3xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  int16_t x_r, y_r, z_r;                 // raw counts
  float x, y, z;                         // scaled (g for accel, dps for gyro)
  float x_offset, y_offset, z_offset;    // calibration offsets
} sensor;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DT            0.01f      // 100 Hz, must match TIM6 (PSC 479, ARR 999)
#define ALPHA         0.98f      // gyro weight
#define RAD_TO_DEG    57.2958f
#define CAL_SAMPLES   50
#define UART_DIVIDER  5          // 100 Hz / 5 = 20 Hz print rate
 
#define ACC_SCALE     0.0039f    // g per LSB (10-bit, 3.9 mg/LSB)
#define GYRO_SENS     0.00875f   // dps per LSB at 245 dps
#define ACC_SIGN      1.0f       // flip to -1.0f if the angle sign is wrong
#define GYRO_SIGN     1.0f       // flip to -1.0f if gyro and accel disagree
 
/* Gyroscope (SPI) */
#define G_CTRL_REG1   0x20
#define G_CTRL_REG1_V 0xCF       // 760 Hz ODR, power on, XYZ enabled
#define G_OUT_X_L     0x28
#define G_OUT_X_H     0x29
#define G_OUT_Y_L     0x2A
#define G_OUT_Y_H     0x2B
#define G_OUT_Z_L     0x2C
#define G_OUT_Z_H     0x2D
#define SPI_READ_BIT  0x80       // bit 7 = 1 -> read, bit 6 = 0 -> no auto-increment
 
/* Accelerometer (I2C) */
#define LSM_W         0x32
#define LSM_R         0x33
#define A_CTRL_REG1   0x20
#define A_CTRL_REG4   0x23
#define A_OUT_X_L     0x28
#define A_OUT_X_H     0x29
#define A_OUT_Y_L     0x2A
#define A_OUT_Y_H     0x2B
#define A_OUT_Z_L     0x2C
#define A_OUT_Z_H     0x2D
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */
sensor acc  = {0};
sensor gyro = {0};
 
volatile float shared_angle = 0;      // filtered angle (display now, PID later)
volatile float shared_acc   = 0;      // accelerometer angle
volatile float shared_gyro  = 0;      // gyro rate
volatile uint8_t  display_flag = 0;
volatile uint32_t i2c_errors   = 0;
 
char msg[128];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);
/* USER CODE BEGIN PFP */
 
static inline void cs_low(void)  { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET); }
 
void gyro_write_reg(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val }; 
  uint8_t rx[2];
  cs_low();
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10);
  cs_high();
}
 
// Read one register: transmit the address, then receive the value
uint8_t gyro_read_reg(uint8_t reg) {
  uint8_t cmd = SPI_READ_BIT | reg;
  uint8_t val = 0;
  cs_low();
  HAL_SPI_Transmit(&hspi1, &cmd, 1, 5);
  HAL_SPI_Receive(&hspi1, &val, 1, 5);
  cs_high();
  return val;
}
 
// Read a low/high register pair and merge into a signed 16-bit value
int16_t gyro_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = gyro_read_reg(low_reg);
  uint8_t high = gyro_read_reg(high_reg);
  return (int16_t)(((uint16_t)high << 8) | low);
}
 
void Init_Gyro(void) {
  cs_high();                                    // CS idles high
  gyro_write_reg(G_CTRL_REG1, G_CTRL_REG1_V);   // power on, enable XYZ
}
 
// Raw reads, scaled to dps, offset removed
void Read_Gyro(sensor *g) {
  g->x_r = gyro_read_axis(G_OUT_X_L, G_OUT_X_H);
  g->y_r = gyro_read_axis(G_OUT_Y_L, G_OUT_Y_H);
  g->z_r = gyro_read_axis(G_OUT_Z_L, G_OUT_Z_H);
  g->x = g->x_r * GYRO_SENS - g->x_offset;
  g->y = g->y_r * GYRO_SENS - g->y_offset;
  g->z = g->z_r * GYRO_SENS - g->z_offset;
}
 
/* ---------- Accelerometer (I2C): one register per read ---------- */
uint8_t lsm_read_reg(uint8_t reg) {
  uint8_t val = 0;
  if (HAL_I2C_Mem_Read(&hi2c1, LSM_R, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 5) != HAL_OK)
    i2c_errors++;
  return val;
}
 
void lsm_write_reg(uint8_t reg, uint8_t val) {
  HAL_I2C_Mem_Write(&hi2c1, LSM_W, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10);
}
 
// Low + high byte merged, shifted right 6 (10-bit left-justified data)
int16_t lsm_read_axis(uint8_t low_reg, uint8_t high_reg) {
  uint8_t low  = lsm_read_reg(low_reg);
  uint8_t high = lsm_read_reg(high_reg);
  return ((int16_t)(((uint16_t)high << 8) | low)) >> 6;
}
 
void Init_LSM(void) {
  lsm_write_reg(A_CTRL_REG1, 0x67);   // 200 Hz, normal mode, XYZ enabled
  lsm_write_reg(A_CTRL_REG4, 0x80);   // BDU on, +-2g
}
 
void Read_LSM(sensor *a) {
  a->x_r = lsm_read_axis(A_OUT_X_L, A_OUT_X_H);
  a->y_r = lsm_read_axis(A_OUT_Y_L, A_OUT_Y_H);
  a->z_r = lsm_read_axis(A_OUT_Z_L, A_OUT_Z_H);
  a->x = a->x_r * ACC_SCALE - a->x_offset;
  a->y = a->y_r * ACC_SCALE - a->y_offset;
  a->z = a->z_r * ACC_SCALE - a->z_offset;
}
 
/* ---------- Calibration (board flat and still) ---------- */
void Offset_Gyro(sensor *g) {
  float sx = 0, sy = 0, sz = 0;
  g->x_offset = g->y_offset = g->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_Gyro(g);
    sx += g->x; sy += g->y; sz += g->z;
    HAL_Delay(10);
  }
  g->x_offset = sx / CAL_SAMPLES;
  g->y_offset = sy / CAL_SAMPLES;
  g->z_offset = sz / CAL_SAMPLES;
}
 
void Offset_LSM(sensor *a) {
  float sx = 0, sy = 0, sz = 0;
  a->x_offset = a->y_offset = a->z_offset = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Read_LSM(a);
    sx += a->x; sy += a->y; sz += a->z;
    HAL_Delay(10);
  }
  a->x_offset = sx / CAL_SAMPLES;
  a->y_offset = sy / CAL_SAMPLES;
  a->z_offset = -1.0f + sz / CAL_SAMPLES;   // flat board should read +1 g on Z
}
 
/* ---------- Angle math ---------- */
// Tilt about the Y axis: gravity moves between the X and Z axes
float Acc_Angle(const sensor *a) {
  return ACC_SIGN * atan2f(a->x, a->z) * RAD_TO_DEG;
}
 
// angle = 0.98 * (angle + gyro * dt) + 0.02 * acc
float Filter_Angle(float prev_angle, float gyro_rate, float acc_angle) {
  return ALPHA * (prev_angle + gyro_rate * DT) + (1.0f - ALPHA) * acc_angle;
}
 
// Comma-separated: acc_angle, gyro_rate, filtered_angle
void Print_Angle(float acc_a, float gyro_r, float angle) {
  int len = snprintf(msg, sizeof(msg), "%.2f,%.2f,%.2f\r\n", acc_a, gyro_r, angle);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, HAL_MAX_DELAY);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6) return;

  static uint8_t counter = 0;

  // Step 1: read sensors
  Read_LSM(&acc);
  Read_Gyro(&gyro);

  // Step 2: angle from accel, rate from gyro (Y axis), complementary filter
  float acc_angle  = Acc_Angle(&acc);
  float gyro_rate  = GYRO_SIGN * gyro.y;
  float new_angle  = Filter_Angle(shared_angle, gyro_rate, acc_angle);

  // Step 3: publish shared values
  shared_acc   = acc_angle;
  shared_gyro  = gyro_rate;
  shared_angle = new_angle;

  // Step 4: slow down UART rate (100 Hz / 5 = 20 Hz)
  if (++counter >= UART_DIVIDER) {
    counter = 0;
    display_flag = 1;
  }
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  /* USER CODE BEGIN 2 */
  Init_Gyro();
  HAL_Delay(100);

  // uint8_t who = gyro_read_reg(0x0F);
  // uint8_t c1  = gyro_read_reg(G_CTRL_REG1);
  // int n = snprintf(msg, sizeof(msg), "WHO=0x%02X CTRL1=0x%02X\r\n", who, c1);
  // HAL_UART_Transmit(&huart1, (uint8_t*)msg, n, HAL_MAX_DELAY);

  Init_LSM();
  HAL_Delay(100);
 
  Offset_Gyro(&gyro);       // keep the board still and flat (about 0.5 s)
  Offset_LSM(&acc);
 
  Read_LSM(&acc);
  shared_angle = Acc_Angle(&acc);        // start the filter at the real angle
 
  HAL_TIM_Base_Start_IT(&htim6);         // start the 100 Hz loop last
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    if (display_flag) {
      display_flag = 0;
      __disable_irq();
      float a = shared_acc, g = shared_gyro, f = shared_angle;
      __enable_irq();
      Print_Angle(a, g, f);
    }
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00201D2B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 479;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USB Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_PCD_Init(void)
{

  /* USER CODE BEGIN USB_Init 0 */

  /* USER CODE END USB_Init 0 */

  /* USER CODE BEGIN USB_Init 1 */

  /* USER CODE END USB_Init 1 */
  hpcd_USB_FS.Instance = USB;
  hpcd_USB_FS.Init.dev_endpoints = 8;
  hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_Init 2 */

  /* USER CODE END USB_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin LD4_Pin LD3_Pin LD5_Pin
                           LD7_Pin LD9_Pin LD10_Pin LD8_Pin
                           LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin
                          |LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
