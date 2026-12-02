/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file  main.c
  * @brief Self-balancing robot: complementary filter + PID, 100 Hz TIM6 loop
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"

/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef struct {
  float kp, ki, kd;
  float integral;
  float prev_error;
  float out_min, out_max;
  float i_min, i_max;
} PID_Controller;

typedef struct {
  float angle;      // filtered tilt (deg)
  float gyro;       // gyro rate (dps)
  float acc;        // accel angle (deg)
} imu_output;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
/* ---- Timing: MUST match TIM6 (PSC 4799, ARR 99 @ 48 MHz = 100 Hz) ---- */
#define DT              0.01f
#define CF_ALPHA        0.98f        // gyro weight of the complementary filter
#define RAD_TO_DEG      57.2958f
#define CAL_SAMPLES     300

/* ---- Sensor scaling ---- */
#define GYRO_SENSITIVITY 0.00875f    // dps/LSB @ 245 dps (L3GD20)
#define GYRO_SIGN        1.0f
#define ACC_SIGN         1.0f        // atan2 is scale-invariant, only the ratio matters

/* ---- PID: PUT THE GAINS FROM YOUR WORKING ROBOT HERE ---- */
#define SETPOINT_DEG    0.0f
#define KP              100.0f
#define KI              6.0f
#define KD              1.5f
#define I_LIMIT         50.0f       // clamp on integral term accumulation
#define FALL_ANGLE_DEG  50.0f        // beyond this the motors are cut

/* ---- Motors ---- */
#define PWM_MAX         999          // = TIM3 ARR
#define PWM_MIN         80            // raise (e.g. 80..200) if motors hum without turning
#define RIGHT_INVERT    0            // flip to 1 if the right wheel runs the wrong way
#define LEFT_INVERT     0            // flip to 1 if the left wheel runs the wrong way
#define STOP            0
#define FORWARD         1
#define BACKWARD        2

/* ---- Telemetry ---- */
#define ENABLE_LOGGING  1
#define UART_DIVIDER    5            // 100 Hz / 5 = 20 Hz

/* ---- Gyroscope L3GD20 (SPI) ---- */
#define GYRO_CTRL_REG1      0x20
#define GYRO_CTRL_REG1_VAL  0xCF     // 760 Hz, power on, XYZ enabled
#define GYRO_OUT_X_L        0x28

/* ---- Accelerometer LSM303DLHC (I2C) ---- */
#define ACC_ADDR_WRITE      0x32
#define ACC_ADDR_READ       0x33
#define ACC_CTRL_REG1_A     0x20
#define ACC_CTRL_REG4_A     0x23
#define ACC_OUT_X_L_A       0x28
#define ACC_CTRL_REG1_VAL   0x67     // 200 Hz, normal mode, XYZ on
#define ACC_CTRL_REG4_VAL   0x80     // BDU on, +-2 g
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
UART_HandleTypeDef huart1;
PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */
static PID_Controller pid;

static float tilt_angle  = 0.0f;
static float gyro_offset = 0.0f;
static float acc_offset  = 0.0f;
static float last_gyro   = 0.0f;     // last good readings (used if a bus read fails)
static float last_acc    = 0.0f;

volatile float    shared_angle  = 0;
volatile float    shared_acc    = 0;
volatile float    shared_gyro   = 0;
volatile float    shared_output = 0;
volatile uint32_t bus_errors    = 0;
volatile uint8_t  display_flag  = 0;

#if ENABLE_LOGGING
char msg[128];
#endif
/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);

/* USER CODE BEGIN PFP */

/* ======================= PID ======================= */
static float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void PID_Init(PID_Controller *p, float kp, float ki, float kd,
                     float out_min, float out_max, float i_lim)
{
  p->kp = kp; p->ki = ki; p->kd = kd;
  p->integral = 0.0f; p->prev_error = 0.0f;
  p->out_min = out_min; p->out_max = out_max;
  p->i_min = -i_lim;    p->i_max = i_lim;
}

static void PID_Reset(PID_Controller *p)
{
  p->integral = 0.0f;
  p->prev_error = 0.0f;
}

// error = setpoint - measurement (same convention as the working robot)
static float PID_Update(PID_Controller *p, float setpoint, float measurement,
                        float rate_dps, float dt)
{
  float error = setpoint - measurement;

  p->integral += error * dt;
  p->integral  = clampf(p->integral, p->i_min, p->i_max);

  // D on the gyro rate: error rate = -(angle rate)
  float out = p->kp * error + p->ki * p->integral - p->kd * rate_dps;
  return clampf(out, p->out_min, p->out_max);
}


/* ======================= Gyro (SPI, burst read) ======================= */
static inline void CS_Low(void)  { HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin, GPIO_PIN_RESET); }
static inline void CS_High(void) { HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin, GPIO_PIN_SET); }

static HAL_StatusTypeDef Gyro_ReadBurst(uint8_t start_reg, uint8_t *data, uint16_t len)
{
  uint8_t tx[7] = {0};
  uint8_t rx[7] = {0};
  if (len > 6U) return HAL_ERROR;

  tx[0] = (uint8_t)(0xC0U | start_reg);     // read + auto-increment
  CS_Low();
  HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(len + 1U), 5);
  CS_High();

  if (st == HAL_OK) memcpy(data, &rx[1], len);
  return st;
}

static void Gyro_Init(void)
{
  uint8_t tx[2] = { GYRO_CTRL_REG1, GYRO_CTRL_REG1_VAL };
  CS_High();
  CS_Low();
  HAL_SPI_Transmit(&hspi1, tx, 2, 10);
  CS_High();
}

// Y-axis rate in dps, offset removed
static float Gyro_GetY(void)
{
  uint8_t b[6];
  if (Gyro_ReadBurst(GYRO_OUT_X_L, b, 6U) != HAL_OK) {
    bus_errors++;
    return last_gyro;
  }
  int16_t y = (int16_t)((b[3] << 8) | b[2]);
  last_gyro = GYRO_SIGN * ((float)y * GYRO_SENSITIVITY - gyro_offset);
  return last_gyro;
}

/* ======================= Accelerometer (I2C, burst read) ======================= */
static void Acc_Init(void)
{
  uint8_t v = ACC_CTRL_REG1_VAL;
  HAL_I2C_Mem_Write(&hi2c1, ACC_ADDR_WRITE, ACC_CTRL_REG1_A, I2C_MEMADD_SIZE_8BIT, &v, 1, 10);
  v = ACC_CTRL_REG4_VAL;
  HAL_I2C_Mem_Write(&hi2c1, ACC_ADDR_WRITE, ACC_CTRL_REG4_A, I2C_MEMADD_SIZE_8BIT, &v, 1, 10);
}

// Tilt angle (deg) from X/Z gravity components, offset removed
static float Acc_GetAngle(void)
{
  uint8_t b[6];
  if (HAL_I2C_Mem_Read(&hi2c1, ACC_ADDR_READ, ACC_OUT_X_L_A | 0x80,
                       I2C_MEMADD_SIZE_8BIT, b, 6, 5) != HAL_OK) {
    bus_errors++;
    return last_acc;
  }
  int16_t x = (int16_t)((b[1] << 8) | b[0]);
  int16_t z = (int16_t)((b[5] << 8) | b[4]);

  last_acc = ACC_SIGN * atan2f((float)x, (float)z) * RAD_TO_DEG - acc_offset;
  return last_acc;
}

/* ======================= Calibration & filter ======================= */
// Hold the robot STILL at its balance point (upright) while this runs (~3 s)
static void IMU_OffsetCalibrate(void)
{
  float g_sum = 0.0f, a_sum = 0.0f;
  gyro_offset = 0.0f;
  acc_offset  = 0.0f;

  for (int i = 0; i < CAL_SAMPLES; i++) {
    g_sum += Gyro_GetY();
    a_sum += Acc_GetAngle();
    HAL_Delay(10);
  }
  gyro_offset = g_sum / CAL_SAMPLES * GYRO_SIGN;   // undo sign so offset is in raw dps
  acc_offset  = a_sum / CAL_SAMPLES;
}

static imu_output IMU_UpdateAngle(void)
{
  float gyro_y = Gyro_GetY();
  float acc_a  = Acc_GetAngle();

  tilt_angle = CF_ALPHA * (tilt_angle + gyro_y * DT) + (1.0f - CF_ALPHA) * acc_a;

  imu_output o = { tilt_angle, gyro_y, acc_a };
  return o;
}

/* ======================= Motors ======================= */
static void setRightMotor(uint8_t dir, uint16_t speed)
{
  if (speed > PWM_MAX) speed = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, speed);
  if (dir == FORWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  } else if (dir == BACKWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  }
}

static void setLeftMotor(uint8_t dir, uint16_t speed)
{
  if (speed > PWM_MAX) speed = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, speed);
  if (dir == FORWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_RESET);
  } else if (dir == BACKWARD) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7, GPIO_PIN_RESET);
  }
}

static uint8_t flip_dir(uint8_t d)
{
  if (d == FORWARD)  return BACKWARD;
  if (d == BACKWARD) return FORWARD;
  return STOP;
}

// Signed output -> direction + duty
static void Motors_Drive(float u)
{
  uint8_t  dir;
  uint16_t duty;

  if (u == 0.0f) {
    dir = STOP;
    duty = 0;
  } else {
    dir = (u > 0.0f) ? FORWARD : BACKWARD;
    float mag = fabsf(u);
    if (mag > (float)PWM_MAX) mag = (float)PWM_MAX;
    duty = (uint16_t)(PWM_MIN + (mag / (float)PWM_MAX) * (float)(PWM_MAX - PWM_MIN));
  }

  setRightMotor(RIGHT_INVERT ? flip_dir(dir) : dir, duty);
  setLeftMotor (LEFT_INVERT  ? flip_dir(dir) : dir, duty);
}

/* ======================= UART telemetry ======================= */
#if ENABLE_LOGGING
// float -> "-12.34" without needing printf-float support
static void fmt2(char *dst, size_t n, float v)
{
  int32_t s = (int32_t)(v * 100.0f + (v >= 0.0f ? 0.5f : -0.5f));
  const char *sign = (s < 0) ? "-" : "";
  if (s < 0) s = -s;
  snprintf(dst, n, "%s%ld.%02ld", sign, (long)(s / 100), (long)(s % 100));
}

static void Print_Data(float acc_a, float gyro_r, float angle, float out)
{
  char aa[16], gg[16], an[16];
  fmt2(aa, sizeof(aa), acc_a);
  fmt2(gg, sizeof(gg), gyro_r);
  fmt2(an, sizeof(an), angle);
  int len = snprintf(msg, sizeof(msg), "ACC:%s GYRO:%s ANGLE:%s OUT:%d ERR:%lu\r\n",
                     aa, gg, an, (int)out, (unsigned long)bus_errors);
  if (len > 0) HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 50);
}
#endif

/* ======================= 100 Hz control loop (TIM6) ======================= */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6) return;

#if ENABLE_LOGGING
  static uint8_t counter = 0;
#endif

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_SET);       // scope: high = ISR running

  imu_output imu = IMU_UpdateAngle();
  float control;

  if (fabsf(imu.angle) > FALL_ANGLE_DEG) {               // fallen over: motors off
    PID_Reset(&pid);
    control = 0.0f;
  } else {
    control = PID_Update(&pid, SETPOINT_DEG, imu.angle, imu.gyro, DT);
  }
  Motors_Drive(control);

  shared_angle  = imu.angle;
  shared_gyro   = imu.gyro;
  shared_acc    = imu.acc;
  shared_output = control;

#if ENABLE_LOGGING
  if (++counter >= UART_DIVIDER) {
    counter = 0;
    display_flag = 1;
  }
#endif

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_RESET);
}
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  /* USER CODE BEGIN 2 */
  PID_Init(&pid, KP, KI, KD, -(float)PWM_MAX, (float)PWM_MAX, I_LIMIT);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  Motors_Drive(0.0f);

  Gyro_Init();
  Acc_Init();
  HAL_Delay(100);

  IMU_OffsetCalibrate();                 // hold the robot upright and still (~3 s)

  tilt_angle = Acc_GetAngle();           // start the filter at the real angle (~0)
  PID_Reset(&pid);

  HAL_TIM_Base_Start_IT(&htim6);         // start the 100 Hz loop last
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
#if ENABLE_LOGGING
    if (display_flag) {
      display_flag = 0;

      float s_acc, s_gyro, s_angle, s_out;
      __disable_irq();
      s_acc   = shared_acc;
      s_gyro  = shared_gyro;
      s_angle = shared_angle;
      s_out   = shared_output;
      __enable_irq();

      Print_Data(s_acc, s_gyro, s_angle, s_out);
    }
#endif
    /* USER CODE END 3 */
  }
}

/* ======================= CubeMX generated code ======================= */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2000090E;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) Error_Handler();
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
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
  if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;                 // 48 MHz / 48 = 1 MHz
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;                   // 1 kHz PWM, 0..999 duty
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim3);
}

static void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 4799;               // 48 MHz / 4800 = 10 kHz
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;                    // 10 kHz / 100 = 100 Hz  (DT = 0.01 s)
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_USART1_UART_Init(void)
{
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
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_USB_PCD_Init(void)
{
  hpcd_USB_FS.Instance = USB;
  hpcd_USB_FS.Init.dev_endpoints = 8;
  hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_7|LD4_Pin|LD3_Pin|LD5_Pin|LD7_Pin
                          |LD9_Pin|LD10_Pin|LD8_Pin|LD6_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin, GPIO_PIN_SET);          // gyro CS idles high
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin|MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|GPIO_PIN_7|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD7_Pin|LD9_Pin|LD10_Pin|LD8_Pin|LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif