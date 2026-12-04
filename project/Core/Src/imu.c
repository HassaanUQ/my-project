/**
  ******************************************************************************
  * @file    imu.c
  * @brief   Angle estimation (moved unchanged from main.c).
  ******************************************************************************
  */
#include "imu.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

extern SPI_HandleTypeDef hspi1;   /* created by CubeMX in main.c */
extern I2C_HandleTypeDef hi2c1;

/* ---- module state ---- */
static float tilt_angle  = 0.0f;
static float gyro_offset = 0.0f;
static float acc_offset  = 0.0f;
static float last_gyro   = 0.0f;     // last good readings (used if a bus read fails)
static float last_acc    = 0.0f;
static volatile int16_t  last_ax = 0, last_az = 0;   // raw accel, for plotting only
static volatile uint32_t bus_errors = 0;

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
  last_ax = x;  last_az = z;                         // plotting only

  last_acc = ACC_SIGN * atan2f((float)x, (float)z) * RAD_TO_DEG - acc_offset;
  return last_acc;
}

/* ======================= Public functions ======================= */
void IMU_Init(void)
{
  Gyro_Init();
  Acc_Init();
}

// Hold the robot STILL at its balance point (upright) while this runs (~3 s)
void IMU_OffsetCalibrate(void)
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

void IMU_ResetFilter(void)
{
  tilt_angle = Acc_GetAngle();           // start the filter at the real angle (~0)
}

imu_output IMU_UpdateAngle(void)
{
  float gyro_y = Gyro_GetY();
  float acc_a  = Acc_GetAngle();

  tilt_angle = CF_ALPHA * (tilt_angle + gyro_y * DT) + (1.0f - CF_ALPHA) * acc_a;

  imu_output o = { tilt_angle, gyro_y, acc_a };
  return o;
}

uint32_t IMU_GetBusErrors(void)
{
  return bus_errors;
}

void IMU_GetRawAccel(int16_t *ax, int16_t *az)
{
  *ax = last_ax;
  *az = last_az;
}
