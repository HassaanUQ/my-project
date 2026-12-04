/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file  main.c
  * @brief Self-balancing robot: complementary filter + PID, 100 Hz TIM6 loop
  *
  *  Plot support: UART commands (t/c/q/w/h), 50 Hz CSV mode for the PC
  *  plotter plot_serial.py (sensors, gyro, accel, tilt, PID terms, wheel PWM).
  *
  *  STAGE 3 of line following:
  *   Stage 1: sensors read by ADC interrupt, blue LEDs show the line
  *   Stage 2: steering keeps the line under the middle of the sensor bar
  *   Stage 3: while on the line the robot leans slightly and rolls slowly
  *            forward. Line lost -> brakes to a stop, then plain balancing.
  *  With no line (or STEER_ENABLE 0 and DRIVE_ENABLE 0) the PID setpoint and
  *  motor commands are exactly those of the original balancing code.
  *
  *   - At reset: hold the robot upright and still with the sensor bar over
  *     WHITE. The white level of each sensor is measured, then the IMU.
  *   - Every 10 ms, at the very end of the balance loop (TIM6), one ADC1 scan
  *     of the 6 good sensors is started. Each conversion raises the ADC
  *     interrupt (lowest priority, ~80 us for the whole scan), the last one
  *     processes the scan: which sensors see black, where the line is.
  *   - Blue LEDs (LD4, LD9) are on while a line is detected.
  *   - Sensor D4 and D7 are not used.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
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

/* Extra values copied out for the live plots only (nothing reads them back) */
typedef struct {
  float   p, i, d;          // PID terms: P = KP*error, I = KI*integral, D = -KD*gyro
  int16_t pwm_r, pwm_l;     // duty actually sent to each wheel, signed: + FORWARD, - BACKWARD
  int16_t ax, az;           // raw accelerometer X and Z (about 16384 per g)
} plot_extra_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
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
#define UART_DIVIDER    5            // TEXT mode: 100 Hz / 5 = 20 Hz
#define PLOT_DIVIDER    2            // PLOT (CSV) mode: 100 Hz / 2 = 50 Hz -> smooth live plots
#define LOG_START_MODE  LOG_TEXT     // mode after reset (the plotter switches to CSV by itself)
#define LOG_QUIET       0            // no output
#define LOG_TEXT        1            // readable lines for a serial terminal
#define LOG_CSV         2            // one compact CSV line per sample, for plot_serial.py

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

/* ================== LINE SENSORS (ADC1, interrupt driven) ================== */
#define LINE_NUM            6U       // sensors used: D1 D2 D3 D5 D6 D8 (D4, D7 left out)
#define LINE_BLACK_ON       50       // above white by more than this -> sees black
#define LINE_BLACK_OFF      40       // must drop below this to count as white again (no flicker)
#define LINE_MAX_BLACK      4        // more sensors on black than this = not a line (lifted / black floor)
#define LINE_CAL_SCANS      64       // white calibration: scans averaged at start-up
#define LINE_SAMPLETIME     ADC_SAMPLETIME_601CYCLES_5   // ~12.8 us per sensor, ~80 us per scan
#define LINE_ADC_IRQ_PRIO   15       // lowest priority: can never delay the balance loop
#define LINE_LED_PINS       (LD4_Pin | LD9_Pin)          // the two blue LEDs
#define LINE_PRINT_SENSORS  1        // 1 = also print the 6 sensor values (white-subtracted)
#define LINE_CENTRE         4.0f     // position 0 = under D4 (was 4.5). Makes D3 and D5 equally far
                                     //   from the centre (+1 / -1), so both sides steer equally
#define LINE_GAP_FILL       1        // 1 = fill the holes left by the dead D4 and D7 (see Line_Process)
#define LINE_GAP_SCANS      30       // keep a filled-in position at most this many scans (30 = 0.3 s)

/* ================== STAGE 2: STEERING (turn in place, no forward drive) ================== */
#define STEER_ENABLE        1        // 0 = no steering: robot balances exactly like Stage 1
#define STEER_SIGN          -1.0f    // -1 confirmed on the robot (flip if it turns AWAY from the line)
#define KP_STEER            18.0f    // turn per sensor-spacing of line offset (outside the deadband)
#define KD_STEER            5.0f     // DAMPING: opposes the line moving across the bar (stops oversteer)
                                     //   still overshoots -> raise (8..12); twitchy/jittery -> lower
#define STEER_DEADBAND      0.6f     // |POS| below this = "centred", no steering (stops left-right hunting)
#define TURN_MAX            60.0f    // steering never uses more than this (out of 999)
#define TURN_RATE           1000.0f  // steering changes at most this much per second
#define STEER_POS_ALPHA     0.3f     // smoothing of the line position (0..1, 1 = none)
#define STEER_D_ALPHA       0.2f     // extra smoothing of the damping term (0..1, 1 = none)
#define STEER_ARM_TIME_S    2.0f     // after reset / a fall: balance this long before steering
#define STEER_HOLD_TIME_S   0.2f     // line lost for less than this: keep the last turn
#define STEER_ARM_TICKS     ((uint16_t)(STEER_ARM_TIME_S  / DT))
#define STEER_HOLD_TICKS    ((uint16_t)(STEER_HOLD_TIME_S / DT))

/* ================== STAGE 3: SLOW FORWARD DRIVE ================== */
/* The robot drives by leaning a tiny bit (a setpoint offset for the unchanged PID).
   How far it leans is set by a slow speed estimate (the averaged motor command),
   so it settles at a slow, steady speed instead of speeding up forever. */
#define DRIVE_ENABLE        1        // 0 = no forward drive: robot behaves exactly like Stage 2
#define DRIVE_SIGN          -1.0f     // +1: roll in the motors' FORWARD direction. Flip to -1.0f if
                                     //     the robot rolls AWAY from the side the sensor bar is on
#define DRIVE_LEAN_DEG      5.775f     // *** MAIN KNOB *** fixed forward lean while following.
                                     //   doesn't move -> raise (2.0, 2.5); too fast -> lower (1.0)
#define DRIVE_SPEED_LIMIT   9999.0f   // above this speed estimate the lean is reduced...
#define KV_LIMIT            0.02f    //   ...by this many deg per unit above the limit (can go negative = slow down)
#define SPEED_TAU_S         0.5f     // speed estimate smoothing time
#define KV_BRAKE            0.02f    // braking: deg of lean back per unit of speed (stronger = stops sooner)
#define KICK_LEAN_DEG       3.5f     // START KICK: extra lean when it starts from (nearly) standing still
#define KICK_TIME_S         1.0f     //   ...for this long, then it eases down to DRIVE_LEAN_DEG
#define KICK_BELOW_SPEED    60.0f    //   kick only if the speed estimate is below this when following starts
#define MAX_LEAN_DEG        7.5f     // never lean more than this to drive
#define LEAN_RATE_DPS       6.0f     // lean changes at most this fast (deg/s) -> no jolts
#define DRIVE_LED_PIN       LD6_Pin  // green LED: ON while it is trying to drive (kick or follow)
#define DRIVE_LOST_TIME_S   0.3f     // keep driving over gaps shorter than this
#define BRAKE_MIN_TIME_S    1.0f     // line lost: always brake at least this long
#define BRAKE_MAX_TIME_S    5.0f     //   ...and at most this long
#define STOP_SPEED          30.0f    //   braking ends once the speed estimate stays below this...
#define STOP_HOLD_TIME_S    0.5f     //   ...for this long -> then plain balancing
#define DRIVE_LOST_TICKS    ((uint16_t)(DRIVE_LOST_TIME_S  / DT))
#define BRAKE_MIN_TICKS     ((uint16_t)(BRAKE_MIN_TIME_S / DT))
#define BRAKE_MAX_TICKS     ((uint16_t)(BRAKE_MAX_TIME_S / DT))
#define STOP_HOLD_TICKS     ((uint16_t)(STOP_HOLD_TIME_S / DT))
#define KICK_TICKS          ((uint16_t)(KICK_TIME_S / DT))
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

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
static volatile int16_t last_ax = 0, last_az = 0;   // raw accel, for plotting only

volatile float    shared_angle  = 0;
volatile float    shared_acc    = 0;
volatile float    shared_gyro   = 0;
volatile float    shared_output = 0;
volatile float    shared_turn   = 0;

/* ---- Steering state (used only inside the TIM6 balance loop) ---- */
static uint16_t steer_arm_ticks  = 0;
static uint16_t steer_lost_ticks = 0xFFFFU;
static float    steer_pos_f      = 0.0f;
static uint8_t  steer_pos_init   = 0;
static float    steer_target     = 0.0f;
static float    steer_turn       = 0.0f;
static float    steer_d_f        = 0.0f;   // smoothed rate of change of the line position

/* ---- Drive state (used only inside the TIM6 balance loop) ---- */
static float    drive_v_est       = 0.0f;   // speed estimate (averaged motor command)
static float    drive_lean        = 0.0f;   // setpoint offset given to the PID (deg)
static uint16_t drive_brake_ticks = 0xFFFFU;
static uint8_t  drive_mode        = 0;      // 0 = idle, 1 = following, 2 = braking, 3 = start kick
static uint16_t drive_kick_ticks  = 0;      // start kick time left
static uint16_t drive_still_ticks = 0;      // braking: how long the speed estimate has been small
volatile float    shared_lean   = 0;
volatile float    shared_speed  = 0;
volatile uint8_t  shared_mode   = 0;
static volatile plot_extra_t shared_extra;   // PID terms, wheel PWM, raw accel (plotting only)
volatile uint32_t bus_errors    = 0;
volatile uint8_t  display_flag  = 0;
volatile uint8_t  log_mode      = LOG_START_MODE;
volatile uint8_t  log_divider   = UART_DIVIDER;

/* ---- Line sensors ---- */
/* Scan order = rank order. Physical position on the bar: D1 = 1 ... D8 = 8.
   D1..D3 are on the RIGHT motor side, D5..D8 on the LEFT motor side. */
static const uint32_t line_channel[LINE_NUM] = {
  ADC_CHANNEL_6,   /* D1 -> PC0 */
  ADC_CHANNEL_7,   /* D2 -> PC1 */
  ADC_CHANNEL_8,   /* D3 -> PC2 */
  ADC_CHANNEL_5,   /* D5 -> ADC1 channel 5 */
  ADC_CHANNEL_1,   /* D6 -> PA0 */
  ADC_CHANNEL_3    /* D8 -> PA2 */
};
static const uint8_t  line_dnum[LINE_NUM] = { 1, 2, 3, 5, 6, 8 };   /* sensor number Dx */
static const uint32_t line_rank[LINE_NUM] = {
  ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3,
  ADC_REGULAR_RANK_4, ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6
};

static volatile uint16_t line_buf[LINE_NUM];     // filled one conversion per interrupt
static volatile uint8_t  line_idx       = 0;
static volatile uint8_t  line_busy      = 0;     // a scan is running
static uint8_t           line_stuck     = 0;
static volatile uint16_t line_raw[LINE_NUM];     // last complete scan
static volatile int16_t  line_rel[LINE_NUM];     // raw - white level
static uint16_t          line_white[LINE_NUM];   // from start-up calibration
static volatile uint8_t  line_cal_done  = 0;
static volatile uint32_t line_scans     = 0;     // complete scans so far
static volatile uint32_t line_scan_err  = 0;     // scans dropped (missed conversion)

/* Result of the latest scan (written in the ADC interrupt) */
static volatile uint8_t  line_black     = 0;     // bit i = sensor line_dnum[i] sees black
static volatile uint8_t  line_found     = 0;     // 1 = a line is under the bar
static volatile float    line_pos       = 0.0f;  // + = toward D1 (right motor), - = toward D8 (left motor)
static uint8_t           line_last_black = 0;    // sensors that saw the line last time it was seen
static uint16_t          line_gap_scans  = 0;    // scans spent in a filled-in gap

#if ENABLE_LOGGING
char msg[200];
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);
static void MX_ADC1_Init(void);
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
  last_ax = x;  last_az = z;                         // plotting only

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

// Signed output -> direction + duty (exactly the original mapping, now per wheel)
static void Wheel_Command(float u, uint8_t *dir, uint16_t *duty)
{
  if (u == 0.0f) {
    *dir = STOP;
    *duty = 0;
  } else {
    *dir = (u > 0.0f) ? FORWARD : BACKWARD;
    float mag = fabsf(u);
    if (mag > (float)PWM_MAX) mag = (float)PWM_MAX;
    *duty = (uint16_t)(PWM_MIN + (mag / (float)PWM_MAX) * (float)(PWM_MAX - PWM_MIN));
  }
}

// u    = balance command (unchanged)
// turn = steering: + turns toward the RIGHT motor side (D1), - toward the LEFT (D8)
// With turn = 0 both wheels get exactly the same command as the original code.
// Balance has priority: steering only uses PWM that balancing isn't using.
static void Motors_Drive(float u, float turn)
{
  uint8_t  dir_r, dir_l;
  uint16_t duty_r, duty_l;

  float headroom = (float)PWM_MAX - fabsf(u);
  if (headroom < 0.0f) headroom = 0.0f;
  turn = clampf(turn, -headroom, headroom);

  Wheel_Command(u - turn, &dir_r, &duty_r);    // right wheel slower -> turn right
  Wheel_Command(u + turn, &dir_l, &duty_l);    // left wheel faster

  shared_extra.pwm_r = (dir_r == FORWARD) ? (int16_t)duty_r : (dir_r == BACKWARD) ? -(int16_t)duty_r : 0;  // plotting only
  shared_extra.pwm_l = (dir_l == FORWARD) ? (int16_t)duty_l : (dir_l == BACKWARD) ? -(int16_t)duty_l : 0;
  setRightMotor(RIGHT_INVERT ? flip_dir(dir_r) : dir_r, duty_r);
  setLeftMotor (LEFT_INVERT  ? flip_dir(dir_l) : dir_l, duty_l);
}

/* ======================= Line sensors (ADC1, interrupt driven) ======================= */
// Switch a pin to analog only if no other peripheral already uses it
static void Line_PinAnalog(GPIO_TypeDef *port, uint16_t pin, uint8_t num)
{
  uint32_t mode = (port->MODER >> (2U * num)) & 0x3U;   // 0 = input, 3 = analog
  if (mode == 0x0U || mode == 0x3U) {
    GPIO_InitTypeDef g = {0};
    g.Pin  = pin;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(port, &g);
  }
}

static void Line_Init(void)
{
  ADC_ChannelConfTypeDef s = {0};

  /* sensor pins -> analog */
  Line_PinAnalog(GPIOC, GPIO_PIN_0, 0);   // D1
  Line_PinAnalog(GPIOC, GPIO_PIN_1, 1);   // D2
  Line_PinAnalog(GPIOC, GPIO_PIN_2, 2);   // D3
  Line_PinAnalog(GPIOF, GPIO_PIN_4, 4);   // D5 (ADC1 channel 5 pin)
  Line_PinAnalog(GPIOA, GPIO_PIN_4, 4);   // D5 (as in your sensor test)
  Line_PinAnalog(GPIOA, GPIO_PIN_0, 0);   // D6
  Line_PinAnalog(GPIOA, GPIO_PIN_2, 2);   // D8

  /* ADC1: one software-started scan of 6 channels, interrupt after every conversion.
     Done here, not in MX_ADC1_Init, so regenerating with CubeMX can't undo it. */
  hadc1.Init.ScanConvMode          = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.NbrOfConversion       = LINE_NUM;
  hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  s.SingleDiff   = ADC_SINGLE_ENDED;
  s.SamplingTime = LINE_SAMPLETIME;
  s.OffsetNumber = ADC_OFFSET_NONE;
  s.Offset       = 0;
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    s.Channel = line_channel[i];
    s.Rank    = line_rank[i];
    if (HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
  HAL_Delay(1);

  /* ADC interrupt at the lowest priority */
  HAL_NVIC_SetPriority(ADC1_2_IRQn, LINE_ADC_IRQ_PRIO, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

// Start one scan of all 6 sensors. Called at the end of the TIM6 balance loop.
static void Line_StartScan(void)
{
  if (line_busy) {
    if (++line_stuck < 5U) return;               // last scan still running
    HAL_ADC_Stop_IT(&hadc1);                     // recovery - should never be needed
    line_scan_err++;
  }
  line_stuck = 0;
  line_idx   = 0;
  line_busy  = 1;
  if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
    line_busy = 0;
    line_scan_err++;
  }
}

// Work out which sensors see black and where the line is. Runs in the ADC interrupt.
static void Line_Process(void)
{
  uint8_t black = 0, count = 0;
  float   sum   = 0.0f;
  uint8_t prev  = line_black;

  for (uint8_t i = 0; i < LINE_NUM; i++) {
    int32_t rel = (int32_t)line_raw[i] - (int32_t)line_white[i];
    line_rel[i] = (int16_t)rel;

    uint8_t was_black = (prev >> i) & 1U;
    uint8_t is_black  = was_black ? (rel > LINE_BLACK_OFF) : (rel > LINE_BLACK_ON);
    if (is_black) {
      black |= (uint8_t)(1U << i);
      count++;
      sum += (float)line_dnum[i];
    }
  }

  line_black = black;
  if (count >= 1U && count <= LINE_MAX_BLACK) {
    line_pos        = LINE_CENTRE - sum / (float)count;   // D3 = +1, D5 = -1, D1 = +3, D8 = -4
    line_found      = 1;
    line_last_black = black;
    line_gap_scans  = 0;
    HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_SET);
    return;
  }

#if LINE_GAP_FILL
  /* No sensor sees the line, but the dead sensors D4 and D7 leave holes in the bar.
     If the line was last seen ONLY next to a hole, it has moved into that hole:
       last seen at D3 and/or D5 -> it is under D4
       last seen at D6 and/or D8 -> it is under D7 (or just past D8: same steering direction)
     Bit i follows line_dnum[]: D1=bit0 D2=bit1 D3=bit2 D5=bit3 D6=bit4 D8=bit5. */
  if (count == 0U && line_last_black != 0U && line_gap_scans < LINE_GAP_SCANS) {
    const uint8_t next_to_d4 = (1U << 2) | (1U << 3);   // D3, D5
    const uint8_t next_to_d7 = (1U << 4) | (1U << 5);   // D6, D8
    float gap_pos = 0.0f;
    uint8_t in_gap = 0;
    if ((line_last_black & (uint8_t)~next_to_d4) == 0U) { gap_pos = LINE_CENTRE - 4.0f; in_gap = 1; }
    else if ((line_last_black & (uint8_t)~next_to_d7) == 0U) { gap_pos = LINE_CENTRE - 7.0f; in_gap = 1; }
    if (in_gap) {
      line_gap_scans++;
      line_pos   = gap_pos;
      line_found = 1;
      HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_SET);
      return;
    }
  }
#endif

  line_found      = 0;
  line_last_black = 0;
  HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_RESET);
}

// ADC interrupt: called once per conversion. The last one of the scan also has EOS set.
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;

  uint16_t v = (uint16_t)HAL_ADC_GetValue(hadc);
  if (line_idx < LINE_NUM) line_buf[line_idx] = v;
  line_idx++;

  if (__HAL_ADC_GET_FLAG(hadc, ADC_FLAG_EOS)) {
    if (line_idx == LINE_NUM) {                  // complete scan, in order
      for (uint8_t i = 0; i < LINE_NUM; i++) line_raw[i] = line_buf[i];
      if (line_cal_done) Line_Process();
      line_scans++;
    } else {
      line_scan_err++;                           // a conversion was missed: drop this scan
    }
    line_idx  = 0;
    line_busy = 0;
  }
}

// Average LINE_CAL_SCANS scans with the sensor bar over WHITE. Returns 0 if the ADC
// interrupt never fired (then the ADC1 interrupt is not enabled in CubeMX).
static uint8_t Line_CalibrateWhite(void)
{
  uint32_t sum[LINE_NUM] = {0};
  uint32_t n = 0;

  for (int k = 0; k < LINE_CAL_SCANS; k++) {
    uint32_t s0 = line_scans;
    uint32_t t0 = HAL_GetTick();
    Line_StartScan();
    while ((line_scans == s0) && ((HAL_GetTick() - t0) < 5U)) { }
    if (line_scans != s0) {
      for (uint8_t i = 0; i < LINE_NUM; i++) sum[i] += line_raw[i];
      n++;
    }
    HAL_Delay(2);
  }
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    line_white[i] = (n > 0U) ? (uint16_t)((sum[i] + n / 2U) / n) : 0U;
  }
  line_cal_done = 1;
  return (n > 0U) ? 1U : 0U;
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

static void UART_Send(int len)
{
  if (len <= 0) return;
  if (len >= (int)sizeof(msg)) len = (int)sizeof(msg) - 1;
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 50);
}

// Sensor pattern D1..D8: '#' black, '.' white, '-' not used (D4, D7)
static void Line_Pattern(char *p, uint8_t black)
{
  for (uint8_t d = 0; d < 8U; d++) p[d] = '-';
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    p[line_dnum[i] - 1U] = ((black >> i) & 1U) ? '#' : '.';
  }
  p[8] = '\0';
}

static void Print_Data(float acc_a, float gyro_r, float angle, float out,
                       uint8_t found, uint8_t black, float pos, const int16_t *rel,
                       float turn, float lean, float speed, uint8_t mode)
{
  char aa[16], gg[16], an[16], ps[16], ln[16], pat[9];
  static const char mode_ch[4] = { 'I', 'F', 'B', 'K' };   // Idle, Following, Braking, Kick
  fmt2(aa, sizeof(aa), acc_a);
  fmt2(gg, sizeof(gg), gyro_r);
  fmt2(an, sizeof(an), angle);
  fmt2(ps, sizeof(ps), pos);
  fmt2(ln, sizeof(ln), lean);
  Line_Pattern(pat, black);

  int len = snprintf(msg, sizeof(msg),
                     "ACC:%s GYRO:%s ANGLE:%s OUT:%d ERR:%lu | LINE:%u [%s] POS:%s TURN:%d | M:%c LEAN:%s SPD:%d\r\n",
                     aa, gg, an, (int)out, (unsigned long)bus_errors,
                     (unsigned)found, pat, found ? ps : "--", (int)turn,
                     mode_ch[mode < 4U ? mode : 0U], ln, (int)speed);
  UART_Send(len);

#if LINE_PRINT_SENSORS
  len = snprintf(msg, sizeof(msg),
                 "   D1:%4d D2:%4d D3:%4d D5:%4d D6:%4d D8:%4d  scans:%lu dropped:%lu\r\n",
                 rel[0], rel[1], rel[2], rel[3], rel[4], rel[5],
                 (unsigned long)line_scans, (unsigned long)line_scan_err);
  UART_Send(len);
#else
  (void)rel;
#endif
}

/* ---- CSV for the live plotter (plot_serial.py). Column order must match the plotter. ---- */
#define CSV_HEADER "#,t_ms,angle,gyro,acc,out,turn,lean,spd,pos,found,mode,D1,D2,D3,D5,D6,D8,bus_err,scan_drop,p,i,d,pwm_r,pwm_l,ax,az\r\n"

static void Print_CSV(float angle, float gyro_r, float acc_a, float out, float turn,
                      float lean, float speed, float pos, uint8_t found, uint8_t mode,
                      const int16_t *rel, const plot_extra_t *x)
{
  char an[16], gg[16], aa[16], ln[16], ps[16], pp[16], ii[16], dd[16];
  fmt2(an, sizeof(an), angle);
  fmt2(gg, sizeof(gg), gyro_r);
  fmt2(aa, sizeof(aa), acc_a);
  fmt2(ln, sizeof(ln), lean);
  fmt2(ps, sizeof(ps), found ? pos : 0.0f);
  fmt2(pp, sizeof(pp), x->p);
  fmt2(ii, sizeof(ii), x->i);
  fmt2(dd, sizeof(dd), x->d);
  int len = snprintf(msg, sizeof(msg),
                     "$,%lu,%s,%s,%s,%d,%d,%s,%d,%s,%u,%u,%d,%d,%d,%d,%d,%d,%lu,%lu,%s,%s,%s,%d,%d,%d,%d\r\n",
                     (unsigned long)HAL_GetTick(), an, gg, aa, (int)out, (int)turn, ln, (int)speed,
                     ps, (unsigned)found, (unsigned)mode,
                     rel[0], rel[1], rel[2], rel[3], rel[4], rel[5],
                     (unsigned long)bus_errors, (unsigned long)line_scan_err,
                     pp, ii, dd, x->pwm_r, x->pwm_l, x->ax, x->az);
  UART_Send(len);
}

static void Print_Str(const char *s)
{
  int len = snprintf(msg, sizeof(msg), "%s", s);
  UART_Send(len);
}

static void Print_Help(void)
{
  Print_Str("\r\n=== Commands (type one key in the serial terminal) ===\r\n");
  Print_Str("  t = TEXT mode, 20 Hz readable lines (default)\r\n");
  Print_Str("  c = CSV mode, 50 Hz, for plot_serial.py / logging\r\n");
  Print_Str("  q = quiet (no output)\r\n");
  Print_Str("  w = show white calibration again\r\n");
  Print_Str("  h = this help\r\n");
  Print_Str("\r\n");
}

static void Print_LineCal(uint8_t ok)
{
  int len = snprintf(msg, sizeof(msg),
                     "\r\nWHITE CAL  D1:%u D2:%u D3:%u D5:%u D6:%u D8:%u\r\n",
                     line_white[0], line_white[1], line_white[2],
                     line_white[3], line_white[4], line_white[5]);
  UART_Send(len);
  if (!ok) {
    len = snprintf(msg, sizeof(msg),
                   "ERROR: ADC interrupt never fired - tick 'ADC1 and ADC2 interrupts' in CubeMX (ADC1 > NVIC)\r\n");
    UART_Send(len);
  }
}
#endif

/* ======================= Steering (runs inside the TIM6 loop) ======================= */
static void Steer_Reset(void)
{
  steer_arm_ticks  = 0;
  steer_lost_ticks = 0xFFFFU;
  steer_pos_init   = 0;
  steer_target     = 0.0f;
  steer_turn       = 0.0f;
  steer_d_f        = 0.0f;
}

// Line toward D1 (POS > 0) -> turn toward the right motor side, and vice versa.
// Returns exactly 0 when steering is off, not armed yet, or no line is seen.
static float Steer_Update(void)
{
  uint8_t found = line_found;
  float   pos   = line_pos;

  // counters always run (the forward drive uses them too)
  if (steer_arm_ticks < STEER_ARM_TICKS) steer_arm_ticks++;
  if (found) steer_lost_ticks = 0;
  else if (steer_lost_ticks < 0xFFFFU) steer_lost_ticks++;

#if STEER_ENABLE

  if (steer_arm_ticks < STEER_ARM_TICKS || steer_lost_ticks > STEER_HOLD_TICKS) {
    steer_target   = 0.0f;                     // no line (or not armed): go straight
    steer_pos_init = 0;
    steer_d_f      = 0.0f;
  } else if (found) {
    if (!steer_pos_init) { steer_pos_f = pos; steer_pos_init = 1; steer_d_f = 0.0f; }
    float prev = steer_pos_f;
    steer_pos_f += STEER_POS_ALPHA * (pos - steer_pos_f);

    // damping: how fast the line is sliding across the bar
    float d_raw = (steer_pos_f - prev) / DT;
    steer_d_f  += STEER_D_ALPHA * (d_raw - steer_d_f);

    // proportional part with a deadband around the centre
    float e = 0.0f;
    if (steer_pos_f >  STEER_DEADBAND) e = steer_pos_f - STEER_DEADBAND;
    if (steer_pos_f < -STEER_DEADBAND) e = steer_pos_f + STEER_DEADBAND;

    steer_target = clampf(STEER_SIGN * (KP_STEER * e + KD_STEER * steer_d_f), -TURN_MAX, TURN_MAX);
  }                                            // short gap: keep steer_target

  float step = TURN_RATE * DT;                 // change smoothly, never a jolt
  steer_turn += clampf(steer_target - steer_turn, -step, step);
  return steer_turn;
#else
  (void)pos;
  return 0.0f;
#endif
}

/* ======================= Forward drive (runs inside the TIM6 loop) ======================= */
static void Drive_Reset(void)
{
  drive_v_est       = 0.0f;
  drive_lean        = 0.0f;
  drive_brake_ticks = 0xFFFFU;
  drive_mode        = 0;
  drive_kick_ticks  = 0;
  drive_still_ticks = 0;
  HAL_GPIO_WritePin(GPIOE, DRIVE_LED_PIN, GPIO_PIN_RESET);
}

// Lean that pushes the speed estimate toward v_target.
// With error = setpoint - angle, a NEGATIVE angle makes the PID drive FORWARD,
// so leaning toward the FORWARD side = negative setpoint offset.
// Braking: lean back in proportion to the speed estimate (P only).
static float Drive_BrakeLean(void)
{
  float lean = clampf(KV_BRAKE * (0.0f - drive_v_est), -MAX_LEAN_DEG, MAX_LEAN_DEG);
  return -lean;
}

// Following: a FIXED forward lean, reduced only if the speed estimate gets too high.
static float Drive_FollowLean(void)
{
  float speed = DRIVE_SIGN * drive_v_est;            // speed in the driving direction
  float lean  = DRIVE_LEAN_DEG;
  if (speed > DRIVE_SPEED_LIMIT) lean -= KV_LIMIT * (speed - DRIVE_SPEED_LIMIT);
  lean = clampf(lean, -MAX_LEAN_DEG, MAX_LEAN_DEG);
  return -DRIVE_SIGN * lean;                         // same sign convention as the kick
}

// Returns the setpoint offset (deg) to add to SETPOINT_DEG. Exactly 0 when idle.
// Uses the same "armed" and "line lost" counters as the steering (call after Steer_Update).
static float Drive_Update(void)
{
#if DRIVE_ENABLE
  float lean_target = 0.0f;
  uint8_t armed    = (steer_arm_ticks >= STEER_ARM_TICKS);
  uint8_t on_line  = (steer_lost_ticks <= DRIVE_LOST_TICKS);

  if (armed && on_line) {
    if (drive_mode != 1 && drive_mode != 3 &&             // just started following...
        fabsf(drive_v_est) < KICK_BELOW_SPEED) {          // ...from (nearly) standing still
      drive_mode = 3;
      drive_kick_ticks = KICK_TICKS;
    }
    drive_brake_ticks = 0;
    drive_still_ticks = 0;

    if (drive_mode == 3 && drive_kick_ticks > 0U) {       // START KICK: fixed lean, ignore speed estimate
      drive_kick_ticks--;
      lean_target = -DRIVE_SIGN * KICK_LEAN_DEG;
      if (drive_kick_ticks == 0U) drive_mode = 1;         // then ease down to the follow lean
    } else {
      drive_mode = 1;                                     // following: fixed lean
      lean_target = Drive_FollowLean();
    }
  } else if (armed && drive_brake_ticks < BRAKE_MAX_TICKS) {
    drive_mode = 2;                                       // line lost: brake until it has stopped
    drive_brake_ticks++;
    if (fabsf(drive_v_est) < STOP_SPEED) { if (drive_still_ticks < 0xFFFFU) drive_still_ticks++; }
    else drive_still_ticks = 0;
    if (drive_brake_ticks >= BRAKE_MIN_TICKS && drive_still_ticks >= STOP_HOLD_TICKS) {
      drive_brake_ticks = BRAKE_MAX_TICKS;                // stopped: hand back to plain balancing
    }
    lean_target = Drive_BrakeLean();
  } else {
    drive_mode = 0;                                       // idle: plain balancing
  }

  HAL_GPIO_WritePin(GPIOE, DRIVE_LED_PIN,
                    (drive_mode == 1 || drive_mode == 3) ? GPIO_PIN_SET : GPIO_PIN_RESET);

  float step = LEAN_RATE_DPS * DT;
  drive_lean += clampf(lean_target - drive_lean, -step, step);
  return drive_lean;
#else
  return 0.0f;
#endif
}

static void Drive_FeedOutput(float control)
{
  drive_v_est += (control - drive_v_est) * (DT / SPEED_TAU_S);
}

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
  float turn = 0.0f;
  float lean = 0.0f;

  if (fabsf(imu.angle) > FALL_ANGLE_DEG) {               // fallen over: motors off
    PID_Reset(&pid);
    Steer_Reset();                                        // NEW: wait again before steering
    Drive_Reset();                                        // NEW: and before driving
    control = 0.0f;
  } else {
    turn = Steer_Update();                                // NEW: 0 when no line
    lean = Drive_Update();                                // NEW: 0 when idle
    control = PID_Update(&pid, SETPOINT_DEG + lean, imu.angle, imu.gyro, DT);
    Drive_FeedOutput(control);                            // NEW: speed estimate

    // plotting only: the same three terms PID_Update just added up (before its clamp)
    shared_extra.p = KP * ((SETPOINT_DEG + lean) - imu.angle);
    shared_extra.i = KI * pid.integral;
    shared_extra.d = -KD * imu.gyro;
  }
  if (fabsf(imu.angle) > FALL_ANGLE_DEG) {
    shared_extra.p = shared_extra.i = shared_extra.d = 0.0f;
  }
  Motors_Drive(control, turn);                            // NEW: + turn (0 = exactly as before)

  shared_angle  = imu.angle;
  shared_gyro   = imu.gyro;
  shared_acc    = imu.acc;
  shared_output = control;
  shared_turn   = turn;
  shared_lean   = lean;
  shared_speed  = drive_v_est;
  shared_mode   = drive_mode;
  shared_extra.ax = last_ax;
  shared_extra.az = last_az;

#if ENABLE_LOGGING
  if (++counter >= log_divider) {
    counter = 0;
    display_flag = 1;
  }
#endif

  Line_StartScan();     // NEW (only change in this loop): sensor scan runs in ADC interrupts after this ISR

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_RESET);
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
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  PID_Init(&pid, KP, KI, KD, -(float)PWM_MAX, (float)PWM_MAX, I_LIMIT);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  Motors_Drive(0.0f, 0.0f);

  Line_Init();                           // NEW: ADC1 6-sensor scan + interrupt

  Gyro_Init();
  Acc_Init();
  HAL_Delay(100);

  // Hold the robot upright and still, sensor bar over WHITE:
  uint8_t line_ok = Line_CalibrateWhite();   // NEW: ~0.2 s
  IMU_OffsetCalibrate();                 // hold the robot upright and still (~3 s)
#if ENABLE_LOGGING
  Print_LineCal(line_ok);
  Print_Help();
#else
  (void)line_ok;
#endif

  tilt_angle = Acc_GetAngle();           // start the filter at the real angle (~0)
  PID_Reset(&pid);
  Steer_Reset();
  Drive_Reset();

  HAL_TIM_Base_Start_IT(&htim6);         // start the 100 Hz loop last
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if ENABLE_LOGGING
    /* ---- one-key commands from the serial terminal (polled, no interrupt needed) ---- */
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE)) __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF);
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
      char c = (char)(huart1.Instance->RDR & 0xFFU);
      if (c == 'c' || c == 'C') {
        log_divider = PLOT_DIVIDER; log_mode = LOG_CSV;
        Print_Str(CSV_HEADER);
      } else if (c == 't' || c == 'T') {
        log_divider = UART_DIVIDER; log_mode = LOG_TEXT;
      } else if (c == 'q' || c == 'Q') {
        log_mode = LOG_QUIET;
      } else if (c == 'w' || c == 'W') {
        Print_LineCal(1U);
      } else if (c == 'h' || c == 'H' || c == '?') {
        Print_Help();
      }
    }

    if (display_flag) {
      display_flag = 0;

      float s_acc, s_gyro, s_angle, s_out, s_pos, s_turn, s_lean, s_speed;
      uint8_t s_found, s_black, s_mode;
      int16_t s_rel[LINE_NUM];
      plot_extra_t s_x;
      __disable_irq();
      s_acc   = shared_acc;
      s_gyro  = shared_gyro;
      s_angle = shared_angle;
      s_out   = shared_output;
      s_found = line_found;
      s_black = line_black;
      s_pos   = line_pos;
      s_turn  = shared_turn;
      s_lean  = shared_lean;
      s_speed = shared_speed;
      s_mode  = shared_mode;
      for (uint8_t i = 0; i < LINE_NUM; i++) s_rel[i] = line_rel[i];
      s_x.p = shared_extra.p;  s_x.i = shared_extra.i;  s_x.d = shared_extra.d;
      s_x.pwm_r = shared_extra.pwm_r;  s_x.pwm_l = shared_extra.pwm_l;
      s_x.ax = shared_extra.ax;  s_x.az = shared_extra.az;
      __enable_irq();

      if (log_mode == LOG_TEXT) {
        Print_Data(s_acc, s_gyro, s_angle, s_out, s_found, s_black, s_pos, s_rel, s_turn,
                   s_lean, s_speed, s_mode);
      } else if (log_mode == LOG_CSV) {
        Print_CSV(s_angle, s_gyro, s_acc, s_out, s_turn, s_lean, s_speed, s_pos,
                  s_found, s_mode, s_rel, &s_x);
      }
    }
#endif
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
                              |RCC_PERIPHCLK_I2C1|RCC_PERIPHCLK_ADC12;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12PLLCLK_DIV1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hi2c1.Init.Timing = 0x2000090E;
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  htim6.Init.Prescaler = 4799;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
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
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|GPIO_PIN_7|LD4_Pin|LD3_Pin
                          |LD5_Pin|LD7_Pin|LD9_Pin|LD10_Pin
                          |LD8_Pin|LD6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pins : DRDY_Pin MEMS_INT3_Pin MEMS_INT4_Pin MEMS_INT1_Pin
                           MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = DRDY_Pin|MEMS_INT3_Pin|MEMS_INT4_Pin|MEMS_INT1_Pin
                          |MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin PE7 LD4_Pin LD3_Pin
                           LD5_Pin LD7_Pin LD9_Pin LD10_Pin
                           LD8_Pin LD6_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|GPIO_PIN_7|LD4_Pin|LD3_Pin
                          |LD5_Pin|LD7_Pin|LD9_Pin|LD10_Pin
                          |LD8_Pin|LD6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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