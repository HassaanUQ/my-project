/**
  ******************************************************************************
  * @file    control.c
  * @brief   Main control logic (moved unchanged from main.c).
  ******************************************************************************
  */
#include "control.h"
#include "robot_config.h"
#include "imu.h"
#include "pid.h"
#include "motor.h"
#include "line_sensor.h"
#include "line_follow.h"
#include "telemetry.h"
#include <math.h>

extern TIM_HandleTypeDef htim6;   /* created by CubeMX in main.c */

/* ---- module state ---- */
static PID_Controller pid;

/* written in the TIM6 interrupt, read by Control_GetSnapshot() */
static volatile float   shared_angle  = 0;
static volatile float   shared_acc    = 0;
static volatile float   shared_gyro   = 0;
static volatile float   shared_output = 0;
static volatile float   shared_turn   = 0;
static volatile float   shared_lean   = 0;
static volatile float   shared_speed  = 0;
static volatile uint8_t shared_mode   = 0;
static volatile float   shared_p = 0, shared_i = 0, shared_d = 0;   // PID terms (plotting only)
static volatile int16_t shared_pwm_r = 0, shared_pwm_l = 0;
static volatile int16_t shared_ax = 0, shared_az = 0;

void Control_Init(void)
{
  PID_Init(&pid, KP, KI, KD, -(float)PWM_MAX, (float)PWM_MAX, I_LIMIT);

  Motor_Init();                          // PWM started, motors stopped

  Line_Init();                           // ADC1 6-sensor scan + interrupt

  IMU_Init();
  HAL_Delay(100);

  // Hold the robot upright and still, sensor bar over WHITE:
  Line_CalibrateWhite();                 // ~0.2 s
  IMU_OffsetCalibrate();                 // hold the robot upright and still (~3 s)
  Telemetry_PrintStartup();              // white calibration + command help

  IMU_ResetFilter();                     // start the filter at the real angle (~0)
  PID_Reset(&pid);
  Steer_Reset();
  Drive_Reset();

  HAL_TIM_Base_Start_IT(&htim6);         // start the 100 Hz loop last
}

/* ======================= 100 Hz control loop (TIM6) ======================= */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6) return;

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_SET);       // scope: high = ISR running

  imu_output imu = IMU_UpdateAngle();
  float control;
  float turn = 0.0f;
  float lean = 0.0f;

  if (fabsf(imu.angle) > FALL_ANGLE_DEG) {               // fallen over: motors off
    PID_Reset(&pid);
    Steer_Reset();                                        // wait again before steering
    Drive_Reset();                                        // and before driving
    control = 0.0f;
  } else {
    turn = Steer_Update();                                // 0 when no line
    lean = Drive_Update();                                // 0 when idle
    control = PID_Update(&pid, SETPOINT_DEG + lean, imu.angle, imu.gyro, DT);
    Drive_FeedOutput(control);                            // speed estimate

    // plotting only: the same three terms PID_Update just added up (before its clamp)
    shared_p = KP * ((SETPOINT_DEG + lean) - imu.angle);
    shared_i = KI * pid.integral;
    shared_d = -KD * imu.gyro;
  }
  if (fabsf(imu.angle) > FALL_ANGLE_DEG) {
    shared_p = shared_i = shared_d = 0.0f;
  }
  Motors_Drive(control, turn);                            // + turn (0 = plain balancing)

  shared_angle  = imu.angle;
  shared_gyro   = imu.gyro;
  shared_acc    = imu.acc;
  shared_output = control;
  shared_turn   = turn;
  shared_lean   = lean;
  shared_speed  = Drive_GetSpeed();
  shared_mode   = Drive_GetMode();
  {
    int16_t ax, az, pr, pl;
    IMU_GetRawAccel(&ax, &az);
    Motor_GetLastPwm(&pr, &pl);
    shared_ax = ax;  shared_az = az;
    shared_pwm_r = pr;  shared_pwm_l = pl;
  }

  Telemetry_OnControlTick();             // sets the print flag every 5th / 2nd tick

  Line_StartScan();     // sensor scan runs in ADC interrupts after this ISR

  HAL_GPIO_WritePin(GPIOE, LD3_Pin, GPIO_PIN_RESET);
}

void Control_GetSnapshot(control_snapshot_t *s)
{
  __disable_irq();
  s->acc   = shared_acc;
  s->gyro  = shared_gyro;
  s->angle = shared_angle;
  s->out   = shared_output;
  s->found = Line_IsFound();
  s->black = Line_GetBlack();
  s->pos   = Line_GetPos();
  s->turn  = shared_turn;
  s->lean  = shared_lean;
  s->speed = shared_speed;
  s->mode  = shared_mode;
  Line_GetRel(s->rel);
  s->p = shared_p;  s->i = shared_i;  s->d = shared_d;
  s->pwm_r = shared_pwm_r;  s->pwm_l = shared_pwm_l;
  s->ax = shared_ax;  s->az = shared_az;
  __enable_irq();
}
