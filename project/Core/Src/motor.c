/**
  ******************************************************************************
  * @file    motor.c
  * @brief   Motor driver (moved unchanged from main.c).
  ******************************************************************************
  */
#include "motor.h"
#include "robot_config.h"
#include "utils.h"
#include <math.h>

extern TIM_HandleTypeDef htim3;   /* created by CubeMX in main.c */

/* ---- module state (plotting only) ---- */
static volatile int16_t last_pwm_r = 0, last_pwm_l = 0;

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

void Motor_Init(void)
{
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  Motors_Drive(0.0f, 0.0f);
}

void Motors_Drive(float u, float turn)
{
  uint8_t  dir_r, dir_l;
  uint16_t duty_r, duty_l;

  float headroom = (float)PWM_MAX - fabsf(u);
  if (headroom < 0.0f) headroom = 0.0f;
  turn = clampf(turn, -headroom, headroom);

  Wheel_Command(u - turn, &dir_r, &duty_r);    // right wheel slower -> turn right
  Wheel_Command(u + turn, &dir_l, &duty_l);    // left wheel faster

  last_pwm_r = (dir_r == FORWARD) ? (int16_t)duty_r : (dir_r == BACKWARD) ? -(int16_t)duty_r : 0;  // plotting only
  last_pwm_l = (dir_l == FORWARD) ? (int16_t)duty_l : (dir_l == BACKWARD) ? -(int16_t)duty_l : 0;
  setRightMotor(RIGHT_INVERT ? flip_dir(dir_r) : dir_r, duty_r);
  setLeftMotor (LEFT_INVERT  ? flip_dir(dir_l) : dir_l, duty_l);
}

void Motor_GetLastPwm(int16_t *pwm_r, int16_t *pwm_l)
{
  *pwm_r = last_pwm_r;
  *pwm_l = last_pwm_l;
}
