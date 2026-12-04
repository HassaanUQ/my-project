/**
  ******************************************************************************
  * @file    motor.h
  * @brief   Motor driver: two DC motors, TIM3 PWM (CH1 right, CH2 left) and
  *          direction pins (right PB0/PB1, left PB2/PE7).
  ******************************************************************************
  */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

void Motor_Init(void);                    // start both PWM channels, motors stopped

/* u    = balance command (-PWM_MAX..PWM_MAX)
   turn = steering: + turns toward the RIGHT motor side (D1), - toward the LEFT (D8)
   With turn = 0 both wheels get the same command. Balance has priority. */
void Motors_Drive(float u, float turn);

void Motor_GetLastPwm(int16_t *pwm_r, int16_t *pwm_l);   // signed duty last sent (plotting)

#endif /* MOTOR_H */
