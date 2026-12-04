/**
  ******************************************************************************
  * @file    control.h
  * @brief   Main control logic: start-up sequence and the 100 Hz TIM6 loop
  *          (IMU -> steering/drive -> PID -> motors -> start sensor scan).
  ******************************************************************************
  */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "robot_config.h"   /* LINE_NUM */

/* One consistent copy of everything the telemetry prints */
typedef struct {
  float   acc, gyro, angle, out;     // IMU + balance output
  float   turn, lean, speed;         // line following
  uint8_t mode;                      // drive mode
  uint8_t found, black;              // line sensor result
  float   pos;
  int16_t rel[LINE_NUM];             // sensor readings minus white
  float   p, i, d;                   // PID terms
  int16_t pwm_r, pwm_l;              // duty sent to each wheel (signed)
  int16_t ax, az;                    // raw accelerometer
} control_snapshot_t;

/* Whole start-up: PID, motors, line sensors, IMU, calibration (hold the robot
   upright and still with the sensor bar over WHITE), then starts TIM6. */
void Control_Init(void);

/* Copy the latest values with interrupts briefly disabled */
void Control_GetSnapshot(control_snapshot_t *s);

#endif /* CONTROL_H */
