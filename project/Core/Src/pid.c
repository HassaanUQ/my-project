/**
  ******************************************************************************
  * @file    pid.c
  * @brief   Generic PID controller (moved unchanged from main.c).
  ******************************************************************************
  */
#include "pid.h"
#include "utils.h"

void PID_Init(PID_Controller *p, float kp, float ki, float kd,
              float out_min, float out_max, float i_lim)
{
  p->kp = kp; p->ki = ki; p->kd = kd;
  p->integral = 0.0f; p->prev_error = 0.0f;
  p->out_min = out_min; p->out_max = out_max;
  p->i_min = -i_lim;    p->i_max = i_lim;
}

void PID_Reset(PID_Controller *p)
{
  p->integral = 0.0f;
  p->prev_error = 0.0f;
}

// error = setpoint - measurement (same convention as the working robot)
float PID_Update(PID_Controller *p, float setpoint, float measurement,
                 float rate_dps, float dt)
{
  float error = setpoint - measurement;

  p->integral += error * dt;
  p->integral  = clampf(p->integral, p->i_min, p->i_max);

  // D on the gyro rate: error rate = -(angle rate)
  float out = p->kp * error + p->ki * p->integral - p->kd * rate_dps;
  return clampf(out, p->out_min, p->out_max);
}
