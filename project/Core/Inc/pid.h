/**
  ******************************************************************************
  * @file    pid.h
  * @brief   Generic PID controller (D term taken from a measured rate).
  ******************************************************************************
  */
#ifndef PID_H
#define PID_H

typedef struct {
  float kp, ki, kd;
  float integral;
  float prev_error;
  float out_min, out_max;
  float i_min, i_max;
} PID_Controller;

void  PID_Init(PID_Controller *p, float kp, float ki, float kd,
               float out_min, float out_max, float i_lim);
void  PID_Reset(PID_Controller *p);

/* error = setpoint - measurement; D acts on rate_dps (error rate = -rate) */
float PID_Update(PID_Controller *p, float setpoint, float measurement,
                 float rate_dps, float dt);

#endif /* PID_H */
