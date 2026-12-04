/**
  ******************************************************************************
  * @file    line_follow.h
  * @brief   Line following: steering (turn term) and forward drive (lean
  *          setpoint added to the balance PID). Both run inside the 100 Hz loop.
  ******************************************************************************
  */
#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

/* Drive modes (Drive_GetMode) */
#define DRIVE_MODE_IDLE    0
#define DRIVE_MODE_FOLLOW  1
#define DRIVE_MODE_BRAKE   2
#define DRIVE_MODE_KICK    3

void    Steer_Reset(void);
float   Steer_Update(void);          // turn term; 0 when no line / not armed

void    Drive_Reset(void);
float   Drive_Update(void);          // setpoint offset (deg); 0 when idle. Call after Steer_Update
void    Drive_FeedOutput(float control);   // feed the balance output (speed estimate)

float   Drive_GetSpeed(void);        // speed estimate (averaged motor command)
uint8_t Drive_GetMode(void);

#endif /* LINE_FOLLOW_H */
