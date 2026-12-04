/**
  ******************************************************************************
  * @file    line_follow.c
  * @brief   Steering + forward drive (moved unchanged from main.c).
  ******************************************************************************
  */
#include "line_follow.h"
#include "line_sensor.h"
#include "robot_config.h"
#include "utils.h"
#include <math.h>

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

/* ======================= Steering (runs inside the TIM6 loop) ======================= */
void Steer_Reset(void)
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
float Steer_Update(void)
{
  uint8_t found = Line_IsFound();
  float   pos   = Line_GetPos();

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
void Drive_Reset(void)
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
float Drive_Update(void)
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

void Drive_FeedOutput(float control)
{
  drive_v_est += (control - drive_v_est) * (DT / SPEED_TAU_S);
}

float   Drive_GetSpeed(void) { return drive_v_est; }
uint8_t Drive_GetMode(void)  { return drive_mode; }
