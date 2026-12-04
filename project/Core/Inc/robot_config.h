/**
  ******************************************************************************
  * @file    robot_config.h
  * @brief   All tuning values and constants of the robot in one place.
  *          (Moved unchanged from main.c.)
  ******************************************************************************
  */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "main.h"     /* HAL types, ADC constants, LED pin names */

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

#endif /* ROBOT_CONFIG_H */
