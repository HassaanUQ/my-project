/**
  ******************************************************************************
  * @file    imu.h
  * @brief   Angle estimation: L3GD20 gyro (SPI1) + LSM303DLHC accel (I2C1),
  *          offset calibration and complementary filter.
  ******************************************************************************
  */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>

typedef struct {
  float angle;      // filtered tilt (deg)
  float gyro;       // gyro rate (dps)
  float acc;        // accel angle (deg)
} imu_output;

void       IMU_Init(void);             // configure gyro and accelerometer registers
void       IMU_OffsetCalibrate(void);  // hold the robot upright and still (~3 s)
void       IMU_ResetFilter(void);      // start the filter at the current accel angle
imu_output IMU_UpdateAngle(void);      // read both sensors, run the filter (call at 100 Hz)

uint32_t   IMU_GetBusErrors(void);     // failed SPI/I2C reads so far
void       IMU_GetRawAccel(int16_t *ax, int16_t *az);   // last raw X/Z (plotting)

#endif /* IMU_H */
