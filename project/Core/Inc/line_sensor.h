/**
  ******************************************************************************
  * @file    line_sensor.h
  * @brief   IR line sensor bar on ADC1 (D1 D2 D3 D5 D6 D8), read by interrupt.
  *          One scan of all 6 sensors is started every 10 ms by the control
  *          loop; each conversion raises the ADC interrupt (lowest priority).
  ******************************************************************************
  */
#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdint.h>
#include "robot_config.h"   /* LINE_NUM */

void     Line_Init(void);              // sensor pins analog, ADC1 scan + interrupt
void     Line_StartScan(void);         // start one scan (end of the control loop)
uint8_t  Line_CalibrateWhite(void);    // bar over WHITE; returns 0 if the ADC IRQ never fired
uint8_t  Line_CalibrationOk(void);     // result of the last Line_CalibrateWhite()

/* Results of the latest scan */
uint8_t  Line_IsFound(void);           // 1 = a line is under the bar
float    Line_GetPos(void);            // + toward D1 (right motor), - toward D8 (left motor)
uint8_t  Line_GetBlack(void);          // bit i = sensor Line_SensorNumber(i) sees black
void     Line_GetRel(int16_t rel[LINE_NUM]);     // readings minus white level
void     Line_GetWhite(uint16_t white[LINE_NUM]);
uint8_t  Line_SensorNumber(uint8_t i); // i = 0..5 -> 1, 2, 3, 5, 6, 8
uint32_t Line_GetScans(void);
uint32_t Line_GetScanErrors(void);

#endif /* LINE_SENSOR_H */
