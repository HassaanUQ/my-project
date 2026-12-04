/**
  ******************************************************************************
  * @file    telemetry.h
  * @brief   Communication over USART1 (ST-Link virtual COM port, 115200):
  *          readable text logs (20 Hz), CSV for plot_serial.py (50 Hz) and
  *          one-key commands: t text, c CSV, q quiet, w white cal, h help.
  ******************************************************************************
  */
#ifndef TELEMETRY_H
#define TELEMETRY_H

void Telemetry_PrintStartup(void);   // white calibration result + command help
void Telemetry_OnControlTick(void);  // call once per control loop (sets the print flag)
void Telemetry_Process(void);        // call from the main loop: keys + printing

#endif /* TELEMETRY_H */
