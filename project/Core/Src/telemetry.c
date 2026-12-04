/**
  ******************************************************************************
  * @file    telemetry.c
  * @brief   UART logs, CSV for the live plotter and one-key commands
  *          (moved unchanged from main.c).
  ******************************************************************************
  */
#include "telemetry.h"
#include "robot_config.h"
#include "control.h"
#include "imu.h"
#include "line_sensor.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;   /* created by CubeMX in main.c */

#if ENABLE_LOGGING

/* ---- module state ---- */
static char             msg[200];
static volatile uint8_t display_flag = 0;
static volatile uint8_t log_mode     = LOG_START_MODE;
static volatile uint8_t log_divider  = UART_DIVIDER;

// float -> "-12.34" without needing printf-float support
static void fmt2(char *dst, size_t n, float v)
{
  int32_t s = (int32_t)(v * 100.0f + (v >= 0.0f ? 0.5f : -0.5f));
  const char *sign = (s < 0) ? "-" : "";
  if (s < 0) s = -s;
  snprintf(dst, n, "%s%ld.%02ld", sign, (long)(s / 100), (long)(s % 100));
}

static void UART_Send(int len)
{
  if (len <= 0) return;
  if (len >= (int)sizeof(msg)) len = (int)sizeof(msg) - 1;
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 50);
}

// Sensor pattern D1..D8: '#' black, '.' white, '-' not used (D4, D7)
static void Line_Pattern(char *p, uint8_t black)
{
  for (uint8_t d = 0; d < 8U; d++) p[d] = '-';
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    p[Line_SensorNumber(i) - 1U] = ((black >> i) & 1U) ? '#' : '.';
  }
  p[8] = '\0';
}

static void Print_Data(float acc_a, float gyro_r, float angle, float out,
                       uint8_t found, uint8_t black, float pos, const int16_t *rel,
                       float turn, float lean, float speed, uint8_t mode)
{
  char aa[16], gg[16], an[16], ps[16], ln[16], pat[9];
  static const char mode_ch[4] = { 'I', 'F', 'B', 'K' };   // Idle, Following, Braking, Kick
  fmt2(aa, sizeof(aa), acc_a);
  fmt2(gg, sizeof(gg), gyro_r);
  fmt2(an, sizeof(an), angle);
  fmt2(ps, sizeof(ps), pos);
  fmt2(ln, sizeof(ln), lean);
  Line_Pattern(pat, black);

  int len = snprintf(msg, sizeof(msg),
                     "ACC:%s GYRO:%s ANGLE:%s OUT:%d ERR:%lu | LINE:%u [%s] POS:%s TURN:%d | M:%c LEAN:%s SPD:%d\r\n",
                     aa, gg, an, (int)out, (unsigned long)IMU_GetBusErrors(),
                     (unsigned)found, pat, found ? ps : "--", (int)turn,
                     mode_ch[mode < 4U ? mode : 0U], ln, (int)speed);
  UART_Send(len);

#if LINE_PRINT_SENSORS
  len = snprintf(msg, sizeof(msg),
                 "   D1:%4d D2:%4d D3:%4d D5:%4d D6:%4d D8:%4d  scans:%lu dropped:%lu\r\n",
                 rel[0], rel[1], rel[2], rel[3], rel[4], rel[5],
                 (unsigned long)Line_GetScans(), (unsigned long)Line_GetScanErrors());
  UART_Send(len);
#else
  (void)rel;
#endif
}

/* ---- CSV for the live plotter (plot_serial.py). Column order must match the plotter. ---- */
#define CSV_HEADER "#,t_ms,angle,gyro,acc,out,turn,lean,spd,pos,found,mode,D1,D2,D3,D5,D6,D8,bus_err,scan_drop,p,i,d,pwm_r,pwm_l,ax,az\r\n"

static void Print_CSV(float angle, float gyro_r, float acc_a, float out, float turn,
                      float lean, float speed, float pos, uint8_t found, uint8_t mode,
                      const int16_t *rel, const control_snapshot_t *x)
{
  char an[16], gg[16], aa[16], ln[16], ps[16], pp[16], ii[16], dd[16];
  fmt2(an, sizeof(an), angle);
  fmt2(gg, sizeof(gg), gyro_r);
  fmt2(aa, sizeof(aa), acc_a);
  fmt2(ln, sizeof(ln), lean);
  fmt2(ps, sizeof(ps), found ? pos : 0.0f);
  fmt2(pp, sizeof(pp), x->p);
  fmt2(ii, sizeof(ii), x->i);
  fmt2(dd, sizeof(dd), x->d);
  int len = snprintf(msg, sizeof(msg),
                     "$,%lu,%s,%s,%s,%d,%d,%s,%d,%s,%u,%u,%d,%d,%d,%d,%d,%d,%lu,%lu,%s,%s,%s,%d,%d,%d,%d\r\n",
                     (unsigned long)HAL_GetTick(), an, gg, aa, (int)out, (int)turn, ln, (int)speed,
                     ps, (unsigned)found, (unsigned)mode,
                     rel[0], rel[1], rel[2], rel[3], rel[4], rel[5],
                     (unsigned long)IMU_GetBusErrors(), (unsigned long)Line_GetScanErrors(),
                     pp, ii, dd, x->pwm_r, x->pwm_l, x->ax, x->az);
  UART_Send(len);
}

static void Print_Str(const char *s)
{
  int len = snprintf(msg, sizeof(msg), "%s", s);
  UART_Send(len);
}

static void Print_Help(void)
{
  Print_Str("\r\n=== Commands (type one key in the serial terminal) ===\r\n");
  Print_Str("  t = TEXT mode, 20 Hz readable lines (default)\r\n");
  Print_Str("  c = CSV mode, 50 Hz, for plot_serial.py / logging\r\n");
  Print_Str("  q = quiet (no output)\r\n");
  Print_Str("  w = show white calibration again\r\n");
  Print_Str("  h = this help\r\n");
  Print_Str("\r\n");
}

static void Print_LineCal(uint8_t ok)
{
  uint16_t line_white[LINE_NUM];
  Line_GetWhite(line_white);
  int len = snprintf(msg, sizeof(msg),
                     "\r\nWHITE CAL  D1:%u D2:%u D3:%u D5:%u D6:%u D8:%u\r\n",
                     line_white[0], line_white[1], line_white[2],
                     line_white[3], line_white[4], line_white[5]);
  UART_Send(len);
  if (!ok) {
    len = snprintf(msg, sizeof(msg),
                   "ERROR: ADC interrupt never fired - tick 'ADC1 and ADC2 interrupts' in CubeMX (ADC1 > NVIC)\r\n");
    UART_Send(len);
  }
}
/* ======================= Public functions ======================= */
void Telemetry_PrintStartup(void)
{
  Print_LineCal(Line_CalibrationOk());
  Print_Help();
}

// Called from the 100 Hz control loop: raise the print flag every log_divider ticks
void Telemetry_OnControlTick(void)
{
  static uint8_t counter = 0;
  if (++counter >= log_divider) {
    counter = 0;
    display_flag = 1;
  }
}

void Telemetry_Process(void)
{
  /* ---- one-key commands from the serial terminal (polled, no interrupt needed) ---- */
  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE)) __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF);
  if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
    char c = (char)(huart1.Instance->RDR & 0xFFU);
    if (c == 'c' || c == 'C') {
      log_divider = PLOT_DIVIDER; log_mode = LOG_CSV;
      Print_Str(CSV_HEADER);
    } else if (c == 't' || c == 'T') {
      log_divider = UART_DIVIDER; log_mode = LOG_TEXT;
    } else if (c == 'q' || c == 'Q') {
      log_mode = LOG_QUIET;
    } else if (c == 'w' || c == 'W') {
      Print_LineCal(1U);
    } else if (c == 'h' || c == 'H' || c == '?') {
      Print_Help();
    }
  }

  if (display_flag) {
    display_flag = 0;

    control_snapshot_t s;
    Control_GetSnapshot(&s);           // consistent copy, interrupts briefly off

    if (log_mode == LOG_TEXT) {
      Print_Data(s.acc, s.gyro, s.angle, s.out, s.found, s.black, s.pos, s.rel, s.turn,
                 s.lean, s.speed, s.mode);
    } else if (log_mode == LOG_CSV) {
      Print_CSV(s.angle, s.gyro, s.acc, s.out, s.turn, s.lean, s.speed, s.pos,
                s.found, s.mode, s.rel, &s);
    }
  }
}

#else  /* ENABLE_LOGGING == 0: no output at all */

void Telemetry_PrintStartup(void)  { }
void Telemetry_OnControlTick(void) { }
void Telemetry_Process(void)       { }

#endif
