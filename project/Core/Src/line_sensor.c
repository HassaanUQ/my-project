/**
  ******************************************************************************
  * @file    line_sensor.c
  * @brief   IR line sensor bar, ADC1 interrupt driven (moved unchanged from main.c).
  ******************************************************************************
  */
#include "line_sensor.h"

extern ADC_HandleTypeDef hadc1;   /* created by CubeMX in main.c */

/* ---- module state ---- */
/* Scan order = rank order. Physical position on the bar: D1 = 1 ... D8 = 8.
   D1..D3 are on the RIGHT motor side, D5..D8 on the LEFT motor side. */
static const uint32_t line_channel[LINE_NUM] = {
  ADC_CHANNEL_6,   /* D1 -> PC0 */
  ADC_CHANNEL_7,   /* D2 -> PC1 */
  ADC_CHANNEL_8,   /* D3 -> PC2 */
  ADC_CHANNEL_5,   /* D5 -> ADC1 channel 5 */
  ADC_CHANNEL_1,   /* D6 -> PA0 */
  ADC_CHANNEL_3    /* D8 -> PA2 */
};
static const uint8_t  line_dnum[LINE_NUM] = { 1, 2, 3, 5, 6, 8 };   /* sensor number Dx */
static const uint32_t line_rank[LINE_NUM] = {
  ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3,
  ADC_REGULAR_RANK_4, ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6
};

static volatile uint16_t line_buf[LINE_NUM];     // filled one conversion per interrupt
static volatile uint8_t  line_idx       = 0;
static volatile uint8_t  line_busy      = 0;     // a scan is running
static uint8_t           line_stuck     = 0;
static volatile uint16_t line_raw[LINE_NUM];     // last complete scan
static volatile int16_t  line_rel[LINE_NUM];     // raw - white level
static uint16_t          line_white[LINE_NUM];   // from start-up calibration
static volatile uint8_t  line_cal_done  = 0;
static uint8_t           line_cal_ok    = 0;
static volatile uint32_t line_scans     = 0;     // complete scans so far
static volatile uint32_t line_scan_err  = 0;     // scans dropped (missed conversion)

/* Result of the latest scan (written in the ADC interrupt) */
static volatile uint8_t  line_black     = 0;     // bit i = sensor line_dnum[i] sees black
static volatile uint8_t  line_found     = 0;     // 1 = a line is under the bar
static volatile float    line_pos       = 0.0f;  // + = toward D1 (right motor), - = toward D8 (left motor)
static uint8_t           line_last_black = 0;    // sensors that saw the line last time it was seen
static uint16_t          line_gap_scans  = 0;    // scans spent in a filled-in gap

// Switch a pin to analog only if no other peripheral already uses it
static void Line_PinAnalog(GPIO_TypeDef *port, uint16_t pin, uint8_t num)
{
  uint32_t mode = (port->MODER >> (2U * num)) & 0x3U;   // 0 = input, 3 = analog
  if (mode == 0x0U || mode == 0x3U) {
    GPIO_InitTypeDef g = {0};
    g.Pin  = pin;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(port, &g);
  }
}

void Line_Init(void)
{
  ADC_ChannelConfTypeDef s = {0};

  /* sensor pins -> analog */
  Line_PinAnalog(GPIOC, GPIO_PIN_0, 0);   // D1
  Line_PinAnalog(GPIOC, GPIO_PIN_1, 1);   // D2
  Line_PinAnalog(GPIOC, GPIO_PIN_2, 2);   // D3
  Line_PinAnalog(GPIOF, GPIO_PIN_4, 4);   // D5 (ADC1 channel 5 pin)
  Line_PinAnalog(GPIOA, GPIO_PIN_4, 4);   // D5 (as in your sensor test)
  Line_PinAnalog(GPIOA, GPIO_PIN_0, 0);   // D6
  Line_PinAnalog(GPIOA, GPIO_PIN_2, 2);   // D8

  /* ADC1: one software-started scan of 6 channels, interrupt after every conversion.
     Done here, not in MX_ADC1_Init, so regenerating with CubeMX can't undo it. */
  hadc1.Init.ScanConvMode          = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.NbrOfConversion       = LINE_NUM;
  hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  s.SingleDiff   = ADC_SINGLE_ENDED;
  s.SamplingTime = LINE_SAMPLETIME;
  s.OffsetNumber = ADC_OFFSET_NONE;
  s.Offset       = 0;
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    s.Channel = line_channel[i];
    s.Rank    = line_rank[i];
    if (HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
  HAL_Delay(1);

  /* ADC interrupt at the lowest priority */
  HAL_NVIC_SetPriority(ADC1_2_IRQn, LINE_ADC_IRQ_PRIO, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

// Start one scan of all 6 sensors. Called at the end of the TIM6 balance loop.
void Line_StartScan(void)
{
  if (line_busy) {
    if (++line_stuck < 5U) return;               // last scan still running
    HAL_ADC_Stop_IT(&hadc1);                     // recovery - should never be needed
    line_scan_err++;
  }
  line_stuck = 0;
  line_idx   = 0;
  line_busy  = 1;
  if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
    line_busy = 0;
    line_scan_err++;
  }
}

// Work out which sensors see black and where the line is. Runs in the ADC interrupt.
static void Line_Process(void)
{
  uint8_t black = 0, count = 0;
  float   sum   = 0.0f;
  uint8_t prev  = line_black;

  for (uint8_t i = 0; i < LINE_NUM; i++) {
    int32_t rel = (int32_t)line_raw[i] - (int32_t)line_white[i];
    line_rel[i] = (int16_t)rel;

    uint8_t was_black = (prev >> i) & 1U;
    uint8_t is_black  = was_black ? (rel > LINE_BLACK_OFF) : (rel > LINE_BLACK_ON);
    if (is_black) {
      black |= (uint8_t)(1U << i);
      count++;
      sum += (float)line_dnum[i];
    }
  }

  line_black = black;
  if (count >= 1U && count <= LINE_MAX_BLACK) {
    line_pos        = LINE_CENTRE - sum / (float)count;   // D3 = +1, D5 = -1, D1 = +3, D8 = -4
    line_found      = 1;
    line_last_black = black;
    line_gap_scans  = 0;
    HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_SET);
    return;
  }

#if LINE_GAP_FILL
  /* No sensor sees the line, but the dead sensors D4 and D7 leave holes in the bar.
     If the line was last seen ONLY next to a hole, it has moved into that hole:
       last seen at D3 and/or D5 -> it is under D4
       last seen at D6 and/or D8 -> it is under D7 (or just past D8: same steering direction)
     Bit i follows line_dnum[]: D1=bit0 D2=bit1 D3=bit2 D5=bit3 D6=bit4 D8=bit5. */
  if (count == 0U && line_last_black != 0U && line_gap_scans < LINE_GAP_SCANS) {
    const uint8_t next_to_d4 = (1U << 2) | (1U << 3);   // D3, D5
    const uint8_t next_to_d7 = (1U << 4) | (1U << 5);   // D6, D8
    float gap_pos = 0.0f;
    uint8_t in_gap = 0;
    if ((line_last_black & (uint8_t)~next_to_d4) == 0U) { gap_pos = LINE_CENTRE - 4.0f; in_gap = 1; }
    else if ((line_last_black & (uint8_t)~next_to_d7) == 0U) { gap_pos = LINE_CENTRE - 7.0f; in_gap = 1; }
    if (in_gap) {
      line_gap_scans++;
      line_pos   = gap_pos;
      line_found = 1;
      HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_SET);
      return;
    }
  }
#endif

  line_found      = 0;
  line_last_black = 0;
  HAL_GPIO_WritePin(GPIOE, LINE_LED_PINS, GPIO_PIN_RESET);
}

// ADC interrupt: called once per conversion. The last one of the scan also has EOS set.
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;

  uint16_t v = (uint16_t)HAL_ADC_GetValue(hadc);
  if (line_idx < LINE_NUM) line_buf[line_idx] = v;
  line_idx++;

  if (__HAL_ADC_GET_FLAG(hadc, ADC_FLAG_EOS)) {
    if (line_idx == LINE_NUM) {                  // complete scan, in order
      for (uint8_t i = 0; i < LINE_NUM; i++) line_raw[i] = line_buf[i];
      if (line_cal_done) Line_Process();
      line_scans++;
    } else {
      line_scan_err++;                           // a conversion was missed: drop this scan
    }
    line_idx  = 0;
    line_busy = 0;
  }
}

// Average LINE_CAL_SCANS scans with the sensor bar over WHITE. Returns 0 if the ADC
// interrupt never fired (then the ADC1 interrupt is not enabled in CubeMX).
uint8_t Line_CalibrateWhite(void)
{
  uint32_t sum[LINE_NUM] = {0};
  uint32_t n = 0;

  for (int k = 0; k < LINE_CAL_SCANS; k++) {
    uint32_t s0 = line_scans;
    uint32_t t0 = HAL_GetTick();
    Line_StartScan();
    while ((line_scans == s0) && ((HAL_GetTick() - t0) < 5U)) { }
    if (line_scans != s0) {
      for (uint8_t i = 0; i < LINE_NUM; i++) sum[i] += line_raw[i];
      n++;
    }
    HAL_Delay(2);
  }
  for (uint8_t i = 0; i < LINE_NUM; i++) {
    line_white[i] = (n > 0U) ? (uint16_t)((sum[i] + n / 2U) / n) : 0U;
  }
  line_cal_done = 1;
  line_cal_ok   = (n > 0U) ? 1U : 0U;
  return line_cal_ok;
}

/* ======================= Getters ======================= */
uint8_t  Line_CalibrationOk(void) { return line_cal_ok; }
uint8_t  Line_IsFound(void)       { return line_found; }
float    Line_GetPos(void)        { return line_pos; }
uint8_t  Line_GetBlack(void)      { return line_black; }
uint8_t  Line_SensorNumber(uint8_t i) { return line_dnum[i]; }
uint32_t Line_GetScans(void)      { return line_scans; }
uint32_t Line_GetScanErrors(void) { return line_scan_err; }

void Line_GetRel(int16_t rel[LINE_NUM])
{
  for (uint8_t i = 0; i < LINE_NUM; i++) rel[i] = line_rel[i];
}

void Line_GetWhite(uint16_t white[LINE_NUM])
{
  for (uint8_t i = 0; i < LINE_NUM; i++) white[i] = line_white[i];
}
