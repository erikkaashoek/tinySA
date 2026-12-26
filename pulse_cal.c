/*
 * PULSE CAL (__PULSE_CAL__, tinySA Ultra): the 30 MHz TCXO measured against pulses of an exactly known period on
 * the audio jack, as a frequency correction (FREQ CORR). Included from main.c.
 * Menu: CONFIG > EXPERT CONFIG > PULSE CAL (period keypad, measurement screen, APPLY). Console:
 *   freq_corr pulse {period} [seconds]       period e.g. 1 or 1m or 0.001, seconds 1..15 (10); prints, applies nothing
 *
 * The Si4468 puts its crystal clock / 30 = 1 MHz on GPIO1, the CTS line to PB9: TIM17_CH1 (PB9 AF1) timestamps its
 * edges, TIM3_CH2 (PA4 AF2) the pulses. Both timers count the 48 MHz system clock; their 16 bit captures are
 * extended to 32 bit with the DWT cycle counter. The TCXO cycles are counted in software from the edge times
 * (P = system clock ticks per TCXO cycle: measured over 64 cycles at the start, then refined) and each pulse is
 * placed between two edges to a fraction of a cycle (fixed point, 2^-24 cycle). Pulses on the grid of the period
 * form a segment; a straight line per segment through (pulse number, TCXO cycles), with one common slope, gives
 * the TCXO cycles per period. It can not run during a sweep: GPIO1 is the CTS line, the clock divider is that of
 * the CAL output.
 */

#define PC_Q          24                      // fixed point of the TCXO / 30 cycles: units of 2^-24 cycle

int64_t pulse_cal_c0;                         // TCXO / 30 cycles per pulse period (Q24), from the PULSE CAL keypad
char pulse_cal_text[12];                      // the result for the APPLY button
static int pulse_cal_ppb;                     // the result in whole ppb

// A period text (seconds, optional m, u or n suffix) as TCXO / 30 cycles per period in Q24, exact for a decimal
// period. 0 when it is not 10 us .. 100 s
int64_t pulse_cal_cycles(const char *s)
{
  uint64_t v = 0;
  int e = 6;                                  // 1 MHz: cycles = seconds * 10^6
  int frac = 0;
  for (; *s; s++) {
    if (*s >= '0' && *s <= '9') {
      if (v >= (1ULL << 35))
        return 0;
      v = v * 10 + (*s - '0');
      if (frac) e--;
    } else if (*s == '.')
      frac = 1;
    else
      break;
  }
  if (*s == 'm') e -= 3;
  else if (*s == 'u') e -= 6;
  else if (*s == 'n') e -= 9;
  v <<= PC_Q;
  for (; e > 0; e--) {
    if (v > (100000000ULL << PC_Q))
      return 0;
    v *= 10;
  }
  for (; e < 0; e++)
    v = (v + 5) / 10;
  if (v < (10ULL << PC_Q) || v > (100000000ULL << PC_Q))
    return 0;
  return v;
}

static inline int32_t pc_round(float x) { return (int32_t)(x < 0 ? x - 0.5f : x + 0.5f); }

static uint32_t pc_e_t;                       // DWT time of the last TCXO edge read
static int32_t  pc_e_n;                       // TCXO cycles from the first edge to the last edge read
static uint32_t pc_ref_t;                     // an edge 0.1 s back: P follows the drift of the system clock
static int32_t  pc_ref_n;
static float    pc_P;                         // system clock ticks per TCXO cycle
static bool     pc_unsure;                    // an edge step was not close to a whole number of cycles
static uint32_t pc_capture_time(volatile uint32_t *ccr, volatile uint32_t *cnt)   // capture in DWT time
{
  chSysLock();
  uint16_t cap = *ccr;
  uint32_t now = DWT->CYCCNT;
  uint16_t c = *cnt;
  chSysUnlock();
  return now - (uint16_t)(c - cap);
}

static void pc_read_edge(void)
{
  uint32_t t = pc_capture_time(&TIM17->CCR1, &TIM17->CNT);
  uint32_t d = t - pc_e_t;
  if (d == 0)
    return;
  const float c = d / pc_P;                   // a stall of the loop (screen, console) makes this large
  const int32_t k = pc_round(c);
  if (c - k > 0.25f || c - k < -0.25f)
    pc_unsure = true;
  pc_e_n += k;
  pc_e_t = t;
  if (pc_e_n - pc_ref_n >= 100000) {
    pc_P = (uint32_t)(pc_e_t - pc_ref_t) / (float)(pc_e_n - pc_ref_n);
    pc_ref_t = pc_e_t;
    pc_ref_n = pc_e_n;
  }
}

static void pc_line(int y, const char *fmt, float v1, float v2)
{
  char buf[32];
  plot_printf(buf, sizeof buf, fmt, v1, v2);
  ili9341_fill(OFFSETX + 10, y, area_width - 10, 13);
  ili9341_drawstring_7x13(buf, OFFSETX + 10, y);
}

// Measure for at least seconds and 10 pulses, or until a key or touch. Progress on the screen or the console.
// Returns NULL with pulse_cal_ppb set, else an error text
static const char *pulse_cal_measure(int64_t c0, int seconds, bool screen)
{
  const float c0f = (float)c0 / (1 << PC_Q);
  const char *error = NULL;

  // Trigger input PA4: TIM3_CH2 capture of the rising edge, filter 8 clocks
  set_audio_mode(A_INPUT);                    // DAC off
  pwmStop(&PWMD3);                            // the next beep sets up TIM3 again
  rccEnableTIM3(false);
  TIM3->CR1 = 0; TIM3->SMCR = 0; TIM3->DIER = 0; TIM3->CCER = 0;
  TIM3->PSC = 0; TIM3->ARR = 0xFFFF;
  TIM3->CCMR1 = TIM_CCMR1_CC2S_0 | (3 << 12);
  TIM3->CCMR2 = 0;
  TIM3->CCER = TIM_CCER_CC2E;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;
  palSetPadMode(GPIOA, 4, PAL_MODE_ALTERNATE(2) | PAL_STM32_PUPDR_PULLDOWN);

  // TCXO / 30 on Si4468 GPIO1 -> PB9: TIM17_CH1 capture
  extChannelDisable(&EXTD1, 9);               // the CTS wake-up interrupt would fire at 1 MHz
  SI4463_clock_on_gpio1(true);
  RCC->APB2ENR |= RCC_APB2ENR_TIM17EN;
  TIM17->CR1 = 0; TIM17->DIER = 0; TIM17->CCER = 0;
  TIM17->PSC = 0; TIM17->ARR = 0xFFFF;
  TIM17->CCMR1 = TIM_CCMR1_CC1S_0;
  TIM17->CCER = TIM_CCER_CC1E;
  TIM17->EGR = TIM_EGR_UG;
  TIM17->SR = 0;
  TIM17->CR1 = TIM_CR1_CEN;
  palSetPadMode(GPIOB, 9, PAL_MODE_ALTERNATE(1));

  if (screen) {                               // before the counting starts: drawing stalls the loop
    ili9341_set_background(LCD_BG_COLOR);
    ili9341_fill(OFFSETX, OFFSETY, area_width, area_height);
    ili9341_set_foreground(LCD_FG_COLOR);
    ili9341_drawstring_7x13("PULSE CAL: touch or push to stop", OFFSETX + 10, 20);
  }
  systime_t start = chVTGetSystemTimeX();
  while (!(TIM17->SR & TIM_SR_CC1IF)) {
    if (chVTGetSystemTimeX() - start > MS2ST(20)) {
      error = "No TCXO clock";
      goto restore;
    }
  }
  {
    // Ticks per cycle over 64 cycles, every edge read with interrupts off
    chSysLock();
    TIM17->SR = 0;
    while (!(TIM17->SR & TIM_SR_CC1IF));
    const uint16_t first = TIM17->CCR1;
    uint16_t last = first;
    for (int i = 0; i < 64; i++) {
      while (!(TIM17->SR & TIM_SR_CC1IF));
      last = TIM17->CCR1;
    }
    chSysUnlock();
    pc_P = (uint16_t)(last - first) / 64.0f;
    pc_e_n = pc_ref_n = 0;
    pc_ref_t = pc_e_t = pc_capture_time(&TIM17->CCR1, &TIM17->CNT);
    pc_unsure = false;    TIM3->SR = 0;                             // pulses from now on

    uint32_t pulses = 0, last_tp = 0;
    systime_t last_pulse = start = chVTGetSystemTimeX();
    const systime_t no_pulse = (c0f > 1e6f ? 3e-6f * c0f : 3) * CH_CFG_ST_FREQUENCY;   // 3 periods, at least 3 s
    int seg = 0;                              // a segment is open
    int64_t n0 = 0;
    float c_est = c0f;
    int32_t klast = 0;
    float sn = 0, mk = 0, my = 0, sxx = 0, sxy = 0, syy = 0;   // open segment (running fit), y = cycles - k * c0
    float SXX = 0, SXY = 0, SRR = 0, NS = 0, NSEG = 0;          // closed segments
    float ppb = 0, sig = 0;
    int second = 1;
    for (;;) {
      const systime_t now = chVTGetSystemTimeX();
      const int stop = operation_requested || (now - start >= S2ST(seconds) && pulses >= 10);
      if (stop || now - start >= S2ST(second)) {           // report, the open segment included
        float xx = SXX, xy = SXY, rr = SRR, ns = NS, nseg = NSEG;
        if (sn >= 3) {
          xx += sxx; xy += sxy; rr += syy - sxy * sxy / sxx; ns += sn; nseg += 1;
        }
        if (xx > 0) {
          ppb = xy / xx / c0f * 1e9f;
          if (ns > nseg + 1 && rr > 0)
            sig = sqrtf(rr / (ns - nseg - 1) / xx) / c0f * 1e9f;
        }
        if (screen) {                         // text only at the end: drawing it stalls the edge reading for
          if (stop) {                         // about 12 ms, the system clock shifts meanwhile (miscounts)
            ili9341_set_background(LCD_BG_COLOR);
            pc_line(45, "Pulses: %.0f in %.1f s", pulses, (float)(now - start) / CH_CFG_ST_FREQUENCY);
            if (xx > 0)
              pc_line(65, "TCXO: %+.1f ppb +- %.1f", ppb, sig);
          } else if (second < 40) {           // a progress mark, a few us
            ili9341_set_background(LCD_BRIGHT_COLOR_GREEN);
            ili9341_fill(OFFSETX + 10 * second, 45, 8, 8);
          }
        } else
          shell_printf("%2d s: pulses %d, TCXO %+.1f ppb +- %.1f\r\n", second, pulses, ppb, sig);
        if (stop) {
          if (xx <= 0)
            error = "Too few pulses";
          else if (pc_unsure)
            error = "TCXO count failed";
          else if (ppb > 20000 || ppb < -20000)
            error = "Wrong period";
          break;
        }
        second++;
      }
      if (now - last_pulse > no_pulse) {
        error = "No pulses";
        break;
      }
      pc_read_edge();
      if (!(TIM3->SR & TIM_SR_CC2IF))
        continue;
      const uint32_t tp = pc_capture_time(&TIM3->CCR2, &TIM3->CNT);   // reading CCR2 clears the flag
      TIM3->SR = ~TIM_SR_CC2OF;
      if (pulses && (uint32_t)(tp - last_tp) < STM32_SYSCLK / 50000)    // within 20 us: bounce
        continue;
      last_tp = tp;
      last_pulse = now;
      pulses++;
      pc_read_edge();                         // an edge close to the pulse
      const int64_t n = ((int64_t)pc_e_n << PC_Q) + (int32_t)((int32_t)(tp - pc_e_t) * ((1 << PC_Q) / pc_P));   // cycles
      if (seg) {
        const int64_t d = n - n0;
        const int32_t k = pc_round((float)d / (1 << PC_Q) / c_est);
        const float y = (float)(d - k * c0) / (1 << PC_Q);
        float r = y - k * (c_est - c0f);      // off the grid of this segment
        if (r < 0) r = -r;
        if (k > klast && r < 0.02f * c0f) {
          sn += 1;
          const float dk = k - mk, dy = y - my;
          mk += dk / sn;
          my += dy / sn;
          sxx += dk * (k - mk);
          sxy += dk * (y - my);
          syy += dy * (y - my);
          klast = k;
          continue;
        }
        if (sn >= 3) {                        // close the segment
          SXX += sxx; SXY += sxy; SRR += syy - sxy * sxy / sxx; NS += sn; NSEG += 1;
          c_est = c0f + SXY / SXX;
        }
      }
      seg = 1; n0 = n; klast = 0;             // a new segment starts with this pulse
      sn = 1; mk = 0; my = 0; sxx = 0; sxy = 0; syy = 0;
    }
    pulse_cal_ppb = pc_round(ppb);
  }

restore:
  TIM17->CR1 = 0; TIM17->CCER = 0;
  TIM3->CR1 = 0; TIM3->CCER = 0; TIM3->CCMR1 = 0;
  palSetPadMode(GPIOA, 4, PAL_MODE_INPUT_PULLDOWN);        // as set_audio_mode(A_INPUT) leaves it
  palSetPadMode(GPIOB, 9, PAL_MODE_INPUT_PULLUP);          // CTS input
  SI4463_clock_on_gpio1(false);
  extChannelEnable(&EXTD1, 9);
  return error;
}

// Console: freq_corr pulse {period} [seconds]
void pulse_cal_console(int argc, char *argv[])
{
  const int64_t c0 = argc >= 2 ? pulse_cal_cycles(argv[1]) : 0;
  const int seconds = argc >= 3 ? my_atoi(argv[2]) : 10;
  if (c0 == 0 || seconds < 1 || seconds > 15) {
    usage_printf("freq_corr pulse {period} [1..15 seconds]\r\n");
    return;
  }
  const char *error = pulse_cal_measure(c0, seconds, false);
  if (error)
    shell_printf("%s\r\n", error);
}

// Menu: run from the sweep loop after the PULSE CAL keypad, then the APPLY menu
void pulse_cal_run(void)
{
  const char *error = pulse_cal_measure(pulse_cal_c0, 10, true);
  plot_printf(pulse_cal_text, sizeof pulse_cal_text, "%+dppb", pulse_cal_ppb);
  pulse_cal_end(error);
}

void pulse_cal_apply(void)
{
  set_freq_corr(pulse_cal_ppb);
}
