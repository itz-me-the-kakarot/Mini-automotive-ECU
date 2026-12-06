#include "ecu.h"
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <ctype.h>

extern ADC_HandleTypeDef hadc1;
extern IWDG_HandleTypeDef hiwdg;
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
extern UART_HandleTypeDef huart1;

typedef enum { ST_OFF, ST_IGN_ON, ST_CRANK, ST_RUN, ST_LIMP, ST_FAULT } State;
static const char *ST_NAME[] = {"OFF","IGN","CRANK","RUN","LIMP","FAULT"};
typedef enum { F_OVERTEMP, F_UNDERV, F_OVERV, F_SENSOR, F_RPMLOSS, F_COUNT } FaultId;
static const uint16_t DTC_CODE[F_COUNT] = {0x0118, 0x0562, 0x0563, 0x0115, 0x0335};
enum { INJ_NONE, INJ_OVERTEMP, INJ_UNDERV, INJ_SENSOR, INJ_RPM, INJ_COUNT };

#define QUAL_TICKS 5          /* 5 x 100ms = 500ms */
#define NAVG 8

typedef struct { bool active; uint8_t cnt; bool stored; uint8_t count; } Fault;
typedef struct { State st; int rpm, temp, volt; uint32_t t; } Freeze;
typedef struct { GPIO_TypeDef *port; uint16_t pin; uint8_t cnt; bool stable; bool evt; } Btn;

static State st = ST_OFF;
static uint32_t state_ms;
static Fault flt[F_COUNT];
static Freeze frz[F_COUNT];
static int rpm, temp, volt, sim_rpm, fan_duty;   /* volt in 0.1V */
static uint8_t inj;
static bool fan_on;
static uint32_t t10, t100, t500;

static Btn b_ign = { BTN_IGN_GPIO_Port, BTN_IGN_Pin };
static Btn b_flt = { BTN_FLT_GPIO_Port, BTN_FLT_Pin };

/* ---------- UART (ring TX + line RX) ---------- */
static char txq[512];
static volatile uint16_t qh, qt, txlen;
static volatile bool txbusy;
static uint8_t rxb;
static char cmd[16];
static uint8_t cl;
static volatile bool cmd_rdy;

static void uart_kick(void)
{
  if (txbusy) return;
  uint16_t h = qh, t = qt;
  if (h == t) return;
  uint16_t n = (h > t) ? (h - t) : (sizeof(txq) - t);
  txlen = n; txbusy = true;
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)&txq[t], n);
}
static void uart_puts(const char *s)
{
  while (*s) {
    uint16_t nh = (qh + 1) % sizeof(txq);
    if (nh == qt) break;               /* full: drop, never block */
    txq[qh] = *s++; qh = nh;
  }
  uart_kick();
}
static void uart_printf(const char *fmt, ...)
{
  char b[110]; va_list a; va_start(a, fmt);
  vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  uart_puts(b);
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
  if (h->Instance == USART1) { qt = (qt + txlen) % sizeof(txq); txbusy = false; uart_kick(); }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
  if (h->Instance != USART1) return;
  if (rxb == '\r' || rxb == '\n') {
    if (cl && !cmd_rdy) { cmd[cl] = 0; cmd_rdy = true; }
  } else if (cl < sizeof(cmd) - 1 && !cmd_rdy) cmd[cl++] = toupper(rxb);
  HAL_UART_Receive_IT(&huart1, &rxb, 1);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)   /* overrun etc: re-arm RX */
{
  if (h->Instance == USART1) HAL_UART_Receive_IT(&huart1, &rxb, 1);
}

/* ---------- RPM input capture ---------- */
static volatile uint32_t cap_period, last_cap_ms;
static volatile uint16_t last_cap, ovf;
static volatile bool have_last;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *h)
{
  if (h->Instance == TIM1 && h->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    uint16_t c = HAL_TIM_ReadCapturedValue(h, TIM_CHANNEL_1);
    if (have_last) cap_period = (((uint32_t)ovf << 16) + c) - last_cap;
    ovf = 0; last_cap = c; have_last = true; last_cap_ms = HAL_GetTick();
  }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h)
{
  if (h->Instance == TIM1) { if (ovf < 255) ovf++; if (ovf > 8) have_last = false; }
}

/* ---------- ADC filter (moving average) ---------- */
static uint16_t adc_dma[3], hist[3][NAVG], raw[3];
static uint32_t sum[3];
static uint8_t hidx;

static void sample_adc(void)
{
  for (int i = 0; i < 3; i++) {
    hist[i][hidx] = adc_dma[i] & 0x0FFF;
    uint32_t s = 0;
    for (int k = 0; k < NAVG; k++) s += hist[i][k];
    raw[i] = s / NAVG;
  }
  hidx = (hidx + 1) % NAVG;
}

/* ---------- helpers ---------- */
static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void set_state(State ns)
{
  st = ns; state_ms = 0;
  if (ns == ST_OFF) for (int i = 0; i < F_COUNT; i++) { flt[i].active = false; flt[i].cnt = 0; }
  uart_printf("STATE -> %s\r\n", ST_NAME[ns]);
}

static void fault_eval(int i, bool cond)
{
  Fault *f = &flt[i];
  if (cond) {
    if (f->cnt < QUAL_TICKS) f->cnt++;
    if (!f->active && f->cnt >= QUAL_TICKS) {
      f->active = true; f->stored = true; if (f->count < 255) f->count++;
      frz[i] = (Freeze){ st, rpm, temp, volt, HAL_GetTick() };
      uart_printf("FAULT SET P%04X\r\n", DTC_CODE[i]);
    }
  } else {
    if (f->cnt) f->cnt--;
    if (f->active && f->cnt == 0) { f->active = false; uart_printf("FAULT CLR P%04X\r\n", DTC_CODE[i]); }
  }
}

static void gen_set_rpm(int r)    /* the "engine": 4 pulses/rev crank signal on TIM3 */
{
  if (r < 150 || inj == INJ_RPM) { __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); return; }
  uint32_t per = 15000000UL / (uint32_t)r;          /* us per pulse */
  per = per > 65535 ? 65535 : (per < 200 ? 200 : per);
  __HAL_TIM_SET_AUTORELOAD(&htim3, per - 1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, per / 2);
}

static void btn_update(Btn *b)
{
  bool down = (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_RESET);
  if (down != b->stable) { if (++b->cnt >= 3) { b->stable = down; b->cnt = 0; if (down) b->evt = true; } }
  else b->cnt = 0;
}

/* ---------- tasks ---------- */
static void task_10ms(void)
{
  sample_adc();
  btn_update(&b_ign);
  btn_update(&b_flt);
  if (b_flt.evt) {
    b_flt.evt = false; inj = (inj + 1) % INJ_COUNT;
    uart_printf("INJECT %d\r\n", inj);
  }
}

static void state_machine(void)
{
  bool ign = b_ign.evt; b_ign.evt = false;
  bool fatal = flt[F_OVERTEMP].active || flt[F_RPMLOSS].active;
  bool warn  = flt[F_UNDERV].active || flt[F_OVERV].active || flt[F_SENSOR].active;
  switch (st) {
  case ST_OFF:    if (ign) set_state(ST_IGN_ON); break;
  case ST_IGN_ON:
    if (ign) { if (flt[F_OVERTEMP].active) uart_puts("CRANK INHIBIT\r\n"); else set_state(ST_CRANK); }
    break;
  case ST_CRANK:
    if (ign) set_state(ST_OFF);
    else if (state_ms >= 500 && rpm > 400) set_state(ST_RUN);
    else if (state_ms > 5000) { uart_puts("CRANK TIMEOUT\r\n"); set_state(ST_IGN_ON); }
    break;
  case ST_RUN:
    if (ign) set_state(ST_OFF); else if (fatal) set_state(ST_FAULT); else if (warn) set_state(ST_LIMP);
    break;
  case ST_LIMP:
    if (ign) set_state(ST_OFF); else if (fatal) set_state(ST_FAULT); else if (!warn) set_state(ST_RUN);
    break;
  case ST_FAULT:  if (ign) set_state(ST_OFF); break;
  }
}

static void task_100ms(void)
{
  uint32_t now = HAL_GetTick();
  state_ms += 100;

  /* RPM from capture */
  __disable_irq(); uint32_t per = cap_period; uint32_t lc = last_cap_ms; __enable_irq();
  int r = 0;
  if (now - lc < 500 && per > 0) r = (int)(7500000UL / per);   /* 500kHz, 4 ppr */
  r = clampi(r, 0, 9999);
  rpm += (r - rpm) / 2;
  if (r == 0 && rpm < 20) rpm = 0;

  /* sensors */
  int rt = raw[0], rb = raw[1];
  if (inj == INJ_SENSOR) rt = 0;
  bool sens_t = (rt < 50 || rt > 4045), sens_b = (rb < 50 || rb > 4045);
  temp = rt * 190 / 4095 - 40;          /* -40..150 C */
  volt = rb * 180 / 4095;               /* 0..18.0 V */
  if (inj == INJ_OVERTEMP) temp = 120;
  if (inj == INJ_UNDERV)   volt = 70;
  if (st == ST_CRANK)      volt = clampi(volt - 15, 0, 180);   /* cranking sag */
  if (sens_t)              temp = 100;  /* substitute safe default */

  /* faults (only while ECU is powered) */
  bool on = (st != ST_OFF);
  fault_eval(F_SENSOR,   on && (sens_t || sens_b));
  fault_eval(F_OVERTEMP, on && (flt[F_OVERTEMP].active ? temp > 100 : temp > 105));
  fault_eval(F_UNDERV,   on && st != ST_CRANK && (flt[F_UNDERV].active ? volt < 95 : volt < 90));
  fault_eval(F_OVERV,    on && (flt[F_OVERV].active ? volt > 155 : volt > 160));
  fault_eval(F_RPMLOSS,  (st == ST_RUN || st == ST_LIMP) && rpm < 100);

  state_machine();

  /* engine model drives the crank-signal generator */
  int thr = 800 + raw[2] * 5700 / 4095, target = 0;
  switch (st) {
  case ST_CRANK: target = state_ms > 1000 ? 900 : 300; break;
  case ST_RUN:   target = thr; break;
  case ST_LIMP:  target = thr < 3000 ? thr : 3000; break;
  default: break;
  }
  sim_rpm += (target - sim_rpm) / 4;
  if (abs(target - sim_rpm) < 20) sim_rpm = target;
  gen_set_rpm(sim_rpm);

  /* fan: hysteresis 95/90, ramp 40..100% */
  if (st == ST_OFF) { fan_on = false; fan_duty = 0; }
  else {
    if (temp >= 95) fan_on = true; else if (temp <= 90) fan_on = false;
    fan_duty = fan_on ? (temp >= 95 ? 40 + (temp - 95) * 6 : 40) : 0;
    fan_duty = clampi(fan_duty, 0, 100);
    if (st == ST_LIMP || flt[F_OVERTEMP].active) fan_duty = 100;
  }
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, fan_duty * 10);

  /* tach needle: 0..7000 rpm -> 1000..2000 us */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1000 + clampi(rpm, 0, 7000) * 1000 / 7000);

  /* LEDs */
  bool any_stored = false;
  for (int i = 0; i < F_COUNT; i++) any_stored |= flt[i].stored;
  bool g = false, y = false, rd = false;
  if (st == ST_RUN) g = true;
  else if (st == ST_CRANK) g = (now / 100) & 1;
  else if (st == ST_IGN_ON) g = (now / 500) & 1;
  if (st != ST_OFF) {
    y = (st == ST_LIMP) || flt[F_UNDERV].active || flt[F_OVERV].active || flt[F_SENSOR].active;
    rd = (st == ST_FAULT) ? true : (any_stored && ((now / 500) & 1));
  }
  HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, g);
  HAL_GPIO_WritePin(LED_Y_GPIO_Port, LED_Y_Pin, y);
  HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, rd);
}

static void task_500ms(void)
{
  HAL_GPIO_TogglePin(LED_HB_GPIO_Port, LED_HB_Pin);
  uart_printf("%s RPM=%d T=%dC V=%d.%dV FAN=%d%% INJ=%d F=%d%d%d%d%d\r\n",
              ST_NAME[st], rpm, temp, volt / 10, volt % 10, fan_duty, inj,
              flt[0].active, flt[1].active, flt[2].active, flt[3].active, flt[4].active);
}

static void uart_poll(void)
{
  if (!cmd_rdy) return;
  if (!strcmp(cmd, "STATUS")) task_500ms();
  else if (!strcmp(cmd, "DTC")) {
    for (int i = 0; i < F_COUNT; i++) if (flt[i].stored)
      uart_printf("P%04X x%d %s | FRZ %s RPM=%d T=%d V=%d.%d t=%lums\r\n", DTC_CODE[i], flt[i].count,
                  flt[i].active ? "ACTIVE" : "stored", ST_NAME[frz[i].st], frz[i].rpm, frz[i].temp,
                  frz[i].volt / 10, frz[i].volt % 10, (unsigned long)frz[i].t);
    uart_puts("END\r\n");
  }
  else if (!strcmp(cmd, "CLEAR")) {
    for (int i = 0; i < F_COUNT; i++) { flt[i].stored = false; flt[i].count = 0; }
    uart_puts("DTC CLEARED\r\n");
  }
  else uart_puts("CMDS: STATUS DTC CLEAR\r\n");
  cl = 0; cmd_rdy = false;
}

/* ---------- public ---------- */
void ecu_init(void)
{
  __HAL_DBGMCU_FREEZE_IWDG();                       /* don't reset on breakpoints */
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma, 3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
  HAL_UART_Receive_IT(&huart1, &rxb, 1);

  HAL_Delay(10);                                    /* prefill filter so we don't start at 0 */
  for (int i = 0; i < 3; i++) {
    for (int k = 0; k < NAVG; k++) hist[i][k] = adc_dma[i];
    sum[i] = (uint32_t)adc_dma[i] * NAVG; raw[i] = adc_dma[i];
  }
  t10 = t100 = t500 = HAL_GetTick();
  uart_puts("\r\nECU BOOT\r\n");
}

void ecu_run(void)
{
  HAL_IWDG_Refresh(&hiwdg);
  uint32_t now = HAL_GetTick();
  if (now - t10  >= 10)  { t10  += 10;  task_10ms(); }
  if (now - t100 >= 100) { t100 += 100; task_100ms(); }
  if (now - t500 >= 500) { t500 += 500; task_500ms(); }
  uart_poll();
}

