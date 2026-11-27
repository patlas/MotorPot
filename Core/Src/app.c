#include "app.h"
#include "adc.h"
#include "step_engine.h"
#include "stm32f4xx_hal.h"
#include "terminal.h"
#include "tmc2209.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RELAY_DELAY_MS 100U
#define CALIBRATION_MAX_STEPS 10000000UL
#define CALIBRATION_TIMEOUT_MS 90000UL
#define HOME_STEP_INTERVAL_US 220U   /* Docelowy okres kroku powrotu do zera [us]; mniej = szybciej. */
#define HOME_RAMP_DURATION_MS 500U  /* Czas rozpędzania przy powrocie do zera [ms]. */
#define STEALTHCHOP_TUNE_WAIT_MS 250U /* Postój przy prądzie roboczym dla autotuningu AT#1 [ms]. */
#define NORMAL_STEP_INTERVAL_US 300U /* Okres kroku pozostałych ruchów [us]; mniej = szybciej. */
#define LOAD_SETTLE_DELAY_MS 100U
#define SET_MOVING_SAMPLE_STEPS 1600UL /* Half a turn at 200 steps/rev, 16 microsteps. */
#define SET_FINE_STEPS 10UL
#define SET_FINE_THRESHOLD_PCT 80U
#define FINE_TUNE_TOLERANCE_PCT 2U
#define ADC_AVERAGE_SAMPLES 16U
#define ADC_SAMPLE_INTERVAL_MS 2U

typedef enum
{
  APP_IDLE = 0,
  APP_CAL_PREPARE,
  APP_CAL_HOME,
  APP_SET_PREPARE,
  APP_SET_LOAD_SETTLE,
  APP_SET_SAMPLE,
  APP_SET_FINE,
  APP_SET_CONTINUOUS,
  APP_SET_FINISH
} AppState;

static AppState app_state;
static uint8_t operation_setv;
static uint8_t debug_mode;
static uint32_t dbg_timeout=0;
static uint8_t calibrated;
static uint8_t left_limit_known;
static int32_t requested_voltage;
static uint32_t current_steps;
static uint32_t total_steps;
static uint16_t minimum_voltage;
static uint16_t maximum_voltage;
static uint16_t measured_voltage;
static uint32_t settle_deadline;
static uint32_t operation_deadline;
static uint32_t next_moving_sample;
static StepDirection last_move_direction;
static uint8_t fine_move_pending;
static uint8_t fine_move_stalled;
static uint32_t fine_move_executed;
/* Deprecated: retained only to preserve the REHO command response. */
static uint8_t reho_mode;
static uint8_t adc_sampling;
static uint8_t adc_sample_count;
static uint32_t adc_sample_sum;
static uint32_t adc_sample_deadline;
static char command_line[TERMINAL_COMMAND_SIZE];

/* Keep the latest samples so a long move still has data from before DIAG. */
#define TMC_DIAG_SAMPLES 32U
#define TMC_DIAG_INTERVAL_MS 20U
struct TmcSample { uint32_t ms, sg, tstep, ok; };
static struct TmcSample tmc_samples[TMC_DIAG_SAMPLES];
static uint8_t tmc_diag_enabled, tmc_sample_count, tmc_sample_next, tmc_finished;
static uint32_t tmc_start_tick, tmc_next_tick, tmc_diag_elapsed, tmc_stop_reason;
static const char *tmc_check = "NONE";
enum
{
  TMC_SNAPSHOT_GSTAT,
  TMC_SNAPSHOT_DRV_STATUS,
  TMC_SNAPSHOT_IOIN,
  TMC_SNAPSHOT_GCONF,
  TMC_SNAPSHOT_CHOPCONF,
  TMC_SNAPSHOT_PWMCONF,
  TMC_SNAPSHOT_PWM_SCALE,
  TMC_SNAPSHOT_PWM_AUTO,
  TMC_SNAPSHOT_IFCNT,
  TMC_SNAPSHOT_COUNT,
  TMC_REPORT_SAMPLE_LINE = 2 + TMC_SNAPSHOT_COUNT
};
static uint32_t tmc_status[TMC_SNAPSHOT_COUNT], tmc_status_ok;
static uint32_t tmc_before[TMC_SNAPSHOT_COUNT], tmc_before_ok;
static const uint8_t tmc_status_regs[TMC_SNAPSHOT_COUNT] =
    {0x01, 0x6f, 0x06, 0x00, 0x6c, 0x70, 0x71, 0x72, 0x02};
static const uint32_t tmc_home_check_mask = (1UL << TMC_SNAPSHOT_GSTAT) |
    (1UL << TMC_SNAPSHOT_GCONF) | (1UL << TMC_SNAPSHOT_CHOPCONF) |
    (1UL << TMC_SNAPSHOT_PWMCONF) | (1UL << TMC_SNAPSHOT_IFCNT);

static const struct TmcSample *tmc_get_sample(uint32_t index)
{
  uint32_t first = tmc_sample_count == TMC_DIAG_SAMPLES ? tmc_sample_next : 0U;
  return &tmc_samples[(first + index) % TMC_DIAG_SAMPLES];
}

/* Two buffers keep a USB transfer intact while preparing the next line. */
static char tmc_report_buffer[2][192];
static uint8_t tmc_report_active, tmc_report_pending, tmc_report_buffer_index;
static uint8_t tmc_report_line;

static void tmc_report_process(void)
{
  char *line = tmc_report_buffer[tmc_report_buffer_index];
  uint32_t sg, cool, pwm, current, microsteps, before, after, writes;
  uint8_t valid;
  if (!tmc_report_active) return;
  if (!tmc_report_pending)
  {
    if (tmc_report_line == 0U)
    {
      TMC2209_DiagnosticSettings(&sg, &cool, &pwm, &current, &microsteps);
      snprintf(line, 192, "TMC REPORT\r\nSGTHRS=%lu TCOOLTHRS=%lu TPWMTHRS=%lu run_pct=%lu microsteps=%lu auto=%u home_us=%u ramp_ms=%u\r\n",
          (unsigned long)sg, (unsigned long)cool, (unsigned long)pwm,
          (unsigned long)current, (unsigned long)microsteps,
          (unsigned)TMC2209_UsesAutoTune(), HOME_STEP_INTERVAL_US, HOME_RAMP_DURATION_MS);
    }
    else if (tmc_report_line == 1U)
    {
      TMC2209_DiagnosticConfig(&before, &after, &writes, &valid);
      snprintf(line, 192, "samples=%u done=%u reason=%lu diag_ms=%lu IFCNT=%lu,%lu writes=%lu valid=%u check=%s\r\n",
          tmc_sample_count, tmc_finished, (unsigned long)tmc_stop_reason,
          (unsigned long)tmc_diag_elapsed, (unsigned long)before, (unsigned long)after,
          (unsigned long)writes, valid, tmc_check);
    }
    else if (tmc_report_line < TMC_REPORT_SAMPLE_LINE)
    {
      uint8_t n = tmc_report_line - 2U;
      snprintf(line, 192, "reg=%02X pre=%08lX pre_ok=%u post=%08lX post_ok=%u\r\n",
          tmc_status_regs[n], (unsigned long)tmc_before[n],
          (unsigned)((tmc_before_ok >> n) & 1U), (unsigned long)tmc_status[n],
          (unsigned)((tmc_status_ok >> n) & 1U));
    }
    else if ((uint32_t)(tmc_report_line - TMC_REPORT_SAMPLE_LINE) < tmc_sample_count)
    {
      uint8_t n = tmc_report_line - TMC_REPORT_SAMPLE_LINE;
      const struct TmcSample *sample = tmc_get_sample(n);
      snprintf(line, 192, "n=%u ms=%lu SG=%lu TSTEP=%lu ok=%lu\r\n", n,
          (unsigned long)sample->ms, (unsigned long)sample->sg,
          (unsigned long)sample->tstep, (unsigned long)sample->ok);
    }
    else snprintf(line, 192, "TMC REPORT END\r\n");
    tmc_report_pending = 1U;
  }
  if (Terminal_TrySend(line))
  {
    tmc_report_pending = 0U;
    tmc_report_buffer_index ^= 1U;
    if (tmc_report_line >= TMC_REPORT_SAMPLE_LINE + tmc_sample_count) tmc_report_active = 0U;
    else ++tmc_report_line;
  }
}

static uint32_t tmc_snapshot(uint32_t *values)
{
  uint32_t ok = 0U;
  for (uint8_t i = 0; i < TMC_SNAPSHOT_COUNT; ++i)
  {
    uint32_t bit = 1UL << i;
    values[i] = 0U;
    if ((tmc_diag_enabled || (tmc_home_check_mask & bit)) &&
        TMC2209_DiagnosticRead(tmc_status_regs[i], &values[i]))
      ok |= bit;
  }
  return ok;
}

static const char *tmc_home_fault(const uint32_t *values, uint32_t ok)
{
  if ((ok & (1UL << TMC_SNAPSHOT_GSTAT)) && (values[TMC_SNAPSHOT_GSTAT] & 1U))
    return "RESET";
  if ((ok & tmc_home_check_mask) != tmc_home_check_mask)
    return "UART";
  if (values[TMC_SNAPSHOT_GSTAT] & 6U)
    return "DRIVER_ERROR";
  if (!TMC2209_MotionConfigMatches(values[TMC_SNAPSHOT_GCONF],
          values[TMC_SNAPSHOT_CHOPCONF], values[TMC_SNAPSHOT_PWMCONF]))
    return "CONFIG_CHANGED";
  return NULL;
}

static void tmc_sample(void)
{
  struct TmcSample *sample;
  if (!tmc_diag_enabled || (int32_t)(HAL_GetTick() - tmc_next_tick) < 0 ||
      StepEngine_IsDone()) return;
  sample = &tmc_samples[tmc_sample_next];
  *sample = (struct TmcSample){0};
  sample->ms = HAL_GetTick() - tmc_start_tick;
  sample->ok = TMC2209_DiagnosticRead(0x41, &sample->sg) ? 1U : 0U;
  if (!StepEngine_IsDone() && TMC2209_DiagnosticRead(0x12, &sample->tstep)) sample->ok |= 2U;
  tmc_sample_next = (tmc_sample_next + 1U) % TMC_DIAG_SAMPLES;
  if (tmc_sample_count < TMC_DIAG_SAMPLES) ++tmc_sample_count;
  tmc_next_tick = HAL_GetTick() + TMC_DIAG_INTERVAL_MS;
}

static uint8_t elapsed(uint32_t deadline)
{
  return ((int32_t)(HAL_GetTick() - deadline) >= 0) ? 1U : 0U;
}

static void relay_pulse(GPIO_TypeDef *port, uint16_t pin)
{
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
  HAL_Delay(RELAY_DELAY_MS);
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

static void adc_switch(uint8_t on)
{
  on = on ? 1U : 0U;
  HAL_GPIO_WritePin(ADC_ON_GPIO_Port, ADC_ON_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ADC_OFF_GPIO_Port, ADC_OFF_Pin, GPIO_PIN_RESET);
  relay_pulse(on ? ADC_ON_GPIO_Port : ADC_OFF_GPIO_Port,
              on ? ADC_ON_Pin : ADC_OFF_Pin);
}

static void output_switch(uint8_t on)
{
  on = on ? 1U : 0U;
  HAL_GPIO_WritePin(OUT_ON_GPIO_Port, OUT_ON_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(OUT_OFF_GPIO_Port, OUT_OFF_Pin, GPIO_PIN_RESET);
  relay_pulse(on ? OUT_ON_GPIO_Port : OUT_OFF_GPIO_Port,
              on ? OUT_ON_Pin : OUT_OFF_Pin);
}

static void reverse_switch(uint8_t reverse)
{
  reverse = reverse ? 1U : 0U;
  HAL_GPIO_WritePin(REV_ON_GPIO_Port, REV_ON_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(REV_OFF_GPIO_Port, REV_OFF_Pin, GPIO_PIN_RESET);
  relay_pulse(reverse ? REV_ON_GPIO_Port : REV_OFF_GPIO_Port,
              reverse ? REV_ON_Pin : REV_OFF_Pin);
}

static uint32_t target_voltage(void)
{
  int64_t target = requested_voltage;
  if (target < 0) target = -target;
  if ((uint32_t)target < minimum_voltage) return minimum_voltage;
  if (left_limit_known && (uint32_t)target > maximum_voltage) return maximum_voltage;
  return (uint32_t)target;
}

static uint8_t within_target_tolerance(uint32_t target, uint32_t error)
{
  if (target == 0U) return error == 0U;
  return ((uint64_t)error * 100U <= (uint64_t)target * FINE_TUNE_TOLERANCE_PCT) ?
         1U : 0U;
}

static uint32_t bounded_move_steps(StepDirection direction, uint32_t requested_steps)
{
  uint32_t available;

  if (direction == STEP_DIRECTION_LEFT)
  {
    uint32_t left_bound = left_limit_known ? total_steps : CALIBRATION_MAX_STEPS;
    available = (current_steps < left_bound) ? left_bound - current_steps : 0U;
  }
  else
    available = current_steps;

  return requested_steps < available ? requested_steps : available;
}

static void update_current_position(uint32_t executed)
{
  if (last_move_direction == STEP_DIRECTION_LEFT)
  {
    uint32_t left_bound = left_limit_known ? total_steps : CALIBRATION_MAX_STEPS;
    current_steps = (current_steps <= left_bound &&
                     executed <= left_bound - current_steps) ?
                    current_steps + executed : left_bound;
  }
  else
    current_steps = (executed <= current_steps) ? current_steps - executed : 0U;
}

static void begin_adc_sampling(void)
{
  adc_sampling = 1U;
  adc_sample_count = 0U;
  adc_sample_sum = 0U;
  adc_sample_deadline = HAL_GetTick();
}

static uint8_t collect_adc_average(void)
{
  if (!adc_sampling || !elapsed(adc_sample_deadline)) return 0U;

  adc_sample_sum += g_adc_mv;
  adc_sample_count++;
  if (adc_sample_count >= ADC_AVERAGE_SAMPLES)
  {
    measured_voltage = (uint16_t)(adc_sample_sum / ADC_AVERAGE_SAMPLES);
    adc_sampling = 0U;
    return 1U;
  }

  adc_sample_deadline = HAL_GetTick() + ADC_SAMPLE_INTERVAL_MS;
  return 0U;
}

static void clear_driver_diag(void)
{
  HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_RESET);
  g_stall_detected = 0U;
}

static void stop_operation(uint8_t send_reply)
{
  if (app_state == APP_CAL_PREPARE)
  {
    calibrated = 0U;
    if (TMC2209_UsesAutoTune()) TMC2209_SetTuningHoldCurrent(0U);
  }
  if (app_state == APP_CAL_HOME)
  {
    calibrated = 0U;
    if (tmc_diag_enabled)
    {
      StepEngine_Stop();
      tmc_stop_reason = (uint32_t)StepEngine_GetStopReason();
      tmc_diag_elapsed = g_stall_detected ? g_diag_tick - tmc_start_tick : 0U;
      tmc_status_ok = tmc_snapshot(tmc_status);
      tmc_check = "ABORTED";
      tmc_finished = 1U;
    }
  }

  if (fine_move_pending)
  {
    StepEngine_Stop();
    if (StepEngine_IsDone()) update_current_position(StepEngine_GetExecutedSteps());
  }
  else
    StepEngine_Stop();

  TMC2209_Disable();
  output_switch(0U);
  adc_switch(0U);
  app_state = APP_IDLE;
  operation_setv = 0U;
  fine_move_pending = 0U;
  adc_sampling = 0U;
  // reho_mode = 0U; // PATLAS
  if (send_reply) Terminal_Send("OK\r\n");
}

static void fail_operation(void)
{
  if (app_state == APP_CAL_PREPARE && TMC2209_UsesAutoTune())
    TMC2209_SetTuningHoldCurrent(0U);
  StepEngine_Stop();
  TMC2209_Disable();
  output_switch(0U);
  adc_switch(0U);
  calibrated = 0U;
  left_limit_known = 0U;
  fine_move_pending = 0U;
  adc_sampling = 0U;
  app_state = APP_IDLE;
  operation_setv = 0U;
  Terminal_Send("ERROR\r\n");
}

static uint8_t start_calibration(uint8_t for_setv)
{
  output_switch(0U);
  adc_switch(0U);

  tmc_sample_count = 0U;
  tmc_sample_next = 0U;
  tmc_finished = 0U;
  tmc_before_ok = 0U;
  tmc_status_ok = 0U;
  tmc_stop_reason = STEP_STOP_NONE;
  tmc_diag_elapsed = 0U;
  tmc_check = "NONE";
  memset(tmc_before, 0, sizeof(tmc_before));
  memset(tmc_status, 0, sizeof(tmc_status));
  if (!TMC2209_IsReady() && TMC2209_Init() != HAL_OK)
  {
    tmc_check = "INIT_FAILED";
    tmc_finished = 1U;
    return 0U;
  }
  operation_setv = for_setv;
  calibrated = 0U;
  left_limit_known = 0U;
  current_steps = 0U;
  total_steps = 0U;
  minimum_voltage = 0U;
  maximum_voltage = 0U;
  fine_move_pending = 0U;
  fine_move_stalled = 0U;
  fine_move_executed = 0U;
  adc_sampling = 0U;
  operation_deadline = HAL_GetTick() + CALIBRATION_TIMEOUT_MS; // PATLAS
  clear_driver_diag();
  /* Keep IHOLD equal to IRUN during AT#1 even if standstill reduction starts. */
  if (TMC2209_UsesAutoTune()) TMC2209_SetTuningHoldCurrent(1U);
  TMC2209_Enable();
  settle_deadline = HAL_GetTick();
  if (TMC2209_UsesAutoTune()) settle_deadline += STEALTHCHOP_TUNE_WAIT_MS;
  app_state = APP_CAL_PREPARE;
  return 1U;
}

static uint8_t start_voltage_adjustment(uint32_t target)
{
  StepDirection direction = measured_voltage < target ? STEP_DIRECTION_LEFT : STEP_DIRECTION_RIGHT;
  uint32_t distance = bounded_move_steps(direction, SET_FINE_STEPS);

  if (distance == 0U)
    return 2U;
  last_move_direction = direction;
  fine_move_stalled = 0U;
  clear_driver_diag();
  TMC2209_Enable();
  if (StepEngine_Start(distance, direction, NORMAL_STEP_INTERVAL_US, 1U, 0U) != HAL_OK)
    return 0U;
  fine_move_pending = 1U;
  app_state = APP_SET_FINE;
  return 1U;
}

static uint8_t start_continuous_move(void)
{
  uint32_t distance = bounded_move_steps(STEP_DIRECTION_LEFT, CALIBRATION_MAX_STEPS);
  if (distance == 0U) return 0U;
  last_move_direction = STEP_DIRECTION_LEFT;
  next_moving_sample = SET_MOVING_SAMPLE_STEPS;
  clear_driver_diag();
  TMC2209_Enable();
  if (StepEngine_Start(distance, STEP_DIRECTION_LEFT, NORMAL_STEP_INTERVAL_US, 1U, 0U) != HAL_OK)
    return 0U;
  fine_move_pending = 1U;
  app_state = APP_SET_CONTINUOUS;
  return 1U;
}

static void handle_command(char *line)
{
  char *command = strtok(line, " ");
  char *argument;
  if (command == NULL) return;
  if (tmc_report_active) return;
  if (app_state != APP_IDLE && strcmp(command, "STOP") != 0)
  {
    Terminal_Send("BUSY\r\n");
    return;
  }
  if (strcmp(command, "HELP") == 0)
  {
    Terminal_Send("Available commands:\r\nINIT\r\nREV <0|1>\r\nON <0|1>\r\nADC <0|1>\r\nSETV <mV>\r\nGETV\r\nDBG <0|1>\r\nCAL\r\nREHO <0|1> (deprecated)\r\nSETECHO <0|1>\r\nSTOP\r\n");
  }
  else if (strcmp(command, "STOP") == 0)
  {
    stop_operation(1U);
  }
  else if (strcmp(command, "INIT") == 0)
  {
    Terminal_Send(TMC2209_Init() == HAL_OK ? "OK\r\n" : "ERROR\r\n");
  }
  else if (strcmp(command, "CAL") == 0)
  {
    if (!start_calibration(0U)) Terminal_Send("ERROR\r\n");
  }
  else if (strcmp(command, "SETV") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR\r\n"); return; }
    requested_voltage = strtol(argument, NULL, 10);
    if (!start_calibration(1U)) Terminal_Send("ERROR\r\n");
  }
  else if (strcmp(command, "TMCDBG") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("TMCDBG 0|1|ALL|INFO|CFG|PRE n|REG n|SAMPLE n\r\n"); return; }
    if (strcmp(argument, "ALL") == 0)
    {
      if (!tmc_finished) Terminal_Send("ERROR: NO DIAGNOSTIC RESULT\r\n");
      else { tmc_report_line = 0U; tmc_report_pending = 0U; tmc_report_active = 1U; }
    }
    else if (strcmp(argument, "0") == 0 || strcmp(argument, "1") == 0)
    {
      tmc_diag_enabled = (uint8_t)(argument[0] == '1');
      Terminal_Sendf("TMCDBG=%u\r\n", tmc_diag_enabled);
    }
    else if (strcmp(argument, "CFG") == 0)
    {
      uint32_t sg, cool, pwm, current, microsteps;
      TMC2209_DiagnosticSettings(&sg, &cool, &pwm, &current, &microsteps);
      Terminal_Sendf("SGTHRS=%lu TCOOLTHRS=%lu TPWMTHRS=%lu run_pct=%lu microsteps=%lu\r\n",
          (unsigned long)sg, (unsigned long)cool, (unsigned long)pwm,
          (unsigned long)current, (unsigned long)microsteps);
    }
    else if (strcmp(argument, "INFO") == 0)
    {
      uint32_t before, after, writes; uint8_t valid;
      TMC2209_DiagnosticConfig(&before, &after, &writes, &valid);
      Terminal_Sendf("samples=%u done=%u reason=%lu diag_ms=%lu IFCNT=%lu,%lu writes=%lu valid=%u check=%s\r\n",
          tmc_sample_count, tmc_finished, (unsigned long)tmc_stop_reason,
          (unsigned long)tmc_diag_elapsed, (unsigned long)before, (unsigned long)after,
          (unsigned long)writes, valid, tmc_check);
    }
    else if (strcmp(argument, "REG") == 0 || strcmp(argument, "PRE") == 0 || strcmp(argument, "SAMPLE") == 0)
    {
      uint8_t reg = (uint8_t)(argument[0] != 'S');
      uint8_t pre = (uint8_t)(argument[0] == 'P');
      char *number = strtok(NULL, " ");
      long n = number ? strtol(number, NULL, 10) : -1;
      if (reg && n >= 0 && n < TMC_SNAPSHOT_COUNT && tmc_finished)
        Terminal_Sendf("reg=%02X value=%08lX ok=%u\r\n", tmc_status_regs[n],
            (unsigned long)(pre ? tmc_before[n] : tmc_status[n]),
            (unsigned)(((pre ? tmc_before_ok : tmc_status_ok) >> n) & 1U));
      else if (!reg && n >= 0 && n < tmc_sample_count)
      {
        const struct TmcSample *sample = tmc_get_sample((uint32_t)n);
        Terminal_Sendf("n=%ld ms=%lu SG=%lu TSTEP=%lu ok=%lu\r\n", n,
            (unsigned long)sample->ms, (unsigned long)sample->sg,
            (unsigned long)sample->tstep, (unsigned long)sample->ok);
      }
      else Terminal_Send("ERROR\r\n");
    }
    else Terminal_Send("ERROR\r\n");
  }
  else if (strcmp(command, "GETV") == 0)
  {
    adc_switch(1U);
    Terminal_Sendf("OK:%u\r\n", g_adc_mv);
    adc_switch(0U);
  }
  else if (strcmp(command, "REV") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR: NO ARGUMENT\r\n"); return; }
    reverse_switch((uint8_t)(strtol(argument, NULL, 10) != 0));
    Terminal_Sendf("OUT REV = %u\r\n", (unsigned)(strtol(argument, NULL, 10) != 0));
  }
  else if (strcmp(command, "ON") == 0 || strcmp(command, "ADC") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR: NO ARGUMENT\r\n"); return; }
    if (strcmp(command, "ON") == 0)
    {
      uint8_t on = (uint8_t)(strtol(argument, NULL, 10) != 0);
      output_switch(on);
      Terminal_Send(on ? "OUT ON\r\n" : "OUT OFF\r\n");
    }
    else
    {
      uint8_t on = (uint8_t)(strtol(argument, NULL, 10) != 0);
      adc_switch(on);
      Terminal_Send(on ? "ADC ON\r\n" : "ADC OFF\r\n");
    }
  }
  else if (strcmp(command, "DBG") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR: NO ARGUMENT\r\n"); return; }
    debug_mode = (uint8_t)(strtol(argument, NULL, 10) != 0);
    Terminal_Sendf("DBG = %u\r\n", debug_mode);
  }
  else if (strcmp(command, "REHO") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR: NO ARGUMENT\r\n"); return; }
    reho_mode = (uint8_t)(strtol(argument, NULL, 10) != 0);
    Terminal_Sendf("REHO = %u\r\n", reho_mode);
  }
  else if (strcmp(command, "SETECHO") == 0)
  {
    argument = strtok(NULL, " ");
    if (argument == NULL) { Terminal_Send("ERROR: NO ARGUMENT\r\n"); return; }
    Terminal_SetEcho((uint8_t)(strtol(argument, NULL, 10) != 0));
    Terminal_Send("OK\r\n");
  }
  else
  {
    Terminal_Send("Unknown command\r\n");
  }
}

void App_Init(void)
{
  Terminal_Init();
  StepEngine_Init();
  app_state = APP_IDLE;
  calibrated = 0U;
  left_limit_known = 0U;
  output_switch(0U);
  adc_switch(0U);
  reverse_switch(0U);
  debug_mode = 0U;
  operation_setv = 0U;
  reho_mode = 0U;
  current_steps = 0U;
  total_steps = 0U;
  minimum_voltage = 0U;
  maximum_voltage = 0U;
  measured_voltage = 0U;
  fine_move_pending = 0U;
  fine_move_stalled = 0U;
  fine_move_executed = 0U;
  adc_sampling = 0U;
  HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_SET);
}

void App_Process(void)
{
  uint32_t target;
  uint32_t error;
  uint8_t start_result;

  if (Terminal_GetCommand(command_line, sizeof(command_line))) handle_command(command_line);
  StepEngine_Process();

  if (app_state == APP_IDLE)
  {
    if (tmc_report_active) { tmc_report_process(); return; }
    if (debug_mode && elapsed(dbg_timeout))
    {
      Terminal_Sendf("ADC:%u\r\n", g_adc_mv);
      dbg_timeout = HAL_GetTick() + 500U;
    }
    return;
  }

  if (elapsed(operation_deadline))
  {
    fail_operation();
    return;
  }

  if (app_state == APP_CAL_PREPARE && elapsed(settle_deadline))
  {
    /* Restore the normal hold current just before starting the homing move. */
    if (TMC2209_UsesAutoTune()) TMC2209_SetTuningHoldCurrent(0U);
    tmc_before_ok = tmc_snapshot(tmc_before);
    const char *fault = tmc_home_fault(tmc_before, tmc_before_ok);
    if (fault != NULL)
    {
      tmc_check = fault;
      tmc_finished = 1U;
      TMC2209_InvalidateConfig();
      fail_operation();
      return;
    }
    tmc_start_tick = HAL_GetTick(); tmc_next_tick = tmc_start_tick;
    if (StepEngine_Start(CALIBRATION_MAX_STEPS, STEP_DIRECTION_RIGHT,
                         HOME_STEP_INTERVAL_US, 1U, HOME_RAMP_DURATION_MS) != HAL_OK)
    {
      tmc_check = "START_FAILED";
      tmc_finished = 1U;
      fail_operation();
      return;
    }
    app_state = APP_CAL_HOME;
  }

  if (app_state == APP_CAL_HOME && tmc_diag_enabled && !StepEngine_IsDone()) tmc_sample();

  if (app_state == APP_CAL_HOME && StepEngine_IsDone())
  {
    tmc_stop_reason = (uint32_t)StepEngine_GetStopReason();
    tmc_diag_elapsed = g_stall_detected ? g_diag_tick - tmc_start_tick : 0U;
    tmc_status_ok = tmc_snapshot(tmc_status);
    tmc_finished = 1U;
    const char *fault = tmc_home_fault(tmc_status, tmc_status_ok);
    /* StepEngine_Start writes GCONF once to set the direction. */
    if (fault == NULL &&
        (uint8_t)(tmc_status[TMC_SNAPSHOT_IFCNT] - tmc_before[TMC_SNAPSHOT_IFCNT]) != 1U)
      fault = "WRITE_COUNT";
    if (fault != NULL || tmc_stop_reason != STEP_STOP_STALL)
    {
      tmc_check = fault != NULL ? fault : "NO_DIAG";
      if (fault != NULL) TMC2209_InvalidateConfig();
      fail_operation();
      return;
    }

    tmc_check = "OK";
    current_steps = 0U;
    total_steps = 0U;
    left_limit_known = 0U;
    calibrated = 1U;
    TMC2209_Disable();
    adc_switch(0U);

    if (!operation_setv)
    {
      app_state = APP_IDLE;
      Terminal_Send("OK\r\n");
    }
    else
    {
      operation_deadline = HAL_GetTick() + CALIBRATION_TIMEOUT_MS;
      settle_deadline = HAL_GetTick() + 1000U;
      app_state = APP_SET_PREPARE;
    }
  }
  else if (app_state == APP_SET_PREPARE && elapsed(settle_deadline))
  {
    if (!calibrated)
    {
      fail_operation();
      return;
    }

    output_switch(0U);
    reverse_switch(requested_voltage < 0 ? 1U : 0U);
    adc_switch(1U);
    output_switch(1U);

    fine_move_pending = 0U;
    fine_move_stalled = 0U;
    fine_move_executed = 0U;
    settle_deadline = HAL_GetTick() + LOAD_SETTLE_DELAY_MS;
    app_state = APP_SET_LOAD_SETTLE;
  }
  else if (app_state == APP_SET_LOAD_SETTLE && elapsed(settle_deadline))
  {
    begin_adc_sampling();
    app_state = APP_SET_SAMPLE;
  }
  else if (app_state == APP_SET_SAMPLE)
  {
    if (!collect_adc_average()) return;

    if (current_steps == 0U) minimum_voltage = measured_voltage;
    if (fine_move_stalled)
    {
      if (last_move_direction == STEP_DIRECTION_LEFT)
      {
        total_steps = current_steps;
        maximum_voltage = measured_voltage;
        left_limit_known = 1U;
      }
      else
      {
        current_steps = 0U;
        minimum_voltage = measured_voltage;
      }
      fine_move_stalled = 0U;
    }

    target = target_voltage();
    error = (measured_voltage > target) ? (measured_voltage - target) :
                                          (target - measured_voltage);
    if (within_target_tolerance(target, error))
    {
      settle_deadline = HAL_GetTick() + 50U;
      app_state = APP_SET_FINISH;
    }
    else
    {
      if (current_steps == 0U && measured_voltage < target &&
          (uint64_t)measured_voltage * 100U < (uint64_t)target * SET_FINE_THRESHOLD_PCT)
        start_result = start_continuous_move() ? 1U : 0U;
      else
        start_result = start_voltage_adjustment(target);
      if (start_result == 2U)
      {
        settle_deadline = HAL_GetTick() + 50U;
        app_state = APP_SET_FINISH;
      }
      else if (start_result == 0U)
        fail_operation();
    }
  }
  else if (app_state == APP_SET_CONTINUOUS)
  {
    if (!StepEngine_IsDone() && StepEngine_GetProgressSteps() >= next_moving_sample)
    {
      uint32_t progress = StepEngine_GetProgressSteps();
      next_moving_sample = progress + SET_MOVING_SAMPLE_STEPS;
      target = target_voltage();
      if ((uint64_t)g_adc_mv * 100U >= (uint64_t)target * SET_FINE_THRESHOLD_PCT)
        StepEngine_Stop();
    }
    if (StepEngine_IsDone())
    {
      StepStopReason reason = StepEngine_GetStopReason();
      fine_move_pending = 0U;
      if (reason != STEP_STOP_ABORTED && reason != STEP_STOP_STALL && reason != STEP_STOP_COMPLETE)
      {
        fail_operation();
        return;
      }
      update_current_position(StepEngine_GetExecutedSteps());
      fine_move_stalled = (reason == STEP_STOP_STALL) ? 1U : 0U;
      settle_deadline = HAL_GetTick() + LOAD_SETTLE_DELAY_MS;
      app_state = APP_SET_LOAD_SETTLE;
    }
  }
  else if (app_state == APP_SET_FINE && fine_move_pending && StepEngine_IsDone())
  {
    StepStopReason stop_reason = StepEngine_GetStopReason();
    fine_move_executed = StepEngine_GetExecutedSteps();
    fine_move_pending = 0U;
    if (stop_reason != STEP_STOP_COMPLETE && stop_reason != STEP_STOP_STALL)
    {
      fail_operation();
      return;
    }

    update_current_position(fine_move_executed);
    fine_move_stalled = (stop_reason == STEP_STOP_STALL) ? 1U : 0U;
    settle_deadline = HAL_GetTick() + LOAD_SETTLE_DELAY_MS;
    app_state = APP_SET_LOAD_SETTLE;
  }
  else if (app_state == APP_SET_FINISH && elapsed(settle_deadline))
  {
    TMC2209_Disable();
    adc_switch(0U);
    Terminal_Sendf("OK:%u\r\n", measured_voltage);
    app_state = APP_IDLE;
    operation_setv = 0U;
  }
}
