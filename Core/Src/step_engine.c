#include "step_engine.h"
#include "tim.h"
#include "tmc2209.h"

#define RAMP_START_INTERVAL_US 300U /* Początkowy okres kroku rampy [us]; mniej = szybciej. */
#define STALLGUARD_MASK_TIME_MS   500U  // Czas ignorowania DIAG w ms (w razie potrzeby zwiększ do 200-300ms)

volatile uint8_t g_stall_detected = 0U;
volatile uint32_t g_diag_tick = 0U;
volatile uint8_t g_started = 0U;
static uint32_t ramp_start_time;
static uint32_t ramp_duration;
static uint32_t ramp_target_interval;
static uint8_t ramp_active;

// Zmienne globalne sterujące mechanizmem
volatile uint8_t g_stallguard_active = 1; // 0 = ignoruj DIAG (silnik startuje), 1 = reaguj na DIAG (silnik jedzie stabilnie)

static volatile uint8_t step_busy;
static volatile uint8_t step_done;
static volatile uint8_t step_stop_on_stall;
static volatile uint32_t step_target;
static volatile uint32_t step_executed;
static volatile uint32_t step_interval_us = 16U;
static volatile StepStopReason step_reason = STEP_STOP_NONE;

static uint32_t clamp_interval(uint32_t us)
{
  if (us < 2U) return 2U;
  if (us > 65535U) return 65535U;
  return us;
}

void StepEngine_Init(void)
{
  step_busy = 0U;
  step_done = 0U;
  step_executed = 0U;
  step_reason = STEP_STOP_NONE;
  g_stall_detected = 0U;
  HAL_GPIO_WritePin(STEP_GPIO_Port, STEP_Pin, GPIO_PIN_RESET);
}

void StepEngine_SetStepTimeUs(uint32_t edge_interval_us)
{
  step_interval_us = clamp_interval(edge_interval_us);
}

HAL_StatusTypeDef StepEngine_Start(uint32_t steps, StepDirection direction,
                                   uint32_t edge_interval_us, uint8_t stop_on_stall,
                                   uint32_t ramp_duration_ms)
{
  if (step_busy || steps == 0U) return HAL_BUSY;

  // HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin,
  //                   direction == STEP_DIRECTION_RIGHT ? GPIO_PIN_SET : GPIO_PIN_RESET);

    TMC2209_SetDirectionInverted((~direction) & 0x01); // PATLAS

  HAL_GPIO_WritePin(STEP_GPIO_Port, STEP_Pin, GPIO_PIN_RESET);

  g_stall_detected = 0U;
  step_target = steps;
  step_executed = 0U;
  step_stop_on_stall = stop_on_stall ? 1U : 0U;
  step_reason = STEP_STOP_NONE;
  step_done = 0U;
  step_busy = 1U;

  ramp_target_interval = clamp_interval(edge_interval_us);
  ramp_duration = ramp_duration_ms;
  ramp_active = (ramp_duration_ms > 0U && ramp_target_interval < RAMP_START_INTERVAL_US);
  StepEngine_SetStepTimeUs(ramp_active ? RAMP_START_INTERVAL_US : ramp_target_interval);

  /* Stop timers */
  HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
  HAL_TIM_Base_Stop(&htim2);
  __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC1);

  /* TIM4 runs at 1 MHz: the period and pulse width are expressed in us. */
  __HAL_TIM_SET_PRESCALER(&htim4, 83U);
  __HAL_TIM_SET_AUTORELOAD(&htim4, step_interval_us - 1U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, step_interval_us / 2U);
  __HAL_TIM_ENABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_3);
  /* Load the prescaler and preloaded values while the step counter is stopped. */
  TIM4->EGR = TIM_EGR_UG;

  /* Reset timer counters */
  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);

  /* Set target step compare match on 32-bit TIM2 */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, steps);
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_CC1);

  ramp_start_time = HAL_GetTick();
  g_started = 1;
  /* Start slave counter first, then master pulse generator */
  HAL_TIM_Base_Start(&htim2);
  return HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
}

void StepEngine_Stop(void)
{
  if (step_busy)
  {
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
    HAL_TIM_Base_Stop(&htim2);
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC1);
    step_executed = __HAL_TIM_GET_COUNTER(&htim2);
    step_reason = STEP_STOP_ABORTED;
    step_busy = 0U;
    step_done = 1U;
    g_started = 0;
    HAL_GPIO_WritePin(STEP_GPIO_Port, STEP_Pin, GPIO_PIN_RESET);
  }
}

void StepEngine_AbortFromISR(void)
{
  if (step_busy && step_stop_on_stall && g_stallguard_active)
  {
    htim4.Instance->CR1 &= ~TIM_CR1_CEN;
    htim2.Instance->CR1 &= ~TIM_CR1_CEN;
    htim2.Instance->DIER &= ~TIM_DIER_CC1IE;

    step_executed = htim2.Instance->CNT;
    step_reason = STEP_STOP_STALL;
    step_busy = 0U;
    step_done = 1U;
    g_started = 0;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  }
}

void StepEngine_TIM2_IRQHandler(void)
{
  if (__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_CC1) != RESET)
  {
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1);
    if (step_busy)
    {
      HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
      HAL_TIM_Base_Stop(&htim2);
      __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC1);

      step_executed = __HAL_TIM_GET_COUNTER(&htim2);

      if (g_stall_detected && step_stop_on_stall)
      {
        step_reason = STEP_STOP_STALL;
      }
      else
      {
        step_reason = STEP_STOP_COMPLETE;
      }
      step_busy = 0U;
      step_done = 1U;
      HAL_GPIO_WritePin(STEP_GPIO_Port, STEP_Pin, GPIO_PIN_RESET);
    }
  }
}

uint8_t StepEngine_IsBusy(void) { return step_busy; }
uint8_t StepEngine_IsDone(void) { return step_done; }
uint32_t StepEngine_GetExecutedSteps(void) { return step_executed; }
uint32_t StepEngine_GetProgressSteps(void)
{
  return step_busy ? __HAL_TIM_GET_COUNTER(&htim2) : step_executed;
}
StepStopReason StepEngine_GetStopReason(void) { return step_reason; }

void StepEngine_Process(void)
{
  uint32_t elapsed_ms;
  uint32_t interval_us;

  if (!ramp_active || !step_busy) return;

  elapsed_ms = HAL_GetTick() - ramp_start_time;
  if (elapsed_ms >= ramp_duration)
  {
    interval_us = ramp_target_interval;
    ramp_active = 0U;
  }
  else
  {
    interval_us = RAMP_START_INTERVAL_US -
        (uint32_t)(((uint64_t)(RAMP_START_INTERVAL_US - ramp_target_interval) *
                    elapsed_ms) / ramp_duration);
  }

  /* Preload transfers both values at the next natural update, without
     generating a spurious TIM4 trigger for the TIM2 step counter. */
  __HAL_TIM_SET_AUTORELOAD(&htim4, interval_us - 1U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, interval_us / 2U);
}

void StallGuard_Masking_Process(void)
{
    static uint32_t movement_start_time = 0;
    static uint8_t watch_started = 0;

    // 1. Wykrycie momentu, w którym silnik dostał sygnał startu ruchu
    if (g_started == 1 && !watch_started)
    {
        g_stallguard_active = 0;        // Blokujemy StallGuard (ignorujemy pin DIAG)
        movement_start_time = HAL_GetTick(); // Zapisujemy czas w ms, w którym silnik ruszył
        watch_started = 1;              // Zapamiętujemy, że odliczanie trwa
    }

    // 2. Odliczanie czasu maskowania przy użyciu SysTick
    if (watch_started)
    {
        // Sprawdzamy czy minął bezpieczny czas na rozpędzenie i stabilizację cewek silnika
        if ((HAL_GetTick() - movement_start_time) >= STALLGUARD_MASK_TIME_MS)
        {
            g_stallguard_active = 1;    // Odblokowujemy StallGuard – teraz uderzenie w ścianę zatrzyma silnik
            watch_started = 0;          // Resetujemy wewnętrzny strażnik funkcji
        }
    }
}
