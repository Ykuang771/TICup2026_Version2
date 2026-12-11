#include "stepper.h"
#include "tim.h"

/* TIM9: APB2 timer clock 168 MHz / (167+1) = 1 MHz. */
#define STEP_TIMER_HZ        1000000U
#define STEP_CONTROL_MS      10U
#define STEP_ENCODER_MS      20U

volatile uint32_t stepper_run_request = 0U;
volatile uint32_t stepper_direction = 0U;
volatile uint32_t stepper_target_hz = STEPPER_DEFAULT_HZ;
volatile uint32_t stepper_state = STEPPER_STOPPED;
volatile uint32_t stepper_error = 0U;
volatile uint32_t stepper_actual_hz = 0U;
volatile uint32_t stepper_driver_enabled = 0U;
volatile uint32_t stepper_encoder_count = 0U;
volatile int32_t stepper_encoder_delta = 0;
volatile int64_t stepper_encoder_position = 0;

static uint8_t initialized;
static uint32_t active_direction;
static uint32_t enable_tick;
static uint32_t energized_tick;
static uint32_t start_wait_ms;
static uint32_t control_tick;
static uint32_t encoder_tick;
static uint32_t command_hz;
static uint32_t accel_hz_per_s = STEPPER_ACCEL_HZ_PER_S;
static uint32_t ramp_fraction_millihz;
static uint16_t previous_encoder;

static uint32_t ClampFrequency(uint32_t hz)
{
  if (hz < STEPPER_MIN_HZ) return STEPPER_MIN_HZ;
  if (hz > STEPPER_MAX_HZ) return STEPPER_MAX_HZ;
  return hz;
}

static void ConfigureStepPin(uint32_t mode)
{
  GPIO_InitTypeDef pin = {0};
  /* Hold STEP at a defined low level whenever PWM is stopped. */
  HAL_GPIO_WritePin(STEP_PULSE_GPIO_Port, STEP_PULSE_Pin, GPIO_PIN_RESET);
  pin.Pin = STEP_PULSE_Pin;
  pin.Mode = mode;
  pin.Pull = GPIO_PULLDOWN;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  pin.Alternate = GPIO_AF3_TIM9;
  HAL_GPIO_Init(STEP_PULSE_GPIO_Port, &pin);
}

static void ApplyFrequency(uint32_t hz, uint32_t running)
{
  uint32_t period = (STEP_TIMER_HZ + hz / 2U) / hz;
  /* UDIS keeps ARR/CCR preloads paired if a timer overflow occurs mid-write.
     While running, the new pair takes effect at the next natural update. */
  SET_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
  __HAL_TIM_SET_AUTORELOAD(&htim9, period - 1U);
  __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, period / 2U);
  CLEAR_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
  if (running == 0U)
  {
    htim9.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);
    __HAL_TIM_SET_COUNTER(&htim9, 0U);
  }
  command_hz = hz;
  stepper_actual_hz = STEP_TIMER_HZ / period;
}

static void StopOutput(uint32_t release)
{
  stepper_run_request = 0U;
  if (initialized != 0U)
  {
    if ((release != 0U) || (stepper_error != 0U))
      HAL_GPIO_WritePin(STEP_EN_GPIO_Port, STEP_EN_Pin, STEPPER_EN_INACTIVE_LEVEL);
    (void)HAL_TIM_PWM_Stop(&htim9, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0U);
    htim9.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);
    ConfigureStepPin(GPIO_MODE_OUTPUT_PP);
  }
  command_hz = 0U;
  ramp_fraction_millihz = 0U;
  stepper_actual_hz = 0U;
  if ((release != 0U) || (stepper_error != 0U)) stepper_driver_enabled = 0U;
  stepper_state = (stepper_error == 0U) ? STEPPER_STOPPED : STEPPER_FAULT;
}

void Stepper_EmergencyStop(void)
{
  StopOutput(1U);
}

void Stepper_Stop(void)
{
  Stepper_EmergencyStop();
}

void Stepper_Hold(void)
{
  StopOutput(0U);
}

void Stepper_EnableHold(void)
{
  if (!initialized || stepper_error) return;
  if (stepper_state != STEPPER_STOPPED || stepper_run_request) StopOutput(0U);
  if (!stepper_driver_enabled) energized_tick = HAL_GetTick();
  HAL_GPIO_WritePin(STEP_EN_GPIO_Port, STEP_EN_Pin, STEPPER_EN_ACTIVE_LEVEL);
  stepper_driver_enabled = 1U;
}

int64_t Stepper_ReadEncoder(void)
{
  if (initialized != 0U)
  {
    uint16_t count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    uint16_t difference = (uint16_t)(count - previous_encoder);
    stepper_encoder_delta = (difference <= 32767U) ? (int32_t)difference
        : (int32_t)difference - 65536;
    stepper_encoder_count = count;
    stepper_encoder_position += stepper_encoder_delta;
    previous_encoder = count;
  }
  return stepper_encoder_position;
}

HAL_StatusTypeDef Stepper_Init(void)
{
  /* MX_GPIO_Init(), MX_TIM4_Init(), MX_TIM9_Init() must run first. */
  if ((htim9.Instance != TIM9) || (htim4.Instance != TIM4)) return HAL_ERROR;
  initialized = 1U;
  stepper_error = 0U;
  /* Breakpoints pause STEP instead of leaving the motor running unattended. */
  __HAL_DBGMCU_FREEZE_TIM9();
  Stepper_Stop();
  HAL_GPIO_WritePin(STEP_DIR_GPIO_Port, STEP_DIR_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
  {
    stepper_error = 1U;
    Stepper_EmergencyStop();
    return HAL_ERROR;
  }
  previous_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  stepper_encoder_count = previous_encoder;
  stepper_encoder_delta = 0;
  stepper_encoder_position = 0;
  encoder_tick = HAL_GetTick();
  control_tick = encoder_tick;
  return HAL_OK;
}

void Stepper_Start(void)
{
  if ((initialized != 0U) && (stepper_error == 0U)) stepper_run_request = 1U;
}

void Stepper_SetSpeed(uint32_t pulse_hz)
{
  if (pulse_hz == 0U)
  {
    Stepper_Stop();
    return;
  }
  stepper_target_hz = ClampFrequency(pulse_hz);
}

void Stepper_SetDirection(uint32_t direction)
{
  direction = (direction != 0U) ? 1U : 0U;
  if ((direction != stepper_direction) && (stepper_state != STEPPER_STOPPED))
    Stepper_Hold();
  stepper_direction = direction;
}

void Stepper_SetAcceleration(uint32_t hz_per_s)
{
  if (hz_per_s < STEPPER_ACCEL_HZ_PER_S) hz_per_s = STEPPER_ACCEL_HZ_PER_S;
  if (hz_per_s > STEPPER_MAX_ACCEL_HZ_PER_S) hz_per_s = STEPPER_MAX_ACCEL_HZ_PER_S;
  accel_hz_per_s = hz_per_s;
}

void Stepper_ClearFault(void)
{
  /* An encoder initialization failure requires reset/reinitialization. */
  if ((stepper_run_request == 0U) && (stepper_state == STEPPER_FAULT)
      && (stepper_error != 1U))
  {
    Stepper_EmergencyStop();
    stepper_error = 0U;
    stepper_state = STEPPER_STOPPED;
  }
}

void Stepper_Task(void)
{
  uint32_t now;
  uint32_t target;
  uint32_t elapsed;
  uint32_t increment;
  uint32_t next_hz;
  uint32_t direction;
  if (initialized == 0U) return;
  now = HAL_GetTick();

  if ((now - encoder_tick) >= STEP_ENCODER_MS)
  {
    (void)Stepper_ReadEncoder();
    encoder_tick = now;
  }

#if STEPPER_USE_LIMITS
  if ((HAL_GPIO_ReadPin(LIMIT_HOME_GPIO_Port, LIMIT_HOME_Pin) == GPIO_PIN_RESET)
      || (HAL_GPIO_ReadPin(LIMIT_UPPER_GPIO_Port, LIMIT_UPPER_Pin) == GPIO_PIN_RESET))
  {
    stepper_error = 3U;
  }
#endif
  if (stepper_error != 0U)
  {
    Stepper_EmergencyStop();
    return;
  }
  if ((stepper_run_request == 0U) || (stepper_target_hz == 0U))
  {
    if (stepper_state != STEPPER_STOPPED) Stepper_Stop();
    else stepper_run_request = 0U;
    return;
  }

  direction = (stepper_direction != 0U) ? 1U : 0U;
  /* A direction edit while running stops; a fresh RUN is required. */
  if ((stepper_state != STEPPER_STOPPED) && (direction != active_direction))
  {
    Stepper_Stop();
    return;
  }
  target = ClampFrequency(stepper_target_hz);
  if (stepper_state == STEPPER_STOPPED)
  {
    /* Enabling hold immediately before RUN must not bypass winding settling. */
    if (!stepper_driver_enabled) energized_tick = now;
    elapsed = now - energized_tick;
    start_wait_ms = elapsed < STEPPER_ENABLE_WAIT_MS ? STEPPER_ENABLE_WAIT_MS - elapsed : 0U;
    if (start_wait_ms < STEPPER_HELD_DIR_WAIT_MS) start_wait_ms = STEPPER_HELD_DIR_WAIT_MS;
    active_direction = direction;
    HAL_GPIO_WritePin(STEP_DIR_GPIO_Port, STEP_DIR_Pin,
        direction ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_EN_GPIO_Port, STEP_EN_Pin, STEPPER_EN_ACTIVE_LEVEL);
    stepper_driver_enabled = 1U;
    enable_tick = now;
    stepper_state = STEPPER_ENABLING;
  }
  else if (stepper_state == STEPPER_ENABLING)
  {
    /* Establish DIR and allow winding current to settle before stepping.
       The actual phase current limit is set on D36A, not by STEP duty. */
    if ((now - enable_tick) >= start_wait_ms)
    {
      ApplyFrequency((target < STEPPER_START_HZ) ? target : STEPPER_START_HZ, 0U);
      ConfigureStepPin(GPIO_MODE_AF_PP);
      if (HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2) != HAL_OK)
      {
        stepper_error = 2U;
        Stepper_EmergencyStop();
        return;
      }
      control_tick = now;
      ramp_fraction_millihz = 0U;
      stepper_state = STEPPER_RUNNING;
    }
  }
  else if (stepper_state == STEPPER_RUNNING)
  {
    elapsed = now - control_tick;
    if (elapsed >= STEP_CONTROL_MS)
    {
      /* Avoid an abrupt speed jump after a long debugger pause. */
      if (elapsed > 100U) elapsed = 100U;
      /* Keep fractions: at 50 Hz/s, a 10 ms interval is only 0.5 Hz.
         Discarding this remainder would leave the motor at the start speed. */
      ramp_fraction_millihz += accel_hz_per_s * elapsed;
      increment = ramp_fraction_millihz / 1000U;
      ramp_fraction_millihz %= 1000U;
      next_hz = command_hz;
      if (command_hz < target)
        next_hz += ((target - command_hz) < increment) ? (target - command_hz) : increment;
      else if (command_hz > target)
        next_hz -= ((command_hz - target) < increment) ? (command_hz - target) : increment;
      if (next_hz != command_hz) ApplyFrequency(next_hz, 1U);
      if (next_hz == target) ramp_fraction_millihz = 0U;
      control_tick = now;
    }
  }
}
