#include "stepper_test.h"
#include "main.h"
#include "tim.h"
#include "stepper_trace.h"

#define STEP_TICK_HZ       50000U
#define STEP_TIMER_CHANNEL TIM_CHANNEL_2 /* PCB STEP=PE6/TIM9_CH2. */
#define STEP_TIMER_PSC     3359U /* 168 MHz / 3360 = 50 kHz; 1 Hz fits 16-bit TIM9. */
#define STEP_START_HZ      100U
#define STEP_APPROACH_HZ   25U
#define STEP_MAX_HZ        1000U
#define STEP_SETUP_MS      100U
#define STEP_SIGN_LEARN_COUNTS 32
#define STEP_ENCODER_COUNTS_PER_REV 4096U
#define STEP_MOVE_COUNTS   (STEP_ENCODER_COUNTS_PER_REV / 4U)
#define STEP_RAMP_COUNTS   128U
#define STEP_STALL_MS      2000U
#define STEP_TIMEOUT_MS    60000U
#define KEY_DEBOUNCE_MS    30U

/* One-shot power-on trial. EN high-active is an unverified hardware assumption.
 * Change STEP_TRIAL_ENABLE_ACTIVE_HIGH to 0 only for a confirmed low-active EN.
 * Set STEP_TRIAL_AUTOSTART to 0 to restore debugger-command-only startup.
 */
#define STEP_TRIAL_AUTOSTART          1U
#define STEP_TRIAL_ENABLE_ACTIVE_HIGH 1U
#define STEP_TRIAL_TARGET_HZ          200U

volatile uint32_t stepper_command = 0U;
/* Preconfigured at the user's request; this flag is not hardware verification. */
volatile uint32_t stepper_interface_confirmed = STEP_TRIAL_AUTOSTART;
volatile uint32_t stepper_enable_active_high = STEP_TRIAL_ENABLE_ACTIVE_HIGH;
volatile uint32_t stepper_target_hz = STEP_TRIAL_TARGET_HZ;
volatile uint32_t stepper_actual_hz = 0U;
volatile uint32_t stepper_state = 0U;
volatile uint32_t stepper_fault = 0U;
volatile uint32_t stepper_direction = 0U;
volatile uint32_t stepper_enable_level = 0U;
volatile uint32_t stepper_run_ms = 0U;
volatile uint32_t stepper_task_tick = 0U;
volatile int32_t stepper_encoder_position = 0;
volatile int32_t stepper_move_counts = 0;
volatile int32_t stepper_angle_mdeg = 0;
volatile int32_t stepper_error_counts = STEP_MOVE_COUNTS;
volatile uint32_t stepper_target_counts = STEP_MOVE_COUNTS;
volatile uint32_t stepper_move_done = 0U;
volatile uint32_t stepper_encoder_raw = 0U;
volatile int32_t stepper_encoder_delta = 0;
volatile uint32_t stepper_encoder_ab = 0U; /* bit0=A/PB6, bit1=B/PB7 */
volatile uint32_t stepper_feedback_age_ms = 0U;
volatile uint32_t stepper_stop_reason = 0U; /* 1=target,2=command,3=key,100+fault */
volatile int32_t stepper_encoder_direction = 0;
static int32_t best_progress;
static uint32_t setup_tick, run_tick, run_target_hz, last_motion_tick;
static uint16_t encoder_previous;
static int32_t move_origin, encoder_move_sign;
static uint8_t pwm_running, enable_known, enable_high;
static uint8_t test_initialized;
static uint8_t trial_autostart_pending;

typedef struct {
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState raw, stable;
  uint32_t changed_tick;
} TestKey;
static TestKey start_key, mode_key;

volatile StepperTraceBuffer stepper_trace;
_Static_assert(sizeof(StepperTraceSample) == 104U, "Trace wire format changed");
_Static_assert(sizeof(StepperTraceBuffer) == 106536U, "Trace buffer layout changed");
static uint32_t trace_last_tick, trace_previous_state, trace_previous_fault;
static int32_t trace_delta_peak;
static uint32_t trace_delta_abs_sum;

static void Pulse_PinMode(uint32_t mode)
{
  GPIO_InitTypeDef cfg = {0};
  HAL_GPIO_WritePin(STEP_PULSE_GPIO_Port, STEP_PULSE_Pin, GPIO_PIN_RESET);
  cfg.Pin = STEP_PULSE_Pin;
  cfg.Mode = mode;
  cfg.Pull = GPIO_PULLDOWN;
  cfg.Speed = GPIO_SPEED_FREQ_LOW;
  cfg.Alternate = GPIO_AF3_TIM9;
  HAL_GPIO_Init(STEP_PULSE_GPIO_Port, &cfg);
}

static void Enable_Write(uint8_t on)
{
  uint8_t level = on ? enable_high : (uint8_t)!enable_high;
  stepper_enable_level = level;
  HAL_GPIO_WritePin(STEP_EN_GPIO_Port, STEP_EN_Pin,
                   level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Stepper_TestEmergencyStop(void)
{
  if (test_initialized == 0U) return;
  __HAL_TIM_SET_COMPARE(&htim9, STEP_TIMER_CHANNEL, 0U);
  if (pwm_running) (void)HAL_TIM_PWM_Stop(&htim9, STEP_TIMER_CHANNEL);
  pwm_running = 0U;
  /* GPIO low is deterministic even if a stopped timer would leave AF floating. */
  Pulse_PinMode(GPIO_MODE_OUTPUT_PP);
  if (enable_known) Enable_Write(0U);
  stepper_actual_hz = 0U;
}

static void PositionStop(void)
{
  /* Normal completion keeps torque; emergency stop/fault still disable EN. */
  __HAL_TIM_SET_COMPARE(&htim9, STEP_TIMER_CHANNEL, 0U);
  if (pwm_running) (void)HAL_TIM_PWM_Stop(&htim9, STEP_TIMER_CHANNEL);
  pwm_running = 0U;
  Pulse_PinMode(GPIO_MODE_OUTPUT_PP);
  stepper_actual_hz = 0U;
  stepper_state = 0U;
  stepper_move_done = 1U;
  stepper_stop_reason = 1U;
}

static void Stop(void)
{
  Stepper_TestEmergencyStop();
  stepper_state = 0U;
}

static void Fault(uint32_t code)
{
  Stepper_TestEmergencyStop();
  stepper_fault = code;
  stepper_state = 4U;
  stepper_stop_reason = 100U + code;
}

static uint8_t Limits_Active(void)
{
  return HAL_GPIO_ReadPin(LIMIT_HOME_GPIO_Port, LIMIT_HOME_Pin) == GPIO_PIN_RESET
      || HAL_GPIO_ReadPin(LIMIT_UPPER_GPIO_Port, LIMIT_UPPER_Pin) == GPIO_PIN_RESET;
}

static uint8_t Clock_Valid(void)
{
  RCC_ClkInitTypeDef clk;
  uint32_t latency;
  HAL_RCC_GetClockConfig(&clk, &latency);
  uint32_t timer_clock = HAL_RCC_GetPCLK2Freq();
  if (clk.APB2CLKDivider != RCC_HCLK_DIV1) timer_clock *= 2U;
  return timer_clock / (htim9.Instance->PSC + 1U) == STEP_TICK_HZ;
}

static void SetFrequency(uint32_t hz)
{
  uint32_t period = (STEP_TICK_HZ + hz / 2U) / hz;
  /* ARR and CCR preload together at next update; no forced update while running. */
  SET_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
  __HAL_TIM_SET_AUTORELOAD(&htim9, period - 1U);
  __HAL_TIM_SET_COMPARE(&htim9, STEP_TIMER_CHANNEL, period / 2U);
  CLEAR_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
  stepper_actual_hz = STEP_TICK_HZ / period;
}

static void Key_Init(TestKey *key, GPIO_TypeDef *port, uint16_t pin, uint32_t now)
{
  key->port = port;
  key->pin = pin;
  key->raw = key->stable = HAL_GPIO_ReadPin(port, pin);
  key->changed_tick = now;
}

static uint8_t Key_Pressed(TestKey *key, uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(key->port, key->pin);
  if (sample != key->raw) {
    key->raw = sample;
    key->changed_tick = now;
  }
  if (key->stable != key->raw && now - key->changed_tick >= KEY_DEBOUNCE_MS) {
    key->stable = key->raw;
    return key->stable == GPIO_PIN_RESET;
  }
  return 0U;
}

static void RequestStart(uint32_t direction, uint32_t now)
{
  if (stepper_state != 0U) return; /* Stop fully before changing DIR. */
  if (stepper_interface_confirmed != 1U || !enable_known
      || stepper_enable_active_high != enable_high) {
    Fault(1U);
    return;
  }
  if (Limits_Active()) { Fault(2U); return; }
  if (!Clock_Valid()) { Fault(5U); return; }
  if (stepper_target_hz < STEP_START_HZ || stepper_target_hz > STEP_MAX_HZ) {
    Fault(4U);
    return;
  }
  if (stepper_target_counts != STEP_MOVE_COUNTS) { Fault(4U); return; }
  move_origin = stepper_encoder_position;
  encoder_move_sign = 0;
  stepper_move_counts = 0;
  stepper_angle_mdeg = 0;
  stepper_error_counts = STEP_MOVE_COUNTS;
  stepper_move_done = 0U;
  stepper_stop_reason = 0U;
  stepper_encoder_direction = 0;
  stepper_feedback_age_ms = 0U;
  best_progress = 0;
  run_target_hz = stepper_target_hz; /* Keep this run's ramp endpoints fixed. */
  stepper_direction = direction ? 1U : 0U;
  HAL_GPIO_WritePin(STEP_DIR_GPIO_Port, STEP_DIR_Pin,
                   direction ? GPIO_PIN_SET : GPIO_PIN_RESET);
  Enable_Write(1U);
  setup_tick = now;
  stepper_run_ms = 0U;
  stepper_state = 1U;
}

void Stepper_TestInit(void)
{
  stepper_trace.magic = 0x53545054U;
  stepper_trace.version = 1U;
  stepper_trace.capacity = STEPPER_TRACE_CAPACITY;
  stepper_trace.sample_ms = STEPPER_TRACE_SAMPLE_MS;
  stepper_trace.record_bytes = sizeof(StepperTraceSample);
  stepper_trace.firmware_tag = 0x20261005U;
  __HAL_DBGMCU_FREEZE_TIM9();
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  __HAL_TIM_SET_COMPARE(&htim9, STEP_TIMER_CHANNEL, 0U);
  /* A 1 MHz counter cannot generate below ~15.3 Hz with 16-bit TIM9.
   * Use 50 kHz so the deceleration can reach 1 Hz before disabling pulses.
   * PSC is loaded by the update event immediately before PWM starts.
   */
  htim9.Init.Prescaler = STEP_TIMER_PSC;
  htim9.Instance->PSC = STEP_TIMER_PSC;
  SET_BIT(htim9.Instance->CR1, TIM_CR1_ARPE);
  SET_BIT(htim9.Instance->CCMR1, TIM_CCMR1_OC2PE);
  Pulse_PinMode(GPIO_MODE_OUTPUT_PP);
  test_initialized = 1U;
  __HAL_DBGMCU_FREEZE_TIM4();
  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  encoder_previous = 0U;
  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) {
    Fault(3U);
    return;
  }
  uint32_t now = HAL_GetTick();
  trial_autostart_pending = STEP_TRIAL_AUTOSTART;
  Key_Init(&start_key, KEY_START_GPIO_Port, KEY_START_Pin, now);
  Key_Init(&mode_key, KEY_MODE_GPIO_Port, KEY_MODE_Pin, now);
}

/* GDB breaks here after the motor is already stopped, exports stepper_trace,
 * and immediately resumes. No UART, second ST-LINK session or motor commands.
 */
__attribute__((noinline)) void Stepper_TraceRunFinished(void)
{
  __asm volatile ("nop" ::: "memory");
}

void Stepper_TraceTask(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t state = stepper_state;
  uint8_t active = state >= 1U && state <= 3U;
  uint8_t was_active = trace_previous_state >= 1U && trace_previous_state <= 3U;
  uint8_t starting = active && !was_active;
  uint8_t ending = !active && was_active;
  uint8_t changed = state != trace_previous_state || stepper_fault != trace_previous_fault;
  if (starting) {
    stepper_trace.count = 0U;
    stepper_trace.write_index = 0U;
    stepper_trace.finished = 0U;
    stepper_trace.run_id++;
    trace_delta_peak = 0;
    trace_delta_abs_sum = 0U;
  }
  int32_t delta = stepper_encoder_delta;
  uint32_t magnitude = delta >= 0 ? (uint32_t)delta : (uint32_t)-delta;
  uint32_t peak_magnitude = trace_delta_peak >= 0 ? (uint32_t)trace_delta_peak
                                                : (uint32_t)-trace_delta_peak;
  if (magnitude > peak_magnitude) trace_delta_peak = delta;
  trace_delta_abs_sum += magnitude;
  if (starting || ending || changed || (active && now - trace_last_tick >= STEPPER_TRACE_SAMPLE_MS)) {
    volatile StepperTraceSample *sample = &stepper_trace.samples[stepper_trace.write_index];
    sample->tick = now;
    sample->state = state;
    sample->fault = stepper_fault;
    sample->stop_reason = stepper_stop_reason;
    sample->run_ms = stepper_run_ms;
    sample->encoder_raw = stepper_encoder_raw;
    sample->encoder_delta = stepper_encoder_delta;
    sample->encoder_position = stepper_encoder_position;
    sample->move_counts = stepper_move_counts;
    sample->angle_mdeg = stepper_angle_mdeg;
    sample->error_counts = stepper_error_counts;
    sample->actual_hz = stepper_actual_hz;
    sample->peak_hz = stepper_target_hz;
    sample->target_counts = stepper_target_counts;
    sample->enable_level = stepper_enable_level;
    sample->direction = stepper_direction;
    sample->encoder_ab = stepper_encoder_ab;
    sample->feedback_age_ms = stepper_feedback_age_ms;
    sample->encoder_direction = stepper_encoder_direction;
    sample->limits = (HAL_GPIO_ReadPin(LIMIT_HOME_GPIO_Port, LIMIT_HOME_Pin) == GPIO_PIN_RESET ? 1U : 0U)
                   | (HAL_GPIO_ReadPin(LIMIT_UPPER_GPIO_Port, LIMIT_UPPER_Pin) == GPIO_PIN_RESET ? 2U : 0U);
    sample->move_done = stepper_move_done;
    sample->origin = move_origin;
    sample->delta_peak = trace_delta_peak;
    sample->delta_abs_sum = trace_delta_abs_sum;
    sample->interface_confirmed = stepper_interface_confirmed;
    sample->task_tick = stepper_task_tick;
    stepper_trace.write_index = (stepper_trace.write_index + 1U) % STEPPER_TRACE_CAPACITY;
    stepper_trace.count++;
    trace_last_tick = now;
    trace_delta_peak = 0;
    trace_delta_abs_sum = 0U;
  }
  trace_previous_state = state;
  trace_previous_fault = stepper_fault;
  if (ending || (!active && changed && state == 4U)) {
    stepper_trace.finished = 1U;
    Stepper_TraceRunFinished();
  }
}

void Stepper_TestTask(void)
{
  uint32_t now = HAL_GetTick();
  stepper_task_tick = now;
  uint16_t encoder_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  uint16_t wrapped_delta = (uint16_t)(encoder_now - encoder_previous);
  int32_t encoder_delta = wrapped_delta <= 32767U ? (int32_t)wrapped_delta
                         : (int32_t)wrapped_delta - 65536;
  encoder_previous = encoder_now;
  stepper_encoder_position += encoder_delta;
  stepper_encoder_raw = encoder_now;
  stepper_encoder_delta = encoder_delta;
  stepper_encoder_ab = (HAL_GPIO_ReadPin(ENC_STEP_A_GPIO_Port, ENC_STEP_A_Pin)
                       == GPIO_PIN_SET ? 1U : 0U)
                    | (HAL_GPIO_ReadPin(ENC_STEP_B_GPIO_Port, ENC_STEP_B_Pin)
                       == GPIO_PIN_SET ? 2U : 0U);
  uint32_t command = stepper_command;
  stepper_command = 0U;
  /* Once configured, snapshot EN polarity until reset: never change live polarity. */
  if (!enable_known && stepper_interface_confirmed == 1U
      && stepper_enable_active_high <= 1U) {
    enable_high = (uint8_t)stepper_enable_active_high;
    enable_known = 1U;
    Enable_Write(0U);
  }
  uint8_t start = Key_Pressed(&start_key, now);
  uint8_t mode = Key_Pressed(&mode_key, now);
  /* Any manual command/key cancels the pending automatic trial, including STOP.
   * Consume before RequestStart so a rejected start cannot retry by itself.
   */
  if (command != 0U || start || mode || stepper_state != 0U) {
    trial_autostart_pending = 0U;
  }
  if (trial_autostart_pending) {
    trial_autostart_pending = 0U;
    command = 1U;
  }
  if (mode && stepper_state == 0U) {
    stepper_target_hz = stepper_target_hz == 200U ? 400U
                      : stepper_target_hz == 400U ? 800U : 200U;
  }
  if (command == 3U) {
    Stepper_TestEmergencyStop();
    if (stepper_state != 4U) stepper_state = 0U;
    if (stepper_fault == 0U) stepper_stop_reason = 2U;
    return;
  }
  if (command == 4U && stepper_state == 4U) {
    if (Limits_Active()) return;
    stepper_fault = 0U;
    Stop();
    return;
  }
  if (stepper_state == 4U) return;
  if (stepper_state != 0U) {
    if (stepper_interface_confirmed != 1U
        || stepper_enable_active_high != enable_high) { Fault(1U); return; }
    if (Limits_Active()) { Fault(2U); return; }
    if (stepper_target_hz < STEP_START_HZ || stepper_target_hz > STEP_MAX_HZ) {
      Fault(4U); return;
    }
  }
  if (start) {
    if (stepper_state != 0U) { Stop(); stepper_stop_reason = 3U; return; }
    RequestStart(stepper_direction, now);
  }
  if (command == 1U || command == 2U) RequestStart(command == 2U, now);
  if (stepper_state == 1U && now - setup_tick >= STEP_SETUP_MS) {
    /* EN may align the rotor before any STEP pulse. Exclude that alignment
     * from the target and from A/B direction learning; only learn while moving.
     */
    move_origin = stepper_encoder_position;
    encoder_move_sign = 0;
    SetFrequency(STEP_START_HZ);
    htim9.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim9, 0U);
    Pulse_PinMode(GPIO_MODE_AF_PP);
    if (HAL_TIM_PWM_Start(&htim9, STEP_TIMER_CHANNEL) != HAL_OK) {
      Fault(3U); return;
    }
    pwm_running = 1U;
    run_tick = last_motion_tick = now;
    stepper_state = 2U;
  }
  if (stepper_state == 2U || stepper_state == 3U) {
    stepper_run_ms = now - run_tick;
    int32_t displacement = stepper_encoder_position - move_origin;
    /* Learn A/B sign after meaningful motion; wiring may swap count direction.
     * Each command moves one relative quarter turn in the selected DIR.
     */
    if (encoder_move_sign == 0 && (displacement >= STEP_SIGN_LEARN_COUNTS
                                 || displacement <= -STEP_SIGN_LEARN_COUNTS)) {
      encoder_move_sign = displacement > 0 ? 1 : -1;
      stepper_encoder_direction = encoder_move_sign;
    }
    stepper_move_counts = encoder_move_sign != 0 ? encoder_move_sign * displacement
                         : (displacement >= 0 ? displacement : -displacement);
    stepper_angle_mdeg = (int32_t)(((int64_t)stepper_move_counts * 360000)
                                  / STEP_ENCODER_COUNTS_PER_REV);
    stepper_error_counts = (int32_t)STEP_MOVE_COUNTS - stepper_move_counts;
    if (stepper_error_counts <= 0) { PositionStop(); return; }
    if (stepper_move_counts < -16) { Fault(8U); return; }
    /* Require forward progress, rather than let encoder chatter reset timeout. */
    if (stepper_move_counts >= best_progress + 4) {
      best_progress = stepper_move_counts;
      last_motion_tick = now;
    }
    stepper_feedback_age_ms = now - last_motion_tick;
    if (now - last_motion_tick >= STEP_STALL_MS) { Fault(6U); return; }
    if (stepper_run_ms >= STEP_TIMEOUT_MS) { Fault(7U); return; }
    uint32_t progress = stepper_move_counts > 0 ? (uint32_t)stepper_move_counts : 0U;
    uint32_t remaining = (uint32_t)stepper_error_counts;
    stepper_state = remaining <= STEP_RAMP_COUNTS ? 3U : 2U;
    uint32_t hz;
    if (stepper_state == 3U) {
      hz = STEP_APPROACH_HZ
           + ((run_target_hz - STEP_APPROACH_HZ) * remaining) / STEP_RAMP_COUNTS;
    } else {
      if (progress > STEP_RAMP_COUNTS) progress = STEP_RAMP_COUNTS;
      hz = STEP_START_HZ
           + ((run_target_hz - STEP_START_HZ) * progress) / STEP_RAMP_COUNTS;
    }
    /* Compare timer periods, since actual_hz is integer-rounded feedback. */
    uint32_t period = (STEP_TICK_HZ + hz / 2U) / hz;
    if (__HAL_TIM_GET_AUTORELOAD(&htim9) != period - 1U) SetFrequency(hz);
  }
}
