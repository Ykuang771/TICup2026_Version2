#include "wheel_test.h"
#include "main.h"
#include "tim.h"

#define SAMPLE_MS 20U
#define RAMP_MS 500U
#define MAX_PWM 500U
#define AUTOSTART_DELAY_MS 3000U
#define AUTOSTART_COMMAND 5U /* Both wheels; reset starts a new trial. */

volatile uint32_t wheels_command = 0U;
/* Autostart explicitly requested by the user; not an electrical measurement. */
volatile uint32_t wheels_interface_confirmed = 1U;
volatile uint32_t wheels_pwm_permille = 300U;
volatile uint32_t wheels_run_ms = 3000U;
/* Open-loop trim: residual left drift, so reduce right duty by 5% relative. */
volatile uint32_t wheel_left_pwm_trim_permille = 1000U;
volatile uint32_t wheel_right_pwm_trim_permille = 950U;
volatile uint32_t wheels_state, wheels_fault, wheels_elapsed_ms;
volatile uint32_t wheels_task_tick, wheels_sample_ms, wheels_stby;
/* Invert the right channel: user observed opposite chassis travel directions. */
volatile int32_t wheel_left_motor_sign = 1, wheel_right_motor_sign = -1;
volatile int32_t wheel_left_encoder_sign = 1, wheel_right_encoder_sign = 1;
volatile uint32_t wheel_left_encoder_raw, wheel_right_encoder_raw;
volatile int32_t wheel_left_encoder_delta, wheel_right_encoder_delta;
volatile int64_t wheel_left_position, wheel_right_position;
volatile int32_t wheel_left_counts_per_second, wheel_right_counts_per_second;
volatile int32_t wheel_left_pwm, wheel_right_pwm;
volatile uint32_t wheels_trial_started, wheels_trial_done;

static uint32_t previous_left, previous_right, sample_tick, run_tick;
static uint32_t run_duty, run_duration;
static uint32_t run_left_trim, run_right_trim;
static int32_t left_direction, right_direction;
static uint32_t initialized;
static uint32_t autostart_tick, autostart_pending;

void Wheel_TestEmergencyStop(void)
{
  /* Also callable before HAL handles have been initialized. */
  if ((RCC->AHB1ENR & RCC_AHB1ENR_GPIODEN) != 0U)
    GPIOD->BSRR = (uint32_t)(MOTOR_STBY_Pin | MOTOR_L_IN1_Pin |
        MOTOR_L_IN2_Pin | MOTOR_R_IN1_Pin | MOTOR_R_IN2_Pin) << 16U;
  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
  {
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
  }
  wheels_stby = 0U;
  wheel_left_pwm = 0;
  wheel_right_pwm = 0;
}

static void fail(uint32_t code)
{
  Wheel_TestEmergencyStop();
  autostart_pending = 0U;
  wheels_trial_done = 1U;
  wheels_fault = code;
  wheels_state = 4U;
}

static uint32_t valid_sign(int32_t sign)
{
  return sign == 1 || sign == -1;
}

static void set_direction(int32_t left, int32_t right)
{
  HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin,
      left > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin,
      left < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin,
      right > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin,
      right < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void set_duty(uint32_t duty)
{
  uint32_t left_duty = duty * run_left_trim / 1000U;
  uint32_t right_duty = duty * run_right_trim / 1000U;
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
      left_direction != 0 ? period * left_duty / 1000U : 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,
      right_direction != 0 ? period * right_duty / 1000U : 0U);
  wheel_left_pwm = left_direction * (int32_t)left_duty;
  wheel_right_pwm = right_direction * (int32_t)right_duty;
}

static void sample_encoders(uint32_t now)
{
  uint32_t elapsed = now - sample_tick;
  if (elapsed < SAMPLE_MS) return;
  uint32_t left = __HAL_TIM_GET_COUNTER(&htim2);
  uint32_t right = __HAL_TIM_GET_COUNTER(&htim3);
  uint32_t ld = left - previous_left;
  uint32_t rd = (right - previous_right) & 0xffffU;
  int64_t left_delta = ld <= 0x7fffffffU ? (int64_t)ld : (int64_t)ld - 4294967296LL;
  int32_t right_delta = rd <= 0x7fffU ? (int32_t)rd : (int32_t)rd - 65536;
  int32_t ls = wheel_left_encoder_sign, rs = wheel_right_encoder_sign;
  if (!valid_sign(ls) || !valid_sign(rs)) { fail(4U); return; }
  /* A sample must contain less than half of the counter's range. */
  left_delta *= ls;
  right_delta *= rs;
  if (left_delta > INT32_MAX || left_delta < INT32_MIN) { fail(4U); return; }
  wheel_left_encoder_raw = left;
  wheel_right_encoder_raw = right;
  wheel_left_encoder_delta = (int32_t)left_delta;
  wheel_right_encoder_delta = right_delta;
  wheel_left_position += left_delta;
  wheel_right_position += right_delta;
  wheel_left_counts_per_second = (int32_t)(left_delta * 1000LL / elapsed);
  wheel_right_counts_per_second = (int32_t)((int64_t)right_delta * 1000LL / elapsed);
  wheels_sample_ms = elapsed;
  previous_left = left;
  previous_right = right;
  sample_tick = now;
}

void Wheel_TestInit(void)
{
  GPIO_InitTypeDef pin = {0};
  Wheel_TestEmergencyStop();
  /* Leave the stepper without STEP pulses in this test mode. */
  HAL_GPIO_WritePin(STEP_PULSE_GPIO_Port, STEP_PULSE_Pin, GPIO_PIN_RESET);
  pin.Pin = STEP_PULSE_Pin;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STEP_PULSE_GPIO_Port, &pin);
  if (htim1.Instance != TIM1 || htim2.Instance != TIM2 || htim3.Instance != TIM3 ||
      TIM1->ARR != 8399U || TIM1->PSC != 0U ||
      TIM2->ARR != 0xffffffffU || TIM3->ARR != 0xffffU)
  { fail(3U); return; }
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  __HAL_TIM_SET_COUNTER(&htim3, 0U);
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
  { fail(2U); return; }
  previous_left = __HAL_TIM_GET_COUNTER(&htim2);
  previous_right = __HAL_TIM_GET_COUNTER(&htim3);
  sample_tick = HAL_GetTick();
  autostart_tick = sample_tick;
  autostart_pending = 1U;
  initialized = 1U;
}

void Wheel_TestTask(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t command = wheels_command;
  wheels_task_tick++;
  if (!initialized) { wheels_command = 0U; return; }
  sample_encoders(now);
  /* Queue exactly once. An explicit command cancels the scheduled trial. */
  if (command != 0U) autostart_pending = 0U;
  if (autostart_pending && wheels_fault == 0U &&
      (now - autostart_tick) >= AUTOSTART_DELAY_MS)
  {
    autostart_pending = 0U;
    command = AUTOSTART_COMMAND;
  }
  if (command != 0U)
  {
    wheels_command = 0U;
    if (command == 7U)
    {
      Wheel_TestEmergencyStop();
      wheels_trial_done = 1U;
      if (wheels_fault == 0U) wheels_state = 0U;
      return;
    }
    if (command == 9U)
    {
      Wheel_TestEmergencyStop();
      wheels_fault = 0U;
      wheels_state = 0U;
      return;
    }
    if (wheels_fault != 0U) return;
    if (wheels_state != 0U) { fail(5U); return; }
    if (command == 8U)
    {
      wheel_left_position = 0;
      wheel_right_position = 0;
      return;
    }
    if (command > 6U) { fail(4U); return; }
    if (wheels_interface_confirmed != 1U) { fail(1U); return; }
    uint32_t duty = wheels_pwm_permille, duration = wheels_run_ms;
    uint32_t lt = wheel_left_pwm_trim_permille, rt = wheel_right_pwm_trim_permille;
    int32_t lm = wheel_left_motor_sign, rm = wheel_right_motor_sign;
    if (duty == 0U || duty > MAX_PWM || duration < 1200U || duration > 10000U ||
        lt == 0U || lt > 1000U || rt == 0U || rt > 1000U ||
        !valid_sign(lm) || !valid_sign(rm)) { fail(4U); return; }
    run_duty = duty;
    run_duration = duration;
    run_left_trim = lt;
    run_right_trim = rt;
    left_direction = (command == 1U || command == 5U) ? lm :
        (command == 2U || command == 6U) ? -lm : 0;
    right_direction = (command == 3U || command == 5U) ? rm :
        (command == 4U || command == 6U) ? -rm : 0;
    set_duty(0U);
    set_direction(left_direction, right_direction);
    /* Start with zero PWM. Direction setup settles during the ramp. */
    HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
    wheels_stby = 1U;
    run_tick = now;
    wheels_trial_started = 1U;
    wheels_trial_done = 0U;
    wheels_elapsed_ms = 0U;
    wheels_state = 1U;
  }
  if (wheels_state >= 1U && wheels_state <= 3U)
  {
    if (wheels_interface_confirmed != 1U) { fail(1U); return; }
    uint32_t elapsed = now - run_tick;
    wheels_elapsed_ms = elapsed;
    if (elapsed >= run_duration)
    {
      Wheel_TestEmergencyStop();
      wheels_trial_done = 1U;
      wheels_state = 0U;
    }
    else if (elapsed < RAMP_MS)
    {
      wheels_state = 1U;
      set_duty(run_duty * elapsed / RAMP_MS);
    }
    else if (elapsed >= run_duration - RAMP_MS)
    {
      wheels_state = 3U;
      set_duty(run_duty * (run_duration - elapsed) / RAMP_MS);
    }
    else
    {
      wheels_state = 2U;
      set_duty(run_duty);
    }
  }
}

void Wheel_DriveInit(void)
{
  Wheel_TestInit();
  autostart_pending = 0U;
}

void Wheel_DriveTask(void)
{
  wheels_task_tick++;
  if (initialized) sample_encoders(HAL_GetTick());
}

void Wheel_DriveForward(uint32_t left, uint32_t right)
{
  if (!initialized || wheels_fault != 0U) { Wheel_TestEmergencyStop(); return; }
  uint32_t lt = wheel_left_pwm_trim_permille, rt = wheel_right_pwm_trim_permille;
  int32_t lm = wheel_left_motor_sign, rm = wheel_right_motor_sign;
  if (left > WHEEL_DRIVE_MAX_PWM || right > WHEEL_DRIVE_MAX_PWM || lt == 0U || lt > 1000U ||
      rt == 0U || rt > 1000U || !valid_sign(lm) || !valid_sign(rm))
  { fail(4U); return; }
  if (left == 0U && right == 0U)
  {
    Wheel_TestEmergencyStop();
    wheels_state = 0U;
    return;
  }
  left = left * lt / 1000U;
  right = right * rt / 1000U;
  set_direction(left != 0U ? lm : 0, right != 0U ? rm : 0);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, period * left / 1000U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, period * right / 1000U);
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
  wheel_left_pwm = lm * (int32_t)left;
  wheel_right_pwm = rm * (int32_t)right;
  wheels_stby = 1U;
  wheels_state = 2U;
}

void Wheel_DriveBrake(void)
{
  if (!initialized || wheels_fault != 0U) { Wheel_TestEmergencyStop(); return; }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
  /* TB6612FNG short brake: STBY high, both direction inputs high. */
  GPIOD->BSRR = MOTOR_L_IN1_Pin | MOTOR_L_IN2_Pin | MOTOR_R_IN1_Pin |
                MOTOR_R_IN2_Pin | MOTOR_STBY_Pin;
  wheel_left_pwm = wheel_right_pwm = 0;
  wheels_stby = 1U;
}
