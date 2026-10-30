#include "line_follow.h"
#include "gray_mux.h"
#include "wheel_test.h"
#include "main.h"
#include "tim.h"

/* state: 0 idle, 1 following, 2 stopped by button, 3 line lost,
 * 4 all sensors active (intersection/ambiguous), 5 fault.
 * fault: 2 PWM init, 3 scan stale, 4 invalid parameters. */
volatile uint32_t line_state, line_fault, line_mask, line_left_duty, line_right_duty;
volatile int32_t line_error; /* -350..350; negative = line left */
static uint32_t seen_scan, last_scan_tick, run_tick;
static uint32_t button_raw, button_stable, button_changed;
static uint32_t autostart_tick, autostart_pending;
#define AUTOSTART_DELAY_MS 3000U
#define DEBOUNCE_MS 30U
#define SCAN_TIMEOUT_MS 100U
#define RAMP_MS 500U
#define BASE_DUTY 180U
#define MAX_CORRECTION 70
#define RIGHT_TRIM 950U

static void stop(uint32_t state, uint32_t fault)
{
  Wheel_TestEmergencyStop();
  line_left_duty = line_right_duty = 0U;
  line_state = state; line_fault = fault; autostart_pending = 0U;
}

void LineFollow_Init(void)
{
  Wheel_TestEmergencyStop();
  line_state = 0U; line_fault = 0U;
  seen_scan = gray_scan_count; last_scan_tick = HAL_GetTick();
  button_raw = button_stable = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin) == GPIO_PIN_RESET;
  button_changed = HAL_GetTick();
  autostart_tick = button_changed; autostart_pending = 1U;
  if (TIM1->ARR != 8399U || TIM1->PSC != 0U ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
    stop(5U, 2U);
}

static void drive(int32_t error, uint32_t now)
{
  int32_t correction = error * MAX_CORRECTION / 350;
  uint32_t ramp = now - run_tick;
  if (ramp > RAMP_MS) ramp = RAMP_MS;
  /* Positive error means the line is right: speed up left, slow right. */
  uint32_t left = (uint32_t)((int32_t)BASE_DUTY + correction) * ramp / RAMP_MS;
  uint32_t right = (uint32_t)((int32_t)BASE_DUTY - correction) * RIGHT_TRIM / 1000U * ramp / RAMP_MS;
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, period * left / 1000U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, period * right / 1000U);
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
  line_left_duty = left; line_right_duty = right;
}

void LineFollow_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t raw = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin) == GPIO_PIN_RESET;
  if (raw != button_raw) { button_raw = raw; button_changed = now; }
  if (raw != button_stable && (now - button_changed) >= DEBOUNCE_MS)
  {
    button_stable = raw;
    if (raw && (line_state == 1U || autostart_pending))
    {
      stop(2U, 0U); return;
    }
  }
  if (autostart_pending && (now - autostart_tick) >= AUTOSTART_DELAY_MS)
  {
    autostart_pending = 0U;
    if (LINE_ACTIVE_LEVEL > 1U || LINE_CHANNEL_1_ON_LEFT > 1U) { stop(5U, 4U); return; }
    if (gray_scan_count == 0U || (now - last_scan_tick) > SCAN_TIMEOUT_MS) { stop(5U, 3U); return; }
    line_state = 1U; line_fault = 0U; run_tick = now;
    /* Wait for a fresh complete scan before enabling the motor. */
    seen_scan = gray_scan_count;
  }
  if (gray_scan_count != seen_scan)
  {
    seen_scan = gray_scan_count; last_scan_tick = now;
    uint32_t bits = gray_raw_bits & 0xffU;
    line_mask = LINE_ACTIVE_LEVEL ? bits : (~bits & 0xffU);
    int32_t sum = 0, count = 0;
    for (uint32_t n = 0; n < 8U; ++n)
      if (line_mask & (1U << n))
      {
        int32_t weight = (int32_t)n * 100 - 350;
        sum += LINE_CHANNEL_1_ON_LEFT ? weight : -weight;
        ++count;
      }
    line_error = count ? sum / count : 0;
    if (line_state == 1U)
    {
      if (count == 0) { stop(3U, 0U); return; }
      if (count == 8) { stop(4U, 0U); return; }
      drive(line_error, now);
    }
  }
  if (line_state == 1U && (now - last_scan_tick) > SCAN_TIMEOUT_MS) stop(5U, 3U);
}
