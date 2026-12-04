#include "stepper_position.h"
#include "stepper.h"
#include "absolute_reference.h"
#include <math.h>

#define AXIS_MAX_TARGET_DEG       90.0f
#define AXIS_TOLERANCE_DEG        1.0f
#define AXIS_MOVE_TIMEOUT_MS      60000U
#define AXIS_NO_FEEDBACK_MS       2000U
#define AXIS_CPR_MIN              64U
#define AXIS_CPR_MAX              1000000U

volatile uint32_t axis_command = AXIS_CMD_NONE;
volatile float axis_target_deg = 0.0f;
volatile uint32_t axis_speed_hz = 20U;
volatile uint32_t axis_encoder_cpr = 0U;
volatile int32_t axis_encoder_sign = 1;
volatile uint32_t axis_positive_dir = 0U;
volatile float axis_calibration_degrees = 360.0f;
volatile uint32_t axis_state = AXIS_FREE;
volatile uint32_t axis_result = AXIS_OK;
volatile uint32_t axis_zero_valid = 0U;
volatile uint32_t axis_scale_valid = 0U;
volatile uint32_t axis_feedback_source = 0U;
volatile uint32_t axis_feedback_cpr = 0U;
volatile int64_t axis_zero_count = 0;
volatile int64_t axis_relative_count = 0;
volatile int64_t axis_calibration_counts = 0;
volatile float axis_angle_deg = 0.0f;

static int64_t calibration_start;
static int64_t goal;
static int64_t tolerance;
static int64_t pulse_start_position;
static int64_t progress_position;
static int32_t move_sign;
static uint32_t move_tick;
static uint32_t progress_tick;
static uint32_t saved_cpr;
static int32_t saved_sign;
static uint32_t saved_positive_dir;
static uint32_t pulses_started;
static uint32_t reference_pending;
static uint32_t relative_move;
static int64_t move_origin;

static uint32_t FeedbackCPR(void)
{ return absolute_reference_configured ? ABS_COUNTS_PER_TURN : axis_encoder_cpr; }

static int64_t AbsCount(int64_t count)
{
  return count < 0 ? -count : count;
}

static void Fail(uint32_t reason)
{
  Stepper_Stop();
  axis_state = AXIS_FAULT;
  axis_result = reason;
  pulses_started = 0U;
}

static void StopAndHold(uint32_t result)
{
  Stepper_Hold();
  axis_state = stepper_driver_enabled ? AXIS_HOLDING
      : (axis_zero_valid ? AXIS_READY : AXIS_FREE);
  axis_result = result;
  pulses_started = 0U;
}

static int64_t UpdatePosition(void)
{
  int64_t raw = Stepper_ReadEncoder();
  if (absolute_reference_configured)
  {
    axis_feedback_source = 2U; /* PWM single-turn position; A/B raw counts remain separate. */
    axis_feedback_cpr = ABS_COUNTS_PER_TURN;
    axis_zero_valid = axis_scale_valid = absolute_record_valid && absolute_signal_valid;
    axis_relative_count = absolute_relative_counts;
    axis_angle_deg = absolute_relative_deg;
    if (reference_pending && axis_zero_valid)
    { axis_state = AXIS_READY; reference_pending = 0U; }
    return raw;
  }
  axis_feedback_source = 1U;
  axis_feedback_cpr = axis_encoder_cpr;
  axis_scale_valid = ((axis_encoder_cpr >= AXIS_CPR_MIN)
      && (axis_encoder_cpr <= AXIS_CPR_MAX)
      && ((axis_encoder_sign == 1) || (axis_encoder_sign == -1)));
  if (axis_zero_valid != 0U)
  {
    axis_relative_count = raw - axis_zero_count;
    if (axis_encoder_sign == -1) axis_relative_count = -axis_relative_count;
    axis_angle_deg = axis_scale_valid
        ? ((float)axis_relative_count * 360.0f / (float)axis_encoder_cpr) : 0.0f;
  }
  else
  {
    axis_relative_count = 0;
    axis_angle_deg = 0.0f;
  }
  return raw;
}

static int64_t MovePosition(void)
{
  if (!relative_move) return axis_relative_count;
  int64_t position = axis_relative_count - move_origin;
  if (absolute_reference_configured)
  {
    const int64_t half_turn = ABS_COUNTS_PER_TURN / 2;
    if (position < -half_turn) position += ABS_COUNTS_PER_TURN;
    else if (position > half_turn) position -= ABS_COUNTS_PER_TURN;
  }
  return position;
}

static void BeginMove(uint32_t now, uint32_t relative)
{
  float target = axis_target_deg;
  float limit = relative ? 179.0f : AXIS_MAX_TARGET_DEG;
  float scaled;
  uint32_t cpr = FeedbackCPR();
  int64_t error;
  Stepper_Hold(); /* Stop an existing move without dropping an existing hold. */
  if (axis_zero_valid == 0U) { Fail(AXIS_ERR_ZERO); return; }
  if (axis_scale_valid == 0U) { Fail(AXIS_ERR_SCALE); return; }
  if (!isfinite(target) || (target < -limit)
      || (target > limit) || (axis_positive_dir > 1U)
      || (axis_speed_hz < 20U) || (axis_speed_hz > 100U))
  { Fail(AXIS_ERR_TARGET); return; }
  /* This controller's accepted operating window is +/-90 motor-shaft degrees.
   * Do not guess a branch for a position outside that window after power loss. */
  if (!relative && absolute_reference_configured && (AbsCount(axis_relative_count) > 1036))
  { Fail(AXIS_ERR_TARGET); return; }
  relative_move = relative;
  move_origin = axis_relative_count;
  scaled = target * (float)cpr / 360.0f;
  goal = (int64_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
  tolerance = (int64_t)(AXIS_TOLERANCE_DEG * (float)cpr / 360.0f);
  if (tolerance < 1) tolerance = 1;
  error = goal - MovePosition();
  /* Do not command a long multi-turn return after manual displacement. */
  if (AbsCount(error) > (int64_t)cpr / 2)
  { Fail(AXIS_ERR_TARGET); return; }
  if (AbsCount(error) <= tolerance)
  { StopAndHold(AXIS_ARRIVED); return; }
  saved_cpr = cpr;
  saved_sign = axis_encoder_sign;
  saved_positive_dir = axis_positive_dir;
  move_sign = error > 0 ? 1 : -1;
  Stepper_SetDirection(move_sign > 0 ? axis_positive_dir : (1U - axis_positive_dir));
  Stepper_SetSpeed(axis_speed_hz);
  Stepper_Start();
  if (stepper_error != 0U) { Fail(AXIS_ERR_DRIVER); return; }
  move_tick = now;
  pulses_started = 0U;
  axis_state = AXIS_MOVING;
  axis_result = AXIS_OK;
}

void StepperPosition_Init(void)
{
  Stepper_Stop();
  axis_command = AXIS_CMD_NONE;
  reference_pending = absolute_reference_configured;
  axis_zero_valid = 0U;
  axis_zero_count = 0;
  axis_relative_count = 0;
  axis_angle_deg = 0.0f;
  axis_target_deg = 0.0f;
  axis_state = AXIS_FREE;
  axis_result = AXIS_OK;
  pulses_started = 0U;
  (void)UpdatePosition();
}

void StepperPosition_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t command = axis_command;
  int64_t raw = UpdatePosition();
  int64_t error;
  int64_t move_position;
  /* Do not clear a new debugger command if it arrived after a zero-valued read. */
  if (command != AXIS_CMD_NONE) axis_command = AXIS_CMD_NONE;

  switch (command)
  {
    case AXIS_CMD_NONE: break;
    case AXIS_CMD_FREE:
      Stepper_Stop();
      axis_state = AXIS_FREE;
      axis_result = AXIS_OK;
      break;
    case AXIS_CMD_ZERO:
      if (absolute_reference_configured)
      { StopAndHold(AXIS_ERR_REFERENCE_LOCKED); break; }
      /* No lock/STEP: the horizontal pose is captured without automatic motion. */
      Stepper_Stop();
      axis_zero_count = raw;
      axis_zero_valid = 1U;
      axis_relative_count = 0;
      axis_angle_deg = 0.0f;
      axis_target_deg = 0.0f;
      axis_state = AXIS_READY;
      axis_result = AXIS_OK;
      break;
    case AXIS_CMD_MOVE: BeginMove(now, 0U); break;
    case AXIS_CMD_MOVE_RELATIVE: BeginMove(now, 1U); break;
    case AXIS_CMD_STOP_HOLD: StopAndHold(AXIS_OK); break;
    case AXIS_CMD_CAL_BEGIN:
      if (absolute_reference_configured)
      { StopAndHold(AXIS_ERR_REFERENCE_LOCKED); break; }
      Stepper_Stop();
      calibration_start = raw;
      axis_calibration_counts = 0;
      axis_zero_valid = 0U;
      axis_encoder_cpr = 0U;
      axis_state = AXIS_CALIBRATING;
      axis_result = AXIS_OK;
      break;
    case AXIS_CMD_CAL_END:
    {
      float degrees = axis_calibration_degrees;
      if (absolute_reference_configured)
      { StopAndHold(AXIS_ERR_REFERENCE_LOCKED); break; }
      float cpr;
      if (axis_state != AXIS_CALIBRATING)
      { Fail(AXIS_ERR_CALIBRATION); break; }
      axis_calibration_counts = raw - calibration_start;
      if (!isfinite(degrees) || (degrees < 5.0f) || (degrees > 3600.0f)
          || (AbsCount(axis_calibration_counts) < 8)
          || (AbsCount(axis_calibration_counts) > 10000000))
      { Fail(AXIS_ERR_CALIBRATION); break; }
      cpr = (float)AbsCount(axis_calibration_counts) * 360.0f / degrees;
      if ((cpr < (float)AXIS_CPR_MIN) || (cpr > (float)AXIS_CPR_MAX))
      { Fail(AXIS_ERR_CALIBRATION); break; }
      axis_encoder_cpr = (uint32_t)(cpr + 0.5f);
      axis_encoder_sign = axis_calibration_counts > 0 ? 1 : -1;
      axis_state = AXIS_FREE;
      axis_result = AXIS_OK;
      break;
    }
    case AXIS_CMD_CLEAR:
      Stepper_Stop();
      Stepper_ClearFault();
      axis_state = axis_zero_valid ? AXIS_READY : AXIS_FREE;
      axis_result = stepper_error ? AXIS_ERR_DRIVER : AXIS_OK;
      break;
    default: Fail(AXIS_ERR_COMMAND); break;
  }
  (void)UpdatePosition();
  if (stepper_error != 0U) { Fail(AXIS_ERR_DRIVER); return; }
  if (axis_state != AXIS_MOVING) return;
  if (absolute_reference_configured && !axis_zero_valid)
  { Fail(AXIS_ERR_ABSOLUTE_SIGNAL); return; }
  if ((saved_cpr != FeedbackCPR()) || (saved_sign != axis_encoder_sign)
      || (saved_positive_dir != axis_positive_dir))
  { Fail(AXIS_ERR_CONFIG_CHANGED); return; }
  if ((uint32_t)(now - move_tick) >= AXIS_MOVE_TIMEOUT_MS)
  { Fail(AXIS_ERR_TIMEOUT); return; }
  move_position = MovePosition();
  error = goal - move_position;
  if (AbsCount(error) <= tolerance)
  { StopAndHold(AXIS_ARRIVED); return; }
  if ((error > 0 ? 1 : -1) != move_sign)
  { StopAndHold(AXIS_ERR_OVERSHOOT); return; }
  if ((stepper_run_request == 0U) && (stepper_state == STEPPER_STOPPED))
  { StopAndHold(AXIS_OK); return; }
  if (stepper_state != STEPPER_RUNNING) return;
  if (pulses_started == 0U)
  {
    pulse_start_position = move_position;
    progress_position = move_position;
    progress_tick = now;
    pulses_started = 1U;
  }
  if ((move_position - pulse_start_position) * move_sign < -2)
  { Fail(AXIS_ERR_DIRECTION); return; }
  if (AbsCount(move_position - progress_position) >= 2)
  {
    progress_position = move_position;
    progress_tick = now;
  }
  else if ((uint32_t)(now - progress_tick) >= AXIS_NO_FEEDBACK_MS)
  { Fail(AXIS_ERR_NO_FEEDBACK); }
}
