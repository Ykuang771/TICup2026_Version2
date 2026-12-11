#include "ball_beam.h"
#include "stepper.h"
#include "absolute_reference.h"
#include "vision_i2c.h"
#include "line_follow.h"
#include "wheel_test.h"
#include <math.h>
#include <string.h>

extern volatile uint32_t stepper_firmware_version;

#define CONTROL_MS              5U
#define BALL_TRACE_PERIOD_MS    70U /* 400 samples x 70 ms = 28 s full-lap trace */
#define QUALITY_MIN             30U
#define BALL_TARGET_LIMIT_CM    10.5f
#define BALL_MEAS_CLAMP_CM      14.0f
#define BALL_LOCK_FRESH_MS      500U
#define BALL_LOSS_GRACE_MS      180U
#define BALL_EDGE_LOSS_MS        55U
#define BALL_FRAME_HOLD_MS       80U
#define BALL_CENTER_COAST_MS    200U
#define BALL_CONTROL_FRESH_MS   100U
#define BALL_BLIND_RESCUE_MS   1500U
#define BALL_RECAPTURE_FRAMES     3U
#define BALL_RECAPTURE_TRAVEL_CM 1.0f
#define BALL_RECAPTURE_MAX_MS    650U
#define BALL_RECAPTURE_FADE_MS   180U
#define BALL_RECAPTURE_RETAIN    0.90f
#define BALL_FINISH_RELEASE_MS  800U
#define BALL_ENCODER_STALE_MS     40U
#define BALL_ENCODER_RECOVERY_MS 100U /* 32 good PWM frames can take about 66 ms. */
#define BALL_K_CM_S2_RAD        950.0f /* Calibrated from live acceleration traces. */
#define GRAVITY_CM_S2           980.0f
#define RAD_TO_DEG              57.2957795f
#define BALL_TILT_PER_ACCEL     (RAD_TO_DEG / BALL_K_CM_S2_RAD)
#define BALL_STOP_ACCEL_CM_S2   30.0f
#define BALL_POSITION_BAND_CM   0.15f
#define BALL_MOTOR_STOP_DEG     0.65f
#define BALL_NORMAL_STEP_HZ     1000U
#define BALL_JOG_MAX_MS          650U
#define BALL_JOG_TRAVEL_DEG      10.0f /* Motor shaft degrees from jog start. */

volatile uint32_t ball_stage, ball_error, ball_request;
volatile float ball_position_cm, ball_velocity_cm_s;
volatile float ball_reference_cm, ball_reference_velocity_cm_s;
volatile float ball_tilt_target_deg, ball_motor_target_deg;
volatile float ball_motor_angle_deg, ball_integral_cm_s2;

volatile uint32_t ball_target_locked, ball_has_valid_sample;
volatile uint32_t ball_encoder_waiting, ball_encoder_pause_events;
/* ST-Link bench jog request: +1 / -1 for DIR high / low, 2 to cancel. */
volatile int32_t ball_jog_request;
enum { JOG_IDLE, JOG_RUNNING, JOG_TIMED_OUT, JOG_TRAVEL_REACHED, JOG_INTERLOCK, JOG_CANCELLED };
volatile uint32_t ball_jog_state, ball_jog_elapsed_ms, ball_jog_peak_hz;
volatile float ball_jog_delta_deg;
static int32_t last_jog_request;
static uint32_t jog_start_tick;
static float jog_start_angle;
volatile float ball_locked_target_cm;
volatile float ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Outer ball loop and inner belt actuator position loop. Beam degrees below
 * are controller units, based on the nominal motor-to-beam calibration. */
volatile float ball_kp = 2.2f;
volatile float ball_kv = 5.2f;
volatile float ball_vel_limit_cm_s = 16.0f;
volatile float ball_ki_dist = 3.5f;
volatile float ball_ki_limit_cm_s2 = 26.0f;
volatile float ball_beam_limit_deg = 7.0f;
volatile float ball_beam_slew_deg_s = 50.0f;
volatile float ball_fast_slew_deg_s = 85.0f;
volatile uint32_t ball_fast_step_hz = BALL_MAX_STEP_HZ;
volatile float ball_near_tilt_deg = 1.8f;
volatile float ball_brake_lead_s = 0.22f;
volatile float ball_motor_servo_gain = 46.0f;
volatile float ball_motor_restart_deg = 1.3f;

/* Tunable launch & longitudinal acceleration feedforward parameters.
 * Positive camera cm is toward rear/right (+13 cm on launch).
 * Positive beam angle accelerates ball toward +cm, so launch compensation
 * uses negative tilt (ball_launch_sign = -1.0f) to lift the rear end. */
volatile uint32_t ball_launch_comp_enable = 1U;
volatile float ball_launch_sign = -1.0f;
volatile float ball_launch_kick_deg = 2.2f;
volatile uint32_t ball_launch_ramp_ms = 80U;
volatile uint32_t ball_launch_hold_ms = 900U;
volatile uint32_t ball_launch_decay_ms = 600U;
volatile float ball_accel_ff_gain = 1.45f;
volatile float ball_brake_ff_gain = 1.35f;
volatile float ball_accel_ff_deadband_cm_s2 = 6.0f;
volatile float ball_accel_ff_max_deg = 4.0f;
/* Measured lap: 46935 counts over 614.2 cm => ~76.42 counts/cm. */
volatile float ball_wheel_counts_per_cm = 76.42f;

/* Grow the rescue tilt after a direction is established from ball observations. */
volatile float ball_edge_loss_cm = 8.0f;
volatile float ball_edge_hint_cm = 9.0f;
volatile float ball_loss_rescue_tilt_deg = 3.8f;
volatile float ball_loss_rescue_max_deg = 8.5f;

volatile float ball_car_speed_cm_s, ball_car_accel_cm_s2;
volatile float ball_launch_ff_deg, ball_accel_ff_deg, ball_total_ff_deg;

volatile uint32_t ball_trace_count, ball_trace_saved_ok;
BallTraceSample ball_trace[BALL_TRACE_CAPACITY];
static uint32_t trace_dirty;

typedef struct {
  uint32_t count, online, valid, quality, camera_tick, received_tick;
  int32_t position;
} CameraSample;

enum { RECAPTURE_WAIT, RECAPTURE_CONFIRM, RECAPTURE_FADE };
static struct {
  uint32_t side, phase, phase_tick, frame, good_frames;
  float held_deg, start_cm;
} rescue_handoff;

static BallBeamCalibration calibration;
static uint32_t ball_control_tick;
static uint32_t camera_count, camera_tick, sample_tick, seen_any_valid;
static uint32_t encoder_count, ball_encoder_tick;
static uint32_t motor_reference_pending;
static uint32_t motor_monitor, motor_tick;
static int32_t motor_direction, backlash_direction;
static float estimate_x, estimate_v, prev_measured_x;
static float last_valid_x, last_valid_v;
static float trail_x, trail_delta_x;
static uint32_t trail_tick;
static float previous_motor, progress_motor, direction_motor;
static float last_raw_abs_deg;
static float uncompensated_target, backlash_offset;

/* Chassis motion observer (read-only observation of line_follow / wheel_test). */
static uint32_t prev_line_state;
static uint32_t launch_armed, launch_active, launch_start_tick;
static uint32_t finish_hold_active, finish_hold_tick;
static uint32_t trace_start_tick, trace_sample_tick;
static float filtered_car_speed, prev_filtered_car_speed, filtered_car_accel;

static float Clamp(float x, float lo, float hi)
{
  return x < lo ? lo : (x > hi ? hi : x);
}

static float WrapDeg180(float deg)
{
  while (deg > 180.0f) deg -= 360.0f;
  while (deg <= -180.0f) deg += 360.0f;
  return deg;
}

static uint32_t Age(uint32_t now, uint32_t then)
{
  return (uint32_t)(then - now) <= 1U ? 0U : now - then;
}

static uint32_t BenchJog(uint32_t now)
{
  /* Leave the command word intact so CubeProgrammer can verify its write. */
  int32_t raw_request = ball_jog_request;
  int32_t request = raw_request != last_jog_request ? raw_request : 0;
  last_jog_request = raw_request;
  if (request == 0 && ball_jog_state != JOG_RUNNING) return 0U;

  uint32_t ready = line_bench_mode == 1U && line_state == 0U &&
      ball_stage == BALL_IDLE && absolute_record_valid && absolute_signal_valid &&
      !stepper_error && isfinite(absolute_relative_deg);
  if (ball_jog_state == JOG_RUNNING) {
    if (stepper_actual_hz > ball_jog_peak_hz) ball_jog_peak_hz = stepper_actual_hz;
    ball_jog_elapsed_ms = Age(now, jog_start_tick);
    if (absolute_signal_valid && isfinite(absolute_relative_deg)) {
      ball_jog_delta_deg = WrapDeg180(absolute_relative_deg - jog_start_angle);
    }
    if (request != 0) ball_jog_state = JOG_CANCELLED;
    else if (!ready) ball_jog_state = JOG_INTERLOCK;
    else if (fabsf(ball_jog_delta_deg) >= BALL_JOG_TRAVEL_DEG) ball_jog_state = JOG_TRAVEL_REACHED;
    else if (ball_jog_elapsed_ms >= BALL_JOG_MAX_MS) ball_jog_state = JOG_TIMED_OUT;
    if (ball_jog_state != JOG_RUNNING) Stepper_Stop();
    return 1U;
  }

  if (!ready || stepper_state != STEPPER_STOPPED || stepper_driver_enabled ||
      (request != 1 && request != -1)) {
    ball_jog_state = request == 2 ? JOG_CANCELLED : JOG_INTERLOCK;
    return 0U;
  }
  jog_start_angle = absolute_relative_deg;
  jog_start_tick = now;
  ball_jog_elapsed_ms = ball_jog_peak_hz = 0U;
  ball_jog_delta_deg = 0.0f;
  ball_jog_state = JOG_RUNNING;
  Stepper_SetDirection(request > 0 ? 1U : 0U);
  Stepper_SetSpeed(STEPPER_START_HZ);
  Stepper_Start();
  return 1U;
}

static void Fail(uint32_t reason)
{
  Stepper_Stop();
  ball_encoder_waiting = 0U;
  ball_error = reason;
  ball_stage = BALL_FAULT;
  ball_integral_cm_s2 = 0.0f;
  motor_monitor = 0U;
}

static void CameraSnapshot(CameraSample *s)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  s->count = vision_frame_count;
  s->online = vision_online;
  s->valid = vision_valid;
  s->quality = vision_quality;
  s->camera_tick = vision_camera_tick;
  s->received_tick = vision_received_tick;
  s->position = vision_position_cmx100;
  __set_PRIMASK(mask);
}

static uint32_t ValidCalibration(void)
{
  const BallBeamCalibration *c = &calibration;
  return c->verified == 15U && (c->motor_to_ball_sign == 1 || c->motor_to_ball_sign == -1) &&
    isfinite(c->motor_deg_per_beam_deg) && c->motor_deg_per_beam_deg >= 0.05f &&
    c->motor_deg_per_beam_deg <= 30.0f && isfinite(c->backlash_motor_deg) &&
    c->backlash_motor_deg >= 0.0f && c->backlash_motor_deg <= 10.0f &&
    isfinite(c->motor_limit_deg) && c->motor_limit_deg > 0.0f && c->motor_limit_deg <= 320.0f &&
    c->max_step_hz >= 20U && c->max_step_hz <= 2000U;
}

static void SaveTraceToFlash(uint32_t end_line_state)
{
  if (!trace_dirty || (ball_trace_count < 10U && ball_error == BALL_OK)) return;
  trace_dirty = 0U;
  /* Stop both motors and suspend I2C2 before blocking Flash erase (~1-2 s)
   * so STM32 never holds SCL low and stalls MaixCAM2's I2C7 controller. */
  Stepper_Stop();
  Wheel_TestEmergencyStop();
  VisionI2C_Suspend();

  BallTraceHeader hdr;
  memset(&hdr, 0, sizeof(hdr));
  hdr.magic = BALL_TRACE_FLASH_MAGIC;
  hdr.firmware_version = stepper_firmware_version;
  hdr.count = ball_trace_count > BALL_TRACE_CAPACITY ? BALL_TRACE_CAPACITY : ball_trace_count;
  hdr.lap_ms = line_race_lap_ms ? line_race_lap_ms : line_race_elapsed_ms;
  hdr.end_line_state = end_line_state;
  hdr.end_line_fault = line_fault;
  hdr.end_ball_error = ball_error;
  hdr.lost_events = ball_vision_lost_events;
  hdr.locked_target_cm = ball_locked_target_cm;
  hdr.max_abs_err_cm = ball_max_abs_err_cm;
  hdr.level_offset_deg = ball_level_offset_deg;
  hdr.encoder_pause_events = ball_encoder_pause_events;

  HAL_StatusTypeDef st = HAL_FLASH_Unlock();
  if (st == HAL_OK) {
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0U;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1U;
    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    if (st == HAL_OK) {
      uint32_t addr = BALL_TRACE_FLASH_ADDR;
      const uint32_t *w = (const uint32_t *)&hdr;
      for (uint32_t i = 0U; i < sizeof(hdr) / 4U && st == HAL_OK; i++, addr += 4U) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w[i]);
      }
      const uint32_t *dw = (const uint32_t *)ball_trace;
      uint32_t total_words = (hdr.count * sizeof(BallTraceSample)) / 4U;
      for (uint32_t i = 0U; i < total_words && st == HAL_OK; i++, addr += 4U) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, dw[i]);
      }
    }
    (void)HAL_FLASH_Lock();
  }
  ball_trace_saved_ok = (st == HAL_OK) ? 1U : 0U;
  VisionI2C_Resume();
}

static void ResetToIdle(void)
{
  Stepper_Stop();
  memset(&rescue_handoff, 0, sizeof(rescue_handoff));
  ball_encoder_waiting = 0U;
  motor_reference_pending = 0U;
  if (ball_stage == BALL_WAIT_CALIBRATION) return;
  ball_error = BALL_OK;
  ball_stage = BALL_IDLE;
  ball_target_locked = 0U;
  ball_tilt_target_deg = 0.0f;
  ball_motor_target_deg = 0.0f;
  ball_integral_cm_s2 = 0.0f;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  motor_monitor = 0U;
  uncompensated_target = backlash_offset = 0.0f;
  backlash_direction = 0;
}

/* Immediately latch current ball position and hand-adjusted beam angle on RUN start. */
static void LockAndActivate(const CameraSample *s, uint32_t now)
{
  if (ball_stage == BALL_WAIT_CALIBRATION) return;
  if (ball_stage == BALL_FAULT) {
    Stepper_ClearFault();
    ball_error = BALL_OK;
  }

  if (line_bench_active) {
    if (!s->online || !s->valid || s->quality < QUALITY_MIN ||
        Age(now, s->received_tick) > BALL_CONTROL_FRESH_MS) {
      Fail(BALL_CAMERA_LOST);
      return;
    }
  }
  if (!absolute_record_valid) {
    Fail(BALL_ENCODER_LOST);
    return;
  }

  float lock_cm = last_valid_x;
  if (s->count != 0U && s->online && s->valid && s->quality >= QUALITY_MIN &&
      Age(now, s->received_tick) <= BALL_CONTROL_FRESH_MS) {
    lock_cm = Clamp((float)s->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM,
                    -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
    estimate_x = lock_cm;
    estimate_v = 0.0f;
    prev_measured_x = lock_cm;
    last_valid_x = lock_cm;
    last_valid_v = 0.0f;
    trail_x = lock_cm;
    trail_delta_x = 0.0f;
    trail_tick = now;
    ball_last_valid_cm = lock_cm;
    ball_position_cm = lock_cm;
    ball_velocity_cm_s = 0.0f;
    camera_count = s->count;
    camera_tick = s->camera_tick;
    sample_tick = s->received_tick;
    seen_any_valid = 1U;
  } else if (!seen_any_valid) {
    lock_cm = 0.0f;
  }

  motor_reference_pending = 1U;
  ball_encoder_tick = now;
  ball_encoder_waiting = ball_encoder_pause_events = 0U;

  ball_locked_target_cm = Clamp(lock_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_cm = ball_locked_target_cm;
  ball_reference_velocity_cm_s = 0.0f;
  ball_target_locked = 1U;
  ball_max_abs_err_cm = 0.0f;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  ball_vision_lost_events = 0U;
  ball_integral_cm_s2 = 0.0f;
  ball_tilt_target_deg = 0.0f;
  ball_motor_target_deg = 0.0f;
  uncompensated_target = 0.0f;
  backlash_offset = 0.0f;
  backlash_direction = 0;
  motor_monitor = 0U;
  ball_trace_count = 0U;
  ball_trace_saved_ok = 0U;
  memset(&rescue_handoff, 0, sizeof(rescue_handoff));
  trace_dirty = 1U;
  trace_start_tick = now;
  trace_sample_tick = now;
  ball_stage = BALL_HOLD_TARGET;
  Stepper_EnableHold();
}

void BallBeam_Init(uint32_t now)
{
  Stepper_Stop();
  calibration = ball_calibration;
  ball_error = BALL_OK;
  ball_request = 0U;
  ball_position_cm = ball_velocity_cm_s = 0.0f;
  ball_reference_cm = ball_reference_velocity_cm_s = 0.0f;
  ball_tilt_target_deg = ball_motor_target_deg = 0.0f;
  ball_motor_angle_deg = ball_integral_cm_s2 = 0.0f;
  ball_target_locked = 0U;
  ball_has_valid_sample = 0U;
  ball_encoder_waiting = ball_encoder_pause_events = 0U;
  ball_locked_target_cm = 0.0f;
  ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  ball_vision_lost_events = 0U;
  ball_last_valid_cm = 0.0f;
  ball_max_abs_err_cm = 0.0f;
  ball_car_speed_cm_s = ball_car_accel_cm_s2 = 0.0f;
  ball_launch_ff_deg = ball_accel_ff_deg = ball_total_ff_deg = 0.0f;
  ball_trace_count = 0U;
  ball_trace_saved_ok = 0U;
  memset(&rescue_handoff, 0, sizeof(rescue_handoff));
  trace_dirty = 0U;

  estimate_x = estimate_v = prev_measured_x = 0.0f;
  last_valid_x = last_valid_v = 0.0f;
  trail_x = trail_delta_x = 0.0f;
  trail_tick = now;
  camera_count = camera_tick = sample_tick = seen_any_valid = 0U;
  encoder_count = ball_encoder_tick = 0U;
  motor_reference_pending = 0U;
  ball_control_tick = motor_tick = trace_start_tick = trace_sample_tick = now;
  motor_monitor = 0U;
  motor_direction = backlash_direction = 0;
  uncompensated_target = backlash_offset = 0.0f;
  prev_line_state = line_state;
  launch_armed = launch_active = finish_hold_active = 0U;
  last_raw_abs_deg = absolute_relative_deg;
  launch_start_tick = finish_hold_tick = now;
  filtered_car_speed = prev_filtered_car_speed = filtered_car_accel = 0.0f;

  if (!ValidCalibration()) {
    ball_stage = BALL_WAIT_CALIBRATION;
    ball_error = BALL_BAD_CALIBRATION;
  } else {
    ball_stage = BALL_IDLE;
  }
}

static uint32_t ClassifyLossSide(float x, float v, float trend)
{
  float edge = fabsf(ball_edge_loss_cm);
  float hint_limit = fabsf(ball_edge_hint_cm);
  float hint = x + Clamp(v * 0.22f, -5.0f, 5.0f);
  if ((x >= edge && v >= -5.0f) ||
      (x >= 5.0f && v >= 12.0f && trend >= 0.8f && hint >= hint_limit)) {
    return BALL_VISION_LOST_RIGHT;
  }
  if ((x <= -edge && v <= 5.0f) ||
      (x <= -5.0f && v <= -12.0f && trend <= -0.8f && hint <= -hint_limit)) {
    return BALL_VISION_LOST_LEFT;
  }
  return BALL_VISION_LOST_CENTER;
}

static void UpdateCamera(const CameraSample *s, uint32_t now, uint32_t active)
{
  uint32_t frame_age = Age(now, s->received_tick);
  uint32_t camera_recent = s->online && frame_age <= BALL_CONTROL_FRESH_MS;
  uint32_t got_valid = 0U;
  if (s->count != 0U && camera_recent && s->count != camera_count &&
      s->valid && s->quality >= QUALITY_MIN) {
    float measured = Clamp((float)s->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM,
                           -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
    uint32_t delta = s->camera_tick - camera_tick;
    uint32_t gap = Age(s->received_tick, sample_tick);
    uint32_t reacquire = (!seen_any_valid) || (ball_vision_lost != BALL_VISION_OK) ||
                         (delta == 0U) || (delta > 250U) || (gap > 250U);

    if (reacquire) {
      estimate_x = measured;
      if (seen_any_valid && gap > 0U && gap <= 450U) {
        float est_v = Clamp((measured - last_valid_x) / ((float)gap * 0.001f), -20.0f, 20.0f);
        /* After a blind interval the old outward velocity is stale. */
        estimate_v = 0.65f * est_v;
      } else {
        estimate_v = 0.0f;
      }
    } else {
      float dt = (float)delta * 0.001f;
      float prediction = estimate_x + estimate_v * dt;
      float residual = measured - prediction;
      float raw_v = Clamp((measured - prev_measured_x) / dt, -80.0f, 80.0f);
      if (fabsf(residual) > 3.5f + 25.0f * dt) {
        estimate_x = measured;
        estimate_v = raw_v * 0.45f;
      } else {
        estimate_x = prediction + 0.80f * residual;
        estimate_v += (dt / (0.020f + dt)) * (raw_v - estimate_v);
      }
    }
    prev_measured_x = measured;
    if (!isfinite(estimate_x)) estimate_x = measured;
    if (!isfinite(estimate_v)) estimate_v = 0.0f;

    seen_any_valid = 1U;
    camera_count = s->count;
    camera_tick = s->camera_tick;
    sample_tick = s->received_tick;
    last_valid_x = estimate_x;
    last_valid_v = estimate_v;
    if (Age(now, trail_tick) >= 180U) {
      trail_delta_x = estimate_x - trail_x;
      trail_x = estimate_x;
      trail_tick = now;
    } else {
      trail_delta_x = estimate_x - trail_x;
    }
    ball_last_valid_cm = estimate_x;
    ball_vision_lost = BALL_VISION_OK;
    ball_lost_ms = 0U;
    got_valid = 1U;
  }

  uint32_t age_ms = seen_any_valid ? Age(now, sample_tick) : 9999U;
  ball_has_valid_sample = (seen_any_valid && s->online && age_ms <= BALL_LOCK_FRESH_MS) ? 1U : 0U;

  if (!active) {
    if (ball_has_valid_sample) {
      ball_position_cm = Clamp(estimate_x, -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
      ball_velocity_cm_s = estimate_v;
    }
    return;
  }

  /* Use observations from this run. With no new frames, require a pronounced
   * outward trajectory before initiating a bounded recovery. */
  uint32_t invalid_frame = camera_recent && s->count != camera_count &&
      (!s->valid || s->quality < QUALITY_MIN);
  uint32_t side = seen_any_valid && age_ms <= Age(now, trace_start_tick) ?
      ClassifyLossSide(last_valid_x, last_valid_v, trail_delta_x) : BALL_VISION_LOST_CENTER;
  uint32_t edge_confirmed = side != BALL_VISION_LOST_CENTER && invalid_frame &&
      age_ms >= BALL_EDGE_LOSS_MS && (uint32_t)(s->count - camera_count) >= 2U;
  uint32_t prev_lost = ball_vision_lost;
  uint32_t blind_budget = frame_age < BALL_BLIND_RESCUE_MS;
  uint32_t edge_latched = blind_budget &&
      (prev_lost == BALL_VISION_LOST_RIGHT || prev_lost == BALL_VISION_LOST_LEFT);
  if (edge_latched) {
    side = prev_lost;
    edge_confirmed = 1U;
  } else if (side != BALL_VISION_LOST_CENTER && !camera_recent && blind_budget &&
             age_ms >= BALL_CONTROL_FRESH_MS &&
             fabsf(last_valid_v) >= 12.0f && last_valid_x * last_valid_v > 0.0f &&
             fabsf(trail_delta_x) >= 0.8f && trail_delta_x * last_valid_v > 0.0f) {
    edge_confirmed = 1U;
  }
  if (!got_valid && (edge_confirmed || age_ms >= BALL_LOSS_GRACE_MS)) {
    if (!edge_confirmed) side = BALL_VISION_LOST_CENTER;
    if (prev_lost == BALL_VISION_OK) ball_vision_lost_events++;
    ball_vision_lost = side;
    ball_lost_ms = age_ms;

    if (side == BALL_VISION_LOST_RIGHT) {
      /* Stuck at far right (+cm) blind end. */
      ball_position_cm = 13.0f;
      ball_velocity_cm_s = 0.0f;
    } else if (side == BALL_VISION_LOST_LEFT) {
      /* Stuck at far left (-cm) blind end. */
      ball_position_cm = -13.0f;
      ball_velocity_cm_s = 0.0f;
    } else if (age_ms <= BALL_CENTER_COAST_MS) {
      float coast_s = (float)age_ms * 0.001f;
      float decay = Clamp(1.0f - (float)age_ms / (float)BALL_CENTER_COAST_MS, 0.0f, 1.0f);
      ball_position_cm = Clamp(last_valid_x + last_valid_v * coast_s * 0.5f,
                               -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
      ball_velocity_cm_s = last_valid_v * decay;
    } else {
      ball_position_cm = last_valid_x;
      ball_velocity_cm_s = 0.0f;
    }
    return;
  }

  ball_lost_ms = 0U;
  float prediction_s = (float)age_ms * 0.001f;
  if (prediction_s > 0.08f) prediction_s = 0.08f;
  ball_position_cm = Clamp(estimate_x + estimate_v * prediction_s,
                           -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
  ball_velocity_cm_s = estimate_v;
}

static uint32_t CheckEncoder(uint32_t now, uint32_t active)
{
  uint32_t age_ms = Age(now, ball_encoder_tick);
  if (!absolute_record_valid || (active && age_ms >= BALL_ENCODER_RECOVERY_MS)) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }

  uint32_t new_frame = absolute_frame_count != encoder_count;
  uint32_t lock_reference = active && motor_reference_pending;
  if (!absolute_signal_valid || (!new_frame && !lock_reference && age_ms > BALL_ENCODER_STALE_MS)) {
    if (active) {
      if (!ball_encoder_waiting) ball_encoder_pause_events++;
      ball_encoder_waiting = 1U;
      /* Keep torque at the current position while PWM feedback is invalid. */
      Stepper_EnableHold();
      motor_monitor = 0U;
    }
    return 0U;
  }
  ball_encoder_waiting = 0U;

  /* Unwrap encoder deltas continuously in active mode so >180 deg motor travel
   * (up to +/-10 deg beam tilt) never wraps across +/-180 deg. */
  if (new_frame || lock_reference) {
    float raw = absolute_relative_deg;
    if (lock_reference) {
      ball_level_offset_deg = raw;
      ball_motor_angle_deg = 0.0f;
      motor_reference_pending = 0U;
    } else if (active) {
      float step = WrapDeg180(raw - last_raw_abs_deg);
      if (!isfinite(step) || fabsf(step) > 15.0f) {
        Fail(BALL_ENCODER_JUMP);
        return 0U;
      }
      ball_motor_angle_deg += step;
    } else {
      ball_motor_angle_deg = WrapDeg180(raw - ball_level_offset_deg);
    }
    last_raw_abs_deg = raw;
    encoder_count = absolute_frame_count;
    ball_encoder_tick = now;
    previous_motor = ball_motor_angle_deg;
  }
  if (!isfinite(ball_motor_angle_deg) || fabsf(ball_motor_angle_deg) > calibration.motor_limit_deg) {
    if (active) Fail(BALL_TRAVEL_LIMIT);
    return 0U;
  }
  return 1U;
}

/* Read-only observation of line_follow / wheel encoders for launch & accel FF. */
static float ComputeLaunchFeedforward(uint32_t now, float dt, uint32_t cur_line_state)
{
  int32_t lv = wheel_left_counts_per_second;
  int32_t rv = wheel_right_counts_per_second;
  float abs_l = (lv < 0) ? -(float)lv : (float)lv;
  float abs_r = (rv < 0) ? -(float)rv : (float)rv;
  float cpc = (ball_wheel_counts_per_cm > 1.0f) ? ball_wheel_counts_per_cm : 76.42f;
  float raw_speed_cm_s = 0.5f * (abs_l + abs_r) / cpc;

  float alpha_v = Clamp(dt / (0.025f + dt), 0.0f, 1.0f);
  filtered_car_speed += alpha_v * (raw_speed_cm_s - filtered_car_speed);
  float raw_accel_cm_s2 = (dt > 0.001f)
      ? (filtered_car_speed - prev_filtered_car_speed) / dt
      : 0.0f;
  prev_filtered_car_speed = filtered_car_speed;

  float alpha_a = Clamp(dt / (0.030f + dt), 0.0f, 1.0f);
  filtered_car_accel += alpha_a * (raw_accel_cm_s2 - filtered_car_accel);
  ball_car_speed_cm_s = filtered_car_speed;
  ball_car_accel_cm_s2 = filtered_car_accel;

  if (!ball_launch_comp_enable || cur_line_state != 1U || line_bench_active) {
    ball_launch_ff_deg = 0.0f;
    ball_accel_ff_deg = 0.0f;
    return 0.0f;
  }

  /* Trigger launch pre-tilt the moment wheels break static friction, not while stalled. */
  if (launch_armed && raw_speed_cm_s >= 0.8f) {
    launch_armed = 0U;
    launch_active = 1U;
    launch_start_tick = now;
  }

  float sign = (ball_launch_sign >= 0.0f) ? 1.0f : -1.0f;

  float kick = 0.0f;
  if (launch_active) {
    uint32_t elapsed = Age(now, launch_start_tick);
    uint32_t ramp = ball_launch_ramp_ms;
    uint32_t hold = ball_launch_hold_ms;
    uint32_t decay = ball_launch_decay_ms;
    float mag = Clamp(fabsf(ball_launch_kick_deg), 0.0f, fabsf(ball_beam_limit_deg));
    if (elapsed < ramp && ramp > 0U) {
      kick = sign * mag * ((float)elapsed / (float)ramp);
    } else if (elapsed < ramp + hold) {
      kick = sign * mag;
    } else if (elapsed < ramp + hold + decay && decay > 0U) {
      float frac = 1.0f - (float)(elapsed - ramp - hold) / (float)decay;
      kick = sign * mag * Clamp(frac, 0.0f, 1.0f);
    } else {
      launch_active = 0U;
      kick = 0.0f;
    }
  }
  ball_launch_ff_deg = kick;

  float accel_ff = 0.0f;
  float db = fabsf(ball_accel_ff_deadband_cm_s2);
  float a_eff = 0.0f;
  if (filtered_car_accel > db) {
    a_eff = (filtered_car_accel - db) * Clamp(ball_accel_ff_gain, 0.0f, 2.0f);
  } else if (filtered_car_accel < -db) {
    a_eff = (filtered_car_accel + db) * Clamp(ball_brake_ff_gain, 0.0f, 2.0f);
  }
  float max_aff = Clamp(fabsf(ball_accel_ff_max_deg), 0.0f, fabsf(ball_beam_limit_deg));
  accel_ff = Clamp(sign * (a_eff / GRAVITY_CM_S2) * RAD_TO_DEG, -max_aff, max_aff);
  ball_accel_ff_deg = accel_ff;

  float total_ff;
  if (kick * accel_ff > 0.0f) {
    total_ff = (fabsf(kick) >= fabsf(accel_ff)) ? kick : accel_ff;
  } else {
    total_ff = kick + accel_ff;
  }
  return Clamp(total_ff, -6.0f, 6.0f);
}

static void MotorServo(uint32_t now, float urgency)
{
  float goal = ball_tilt_target_deg * calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign;
  float change = goal - uncompensated_target;
  if (fabsf(change) >= 0.05f) {
    int32_t direction = change > 0.0f ? 1 : -1;
    if (direction != backlash_direction) {
      backlash_direction = direction;
      backlash_offset = (float)direction * calibration.backlash_motor_deg * 0.5f;
    }
    uncompensated_target = goal;
  }
  float safe_limit = calibration.motor_limit_deg - 4.0f;
  ball_motor_target_deg = Clamp(goal + backlash_offset, -safe_limit, safe_limit);

  float error = ball_motor_target_deg - ball_motor_angle_deg;
  int32_t direction = error > 0.0f ? 1 : -1;
  float stop_band = BALL_MOTOR_STOP_DEG;
  if (stepper_state == STEPPER_STOPPED || direction != motor_direction) {
    stop_band = Clamp(ball_motor_restart_deg, BALL_MOTOR_STOP_DEG, 4.0f);
  }
  if (fabsf(error) <= stop_band) {
    Stepper_EnableHold();
    motor_monitor = 0U;
    return;
  }
  if (direction != motor_direction || !motor_monitor) {
    motor_direction = direction;
    motor_monitor = 0U;
    direction_motor = progress_motor = ball_motor_angle_deg;
    motor_tick = now;
  }
  /* Current wiring: DIR=1 increases permanent-reference motor angle. */
  Stepper_SetDirection(direction > 0 ? 1U : 0U);
  float gain = Clamp(ball_motor_servo_gain + 16.0f * urgency, 10.0f, 100.0f);
  float normal_hz = fminf(BALL_NORMAL_STEP_HZ, (float)calibration.max_step_hz);
  float fast_hz = Clamp((float)ball_fast_step_hz, normal_hz, (float)calibration.max_step_hz);
  uint32_t hz = (uint32_t)Clamp(fabsf(error) * gain, 140.0f,
                                normal_hz + urgency * (fast_hz - normal_hz));
  Stepper_SetAcceleration(STEPPER_ACCEL_HZ_PER_S +
      (uint32_t)(urgency * (STEPPER_MAX_ACCEL_HZ_PER_S - STEPPER_ACCEL_HZ_PER_S)));
  Stepper_SetSpeed(hz);
  Stepper_Start();
  if (stepper_state != STEPPER_RUNNING) return;
  if (!motor_monitor) {
    motor_monitor = 1U;
    motor_tick = now;
    progress_motor = direction_motor = ball_motor_angle_deg;
  }
  if ((ball_motor_angle_deg - direction_motor) * (float)direction < -2.0f) {
    Fail(BALL_WRONG_DIRECTION);
    return;
  }
  if (fabsf(ball_motor_angle_deg - progress_motor) >= 0.09f) {
    progress_motor = ball_motor_angle_deg;
    motor_tick = now;
  } else if (Age(now, motor_tick) >= 2000U) {
    Fail(BALL_NO_MOTOR_PROGRESS);
  }
}

static float VisibleBallTilt(float error, float ff, float beam_limit, float dt)
{
  float speed = ball_velocity_cm_s;
  float toward = error >= 0.0f ? 1.0f : -1.0f;
  float abs_error = fabsf(error);
  float closing = Clamp(toward * speed, 0.0f, 35.0f);
  float lead = Clamp(ball_brake_lead_s, 0.0f, 0.35f);
  float remaining = Clamp(abs_error - BALL_POSITION_BAND_CM - closing * lead,
                          0.0f, BALL_MEAS_CLAMP_CM * 2.0f);
  float speed_limit = Clamp(ball_vel_limit_cm_s, 4.0f, 35.0f);
  float approach = Clamp(ball_kp, 0.5f, 6.0f) * remaining;
  float stopping_speed = sqrtf(2.0f * BALL_STOP_ACCEL_CM_S2 * remaining);
  ball_reference_velocity_cm_s = toward * Clamp(approach, 0.0f,
                                                fminf(stopping_speed, speed_limit));

  /* Small tilt around the setpoint at low speed. Give a fast ball room to
   * brake even when it is already close to the target. */
  float control_speed = Clamp(speed, -35.0f, 35.0f);
  float stop_distance = control_speed * control_speed / (2.0f * BALL_STOP_ACCEL_CM_S2);
  float blend = Clamp((fmaxf(abs_error, stop_distance) - 0.5f) / 4.5f, 0.0f, 1.0f);
  float near_limit = Clamp(ball_near_tilt_deg, 0.5f, beam_limit);
  float feedback_limit = near_limit + blend * (beam_limit - near_limit);
  float pd = Clamp(ball_kv, 1.0f, 12.0f) * (ball_reference_velocity_cm_s - control_speed);
  float correction = Clamp(pd * BALL_TILT_PER_ACCEL, -feedback_limit, feedback_limit);
  /* Let chassis compensation reinforce active ball feedback only. */
  ff = (ff * correction > 0.0f) ? Clamp(ff, -fabsf(correction), fabsf(correction)) : 0.0f;
  ball_total_ff_deg = ff;
  float i_limit = Clamp(ball_ki_limit_cm_s2, 0.0f, 80.0f);
  float integral = Clamp(ball_integral_cm_s2, -i_limit, i_limit);
  float requested = correction + integral * BALL_TILT_PER_ACCEL + ff;
  float applied = Clamp(requested, -beam_limit, beam_limit);
  float actual = ball_motor_angle_deg /
      (calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign);

  /* Correct slow bias only when the requested correction is still available. */
  if (abs_error > BALL_POSITION_BAND_CM && abs_error <= 4.0f &&
      fabsf(speed) <= 4.0f && fabsf(ff) <= 0.6f) {
    if (error * (requested - applied) <= 0.0f &&
        error * (applied - actual) <= fabsf(error) * 0.9f) {
      float ki = Clamp(ball_ki_dist, 0.0f, 30.0f);
      integral = Clamp(integral + ki * error * dt, -i_limit, i_limit);
    }
  }
  ball_integral_cm_s2 = integral;
  return correction + integral * BALL_TILT_PER_ACCEL + ff;
}

static float RescueDirection(uint32_t side)
{
  return side == BALL_VISION_LOST_RIGHT ? -1.0f : 1.0f;
}

/* Return the signed tilt floor to retain while vision confirms the return.
 * Let the normal controller brake as soon as the ball needs that distance. */
static float RecaptureFloor(const CameraSample *sample, uint32_t now, uint32_t fresh_ball)
{
  if (rescue_handoff.side == BALL_VISION_OK) return 0.0f;
  float direction = RescueDirection(rescue_handoff.side);
  float remaining = direction * (ball_reference_cm - ball_position_cm);
  float closing = Clamp(direction * ball_velocity_cm_s, 0.0f, 35.0f);
  float brake_distance = closing * closing / (2.0f * BALL_STOP_ACCEL_CM_S2) +
                         closing * Clamp(ball_brake_lead_s, 0.0f, 0.35f);
  if (!sample->online || Age(now, sample_tick) > BALL_CONTROL_FRESH_MS ||
      (fresh_ball && remaining <= 0.6f + brake_distance)) {
    memset(&rescue_handoff, 0, sizeof(rescue_handoff));
    return 0.0f;
  }

  if (rescue_handoff.phase == RECAPTURE_WAIT) {
    if (!fresh_ball) return 0.0f;
    rescue_handoff.phase = RECAPTURE_CONFIRM;
    rescue_handoff.phase_tick = now;
    rescue_handoff.start_cm = (float)sample->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM;
    rescue_handoff.frame = sample->count;
    rescue_handoff.good_frames = 1U;
  } else if (rescue_handoff.phase == RECAPTURE_CONFIRM) {
    if (sample->count != rescue_handoff.frame) {
      uint32_t consecutive = (uint32_t)(sample->count - rescue_handoff.frame) == 1U;
      rescue_handoff.frame = sample->count;
      rescue_handoff.good_frames = fresh_ball ?
          (consecutive ? rescue_handoff.good_frames + 1U : 1U) : 0U;
    }
    float measured_cm = (float)sample->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM;
    float travel = direction * (measured_cm - rescue_handoff.start_cm);
    if ((fresh_ball && rescue_handoff.good_frames >= BALL_RECAPTURE_FRAMES &&
         travel >= BALL_RECAPTURE_TRAVEL_CM) ||
        Age(now, rescue_handoff.phase_tick) >= BALL_RECAPTURE_MAX_MS) {
      rescue_handoff.phase = RECAPTURE_FADE;
      rescue_handoff.phase_tick = now;
    }
  }

  float fraction = BALL_RECAPTURE_RETAIN;
  if (rescue_handoff.phase == RECAPTURE_FADE) {
    uint32_t elapsed = Age(now, rescue_handoff.phase_tick);
    if (elapsed >= BALL_RECAPTURE_FADE_MS) {
      memset(&rescue_handoff, 0, sizeof(rescue_handoff));
      return 0.0f;
    }
    fraction *= 1.0f - (float)elapsed / (float)BALL_RECAPTURE_FADE_MS;
  }
  return direction * fraction * rescue_handoff.held_deg;
}

static void RecordTraceSample(uint32_t now, uint32_t fresh_ball)
{
  if (ball_trace_count >= BALL_TRACE_CAPACITY || Age(now, trace_sample_tick) < BALL_TRACE_PERIOD_MS) return;
  trace_sample_tick = now;
  BallTraceSample *ts = &ball_trace[ball_trace_count];
  ts->t_ms = Age(now, trace_start_tick);
  ts->pos_cm = ball_position_cm;
  ts->vel_cm_s = ball_velocity_cm_s;
  ts->ref_cm = ball_reference_cm;
  ts->tilt_cmd_deg = ball_tilt_target_deg;
  ts->beam_actual_deg = ball_motor_angle_deg /
      (calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign);
  ts->wheel_l_cps = wheel_left_counts_per_second;
  ts->wheel_r_cps = wheel_right_counts_per_second;
  ts->stepper_hz = (uint16_t)(stepper_actual_hz |
      (ball_encoder_waiting ? BALL_TRACE_ENCODER_WAIT : 0U));
  ts->vision_lost = (uint8_t)ball_vision_lost;
  ts->vision_valid = (uint8_t)fresh_ball;
  ball_trace_count++;
}

void BallBeam_Task(uint32_t now)
{
  if (BenchJog(now)) return;
  if (ball_request == 2U || ball_request == 3U) {
    ball_request = 0U;
    ResetToIdle();
    return;
  }
  if (ball_request == 1U) {
    BallBeam_Init(now);
    return;
  }
  if (ball_stage == BALL_WAIT_CALIBRATION || ball_stage == BALL_STOPPED) return;

  if (Age(now, ball_control_tick) < CONTROL_MS) return;
  float dt = Clamp((float)Age(now, ball_control_tick) * 0.001f, 0.002f, 0.050f);
  ball_control_tick = now;

  CameraSample sample;
  CameraSnapshot(&sample);

  uint32_t cur_line_state = line_state;
  if (cur_line_state == 1U && prev_line_state != 1U) {
    /* RUN pressed: immediately latch current ball position & beam angle and arm launch FF. */
    launch_armed = 1U;
    launch_active = 0U;
    finish_hold_active = 0U;
    launch_start_tick = now;
    LockAndActivate(&sample, now);
  } else if ((cur_line_state == 0U && prev_line_state != 0U) ||
             (cur_line_state == 2U && prev_line_state != 2U)) {
    /* Manual stop or line fault: disable stepper immediately and persist trace to Flash. */
    launch_armed = 0U;
    launch_active = 0U;
    finish_hold_active = 0U;
    SaveTraceToFlash(cur_line_state);
    ResetToIdle();
  } else if (cur_line_state == 3U && prev_line_state != 3U) {
    /* Lap finished cleanly at A: hold briefly to settle the ball, then auto-release stepper. */
    launch_armed = 0U;
    launch_active = 0U;
    finish_hold_active = 1U;
    finish_hold_tick = now;
  }
  prev_line_state = cur_line_state;

  if (finish_hold_active && Age(now, finish_hold_tick) >= BALL_FINISH_RELEASE_MS) {
    finish_hold_active = 0U;
    SaveTraceToFlash(3U);
    ResetToIdle();
  }

  float ff_tilt_deg = ComputeLaunchFeedforward(now, dt, cur_line_state);
  ball_total_ff_deg = 0.0f;

  if (ball_stage == BALL_FAULT) return;

  if (ball_stage == BALL_IDLE) {
    /* Power-up / standby: stepper stays completely free and motionless until RUN. */
    Stepper_Stop();
    (void)CheckEncoder(now, 0U);
    UpdateCamera(&sample, now, 0U);
    return;
  }

  /* Active mode (BALL_HOLD_TARGET): running the course or holding after lap finish. */
  UpdateCamera(&sample, now, 1U);
  uint32_t fresh_ball = ball_vision_lost == BALL_VISION_OK && sample.online &&
      sample.valid && sample.quality >= QUALITY_MIN &&
      Age(now, sample_tick) <= BALL_CONTROL_FRESH_MS;
  ball_reference_cm = Clamp(ball_locked_target_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  float error = ball_reference_cm - ball_position_cm;
  if (cur_line_state == 1U && fresh_ball) {
    float abs_err = fabsf(error);
    if (abs_err > ball_max_abs_err_cm) ball_max_abs_err_cm = abs_err;
  }

  if (!CheckEncoder(now, 1U)) {
    if (ball_encoder_waiting) RecordTraceSample(now, fresh_ball);
    return;
  }
  if (stepper_error) { Fail(BALL_DRIVE_ERROR); return; }

  ball_reference_velocity_cm_s = 0.0f;

  float beam_lim = Clamp(fabsf(ball_beam_limit_deg), 1.0f, 10.5f);
  float beam_slew = Clamp(fabsf(ball_beam_slew_deg_s), 15.0f, 100.0f);
  float fast_slew = Clamp(ball_fast_slew_deg_s, beam_slew, 100.0f);
  float active_lim = beam_lim;
  float raw_tilt;
  float urgency = 0.0f;
  float max_rescue = Clamp(fabsf(ball_loss_rescue_max_deg), beam_lim, 12.5f);
  uint32_t edge_loss = ball_vision_lost == BALL_VISION_LOST_RIGHT ||
                       ball_vision_lost == BALL_VISION_LOST_LEFT;

  if (edge_loss) {
    if (rescue_handoff.side != ball_vision_lost) {
      memset(&rescue_handoff, 0, sizeof(rescue_handoff));
      rescue_handoff.side = ball_vision_lost;
    }
    rescue_handoff.phase = RECAPTURE_WAIT;
    float base_rescue = Clamp(fabsf(ball_loss_rescue_tilt_deg), 0.5f, max_rescue);
    float lost_s = (float)(ball_lost_ms - BALL_EDGE_LOSS_MS) * 0.001f;
    active_lim = max_rescue;
    urgency = 1.0f;
    float direction = RescueDirection(ball_vision_lost);
    float rescue = fmaxf(base_rescue + 4.5f * lost_s, direction * ball_tilt_target_deg);
    rescue = fmaxf(rescue, BALL_RECAPTURE_RETAIN * rescue_handoff.held_deg);
    raw_tilt = direction * Clamp(rescue, base_rescue, max_rescue);
  } else if (fresh_ball) {
    float speed = ball_velocity_cm_s;
    urgency = fmaxf(Clamp((fabsf(error) - 1.0f) / 3.0f, 0.0f, 1.0f),
                    Clamp((fabsf(speed) - 8.0f) / 14.0f, 0.0f, 1.0f));
    /* Look ahead only when the ball is escaping. When it is returning,
     * leave the existing approach and early braking law in charge. */
    if (error * speed < 0.0f) {
      urgency = fmaxf(urgency, Clamp((fabsf(error) - 0.6f) / 1.4f, 0.0f, 1.0f));
      error -= Clamp(0.055f * speed * urgency, -1.5f, 1.5f);
    }
    raw_tilt = VisibleBallTilt(error, ff_tilt_deg, beam_lim, dt);
  } else if (ball_vision_lost == BALL_VISION_OK && sample.online && seen_any_valid &&
             Age(now, sample_tick) <= BALL_FRAME_HOLD_MS) {
    raw_tilt = ball_tilt_target_deg;
  } else {
    /* With neither a trusted ball nor a known end, keep only learned trim. */
    raw_tilt = ball_integral_cm_s2 * BALL_TILT_PER_ACCEL;
    beam_slew = fminf(beam_slew, 20.0f);
  }

  if (!edge_loss) {
    float floor = Clamp(RecaptureFloor(&sample, now, fresh_ball), -max_rescue, max_rescue);
    if (floor != 0.0f) {
      raw_tilt = floor > 0.0f ? fmaxf(raw_tilt, floor) : fminf(raw_tilt, floor);
      active_lim = fmaxf(active_lim, fabsf(floor));
    }
  }
  beam_slew += urgency * (fast_slew - beam_slew);
  float desired = Clamp(raw_tilt, -active_lim, active_lim);
  float next = Clamp(desired, ball_tilt_target_deg - beam_slew * dt,
                     ball_tilt_target_deg + beam_slew * dt);
  ball_tilt_target_deg = next;
  if (edge_loss) {
    float applied = RescueDirection(ball_vision_lost) * next;
    rescue_handoff.held_deg = fmaxf(rescue_handoff.held_deg, applied);
  }
  MotorServo(now, urgency);

  RecordTraceSample(now, fresh_ball);
}
