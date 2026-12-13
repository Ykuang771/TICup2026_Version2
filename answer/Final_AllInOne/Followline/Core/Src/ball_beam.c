#include "ball_beam.h"
#include "stepper.h"
#include "absolute_reference.h"
#include "vision_i2c.h"
#include "i2c.h"
#include "line_follow.h"
#include "wheel_test.h"
#include <math.h>
#include <string.h>

extern volatile uint32_t stepper_firmware_version;

#define CONTROL_MS              5U
#define BALL_TRACE_PERIOD_MS    85U /* 400 samples x 85 ms = 34 s full-lap + finish settle */
#define QUALITY_MIN             10U /* Accept valid fallback-tracker frames (Q=0.10..0.29) instead of going blind */
#define BALL_TARGET_LIMIT_CM    10.5f
#define BALL_MEAS_CLAMP_CM      14.0f
#define BALL_LOCK_FRESH_MS      500U
#define BALL_LOSS_GRACE_MS      180U
#define BALL_CENTER_COAST_MS    200U
#define BALL_CENTER_PROBE_MS    2500U
#define BALL_CENTER_PROBE_DEG   2.0f
#define BALL_FINISH_MIN_MS      1000U
#define BALL_FINISH_SETTLE_MS   600U
#define BALL_FINISH_MAX_MS      5000U
#define BALL_FINISH_ERR_CM      0.40f
#define BALL_FINISH_VEL_CM_S    0.80f
/* Q4 fast stop-and-release: settle ball briefly, then drive beam cleanly back to
 * physical level 0.0 deg (~0.1 s) before releasing stepper power so ball never rolls off. */
#define BALL_Q4_FINISH_MIN_MS    140U
#define BALL_Q4_FINISH_SETTLE_MS 160U
#define BALL_Q4_FINISH_MAX_MS    450U
#define BALL_Q4_LEVEL_MAX_MS     450U
#define BALL_Q4_FINISH_ERR_CM    0.50f
#define BALL_Q4_FINISH_VEL_CM_S  0.85f
#define BALL_REANCHOR_MAX_CNT   4U
#define BALL_STICTION_WAIT_MS   140U
#define BALL_STICTION_TILT_DEG  0.55f
#define BALL_K_CM_S2_RAD        950.0f /* Calibrated from live acceleration traces. */
#define GRAVITY_CM_S2           980.0f
#define RAD_TO_DEG              57.2957795f

volatile uint32_t ball_stage, ball_error, ball_request, ball_last_fault_reason;
volatile uint32_t ball_encoder_glitches;
volatile float ball_position_cm, ball_velocity_cm_s;
volatile float ball_reference_cm, ball_reference_velocity_cm_s;
volatile float ball_tilt_target_deg, ball_motor_target_deg;
volatile float ball_motor_angle_deg, ball_integral_cm_s2;

volatile uint32_t ball_target_locked, ball_has_valid_sample;
volatile float ball_locked_target_cm;
volatile float ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Overdamped 200 Hz PD decoupled from learned physical level bias:
 * - Higher velocity damping (kv=7.0) + capped return speed (11.5 cm/s) kills
 *   large-excursion overshoot oscillation under 80 Hz lift phase lag.
 * - Dynamic tilt around true physical level stays gentle (+/-5.5 deg normal). */
volatile float ball_kp = 2.15f;
volatile float ball_kv = 6.2f;
volatile float ball_vel_limit_cm_s = 11.5f;
volatile float ball_ki_dist = 8.5f;
volatile float ball_ki_limit_cm_s2 = 360.0f;
volatile float ball_beam_limit_deg = 4.5f;
volatile float ball_beam_slew_deg_s = 75.0f;
volatile float ball_motor_servo_gain = 22.0f;
/* Stay strictly in the proven high-torque low-frequency band (80 Hz up, 160 Hz down). */
volatile uint32_t ball_motor_up_max_hz = 80U;
volatile uint32_t ball_motor_down_max_hz = 160U;
volatile uint32_t ball_motor_slip_recoveries = 0U;
volatile uint32_t ball_slip_reanchors = 0U;

/* Tunable launch & longitudinal acceleration feedforward parameters.
 * Positive camera cm is toward rear/right (+13 cm on launch).
 * Positive beam angle accelerates ball toward +cm, so launch compensation
 * uses negative tilt (ball_launch_sign = -1.0f) to lift the rear end. */
volatile uint32_t ball_launch_comp_enable = 1U;
volatile float ball_launch_sign = -1.0f;
volatile float ball_launch_kick_deg = 1.8f;
volatile uint32_t ball_launch_pre_delay_ms = 160U; /* Start pre-tilting right after 160 ms driver energize, 160 ms before wheels move */
volatile uint32_t ball_launch_ramp_ms = 120U;
volatile uint32_t ball_launch_hold_ms = 650U;
volatile uint32_t ball_launch_decay_ms = 900U; /* Gentle tail covers 1.6..2.3 s ramp up to 30 cm/s */
volatile float ball_accel_ff_gain = 1.45f;
volatile float ball_brake_ff_gain = 1.35f;
volatile float ball_brake_pre_tilt_deg = 2.0f;
volatile float ball_accel_ff_deadband_cm_s2 = 6.0f;
volatile float ball_accel_ff_max_deg = 6.0f;
/* Measured lap: 46935 counts over 614.2 cm => ~76.42 counts/cm. */
volatile float ball_wheel_counts_per_cm = 76.42f;

/* Edge-stuck detection & gentle progressive rescue relative to learned level bias.
 * Raised edge threshold to 9.5 cm so off-center targets (e.g. +/-5..7 cm) never false-trigger. */
volatile float ball_edge_loss_cm = 9.5f;
volatile float ball_edge_hint_cm = 10.5f;
volatile float ball_loss_rescue_tilt_deg = 3.0f;
volatile float ball_loss_rescue_max_deg = 7.5f;

volatile float ball_car_speed_cm_s, ball_car_accel_cm_s2;
volatile float ball_launch_ff_deg, ball_accel_ff_deg, ball_total_ff_deg;

volatile uint32_t ball_trace_count, ball_trace_saved_ok, ball_trace_last_slot;
BallTraceSample ball_trace[BALL_TRACE_CAPACITY];
static uint32_t trace_dirty;

typedef struct {
  uint32_t count, online, valid, quality, camera_tick, received_tick;
  int32_t position;
} CameraSample;

static BallBeamCalibration calibration;
static uint32_t ball_control_tick;
static uint32_t camera_count, camera_tick, sample_tick, seen_any_valid;
static uint32_t encoder_count, ball_encoder_tick;
static uint32_t motor_monitor, motor_tick, motor_recover_until_tick, motor_up_cap_hz;
static int32_t motor_direction, backlash_direction;
static float motor_wrong_accum_deg;
static float estimate_x, estimate_v, prev_measured_x;
static float last_valid_x, last_valid_v;
static float trail_x, trail_delta_x;
static uint32_t trail_tick;
static float previous_motor, progress_motor, direction_motor;
static float last_raw_abs_deg;
static float uncompensated_target, backlash_offset;

/* Chassis motion observer (read-only observation of line_follow / wheel_test). */
static uint32_t prev_line_state, prev_race_phase;
static uint32_t launch_armed, launch_active, launch_start_tick;
static uint32_t brake_ff_active, brake_ff_start_tick, brake_ff_decay_tick;
static uint32_t finish_hold_active, finish_hold_tick, finish_settle_tick;
static uint32_t finish_level_active, finish_level_tick;
/* Q3 stationary trajectory state (O -> +5 cm -> -5 cm settle <= 5 s). */
enum { Q3_IDLE = 0U, Q3_ENERGIZE = 1U, Q3_TO_POS5 = 2U, Q3_TO_NEG5 = 3U, Q3_HOLD_NEG5 = 4U };
static uint32_t q3_phase, q3_run_start_tick, q3_stage_tick, q3_stable_tick, q3_done_notified;
static float q3_traj_start, q3_traj_end, q3_traj_seconds;
static uint32_t prev_q3_running;
static uint32_t stiction_tick, stiction_active;
static int32_t stiction_dir;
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

static void Fail(uint32_t reason)
{
  Stepper_Stop();
  ball_error = reason;
  ball_last_fault_reason = reason;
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
    isfinite(c->motor_limit_deg) && c->motor_limit_deg > 0.0f && c->motor_limit_deg <= 600.0f &&
    c->max_step_hz >= 20U && c->max_step_hz <= 2000U;
}

static void SaveTraceToFlash(uint32_t end_line_state)
{
  if (!trace_dirty || ball_trace_count == 0U) return;
  trace_dirty = 0U;
  /* Stop both motors, let any in-flight OLED I2C1 frame finish, and suspend I2C2
   * before blocking Flash programming so neither I2C bus stalls. */
  Stepper_Stop();
  Wheel_TestEmergencyStop();
  uint32_t oled_wait = HAL_GetTick();
  while (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY && Age(HAL_GetTick(), oled_wait) < 15U) {}
  VisionI2C_Suspend();

  BallTraceHeader hdr;
  memset(&hdr, 0, sizeof(hdr));
  hdr.magic = BALL_TRACE_FLASH_MAGIC;
  hdr.firmware_version = stepper_firmware_version;
  hdr.count = ball_trace_count > BALL_TRACE_CAPACITY ? BALL_TRACE_CAPACITY : ball_trace_count;
  hdr.lap_ms = line_race_lap_ms ? line_race_lap_ms : line_race_elapsed_ms;
  hdr.end_line_state = end_line_state;
  hdr.end_line_fault = line_fault;
  hdr.end_ball_error = ball_error ? ball_error : ball_last_fault_reason;
  hdr.lost_events = ball_vision_lost_events;
  hdr.locked_target_cm = ball_locked_target_cm;
  hdr.max_abs_err_cm = ball_max_abs_err_cm;
  hdr.level_offset_deg = ball_level_offset_deg;

  /* Append across 8 x 16 KB slots in 128 KB Sector 11 so multi-lap tests keep
   * every run intact; only erase Sector 11 once all 8 slots are occupied. */
  uint32_t slot = BALL_TRACE_FLASH_SLOTS;
  for (uint32_t s = 0U; s < BALL_TRACE_FLASH_SLOTS; s++) {
    uint32_t base = BALL_TRACE_FLASH_ADDR + s * BALL_TRACE_FLASH_SLOT_SIZE;
    if (*(const volatile uint32_t *)base == 0xFFFFFFFFU) {
      slot = s;
      break;
    }
  }

  HAL_StatusTypeDef st = HAL_FLASH_Unlock();
  if (st == HAL_OK) {
    if (slot >= BALL_TRACE_FLASH_SLOTS) {
      FLASH_EraseInitTypeDef erase = {0};
      uint32_t sector_err = 0U;
      erase.TypeErase = FLASH_TYPEERASE_SECTORS;
      erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
      erase.Sector = FLASH_SECTOR_11;
      erase.NbSectors = 1U;
      st = HAL_FLASHEx_Erase(&erase, &sector_err);
      slot = 0U;
    }
    if (st == HAL_OK) {
      hdr.reserved = slot;
      ball_trace_last_slot = slot;
      uint32_t addr = BALL_TRACE_FLASH_ADDR + slot * BALL_TRACE_FLASH_SLOT_SIZE;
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

  float lock_cm = 0.0f;
  uint32_t start_lost = BALL_VISION_OK;
  if (s->count != 0U && s->online && s->valid && s->quality >= QUALITY_MIN) {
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
  } else {
    /* RUN pressed while ball momentarily occluded/undetected: hold level cleanly
     * at 0 deg until the first fresh frame arrives instead of blind-slamming. */
    lock_cm = seen_any_valid ? Clamp(last_valid_x, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM) : 0.0f;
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
    sample_tick = now;
    start_lost = BALL_VISION_LOST_CENTER;
  }

  if (absolute_record_valid && absolute_signal_valid) {
    ball_level_offset_deg = absolute_relative_deg;
    last_raw_abs_deg = absolute_relative_deg;
    ball_motor_angle_deg = 0.0f;
    previous_motor = 0.0f;
    encoder_count = absolute_frame_count;
    ball_encoder_tick = now;
  }

  ball_locked_target_cm = Clamp(lock_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_cm = ball_locked_target_cm;
  ball_reference_velocity_cm_s = 0.0f;
  ball_target_locked = 1U;
  ball_max_abs_err_cm = 0.0f;
  ball_vision_lost = start_lost;
  ball_lost_ms = 0U;
  ball_vision_lost_events = 0U;
  ball_integral_cm_s2 = 0.0f;
  ball_tilt_target_deg = 0.0f;
  ball_motor_target_deg = 0.0f;
  uncompensated_target = 0.0f;
  backlash_offset = 0.0f;
  backlash_direction = 0;
  motor_monitor = 0U;
  motor_recover_until_tick = 0U;
  motor_up_cap_hz = ball_motor_up_max_hz;
  motor_wrong_accum_deg = 0.0f;
  ball_motor_slip_recoveries = 0U;
  ball_slip_reanchors = 0U;
  stiction_tick = 0U;
  stiction_active = 0U;
  stiction_dir = 0;
  ball_last_fault_reason = BALL_OK;
  ball_trace_count = 0U;
  ball_trace_saved_ok = 0U;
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
  trace_dirty = 0U;

  estimate_x = estimate_v = prev_measured_x = 0.0f;
  last_valid_x = last_valid_v = 0.0f;
  trail_x = trail_delta_x = 0.0f;
  trail_tick = now;
  camera_count = camera_tick = sample_tick = seen_any_valid = 0U;
  encoder_count = ball_encoder_tick = 0U;
  ball_control_tick = motor_tick = trace_start_tick = trace_sample_tick = now;
  motor_monitor = 0U;
  motor_recover_until_tick = 0U;
  motor_up_cap_hz = ball_motor_up_max_hz;
  motor_wrong_accum_deg = 0.0f;
  ball_motor_slip_recoveries = 0U;
  ball_slip_reanchors = 0U;
  stiction_tick = 0U;
  stiction_active = 0U;
  stiction_dir = 0;
  motor_direction = backlash_direction = 0;
  uncompensated_target = backlash_offset = 0.0f;
  prev_line_state = line_state;
  prev_race_phase = line_race_phase;
  launch_armed = launch_active = finish_hold_active = finish_level_active = 0U;
  q3_phase = Q3_IDLE;
  q3_done_notified = 0U;
  prev_q3_running = line_q3_running;
  q3_run_start_tick = q3_stage_tick = q3_stable_tick = now;
  q3_traj_start = q3_traj_end = 0.0f;
  q3_traj_seconds = 1.0f;
  brake_ff_active = 0U;
  last_raw_abs_deg = absolute_relative_deg;
  launch_start_tick = finish_hold_tick = finish_settle_tick = brake_ff_start_tick = brake_ff_decay_tick = now;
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
  /* Require strong physical evidence that the ball actually exited at an end;
   * mid-beam and off-center (+/-7 cm) glare/blur dropouts stay BALL_VISION_LOST_CENTER. */
  if (x >= edge || (hint >= hint_limit && v >= 12.0f) ||
      (x >= 7.5f && (v >= 14.0f || trend >= 3.0f))) {
    return BALL_VISION_LOST_RIGHT;
  }
  if (x <= -edge || (hint <= -hint_limit && v <= -12.0f) ||
      (x <= -7.5f && (v <= -14.0f || trend <= -3.0f))) {
    return BALL_VISION_LOST_LEFT;
  }
  return BALL_VISION_LOST_CENTER;
}

static void UpdateCamera(const CameraSample *s, uint32_t now, uint32_t active)
{
  uint32_t got_valid = 0U;
  if (s->count != 0U && s->online && s->count != camera_count &&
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
        estimate_v = 0.5f * est_v + 0.3f * last_valid_v;
      } else {
        estimate_v = 0.0f;
      }
    } else {
      float dt = (float)delta * 0.001f;
      float prediction = estimate_x + estimate_v * dt;
      float residual = measured - prediction;
      float raw_v = Clamp((measured - prev_measured_x) / dt, -50.0f, 50.0f);
      if (fabsf(residual) > 1.8f + 18.0f * dt) {
        /* Suppress single-frame detection-box jump spikes so PD does not jerk. */
        estimate_x = prediction + 0.50f * residual;
        float clamped_v = Clamp(raw_v, -15.0f, 15.0f);
        estimate_v += 0.25f * (clamped_v - estimate_v);
      } else {
        estimate_x = prediction + 0.78f * residual;
        estimate_v += 0.45f * (raw_v - estimate_v);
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

  uint32_t active_age_ms = seen_any_valid ? age_ms : Age(now, sample_tick);
  /* Active mode: never fault on camera dropout; remember left/right disappearance side. */
  uint32_t missing_now = (!got_valid) &&
      ((!s->online) || (s->count != camera_count && (!s->valid || s->quality < QUALITY_MIN)) ||
       (active_age_ms > BALL_LOSS_GRACE_MS));

  if (missing_now && active_age_ms >= BALL_LOSS_GRACE_MS) {
    uint32_t prev_lost = ball_vision_lost;
    uint32_t side;
    if (prev_lost == BALL_VISION_LOST_RIGHT || prev_lost == BALL_VISION_LOST_LEFT) {
      side = prev_lost;
    } else {
      /* Never blindly upgrade a mid-beam glare/blur dropout into a hard end-slam. */
      side = ClassifyLossSide(last_valid_x, last_valid_v, trail_delta_x);
    }
    if (prev_lost == BALL_VISION_OK) ball_vision_lost_events++;
    ball_vision_lost = side;
    ball_lost_ms = active_age_ms;

    if (side == BALL_VISION_LOST_RIGHT) {
      /* Stuck at far right (+cm) blind end. */
      ball_position_cm = 13.0f;
      ball_velocity_cm_s = 0.0f;
    } else if (side == BALL_VISION_LOST_LEFT) {
      /* Stuck at far left (-cm) blind end. */
      ball_position_cm = -13.0f;
      ball_velocity_cm_s = 0.0f;
    } else if (active_age_ms <= BALL_CENTER_COAST_MS) {
      float coast_s = (float)active_age_ms * 0.001f;
      float decay = Clamp(1.0f - (float)active_age_ms / (float)BALL_CENTER_COAST_MS, 0.0f, 1.0f);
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
  ball_position_cm = Clamp(estimate_x + estimate_v * ((float)age_ms * 0.001f),
                           -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
  ball_velocity_cm_s = estimate_v;
}

static uint32_t CheckEncoder(uint32_t now, uint32_t active)
{
  if (!absolute_record_valid) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  /* Tolerate brief EMI/vibration dropouts (up to 500 ms) by holding stepper
   * in place instead of permanently killing ball control on a single glitch. */
  if (!absolute_signal_valid) {
    if (active) {
      ball_encoder_glitches++;
      Stepper_EnableHold();
      motor_monitor = 0U;
      if (Age(now, ball_encoder_tick) > 500U) {
        Fail(BALL_ENCODER_LOST);
      }
    }
    return 0U;
  }
  /* Unwrap encoder deltas continuously in active mode so >180 deg motor travel
   * (up to +/-13 deg beam tilt) never wraps across +/-180 deg. */
  if (absolute_frame_count != encoder_count) {
    float raw = absolute_relative_deg;
    if (active) {
      float step = WrapDeg180(raw - last_raw_abs_deg);
      if (!isfinite(step) || fabsf(step) > 25.0f) {
        /* Reject single-frame capture spike instead of latching a fatal fault. */
        ball_encoder_glitches++;
        encoder_count = absolute_frame_count;
        Stepper_EnableHold();
        motor_monitor = 0U;
        if (Age(now, ball_encoder_tick) > 500U) {
          Fail(BALL_ENCODER_JUMP);
        }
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
  } else if (Age(now, ball_encoder_tick) > 500U) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  if (!isfinite(ball_motor_angle_deg) ||
      ball_motor_angle_deg < BALL_MOTOR_MIN_LIMIT_DEG ||
      ball_motor_angle_deg > calibration.motor_limit_deg) {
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

  if (!ball_launch_comp_enable ||
      app_question_mode == APP_MODE_Q2 || app_question_mode == APP_MODE_Q3 ||
      (cur_line_state != 1U && !(cur_line_state == 3U && brake_ff_active))) {
    brake_ff_active = 0U;
    prev_race_phase = line_race_phase;
    ball_launch_ff_deg = 0.0f;
    ball_accel_ff_deg = 0.0f;
    ball_total_ff_deg = 0.0f;
    return 0.0f;
  }

  uint32_t rphase = line_race_phase;
  if (cur_line_state == 1U) {
    /* Chassis holds stationary for 320 ms after RUN:
     * - 0..160 ms: stepper driver energizes cleanly at 0 deg.
     * - 160..320 ms: beam pre-tilts toward -1.5 deg before wheels start moving.
     * This eliminates the 350 ms phase lag that previously let the ball surge uphill. */
    if (launch_armed &&
        (raw_speed_cm_s >= 0.8f || Age(now, launch_start_tick) >= ball_launch_pre_delay_ms)) {
      launch_armed = 0U;
      launch_active = 1U;
      launch_start_tick = now;
    }
    /* Coordinated finish-brake pre-tilt: the instant chassis enters RACE_BRAKE (5),
     * lift the beam early so the 80 Hz low-frequency lift is already in place before
     * deceleration pushes the steel ball forward. */
    if (rphase == 5U && prev_race_phase != 5U) {
      brake_ff_active = 1U;
      brake_ff_start_tick = now;
      brake_ff_decay_tick = 0U;
    } else if (rphase != 5U && rphase != 6U) {
      brake_ff_active = 0U;
    }
  }
  prev_race_phase = rphase;

  float sign = (ball_launch_sign >= 0.0f) ? 1.0f : -1.0f;

  float kick = 0.0f;
  if (launch_active) {
    uint32_t elapsed = Age(now, launch_start_tick);
    uint32_t ramp = ball_launch_ramp_ms;
    /* Preserve exact field-verified launch windows for Q4 (2026120446) vs Q5/Q6 (2026120431). */
    uint32_t hold = line_q4_mode ? 650U : 550U;
    uint32_t decay = line_q4_mode ? 900U : 450U;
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
  if (brake_ff_active) {
    float bmag = line_q4_mode ? 1.15f : Clamp(fabsf(ball_brake_pre_tilt_deg), 0.0f, fabsf(ball_beam_limit_deg));
    uint32_t belapsed = Age(now, brake_ff_start_tick);
    float bkick = -sign * bmag * Clamp((float)belapsed / 100.0f, 0.0f, 1.0f);
    float cut_spd = line_q4_mode ? 2.5f : 1.5f;
    uint32_t decay_win = line_q4_mode ? 80U : 350U;
    if (brake_ff_decay_tick == 0U && (raw_speed_cm_s < cut_spd || cur_line_state == 3U)) {
      brake_ff_decay_tick = now;
    }
    if (brake_ff_decay_tick != 0U) {
      uint32_t dms = Age(now, brake_ff_decay_tick);
      if (dms >= decay_win) {
        brake_ff_active = 0U;
        bkick = 0.0f;
      } else {
        bkick *= 1.0f - (float)dms / (float)decay_win;
      }
    }
    kick = bkick;
  } else if (rphase == 3U) {
    /* Subtle positive pre-tilt during gradual approach deceleration;
     * in Q4, pre-lift gently to +1.0 deg in the last ~10 cm before stop. */
    float pre = 0.45f;
    if (line_q4_mode && line_race_progress_counts + 700U >= line_q4_brake_after_b_counts) {
      pre = 1.00f;
    }
    kick = -sign * pre;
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
  total_ff = Clamp(total_ff, -6.0f, 6.0f);
  ball_total_ff_deg = total_ff;
  return total_ff;
}

static void MotorServo(uint32_t now)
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
  float safe_min = BALL_MOTOR_MIN_LIMIT_DEG + 4.0f;
  float safe_max = calibration.motor_limit_deg - 4.0f;
  ball_motor_target_deg = Clamp(goal + backlash_offset, safe_min, safe_max);

  float error = ball_motor_target_deg - ball_motor_angle_deg;
  if (fabsf(error) <= 0.65f) {
    Stepper_EnableHold();
    motor_monitor = 0U;
    return;
  }
  if (motor_recover_until_tick != 0U) {
    if ((int32_t)(now - motor_recover_until_tick) < 0) {
      Stepper_EnableHold();
      return;
    }
    motor_recover_until_tick = 0U;
  }
  int32_t direction = error > 0.0f ? 1 : -1;
  if (direction != motor_direction || !motor_monitor) {
    motor_direction = direction;
    motor_monitor = 0U;
    direction_motor = progress_motor = ball_motor_angle_deg;
    motor_tick = now;
  }
  /* Current wiring: DIR=1 increases permanent-reference motor angle (lifts beam). */
  Stepper_SetDirection(direction > 0 ? 1U : 0U);
  float gain = Clamp(ball_motor_servo_gain, 10.0f, 100.0f);
  uint32_t up_lim = (app_question_mode == APP_MODE_Q3) ? 110U : ball_motor_up_max_hz;
  if (up_lim < 45U) up_lim = 45U;
  if (up_lim > calibration.max_step_hz) up_lim = calibration.max_step_hz;
  if (motor_up_cap_hz < 45U || motor_up_cap_hz > up_lim) motor_up_cap_hz = up_lim;
  uint32_t down_lim = ball_motor_down_max_hz;
  if (down_lim < 55U) down_lim = 55U;
  if (down_lim > calibration.max_step_hz) down_lim = calibration.max_step_hz;
  uint32_t max_hz = (direction > 0) ? motor_up_cap_hz : down_lim;
  uint32_t min_hz = (direction > 0) ? 45U : 55U;
  if (min_hz > max_hz) min_hz = max_hz;
  uint32_t hz = (uint32_t)Clamp(fabsf(error) * gain, (float)min_hz, (float)max_hz);
  Stepper_SetSpeed(hz);
  Stepper_Start();
  if (stepper_state != STEPPER_RUNNING) return;
  if (!motor_monitor) {
    motor_monitor = 1U;
    motor_tick = now;
    progress_motor = direction_motor = ball_motor_angle_deg;
  }
  float dir_delta = (ball_motor_angle_deg - direction_motor) * (float)direction;
  if (dir_delta > 0.0f) {
    direction_motor = ball_motor_angle_deg;
    if (motor_wrong_accum_deg > 0.0f) {
      motor_wrong_accum_deg -= dir_delta * 2.0f;
      if (motor_wrong_accum_deg < 0.0f) motor_wrong_accum_deg = 0.0f;
    }
  } else if (dir_delta < -4.0f) {
    /* Gravity slip detected on reversal/lift: brake briefly, drop lift speed
     * into higher-torque band, and retry instead of permanently latching BERR8. */
    motor_wrong_accum_deg += -dir_delta;
    if (motor_wrong_accum_deg >= 95.0f) {
      Fail(BALL_WRONG_DIRECTION);
      return;
    }
    ball_motor_slip_recoveries++;
    if (direction > 0) {
      if (motor_up_cap_hz > 85U) motor_up_cap_hz = 85U;
      else if (motor_up_cap_hz > 65U) motor_up_cap_hz = 65U;
      else if (motor_up_cap_hz > 50U) motor_up_cap_hz = 50U;
    }
    Stepper_EnableHold();
    motor_monitor = 0U;
    direction_motor = progress_motor = ball_motor_angle_deg;
    motor_recover_until_tick = now + 25U;
    return;
  }
  if (fabsf(ball_motor_angle_deg - progress_motor) >= 0.09f) {
    progress_motor = ball_motor_angle_deg;
    motor_tick = now;
  } else if (direction > 0 && motor_up_cap_hz > 50U && Age(now, motor_tick) >= 450U) {
    motor_up_cap_hz = (motor_up_cap_hz > 75U) ? 75U : 50U;
    ball_motor_slip_recoveries++;
    Stepper_EnableHold();
    motor_monitor = 0U;
    motor_recover_until_tick = now + 25U;
    motor_tick = now;
    return;
  } else if (Age(now, motor_tick) >= 3500U) {
    Fail(BALL_NO_MOTOR_PROGRESS);
  }
}

static void BeginQ3Stage(uint32_t phase, float start_cm, float end_cm, float seconds, uint32_t now)
{
  q3_phase = phase;
  q3_stage_tick = now;
  q3_stable_tick = 0U;
  q3_traj_start = start_cm;
  q3_traj_end = end_cm;
  q3_traj_seconds = seconds > 0.2f ? seconds : 0.2f;
}

/* Quintic polynomial reference (zero vel & accel at endpoints) for Q3 O -> +5 -> -5 cm. */
static float EvalQ3Quintic(uint32_t now)
{
  float t = (float)Age(now, q3_stage_tick) * 0.001f;
  float dur = q3_traj_seconds;
  float s = Clamp(t / dur, 0.0f, 1.0f);
  float s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;
  float d = q3_traj_end - q3_traj_start;
  ball_reference_cm = q3_traj_start + d * (10.0f * s3 - 15.0f * s4 + 6.0f * s5);
  ball_reference_velocity_cm_s = d * (30.0f * s2 - 60.0f * s3 + 30.0f * s4) / dur;
  return d * (60.0f * s - 180.0f * s2 + 120.0f * s3) / (dur * dur);
}

void BallBeam_Task(uint32_t now)
{
  if (ball_request == 2U || ball_request == 3U) {
    ball_request = 0U;
    q3_phase = Q3_IDLE;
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

  uint32_t cur_mode = app_question_mode;
  uint32_t cur_line_state = line_state;
  uint32_t cur_q3_run = line_q3_running;

  if (cur_mode == APP_MODE_Q2) {
    /* Q2 fast line-following only: stepper stays completely disabled and idle. */
    if (ball_stage != BALL_IDLE) ResetToIdle();
    launch_armed = launch_active = finish_hold_active = finish_level_active = 0U;
    q3_phase = Q3_IDLE;
    prev_line_state = cur_line_state;
    prev_q3_running = cur_q3_run;
    Stepper_Stop();
    (void)CheckEncoder(now, 0U);
    UpdateCamera(&sample, now, 0U);
    return;
  }

  if (cur_mode == APP_MODE_Q3) {
    if (cur_q3_run && !prev_q3_running) {
      /* Q3 started on RUN: latch level 0 deg, energize 160 ms, then run O -> +5 -> -5 cm. */
      launch_armed = launch_active = finish_hold_active = finish_level_active = 0U;
      LockAndActivate(&sample, now);
      q3_run_start_tick = now;
      q3_done_notified = 0U;
      BeginQ3Stage(Q3_ENERGIZE, ball_locked_target_cm, ball_locked_target_cm, 0.16f, now);
    } else if (!cur_q3_run && prev_q3_running) {
      q3_phase = Q3_IDLE;
      q3_done_notified = 0U;
      ResetToIdle();
      SaveTraceToFlash(0U);
    }
    prev_q3_running = cur_q3_run;
    prev_line_state = cur_line_state;
  } else {
    if (prev_q3_running) {
      q3_phase = Q3_IDLE;
      q3_done_notified = 0U;
      prev_q3_running = 0U;
      ResetToIdle();
    }
    if (cur_line_state == 1U && prev_line_state != 1U) {
      /* RUN pressed: immediately latch current ball position & beam angle and arm launch FF. */
      launch_armed = 1U;
      launch_active = 0U;
      finish_hold_active = 0U;
      finish_level_active = 0U;
      launch_start_tick = now;
      LockAndActivate(&sample, now);
    } else if ((cur_line_state == 0U && prev_line_state != 0U) ||
               (cur_line_state == 2U && prev_line_state != 2U)) {
      /* Manual stop or line fault: disable stepper immediately and persist trace to Flash. */
      launch_armed = 0U;
      launch_active = 0U;
      finish_hold_active = 0U;
      finish_level_active = 0U;
      ResetToIdle();
      SaveTraceToFlash(cur_line_state);
    } else if (cur_line_state == 3U && prev_line_state != 3U) {
      /* Lap finished cleanly: actively settle the ball onto locked target before releasing. */
      launch_armed = 0U;
      launch_active = 0U;
      finish_hold_active = 1U;
      finish_level_active = 0U;
      finish_hold_tick = now;
      finish_settle_tick = 0U;
      if (line_q4_mode) {
        /* Bleed off deceleration bias integral so stationary beam returns naturally to 0 deg. */
        ball_integral_cm_s2 *= 0.25f;
      }
    }
    prev_line_state = cur_line_state;
  }

  if (finish_hold_active) {
    uint32_t held_ms = Age(now, finish_hold_tick);
    uint32_t min_ms = line_q4_mode ? BALL_Q4_FINISH_MIN_MS : BALL_FINISH_MIN_MS;
    uint32_t settle_ms = line_q4_mode ? BALL_Q4_FINISH_SETTLE_MS : BALL_FINISH_SETTLE_MS;
    uint32_t max_ms = line_q4_mode ? BALL_Q4_FINISH_MAX_MS : BALL_FINISH_MAX_MS;
    float err_th = line_q4_mode ? BALL_Q4_FINISH_ERR_CM : BALL_FINISH_ERR_CM;
    float vel_th = line_q4_mode ? BALL_Q4_FINISH_VEL_CM_S : BALL_FINISH_VEL_CM_S;
    uint32_t settled = (ball_vision_lost == BALL_VISION_OK &&
                        fabsf(ball_reference_cm - ball_position_cm) <= err_th &&
                        fabsf(ball_velocity_cm_s) <= vel_th);
    if (settled) {
      if (finish_settle_tick == 0U) finish_settle_tick = now;
    } else {
      finish_settle_tick = 0U;
    }
    uint32_t lost_finish = (ball_vision_lost != BALL_VISION_OK && ball_lost_ms >= 1000U);
    if (held_ms >= max_ms || lost_finish ||
        (held_ms >= min_ms && finish_settle_tick != 0U &&
         Age(now, finish_settle_tick) >= settle_ms)) {
      finish_hold_active = 0U;
      if (line_q4_mode && fabsf(ball_motor_angle_deg) > 2.5f) {
        /* Briefly drive beam cleanly back to level 0.0 deg (~100 ms) before power-off. */
        finish_level_active = 1U;
        finish_level_tick = now;
        ball_integral_cm_s2 = 0.0f;
      } else {
        ResetToIdle();
        SaveTraceToFlash(3U);
      }
    }
  }
  if (finish_level_active) {
    if (fabsf(ball_motor_angle_deg) <= 2.5f || Age(now, finish_level_tick) >= BALL_Q4_LEVEL_MAX_MS) {
      finish_level_active = 0U;
      ResetToIdle();
      SaveTraceToFlash(3U);
    }
  }

  float ff_tilt_deg = ComputeLaunchFeedforward(now, dt, cur_line_state);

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
  if (!CheckEncoder(now, 1U)) return;
  if (stepper_error) { Fail(BALL_DRIVE_ERROR); return; }

  float q3_accel_ff = 0.0f;
  if (cur_mode == APP_MODE_Q3 && q3_phase != Q3_IDLE) {
    if (q3_phase == Q3_ENERGIZE) {
      ball_reference_cm = ball_locked_target_cm;
      ball_reference_velocity_cm_s = 0.0f;
      if (Age(now, q3_stage_tick) >= 160U) {
        BeginQ3Stage(Q3_TO_POS5, ball_position_cm, 5.0f, 1.45f, now);
      }
    } else if (q3_phase == Q3_TO_POS5) {
      q3_accel_ff = EvalQ3Quintic(now);
      uint32_t stage_ms = Age(now, q3_stage_tick);
      if (ball_vision_lost == BALL_VISION_OK &&
          ((stage_ms >= 850U && ball_position_cm >= 4.65f && ball_velocity_cm_s <= 2.4f) ||
           (stage_ms >= 1450U && ball_position_cm >= 4.35f) ||
           stage_ms >= 1850U)) {
        ball_integral_cm_s2 = 0.0f;
        BeginQ3Stage(Q3_TO_NEG5, Clamp(ball_position_cm, 3.0f, 6.0f), -5.0f, 1.95f, now);
      }
    } else if (q3_phase == Q3_TO_NEG5) {
      q3_accel_ff = EvalQ3Quintic(now);
      uint32_t stage_ms = Age(now, q3_stage_tick);
      if (ball_vision_lost == BALL_VISION_OK && stage_ms >= 1500U &&
          fabsf(ball_position_cm + 5.0f) <= 0.60f && fabsf(ball_velocity_cm_s) <= 2.0f) {
        if (q3_stable_tick == 0U) q3_stable_tick = now;
        if (Age(now, q3_stable_tick) >= 100U) {
          q3_phase = Q3_HOLD_NEG5;
          if (!q3_done_notified) {
            q3_done_notified = 1U;
            LineFollow_NotifyQ3Done(Age(now, q3_run_start_tick));
          }
        }
      } else {
        q3_stable_tick = 0U;
      }
    } else {
      /* Q3_HOLD_NEG5: hold calmly and rock-steady at -5.0 cm until RUN/MODE. */
      ball_reference_cm = -5.0f;
      ball_reference_velocity_cm_s = 0.0f;
    }
  } else {
    ball_reference_cm = Clamp(ball_locked_target_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
    ball_reference_velocity_cm_s = 0.0f;
  }

  float error = ball_reference_cm - ball_position_cm;
  if (cur_line_state == 1U && ball_vision_lost == BALL_VISION_OK) {
    float abs_err = fabsf(error);
    if (abs_err > ball_max_abs_err_cm) ball_max_abs_err_cm = abs_err;
  }

  /* Asymmetric dynamic tilt bounds matched to asymmetric actuator speed (80 Hz up vs 160 Hz down):
   * - Lifting (+tilt) up to +4.5 deg is safe because dropping back down runs fast at 160 Hz.
   * - Pressing down (-tilt) is strictly capped at -3.2 deg (-3.8 deg during launch FF) so the
   *   beam never falls into a deep negative well that takes 0.8-1.0 s for 80 Hz lift to climb
   *   out of, eliminating large-excursion ping-pong limit-cycle oscillation. */
  float dyn_pos_lim = Clamp(fabsf(ball_beam_limit_deg), 1.5f, 8.5f);
  float dyn_neg_lim = (ff_tilt_deg < -0.60f) ? 3.8f : 3.2f;
  if (dyn_neg_lim > dyn_pos_lim) dyn_neg_lim = dyn_pos_lim;
  float beam_slew = Clamp(fabsf(ball_beam_slew_deg_s), 15.0f, 100.0f);
  float abs_min_deg = (ball_vision_lost == BALL_VISION_LOST_RIGHT) ? -8.5f : -4.8f;
  float abs_max_deg = 26.5f;
  float bias_deg = ball_integral_cm_s2 * (RAD_TO_DEG / BALL_K_CM_S2_RAD);
  float raw_tilt;

  if (finish_level_active || (cur_mode == APP_MODE_Q3 && q3_phase == Q3_ENERGIZE)) {
    raw_tilt = 0.0f;
  } else if (ball_vision_lost == BALL_VISION_LOST_RIGHT || ball_vision_lost == BALL_VISION_LOST_LEFT) {
    /* Ball is truly pinned at far end (strong edge evidence): climb smoothly from
     * 3.0 -> 7.5 deg relative to learned level bias; if still unseen past 1.5 s,
     * deepen gently up to 9.5 deg to break end stiction while keeping bias frozen. */
    float max_rescue = Clamp(fabsf(ball_loss_rescue_max_deg), dyn_pos_lim, 9.5f);
    float base_rescue = Clamp(fabsf(ball_loss_rescue_tilt_deg), 0.5f, max_rescue);
    float lost_s = (float)ball_lost_ms * 0.001f;
    float rescue = Clamp(base_rescue + 3.0f * lost_s, base_rescue, max_rescue);
    if (lost_s > 1.5f) {
      float extra = Clamp((lost_s - 1.5f) * 1.5f, 0.0f, 2.0f);
      rescue = Clamp(rescue + extra, base_rescue, 9.5f);
    }
    if (beam_slew > 55.0f) beam_slew = 55.0f;
    if (ball_vision_lost == BALL_VISION_LOST_RIGHT) {
      float hold_prior = (ball_tilt_target_deg < bias_deg) ? (bias_deg - ball_tilt_target_deg) : 0.0f;
      if (hold_prior > rescue) rescue = Clamp(hold_prior, base_rescue, 9.5f);
      float boost = (ff_tilt_deg < 0.0f) ? ff_tilt_deg * 0.5f : 0.0f;
      raw_tilt = bias_deg - rescue + boost;
    } else {
      float hold_prior = (ball_tilt_target_deg > bias_deg) ? (ball_tilt_target_deg - bias_deg) : 0.0f;
      if (hold_prior > rescue) rescue = Clamp(hold_prior, base_rescue, 9.5f);
      float boost = (ff_tilt_deg > 0.0f) ? ff_tilt_deg * 0.5f : 0.0f;
      raw_tilt = bias_deg + rescue + boost;
    }
  } else if (ball_vision_lost == BALL_VISION_LOST_CENTER) {
    /* Mid-beam glare/blur dropout or waiting for first frame on RUN:
     * freeze bias integral and calmly hold learned physical level (plus mild FF)
     * so we never slam the ball off-center. Only after 2.5 s unseen, apply a
     * gentle +/-2.0 deg nudge to coax the ball back into view. */
    float mild_ff = Clamp(ff_tilt_deg * 0.5f, -2.5f, 2.5f);
    float probe = 0.0f;
    /* Never blind-probe during stationary finish settle (would tilt an already-settled ball). */
    if (!finish_hold_active && ball_lost_ms >= BALL_CENTER_PROBE_MS) {
      float side_hint = last_valid_x + Clamp(last_valid_v * 0.12f, -3.0f, 3.0f);
      probe = (side_hint >= 0.0f) ? -BALL_CENTER_PROBE_DEG : BALL_CENTER_PROBE_DEG;
    }
    if (beam_slew > 40.0f) beam_slew = 40.0f;
    raw_tilt = bias_deg + mild_ff + probe;
  } else {
    float kp = Clamp(ball_kp, 0.5f, 6.0f);
    float kv = Clamp(ball_kv, 1.0f, 12.0f);
    float vlim = Clamp(ball_vel_limit_cm_s, 4.0f, 35.0f);
    if (cur_mode == APP_MODE_Q3) {
      if (q3_phase == Q3_HOLD_NEG5) {
        /* Calm low-noise hold at -5 cm so pixel velocity jitter never excites micro-oscillation. */
        kp = 1.35f;
        kv = 3.2f;
        vlim = 9.0f;
      } else {
        kp = 1.60f;
        kv = 4.5f;
        vlim = 10.5f;
      }
    }
    float requested_velocity = ball_reference_velocity_cm_s + kp * error;
    float velocity = Clamp(requested_velocity, -vlim, vlim);
    float velocity_error = velocity - ball_velocity_cm_s;

    if (cur_mode == APP_MODE_Q3) {
      uint32_t q3_ms = Age(now, q3_stage_tick);
      if (q3_phase == Q3_TO_POS5) {
        /* Asymmetric push vs brake: +2.55 deg crisp push toward +5 cm, -3.5 deg brake -> zero overshoot.
         * Unlock gentle stiction integral if ball stalls late in stage so it never hangs short of +5. */
        if (q3_ms >= 1200U && fabsf(error) > 0.25f && fabsf(ball_velocity_cm_s) <= 1.2f) {
          ball_integral_cm_s2 = Clamp(ball_integral_cm_s2 + 12.0f * error * dt, -45.0f, 45.0f);
        } else {
          ball_integral_cm_s2 *= Clamp(1.0f - 8.0f * dt, 0.0f, 1.0f);
        }
        dyn_pos_lim = 2.55f;
        dyn_neg_lim = 3.50f;
        if (beam_slew > 65.0f) beam_slew = 65.0f;
      } else if (q3_phase == Q3_TO_NEG5) {
        /* Asymmetric push vs brake: -2.55 deg crisp push toward -5 cm, +3.5 deg brake.
         * Unlock stiction integral late in stage (t >= 1.3 s) so ball never stalls short at -4.2 cm! */
        if (q3_ms >= 1300U && fabsf(error) > 0.25f && fabsf(ball_velocity_cm_s) <= 1.8f) {
          ball_integral_cm_s2 = Clamp(ball_integral_cm_s2 + 12.0f * error * dt, -45.0f, 45.0f);
        } else if (fabsf(ball_velocity_cm_s) > 2.2f) {
          ball_integral_cm_s2 *= Clamp(1.0f - 6.0f * dt, 0.0f, 1.0f);
        }
        dyn_pos_lim = 3.50f;
        dyn_neg_lim = 2.55f;
        if (beam_slew > 65.0f) beam_slew = 65.0f;
      } else {
        /* Q3_HOLD_NEG5: gently absorb true static table tilt (+/-2.7 deg), freeze inside +/-0.25 cm. */
        if (fabsf(error) > 0.25f && fabsf(ball_velocity_cm_s) <= 2.2f) {
          ball_integral_cm_s2 = Clamp(ball_integral_cm_s2 + 6.0f * error * dt, -45.0f, 45.0f);
        }
        dyn_pos_lim = 2.60f;
        dyn_neg_lim = 2.60f;
        if (beam_slew > 40.0f) beam_slew = 40.0f;
      }
    } else {
      /* Steady-state tilt bias integrator: absorbs chassis pitch & upward belt slip
       * (asymmetric: up to +21.7 deg positive drift, -2.7 deg negative so oscillation
       * never winds bias negative into a deep -7 deg well).
       * During stationary finish settle, gently boost ki (1.8x) to break rolling
       * stiction and bring the ball precisely back onto the locked target. */
      float ki = Clamp(ball_ki_dist, 0.0f, 30.0f);
      if (finish_hold_active) ki *= 1.8f;
      float ki_lim = Clamp(ball_ki_limit_cm_s2, 0.0f, 380.0f);
      float ki_neg_lim = (ki_lim > 45.0f) ? 45.0f : ki_lim;
      if (ball_vision_lost == BALL_VISION_OK && fabsf(ff_tilt_deg) <= 0.60f &&
          fabsf(ball_velocity_cm_s) <= 7.0f) {
        if (fabsf(error) > 0.15f) {
          ball_integral_cm_s2 = Clamp(ball_integral_cm_s2 + ki * error * dt, -ki_neg_lim, ki_lim);
        }
      }
    }
    bias_deg = ball_integral_cm_s2 * (RAD_TO_DEG / BALL_K_CM_S2_RAD);

    /* Software fallback against progressive upward belt/pulley slip:
     * If encoder angle & learned bias climb high while the ball is still pinned
     * on the negative side, seamlessly shift software zero by -5.0 deg (-95 deg motor)
     * so control never hits the +26.5 deg ceiling (0 intervention when screw is tight). */
    if (ball_slip_reanchors < BALL_REANCHOR_MAX_CNT &&
        bias_deg >= 14.0f && ball_motor_angle_deg >= 320.0f && error > 0.8f) {
      float shift_beam = 5.0f;
      float shift_motor = shift_beam * calibration.motor_deg_per_beam_deg *
                          (float)calibration.motor_to_ball_sign;
      ball_motor_angle_deg -= shift_motor;
      ball_motor_target_deg -= shift_motor;
      ball_tilt_target_deg -= shift_beam;
      uncompensated_target -= shift_motor;
      previous_motor -= shift_motor;
      direction_motor -= shift_motor;
      progress_motor -= shift_motor;
      ball_integral_cm_s2 -= shift_beam * (BALL_K_CM_S2_RAD / RAD_TO_DEG);
      bias_deg = ball_integral_cm_s2 * (RAD_TO_DEG / BALL_K_CM_S2_RAD);
      ball_slip_reanchors++;
    }

    float pd_tilt = (kv * velocity_error + q3_accel_ff) * (RAD_TO_DEG / BALL_K_CM_S2_RAD);

    /* Gentle stiction breakaway: if the ball stalls near target (0.55..3.0 cm,
     * |vel| < 0.55 cm/s) for >140 ms, add a subtle +/-0.55 deg nudge and drop
     * it immediately once motion starts (|vel| > 0.85 cm/s). */
    float stiction_tilt = 0.0f;
    float abs_err = fabsf(error);
    float abs_vel = fabsf(ball_velocity_cm_s);
    if (cur_mode != APP_MODE_Q3 && fabsf(ff_tilt_deg) <= 0.60f && abs_err >= 0.55f && abs_err <= 3.0f && abs_vel <= 0.55f) {
      int32_t dir = (error > 0.0f) ? 1 : -1;
      if (dir != stiction_dir) {
        stiction_dir = dir;
        stiction_tick = now;
        stiction_active = 0U;
      } else if (Age(now, stiction_tick) >= BALL_STICTION_WAIT_MS) {
        stiction_active = 1U;
      }
    } else if (abs_err <= 0.45f || abs_vel >= 0.85f || fabsf(ff_tilt_deg) > 0.60f) {
      stiction_active = 0U;
      stiction_dir = 0;
      stiction_tick = now;
    }
    if (stiction_active) {
      stiction_tilt = (float)stiction_dir * BALL_STICTION_TILT_DEG;
    }

    float dyn_tilt = Clamp(pd_tilt + ff_tilt_deg + stiction_tilt, -dyn_neg_lim, dyn_pos_lim);
    if (cur_mode == APP_MODE_Q3 && q3_phase == Q3_HOLD_NEG5 &&
        abs_err <= 0.30f && abs_vel <= 0.65f) {
      /* Settled deadband at -5 cm: lock stepper still on learned static level bias so ball stops dead. */
      dyn_tilt = 0.0f;
    }
    raw_tilt = bias_deg + dyn_tilt;

    /* Anti-slapback: while the ball is returning toward target and still >2.5 cm
     * away, never slam strong opposite-sign brake tilt that knocks it back to end. */
    if (error > 2.5f && ball_velocity_cm_s > 0.0f) {
      float floor_tilt = bias_deg - 1.5f;
      if (raw_tilt < floor_tilt) raw_tilt = floor_tilt;
    } else if (error < -2.5f && ball_velocity_cm_s < 0.0f) {
      float ceil_tilt = bias_deg + 1.5f;
      if (raw_tilt > ceil_tilt) raw_tilt = ceil_tilt;
    }
  }

  float desired = Clamp(raw_tilt, abs_min_deg, abs_max_deg);
  float next = Clamp(desired, ball_tilt_target_deg - beam_slew * dt,
                     ball_tilt_target_deg + beam_slew * dt);
  ball_tilt_target_deg = next;
  MotorServo(now);

  if (ball_trace_count < BALL_TRACE_CAPACITY && Age(now, trace_sample_tick) >= BALL_TRACE_PERIOD_MS) {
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
    ts->stepper_hz = (uint16_t)stepper_actual_hz;
    ts->vision_lost = (uint8_t)ball_vision_lost;
    ts->vision_valid = (uint8_t)vision_valid;
    ball_trace_count++;
  }
}
