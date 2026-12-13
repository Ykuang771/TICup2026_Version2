#include "ball_beam.h"
#include "ball_observer.h"
#include "stepper.h"
#include "absolute_reference.h"
#include "vision_i2c.h"
#include "line_follow.h"
#include "wheel_test.h"
#include <math.h>
#include <string.h>

extern volatile uint32_t stepper_firmware_version;

#define CONTROL_MS              10U
#define BALL_TRACE_PERIOD_MS    70U
#define QUALITY_MIN             30U
#define BALL_TARGET_LIMIT_CM    10.5f
#define BALL_MEAS_CLAMP_CM      14.0f
#define BALL_LOCK_FRESH_MS      500U
#define BALL_LOSS_GRACE_MS      180U
#define BALL_CENTER_UPGRADE_MS  220U
#define CAMERA_CONFIRM_GAP_MS   180U
#define CAMERA_RECOVERY_SLEW_MS 120U
#define CAMERA_TRACE_ADDR       0x080E5000U
#define CAMERA_TRACE_MAGIC      0x31525642U /* "BVR1" */
#define CAMERA_TRACE_CAPACITY   1600U
#define BALL_CENTER_COAST_MS    220U
#define BALL_FINISH_RELEASE_MS  800U
#define MOTOR_REVERSE_WAIT_MS   10U
#define MOTOR_PROGRESS_DEG      1.0f
#define MOTOR_PROGRESS_MS       2500U
#define MOTOR_RAMP_TRAVEL_DEG   10.0f
#define MOTOR_APPROACH_DEG      8.0f
#define MOTOR_APPROACH_HZ       40.0f
#define MOTOR_STALL_STEP1_MS    240U
#define MOTOR_STALL_STEP2_MS    520U
#define MOTOR_STALL_RESYNC_MS   950U
#define MOTOR_STALL_HOLD_MS     50U
#define MOTOR_STALL_MAX_RETRIES 2U
#define GRAVITY_CM_S2           980.0f
#define RAD_TO_DEG              57.2957795f

volatile uint32_t ball_stage, ball_error, ball_request;
volatile float ball_position_cm, ball_velocity_cm_s;
volatile float ball_reference_cm, ball_reference_velocity_cm_s;
volatile float ball_tilt_target_deg, ball_motor_target_deg;
volatile float ball_motor_angle_deg;

volatile uint32_t ball_target_locked, ball_has_valid_sample;
volatile float ball_locked_target_cm;
volatile float ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Asymmetric left-boost & upward-slip-resistant controller (2026121117):
 * - Separates relative corrective tilt delta_tilt ([-4.5, +5.5] deg) from
 *   learned level_trim ([-4.0, +7.5] deg), total travel [-8.0, +11.5] deg.
 * - Left side (ball at -cm, error > 0): stronger kp_left=0.95 deg/cm, strict
 *   sign lock, smart fast lift integrator when ball fails to accelerate right,
 *   and non-dropping left blind-end rescue climbing to +11.5 deg.
 * - Slip-immune zero re-anchoring when upward mechanical slip pushes integral >= +5.5 deg;
 *   upward stepper speed capped at 260 Hz (high torque) while downward stays crisp at 320 Hz. */
volatile float ball_beam_limit_deg = 14.5f;
volatile float ball_beam_slew_deg_s = 75.0f;
volatile float ball_motor_servo_gain = 36.0f;
volatile float ball_observer_bandwidth = 9.0f;
volatile float ball_control_bandwidth = 2.3f;
volatile float ball_damping_ratio = 2.50f;
volatile float ball_actuator_lead_s = 0.0f;
volatile float ball_cascade_kx = 1.00f;     /* Left-side position-to-tilt gain (deg/cm) */
volatile float ball_cascade_vmax = 2.2f;    /* Origin capture zone half-width (cm) */
volatile float ball_cascade_kv = 0.70f;     /* Near-origin overdamped catch damping (deg/(cm/s)) */
volatile float ball_cascade_kp = 0.35f;     /* Far-side soft damping (never flips sign) */
volatile float ball_cascade_ki = 0.45f;     /* Normal level trim integral gain */
volatile float ball_cascade_beam_lead = 0.75f; /* Right-side position-to-tilt gain (deg/cm) */
volatile float ball_integral_deg = 0.0f;
volatile float ball_integral_cm_s2 = 0.0f;
volatile float ball_k_cm_s2_rad = 950.0f;
volatile float ball_plant_gain = 6.5f;
volatile float ball_disturbance_cm_s2;
volatile float ball_camera_raw_cm, ball_camera_corrected_cm;
/* Measured capture-to-I2C latency from 2026121108 BVR1/BTR2 cross-correlation. */
volatile uint32_t ball_camera_latency_ms = 45U;
/* Enable only after fixed-ball tests verify the fit across several positions. */
volatile float ball_camera_height_cm, ball_camera_pivot_cm, ball_camera_optical_center_cm;
volatile float ball_geometry_motor_deg_per_beam_deg, ball_geometry_start_angle_deg;
/* Optional mapping from common PWM ramp to measured chassis speed. */
volatile float ball_planned_speed_per_pwm;

/* Tunable launch & longitudinal acceleration feedforward parameters.
 * Positive camera cm is toward rear/right (+13 cm on launch).
 * Positive beam angle accelerates ball toward +cm, so launch compensation
 * uses negative tilt (ball_launch_sign = -1.0f) to lift the rear end. */
volatile uint32_t ball_launch_comp_enable = 1U;
volatile float ball_launch_sign = -1.0f;
volatile float ball_launch_kick_deg = 2.6f;
volatile uint32_t ball_launch_ramp_ms = 80U;
volatile uint32_t ball_launch_hold_ms = 260U;
volatile uint32_t ball_launch_decay_ms = 260U;
volatile float ball_accel_ff_gain = 0.72f;
volatile float ball_brake_ff_gain = 0.70f;
volatile float ball_accel_ff_deadband_cm_s2 = 4.0f;
volatile float ball_accel_ff_max_deg = 7.5f;
/* Measured lap: 46935 counts over 614.2 cm => ~76.42 counts/cm. */
volatile float ball_wheel_counts_per_cm = 76.42f;

/* Non-dropping edge rescue: climbs steadily above current tilt up to +14.5 / -8.0 deg. */
volatile float ball_edge_loss_cm = 7.0f;
volatile float ball_edge_hint_cm = 8.0f;
volatile float ball_loss_rescue_tilt_deg = 4.5f;
volatile float ball_loss_rescue_max_deg = 14.5f;

volatile float ball_car_speed_cm_s, ball_car_accel_cm_s2;
volatile float ball_launch_ff_deg, ball_accel_ff_deg, ball_total_ff_deg;

volatile uint32_t ball_trace_count, ball_trace_saved_ok;
BallTraceSample ball_trace[BALL_TRACE_CAPACITY];
static uint32_t trace_dirty;
typedef struct {
  uint32_t elapsed_ms, camera_tick;
  int16_t raw_cm100, estimate_cm100, speed_cm100;
  uint8_t quality, flags;
} CameraTraceSample;
static CameraTraceSample camera_trace[CAMERA_TRACE_CAPACITY];
static uint32_t camera_trace_count;
_Static_assert(sizeof(CameraTraceSample) == 16, "Camera trace format");
_Static_assert(sizeof(BallTraceHeader) + sizeof(ball_trace) <=
               CAMERA_TRACE_ADDR - BALL_TRACE_FLASH_ADDR, "Trace regions overlap");

typedef struct {
  uint32_t count, online, valid, quality, camera_tick, received_tick;
  int32_t position;
} CameraSample;

static BallBeamCalibration calibration;
static uint32_t ball_control_tick;
static uint32_t camera_count, camera_tick, sample_tick, seen_any_valid;
static uint32_t raw_camera_count, raw_frame_new, camera_confirm, camera_candidate_tick;
static uint32_t camera_recent_recovery, camera_recovery_tick, camera_accepted;
static float camera_candidate_cm;
static uint32_t encoder_count, ball_encoder_tick;
static uint32_t motor_monitor, motor_tick, motor_resync_wait, motor_stall_retries;
static int32_t motor_direction, backlash_direction;
static BallObserver observer;
static float cam_pos_cm, cam_vel_cm_s, cam_prev_pos_cm, prev_ctrl_vel;
static uint32_t cam_prev_tick, cam_has_prev;
static float last_valid_x, last_valid_v;
static float trail_x, trail_delta_x;
static uint32_t trail_tick;
static float progress_motor, direction_motor, reverse_slip_deg, motor_breakaway_hz;
static float last_raw_abs_deg;
static float uncompensated_target, backlash_offset;
static uint32_t left_loss_reanchors;

/* Chassis motion observer (read-only observation of line_follow / wheel_test). */
static uint32_t prev_line_state;
static uint32_t launch_armed, launch_active, launch_start_tick;
static uint32_t finish_hold_active, finish_hold_tick;
static uint32_t trace_start_tick, trace_sample_tick;
static float filtered_car_speed, prev_filtered_car_speed, filtered_car_accel;
static uint32_t chassis_sample_tick;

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
  ball_stage = BALL_FAULT;
  motor_monitor = 0U;
  if (line_state == 1U) {
    Wheel_TestEmergencyStop();
    line_command = 2U;
  }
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

uint32_t BallBeam_CanStart(uint32_t now)
{
  CameraSample s;
  CameraSnapshot(&s);
  return ball_stage != BALL_WAIT_CALIBRATION && ball_stage != BALL_STOPPED &&
      absolute_record_valid && absolute_signal_valid && s.count != 0U && s.online &&
      s.valid && s.quality >= QUALITY_MIN && Age(now, s.received_tick) <= 100U &&
      fabsf((float)s.position * 0.01f) <= BALL_TARGET_LIMIT_CM;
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

static void SaveCameraTraceToFlash(void)
{
  if (!camera_trace_count) return;
  uint32_t addr = CAMERA_TRACE_ADDR + 4U;
  uint32_t header[] = {stepper_firmware_version, camera_trace_count, sizeof(CameraTraceSample)};
  HAL_StatusTypeDef status = HAL_OK;
  for (uint32_t i = 0; i < 3U && status == HAL_OK; i++, addr += 4U)
    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, header[i]);
  const uint32_t *sample = (const uint32_t *)camera_trace;
  uint32_t words = camera_trace_count * sizeof(CameraTraceSample) / sizeof(uint32_t);
  for (uint32_t i = 0; i < words && status == HAL_OK; i++, addr += 4U)
    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, sample[i]);
  if (status == HAL_OK)
    (void)HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CAMERA_TRACE_ADDR, CAMERA_TRACE_MAGIC);
}

static void SaveTraceToFlash(uint32_t end_line_state)
{
  if (!trace_dirty || ball_trace_count == 0U) return;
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
      addr += 4U; /* Write the valid marker after the payload. */
      for (uint32_t i = 1U; i < sizeof(hdr) / 4U && st == HAL_OK; i++, addr += 4U) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w[i]);
      }
      const uint32_t *dw = (const uint32_t *)ball_trace;
      uint32_t total_words = (hdr.count * sizeof(BallTraceSample)) / 4U;
      for (uint32_t i = 0U; i < total_words && st == HAL_OK; i++, addr += 4U) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, dw[i]);
      }
      if (st == HAL_OK) {
        SaveCameraTraceToFlash();
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, BALL_TRACE_FLASH_ADDR, hdr.magic);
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
  ball_integral_deg = 0.0f;
  ball_integral_cm_s2 = 0.0f;
  cam_vel_cm_s = 0.0f;
  prev_ctrl_vel = 0.0f;
  cam_has_prev = 0U;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  motor_monitor = 0U;
  motor_resync_wait = 0U;
  motor_stall_retries = 0U;
  motor_breakaway_hz = (float)STEPPER_START_HZ;
  uncompensated_target = backlash_offset = 0.0f;
  backlash_direction = 0;
  left_loss_reanchors = 0U;
}

static void ReanchorUpwardSlip(float shift_deg)
{
  float shift_motor = shift_deg * calibration.motor_deg_per_beam_deg *
      (float)calibration.motor_to_ball_sign;
  ball_integral_deg -= shift_deg;
  ball_tilt_target_deg -= shift_deg;
  ball_motor_angle_deg -= shift_motor;
  ball_motor_target_deg -= shift_motor;
  uncompensated_target -= shift_motor;
  direction_motor -= shift_motor;
}

/* Immediately latch current ball position and hand-adjusted beam angle on RUN start. */
static void LockAndActivate(const CameraSample *s, uint32_t now)
{
  if (ball_stage == BALL_WAIT_CALIBRATION) return;
  if (ball_stage == BALL_FAULT) {
    Stepper_ClearFault();
    ball_error = BALL_OK;
  }

  float raw = (float)s->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM;
  float lock_cm = raw;
  if (ball_geometry_motor_deg_per_beam_deg > 0.0f)
    lock_cm = BallObserver_CorrectProjection(raw, ball_geometry_start_angle_deg,
        ball_camera_pivot_cm, ball_camera_optical_center_cm, ball_camera_height_cm);
  BallObserver_Reset(&observer);
  uint32_t init_latency = ball_camera_latency_ms <= 100U ? ball_camera_latency_ms : 100U;
  BallObserver_Measure(&observer, s->received_tick - init_latency, lock_cm, 12.0f, 0.0f, 1U);
  BallObserver_RecordInput(&observer, s->received_tick - init_latency,
                           ball_geometry_start_angle_deg, 0.0f);
  ball_camera_raw_cm = raw;
  ball_camera_corrected_cm = lock_cm;
  last_valid_x = trail_x = ball_last_valid_cm = ball_position_cm = lock_cm;
  cam_pos_cm = cam_prev_pos_cm = lock_cm;
  cam_vel_cm_s = 0.0f;
  prev_ctrl_vel = 0.0f;
  cam_prev_tick = s->received_tick;
  cam_has_prev = 1U;
  ball_integral_deg = 0.0f;
  ball_integral_cm_s2 = 0.0f;
  last_valid_v = trail_delta_x = ball_velocity_cm_s = ball_disturbance_cm_s2 = 0.0f;
  trail_tick = now;
  camera_count = s->count;
  raw_camera_count = s->count;
  camera_confirm = camera_candidate_tick = camera_recent_recovery = 0U;
  camera_tick = s->camera_tick;
  sample_tick = s->received_tick;
  seen_any_valid = 1U;

  if (absolute_record_valid && absolute_signal_valid) {
    ball_level_offset_deg = absolute_relative_deg;
    last_raw_abs_deg = absolute_relative_deg;
    ball_motor_angle_deg = 0.0f;
    encoder_count = absolute_frame_count;
    ball_encoder_tick = now;
  }

  ball_locked_target_cm = Clamp(lock_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_cm = ball_locked_target_cm;
  ball_reference_velocity_cm_s = 0.0f;
  ball_target_locked = 1U;
  ball_max_abs_err_cm = 0.0f;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  ball_vision_lost_events = 0U;
  left_loss_reanchors = 0U;
  ball_tilt_target_deg = 0.0f;
  ball_motor_target_deg = 0.0f;
  uncompensated_target = 0.0f;
  backlash_offset = 0.0f;
  backlash_direction = 0;
  motor_monitor = 0U;
  motor_resync_wait = 0U;
  motor_stall_retries = 0U;
  motor_breakaway_hz = (float)STEPPER_START_HZ;
  ball_trace_count = 0U;
  camera_trace_count = 0U;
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
  ball_motor_angle_deg = 0.0f;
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

  BallObserver_Reset(&observer);
  ball_camera_raw_cm = ball_camera_corrected_cm = ball_disturbance_cm_s2 = 0.0f;
  ball_integral_deg = 0.0f;
  ball_integral_cm_s2 = 0.0f;
  cam_pos_cm = cam_vel_cm_s = cam_prev_pos_cm = prev_ctrl_vel = 0.0f;
  cam_prev_tick = now;
  cam_has_prev = 0U;
  chassis_sample_tick = now;
  last_valid_x = last_valid_v = 0.0f;
  trail_x = trail_delta_x = 0.0f;
  trail_tick = now;
  camera_count = camera_tick = sample_tick = seen_any_valid = 0U;
  raw_camera_count = camera_confirm = camera_candidate_tick = camera_recent_recovery = 0U;
  camera_trace_count = 0U;
  encoder_count = ball_encoder_tick = 0U;
  ball_control_tick = motor_tick = trace_start_tick = trace_sample_tick = now;
  motor_monitor = 0U;
  motor_resync_wait = 0U;
  motor_stall_retries = 0U;
  motor_breakaway_hz = (float)STEPPER_START_HZ;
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
  float hint = x + Clamp(v * 0.22f, -6.0f, 6.0f);
  if (x >= edge || hint >= hint_limit ||
      (x >= 4.0f && (v >= 10.0f || trend >= 2.0f))) {
    return BALL_VISION_LOST_RIGHT;
  }
  if (x <= -edge || hint <= -hint_limit ||
      (x <= -4.0f && (v <= -10.0f || trend <= -2.0f))) {
    return BALL_VISION_LOST_LEFT;
  }
  return BALL_VISION_LOST_CENTER;
}

static uint32_t ConfirmCamera(const CameraSample *s, uint32_t active)
{
  raw_frame_new = s->count != 0U && s->count != raw_camera_count;
  if (!raw_frame_new) return 0U;
  uint32_t previous = raw_camera_count;
  raw_camera_count = s->count;
  if (!s->online || !s->valid || s->quality < QUALITY_MIN) {
    camera_confirm = 1U;
    camera_candidate_tick = 0U;
    return 0U;
  }
  if (!active) {
    camera_confirm = camera_candidate_tick = 0U;
    return 1U;
  }
  if (Age(s->received_tick, sample_tick) > CAMERA_CONFIRM_GAP_MS)
    camera_confirm = 1U;
  if (!camera_confirm) return 1U;

  float position = (float)s->position * 0.01f;
  /* Fast-moving ball returning from a blind end with high quality: reacquire
   * cleanly without rejecting fast roll (>60 cm/s) or single dropped frame counts. */
  uint32_t gap = Age(s->received_tick, camera_candidate_tick);
  float max_shift = 2.0f + 0.095f * (float)gap;
  if (camera_candidate_tick != 0U && gap > 0U && gap <= CAMERA_CONFIRM_GAP_MS &&
      (s->count - previous) <= 2U && fabsf(position - camera_candidate_cm) <= max_shift) {
    camera_candidate_tick = 0U;
    return 1U;
  }
  camera_candidate_cm = position;
  camera_candidate_tick = s->received_tick;
  return 0U;
}

static void UpdateCamera(const CameraSample *s, uint32_t now, uint32_t active,
                         float feedforward_deg, float plant_gain)
{
  float angle = active ? ball_motor_angle_deg /
      (calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign) : 0.0f;
  float geometry_angle = ball_geometry_start_angle_deg;
  if (ball_geometry_motor_deg_per_beam_deg > 0.0f)
    geometry_angle += angle * calibration.motor_deg_per_beam_deg / ball_geometry_motor_deg_per_beam_deg;
  BallObserver_RecordInput(&observer, now, geometry_angle, plant_gain * (angle - feedforward_deg));

  uint32_t got_valid = ConfirmCamera(s, active);
  camera_accepted = got_valid;
  if (got_valid) {
    float raw = (float)s->position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM;
    uint32_t delta = s->camera_tick - camera_tick;
    uint32_t gap = Age(s->received_tick, sample_tick);
    uint32_t latency = ball_camera_latency_ms;
    if (latency > 100U) latency = 100U;
    uint32_t tick = s->received_tick - latency;
    float delayed_angle;
    if (!BallObserver_AngleAt(&observer, tick, &delayed_angle)) {
      tick = s->received_tick;
      delayed_angle = geometry_angle;
    }
    float measured = raw;
    if (ball_geometry_motor_deg_per_beam_deg > 0.0f)
      measured = BallObserver_CorrectProjection(raw, delayed_angle,
          ball_camera_pivot_cm, ball_camera_optical_center_cm, ball_camera_height_cm);
    measured = Clamp(measured, -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
    uint32_t reacquire = !seen_any_valid || camera_confirm || ball_vision_lost != BALL_VISION_OK ||
        delta == 0U || delta > 180U || gap > 180U;
    BallObserver_Measure(&observer, tick, measured, Clamp(ball_observer_bandwidth, 6.0f, 18.0f),
                         5.0f * plant_gain, reacquire);

    /* Exact 5cm-stable (2026112711) alpha-beta filter driven by physical cm
     * and camera sample tick: low lag, clean velocity, zero model drift. */
    if (reacquire || !cam_has_prev) {
      cam_pos_cm = measured;
      cam_vel_cm_s = 0.0f;
    } else if (delta >= 5U && delta <= 400U) {
      float dt_c = (float)delta * 0.001f;
      float prediction = cam_pos_cm + cam_vel_cm_s * dt_c;
      float residual = measured - prediction;
      cam_pos_cm = prediction + 0.65f * residual;
      cam_vel_cm_s = Clamp(cam_vel_cm_s + 0.15f * residual / dt_c, -60.0f, 60.0f);
    } else {
      cam_pos_cm = measured;
      cam_vel_cm_s = 0.0f;
    }
    cam_prev_pos_cm = measured;
    cam_prev_tick = s->received_tick;
    cam_has_prev = 1U;

    ball_camera_raw_cm = raw;
    ball_camera_corrected_cm = measured;
    seen_any_valid = 1U;
    camera_count = s->count;
    camera_tick = s->camera_tick;
    sample_tick = s->received_tick;
    last_valid_x = Clamp(cam_pos_cm, -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
    last_valid_v = Clamp(cam_vel_cm_s, -45.0f, 45.0f);
    if (Age(now, trail_tick) >= 180U) {
      trail_delta_x = last_valid_x - trail_x;
      trail_x = last_valid_x;
      trail_tick = now;
    } else {
      trail_delta_x = last_valid_x - trail_x;
    }
    ball_last_valid_cm = last_valid_x;
    ball_vision_lost = BALL_VISION_OK;
    ball_lost_ms = 0U;
    if (active && reacquire) {
      camera_recent_recovery = 1U;
      camera_recovery_tick = now;
    }
    camera_confirm = 0U;
  }
  if (camera_recent_recovery && Age(now, camera_recovery_tick) >= CAMERA_RECOVERY_SLEW_MS)
    camera_recent_recovery = 0U;

  uint32_t age_ms = seen_any_valid ? Age(now, sample_tick) : 9999U;
  ball_has_valid_sample = (seen_any_valid && s->online && age_ms <= BALL_LOCK_FRESH_MS) ? 1U : 0U;

  if (!active) {
    if (ball_has_valid_sample) {
      ball_position_cm = last_valid_x;
      ball_velocity_cm_s = last_valid_v;
    }
    return;
  }

  /* Active mode: never fault-stop on ball loss or brief I2C glitches.
   * Keep estimating and upgrade ambiguous loss into directional rescue so the
   * pipe continuously pulls the ball back into view. */
  uint32_t missing_now = (!got_valid) &&
      ((!s->online) || (s->count != camera_count && (!s->valid || s->quality < QUALITY_MIN)) ||
       (age_ms > BALL_LOSS_GRACE_MS));

  if (missing_now && age_ms >= BALL_LOSS_GRACE_MS) {
    uint32_t prev_lost = ball_vision_lost;
    uint32_t side;
    if (prev_lost == BALL_VISION_LOST_RIGHT || prev_lost == BALL_VISION_LOST_LEFT) {
      side = prev_lost;
    } else if (!s->online) {
      /* I2C transport hiccup: hold steady rather than blindly tilting to an end. */
      side = BALL_VISION_LOST_CENTER;
    } else {
      side = ClassifyLossSide(last_valid_x, last_valid_v, trail_delta_x);
      /* Only upgrade center dropout to directional edge rescue when the ball
       * was actually near an edge or moving rapidly toward one; if the ball
       * was calmly in the center (e.g. hand blocking camera while nudging),
       * keep BALL_VISION_LOST_CENTER and hold the beam steady. */
      if (side == BALL_VISION_LOST_CENTER && age_ms >= BALL_CENTER_UPGRADE_MS &&
          (fabsf(last_valid_x) >= 6.5f || fabsf(last_valid_v) >= 8.0f)) {
        float dir_hint = (last_valid_x - ball_locked_target_cm) +
                         Clamp(last_valid_v * 0.20f, -6.0f, 6.0f) + trail_delta_x * 0.6f;
        if (fabsf(dir_hint) < 0.5f) dir_hint = last_valid_x;
        side = (dir_hint >= 0.0f) ? BALL_VISION_LOST_RIGHT : BALL_VISION_LOST_LEFT;
      }
    }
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
  float extrap_s = Clamp((float)Age(now, sample_tick) * 0.001f, 0.0f, 0.100f);
  ball_position_cm = Clamp(cam_pos_cm + cam_vel_cm_s * extrap_s,
                           -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
  ball_velocity_cm_s = Clamp(cam_vel_cm_s, -60.0f, 60.0f);
  ball_disturbance_cm_s2 = ball_integral_cm_s2;
}

static void RecordCameraTrace(const CameraSample *s)
{
  if (!raw_frame_new || camera_trace_count >= CAMERA_TRACE_CAPACITY) return;
  CameraTraceSample *record = &camera_trace[camera_trace_count++];
  record->elapsed_ms = Age(s->received_tick, trace_start_tick);
  record->camera_tick = s->camera_tick;
  record->raw_cm100 = (int16_t)s->position;
  record->estimate_cm100 = (int16_t)(100.0f * ball_position_cm);
  record->speed_cm100 = (int16_t)(100.0f * Clamp(ball_velocity_cm_s, -100.0f, 100.0f));
  record->quality = (uint8_t)s->quality;
  record->flags = (s->valid ? 1U : 0U) | (camera_accepted ? 2U : 0U) |
      (camera_confirm ? 4U : 0U) | (camera_recent_recovery ? 8U : 0U) |
      ((uint8_t)ball_vision_lost << 4U);
}

static uint32_t CheckEncoder(uint32_t now, uint32_t active)
{
  if (!absolute_record_valid || !absolute_signal_valid) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  /* Unwrap encoder deltas continuously in active mode so >180 deg motor travel
   * (up to +/-10 deg beam tilt) never wraps across +/-180 deg. */
  if (absolute_frame_count != encoder_count) {
    float raw = absolute_relative_deg;
    if (active) {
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
  } else if (Age(now, ball_encoder_tick) > 40U) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  if (!isfinite(ball_motor_angle_deg) || fabsf(ball_motor_angle_deg) > calibration.motor_limit_deg) {
    if (active) Fail(BALL_TRAVEL_LIMIT);
    return 0U;
  }
  return 1U;
}

/* Read-only observation of line_follow / wheel encoders for launch & accel FF. */
static float ComputeLaunchFeedforward(uint32_t now, uint32_t cur_line_state, float plant_gain)
{
  int32_t lv = wheel_left_counts_per_second;
  int32_t rv = wheel_right_counts_per_second;
  float abs_l = (lv < 0) ? -(float)lv : (float)lv;
  float abs_r = (rv < 0) ? -(float)rv : (float)rv;
  float cpc = (ball_wheel_counts_per_cm > 1.0f) ? ball_wheel_counts_per_cm : 76.42f;
  float raw_speed_cm_s = 0.5f * (abs_l + abs_r) / cpc;

  uint32_t speed_elapsed = Age(now, chassis_sample_tick);
  if (speed_elapsed >= 20U) {
    chassis_sample_tick = now;
    float speed_dt = Clamp((float)speed_elapsed * 0.001f, 0.020f, 0.100f);
    float alpha_v = speed_dt / (0.025f + speed_dt);
    filtered_car_speed += alpha_v * (raw_speed_cm_s - filtered_car_speed);
    float raw_accel_cm_s2 = (filtered_car_speed - prev_filtered_car_speed) / speed_dt;
    prev_filtered_car_speed = filtered_car_speed;

    float alpha_a = speed_dt / (0.030f + speed_dt);
    filtered_car_accel += alpha_a * (raw_accel_cm_s2 - filtered_car_accel);
  }
  ball_car_speed_cm_s = filtered_car_speed;
  ball_car_accel_cm_s2 = filtered_car_accel;

  if (!ball_launch_comp_enable || cur_line_state != 1U) {
    ball_launch_ff_deg = 0.0f;
    ball_accel_ff_deg = 0.0f;
    ball_total_ff_deg = 0.0f;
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
  float longitudinal_accel = filtered_car_accel;
  if (ball_planned_speed_per_pwm > 0.0f && line_launch_pwm_rate > 0.0f && raw_speed_cm_s >= 0.8f)
    longitudinal_accel = line_launch_pwm_rate * Clamp(ball_planned_speed_per_pwm, 0.0f, 0.5f);
  if (longitudinal_accel > db) {
    a_eff = (longitudinal_accel - db) * Clamp(ball_accel_ff_gain, 0.0f, 2.0f);
  } else if (longitudinal_accel < -db) {
    a_eff = (longitudinal_accel + db) * Clamp(ball_brake_ff_gain, 0.0f, 2.0f);
  }
  float max_aff = Clamp(fabsf(ball_accel_ff_max_deg), 0.0f, fabsf(ball_beam_limit_deg));
  accel_ff = Clamp(sign * (a_eff / plant_gain), -max_aff, max_aff);
  /* Zero-lag finish brake pre-tilt: act immediately when line_follow enters RACE_BRAKE (phase 5). */
  if (line_race_phase == 5U && raw_speed_cm_s > 1.5f) {
    float brake_pre = -sign * Clamp(0.58f * raw_speed_cm_s, 0.0f, 5.5f);
    if (fabsf(brake_pre) > fabsf(accel_ff)) accel_ff = brake_pre;
  }
  ball_accel_ff_deg = accel_ff;

  float total_ff;
  if (kick * accel_ff > 0.0f) {
    total_ff = (fabsf(kick) >= fabsf(accel_ff)) ? kick : accel_ff;
  } else {
    total_ff = kick + accel_ff;
  }
  total_ff = Clamp(total_ff, -max_aff, max_aff);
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
  float safe_limit = calibration.motor_limit_deg - 4.0f;
  ball_motor_target_deg = Clamp(goal + backlash_offset, -155.0f, safe_limit);

  float error = ball_motor_target_deg - ball_motor_angle_deg;
  uint32_t settled = (ball_vision_lost == BALL_VISION_OK) &&
      (fabsf(ball_reference_cm - ball_position_cm) < 0.30f) &&
      (fabsf(ball_velocity_cm_s) < 1.0f);
  float position_deadband = settled ? (motor_monitor ? 1.2f : 2.2f)
                                    : (motor_monitor ? 0.8f : 1.0f);
  if (fabsf(error) <= position_deadband) {
    Stepper_EnableHold();
    motor_monitor = 0U;
    motor_resync_wait = 0U;
    motor_stall_retries = 0U;
    return;
  }
  int32_t direction = error > 0.0f ? 1 : -1;
  if (motor_resync_wait) {
    if (Age(now, motor_tick) < MOTOR_STALL_HOLD_MS) return;
    motor_resync_wait = 0U;
  }
  if (!motor_monitor && direction != motor_direction && Age(now, motor_tick) < MOTOR_REVERSE_WAIT_MS) return;
  if (motor_monitor && direction != motor_direction) {
    Stepper_EnableHold();
    motor_monitor = 0U;
    motor_resync_wait = 0U;
    motor_stall_retries = 0U;
    motor_tick = now;
    return;
  }
  if (!motor_monitor) {
    if (direction != motor_direction) motor_stall_retries = 0U;
    motor_direction = direction;
  }
  /* Current wiring: DIR=1 increases permanent-reference motor angle. */
  Stepper_SetDirection(direction > 0 ? 1U : 0U);
  float forward_deg = motor_monitor ? (ball_motor_angle_deg - direction_motor) * (float)direction : 0.0f;
  float approach_fraction = Clamp(fabsf(error) / MOTOR_APPROACH_DEG, 0.0f, 1.0f);
  /* Cap upward lifting (direction > 0, against gravity) at 260 Hz for higher torque
   * and zero belt/pulley slip; downward (gravity-assisted) uses full max_step_hz (320 Hz). */
  float ceiling = (float)calibration.max_step_hz;
  if (direction > 0 && ceiling > 260.0f) ceiling = 260.0f;
  float base_hz = motor_monitor ? motor_breakaway_hz :
      ((motor_stall_retries > 0U) ? MOTOR_APPROACH_HZ : (float)STEPPER_START_HZ);
  /* Adaptive high-torque breakaway: if rotor fails to advance 1 deg from rest,
     step base frequency down (80 -> 60 -> 40 Hz) and hold the lower torque floor
     through the first 2.5 deg of motion before ramping smoothly up to ceiling. */
  if (motor_monitor && progress_motor < MOTOR_PROGRESS_DEG) {
    uint32_t stall_ms = Age(now, motor_tick);
    if (stall_ms >= MOTOR_STALL_STEP2_MS && base_hz > MOTOR_APPROACH_HZ) {
      base_hz = MOTOR_APPROACH_HZ;
      motor_breakaway_hz = base_hz;
    } else if (stall_ms >= MOTOR_STALL_STEP1_MS && base_hz > 60.0f) {
      base_hz = 60.0f;
      motor_breakaway_hz = base_hz;
    }
  }
  float ramp_offset = (base_hz < (float)STEPPER_START_HZ) ? 2.5f : 0.0f;
  float travel_fraction = motor_monitor ?
      Clamp((progress_motor - ramp_offset) / MOTOR_RAMP_TRAVEL_DEG, 0.0f, 1.0f) : 0.0f;
  float progress_limit = base_hz + travel_fraction * (ceiling - base_hz);
  float approach_limit = MOTOR_APPROACH_HZ + approach_fraction * (ceiling - MOTOR_APPROACH_HZ);
  float gain = Clamp(ball_motor_servo_gain, 10.0f, 100.0f);
  uint32_t hz = (uint32_t)Clamp(fminf(fabsf(error) * gain, fminf(progress_limit, approach_limit)),
                               MOTOR_APPROACH_HZ, ceiling);
  Stepper_SetSpeed(hz);
  Stepper_Start();
  if (stepper_state != STEPPER_RUNNING) return;
  if (!motor_monitor) {
    motor_monitor = 1U;
    motor_tick = now;
    direction_motor = ball_motor_angle_deg;
    progress_motor = 0.0f;
    reverse_slip_deg = 0.0f;
    motor_breakaway_hz = (motor_stall_retries > 0U) ? MOTOR_APPROACH_HZ : (float)STEPPER_START_HZ;
    forward_deg = 0.0f;
  }
  /* Absorb transient reversal coasting / gravity slip without killing the car:
     only fault BERR8 if cumulative wrong-way travel exceeds 60 deg (true reversed wiring). */
  if (forward_deg < -3.0f) {
    reverse_slip_deg += -forward_deg;
    direction_motor = ball_motor_angle_deg;
    progress_motor = 0.0f;
    if (reverse_slip_deg > 60.0f) {
      Fail(BALL_WRONG_DIRECTION);
      return;
    }
    return;
  }
  /* Only a new forward high-water mark can reset the progress deadline. */
  if (forward_deg >= progress_motor + MOTOR_PROGRESS_DEG) {
    progress_motor = forward_deg;
    reverse_slip_deg = 0.0f;
    motor_stall_retries = 0U;
    motor_tick = now;
  } else if (progress_motor < MOTOR_PROGRESS_DEG &&
             motor_stall_retries < MOTOR_STALL_MAX_RETRIES &&
             Age(now, motor_tick) >= MOTOR_STALL_RESYNC_MS) {
    /* Brief energized hold so a desynchronized rotor locks back to a detent,
       then re-launch directly at maximum-torque 40 Hz. */
    Stepper_EnableHold();
    motor_monitor = 0U;
    motor_resync_wait = 1U;
    motor_stall_retries++;
    motor_tick = now;
  } else if (Age(now, motor_tick) >= MOTOR_PROGRESS_MS) {
    Fail(BALL_NO_MOTOR_PROGRESS);
  }
}

void BallBeam_Task(uint32_t now)
{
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

  if (Age(now, ball_control_tick) < CONTROL_MS) {
    if (ball_stage == BALL_HOLD_TARGET && (line_state == 1U || finish_hold_active) &&
        CheckEncoder(now, 1U)) {
      if (stepper_error) Fail(BALL_DRIVE_ERROR);
      else MotorServo(now);
    }
    return;
  }
  float dt = Clamp((float)Age(now, ball_control_tick) * 0.001f, 0.002f, 0.050f);
  ball_control_tick = now;

  CameraSample sample;
  CameraSnapshot(&sample);

  uint32_t cur_line_state = line_state;
  if (cur_line_state == 1U && prev_line_state != 1U) {
    if (!BallBeam_CanStart(now)) {
      Fail(BALL_CAMERA_LOST);
      return;
    }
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
    if (ball_stage != BALL_FAULT) ResetToIdle();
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
    if (ball_stage != BALL_FAULT) ResetToIdle();
  }

  float plant_gain = Clamp(ball_plant_gain, 3.5f, 20.0f);
  float ff_tilt_deg = ComputeLaunchFeedforward(now, cur_line_state, plant_gain);

  if (ball_stage == BALL_FAULT) return;

  if (ball_stage == BALL_IDLE) {
    /* Power-up / standby: stepper stays completely free and motionless until RUN. */
    Stepper_Stop();
    (void)CheckEncoder(now, 0U);
    UpdateCamera(&sample, now, 0U, 0.0f, plant_gain);
    return;
  }

  /* Active mode (BALL_HOLD_TARGET): running the course or holding after lap finish. */
  if (!CheckEncoder(now, 1U)) return;
  UpdateCamera(&sample, now, 1U, ff_tilt_deg, plant_gain);
  RecordCameraTrace(&sample);
  if (ball_stage == BALL_FAULT) return;
  if (stepper_error) { Fail(BALL_DRIVE_ERROR); return; }

  ball_reference_cm = Clamp(ball_locked_target_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_velocity_cm_s = 0.0f;

  float error = ball_reference_cm - ball_position_cm;
  if (cur_line_state == 1U && !camera_confirm && sample.online && sample.valid && sample.quality >= QUALITY_MIN &&
      ball_vision_lost == BALL_VISION_OK) {
    float abs_err = fabsf(error);
    if (abs_err > ball_max_abs_err_cm) ball_max_abs_err_cm = abs_err;
  }

  float beam_lim_up = Clamp(fabsf(ball_beam_limit_deg), 2.0f, 16.0f);
  float beam_lim_dn = fminf(beam_lim_up, 8.0f);
  float beam_slew = Clamp(fabsf(ball_beam_slew_deg_s), 15.0f, 100.0f);
  float lim_hi = beam_lim_up;
  float lim_lo = -beam_lim_dn;
  float beam_act = ball_motor_angle_deg /
      (calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign);
  float raw_tilt;

  if (ball_vision_lost == BALL_VISION_LOST_RIGHT || ball_vision_lost == BALL_VISION_LOST_LEFT) {
    /* Non-dropping progressive blind-end rescue: NEVER lower tilt when entering
     * the left blind end; hold >= current tilt and climb steadily until ball returns. */
    float max_rescue_up = Clamp(fabsf(ball_loss_rescue_max_deg), beam_lim_up, 16.0f);
    float max_rescue_dn = fminf(max_rescue_up, 8.5f);
    float base_offset = Clamp(fabsf(ball_loss_rescue_tilt_deg), 1.0f, 6.0f);
    float lost_s = (float)ball_lost_ms * 0.001f;
    lim_hi = max_rescue_up;
    lim_lo = -max_rescue_dn;
    if (beam_slew > 65.0f) beam_slew = 65.0f;
    if (ball_vision_lost == BALL_VISION_LOST_LEFT) {
      float floor_tilt = fmaxf(ball_tilt_target_deg, ball_integral_deg + base_offset);
      raw_tilt = Clamp(floor_tilt + 3.0f * lost_s, floor_tilt, max_rescue_up);
      if (ball_lost_ms > 200U) {
        ball_integral_deg = Clamp(ball_integral_deg + 2.5f * dt, -4.0f, 10.0f);
      }
      if (ball_integral_deg >= 5.5f && beam_act >= 4.5f && left_loss_reanchors < 4U) {
        ReanchorUpwardSlip(4.0f);
        raw_tilt -= 4.0f;
        left_loss_reanchors++;
      }
    } else {
      float ceil_tilt = fminf(ball_tilt_target_deg, ball_integral_deg - base_offset);
      raw_tilt = Clamp(ceil_tilt - 2.0f * lost_s, -max_rescue_dn, ceil_tilt);
    }
  } else if (ball_vision_lost == BALL_VISION_LOST_CENTER) {
    /* Center occlusion (e.g. hand over pipe): hold current tilt without dropping! */
    raw_tilt = ball_tilt_target_deg;
  } else {
    left_loss_reanchors = 0U;
    float kp_left = Clamp(ball_cascade_kx, 0.30f, 2.0f);
    float kp_right = Clamp(ball_cascade_beam_lead, 0.30f, 2.0f);
    float near_cm = Clamp(ball_cascade_vmax, 1.0f, 4.0f);
    float kd_near = Clamp(ball_cascade_kv, 0.10f, 1.20f);
    float kd_far = Clamp(ball_cascade_kp, 0.0f, kd_near);
    float ki = Clamp(ball_cascade_ki, 0.0f, 1.20f);

    float dv_dt_step = ball_velocity_cm_s - prev_ctrl_vel;
    prev_ctrl_vel = ball_velocity_cm_s;

    float far_frac = Clamp((fabsf(error) - near_cm) / 2.0f, 0.0f, 1.0f);
    float kd = kd_near + (kd_far - kd_near) * far_frac;
    float kp = (error > 0.0f) ? kp_left : kp_right;
    float delta_tilt = kp * Clamp(error, -6.0f, 7.0f) - kd * ball_velocity_cm_s;

    /* Enforce strict position-side direction outside the origin capture zone. */
    if (error > near_cm && delta_tilt < 0.0f) {
      delta_tilt = 0.0f;
    } else if (error < -near_cm && delta_tilt > 0.0f) {
      delta_tilt = 0.0f;
    }

    /* Separate relative corrective tilt ([-4.5, +6.2] deg) from adaptive level_trim
     * and re-anchor automatically whenever upward mechanical slip pushes integral >= +5.5 deg. */
    delta_tilt = Clamp(delta_tilt, -4.5f, 6.2f);
    raw_tilt = ball_integral_deg + delta_tilt + ff_tilt_deg;

    uint32_t sat_hi = (raw_tilt >= beam_lim_up) && (error > 0.0f);
    uint32_t sat_lo = (raw_tilt <= -beam_lim_dn) && (error < 0.0f);
    if (!sat_hi && !sat_lo && !camera_confirm) {
      if (error > 0.8f && ball_velocity_cm_s < 1.0f && dv_dt_step <= 0.10f &&
          beam_act >= ball_tilt_target_deg - 1.2f) {
        /* Ball on LEFT refusing to accelerate right: lift level_trim decisively! */
        ball_integral_deg = Clamp(ball_integral_deg + 2.4f * dt, -4.0f, 10.0f);
      } else {
        ball_integral_deg = Clamp(ball_integral_deg + ki * Clamp(error, -3.0f, 3.0f) * dt,
                                  -4.0f, 10.0f);
      }
    }
    if (ball_integral_deg >= 5.5f && beam_act >= 4.5f) {
      ReanchorUpwardSlip(4.0f);
      raw_tilt -= 4.0f;
    }
    ball_integral_cm_s2 = ball_integral_deg * plant_gain;
  }

  float desired = Clamp(raw_tilt, lim_lo, lim_hi);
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
