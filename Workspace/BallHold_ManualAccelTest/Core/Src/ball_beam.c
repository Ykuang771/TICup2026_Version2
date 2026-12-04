#include "ball_beam.h"
#include "stepper.h"
#include "absolute_reference.h"
#include "vision_i2c.h"
#include "tim.h"
#include <math.h>

#define CONTROL_MS              5U
#define QUALITY_MIN             30U
#define BALL_TARGET_LIMIT_CM    10.5f
#define BALL_MEAS_CLAMP_CM      14.0f
#define BALL_LOCK_FRESH_MS      500U
#define BALL_LOSS_GRACE_MS      80U
#define BALL_CENTER_COAST_MS    150U
#define BALL_K_CM_S2_RAD        950.0f /* Calibrated from live acceleration traces. */
#define RAD_TO_DEG              57.2957795f

volatile uint32_t ball_stage, ball_error, ball_request;
volatile float ball_position_cm, ball_velocity_cm_s;
volatile float ball_reference_cm, ball_reference_velocity_cm_s;
volatile float ball_tilt_target_deg, ball_motor_target_deg;
volatile float ball_motor_angle_deg, ball_integral_cm_s2;

volatile uint32_t ball_target_locked, ball_has_valid_sample, ball_no_ball_notice;
volatile float ball_locked_target_cm;
volatile float ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Crisp low-latency PD gains for manual accel/decel testing (damping ratio ~0.76). */
volatile float ball_kp = 2.6f;
volatile float ball_kv = 6.0f;
volatile float ball_vel_limit_cm_s = 16.0f;
/* Light anti-stiction integral only; avoids sticky rebound after push stops. */
volatile float ball_ki_dist = 4.0f;
volatile float ball_ki_limit_cm_s2 = 12.0f;
volatile float ball_beam_limit_deg = 3.8f;
volatile float ball_beam_slew_deg_s = 95.0f;
volatile float ball_motor_servo_gain = 55.0f;

/* Passive wheel encoder telemetry (motors remain disabled; for optional future FF). */
volatile int32_t ball_wheel_l_pos, ball_wheel_r_pos;
volatile int32_t ball_wheel_l_cps, ball_wheel_r_cps;
volatile uint32_t ball_trace_count;
BallTraceSample ball_trace[BALL_TRACE_CAPACITY];

/* Edge-loss memory: disappearing near either end triggers gentle rescue tilt back in view. */
volatile float ball_edge_loss_cm = 5.5f;
volatile float ball_edge_hint_cm = 7.5f;
volatile float ball_loss_rescue_tilt_deg = 1.6f;

typedef struct {
  uint32_t count, online, valid, quality, camera_tick, received_tick;
  int32_t position;
} CameraSample;

static BallBeamCalibration calibration;
static uint32_t ball_control_tick;
static uint32_t camera_count, camera_tick, sample_tick, seen_any_valid;
static uint32_t encoder_count, ball_encoder_tick;
static uint32_t motor_monitor, motor_tick;
static uint32_t notice_until_tick;
static int32_t motor_direction, backlash_direction;
static float estimate_x, estimate_v, prev_measured_x;
static float last_valid_x, last_valid_v;
static uint32_t wheel_enc_tick, prev_wl_cnt, prev_wr_cnt;
static uint32_t trace_start_tick, trace_sample_tick;
static float previous_motor, progress_motor, direction_motor;
static float uncompensated_target, backlash_offset;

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
    isfinite(c->motor_limit_deg) && c->motor_limit_deg > 0.0f && c->motor_limit_deg <= 170.0f &&
    c->max_step_hz >= 20U && c->max_step_hz <= 2000U;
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
  ball_no_ball_notice = 0U;
  ball_locked_target_cm = 0.0f;
  ball_level_offset_deg = BALL_LEVEL_MOTOR_OFFSET_DEG;
  ball_vision_lost = BALL_VISION_OK;
  ball_lost_ms = 0U;
  ball_vision_lost_events = 0U;
  ball_last_valid_cm = 0.0f;
  ball_max_abs_err_cm = 0.0f;

  estimate_x = estimate_v = prev_measured_x = 0.0f;
  last_valid_x = last_valid_v = 0.0f;
  ball_wheel_l_pos = ball_wheel_r_pos = 0;
  ball_wheel_l_cps = ball_wheel_r_cps = 0;
  ball_trace_count = 0U;
  prev_wl_cnt = __HAL_TIM_GET_COUNTER(&htim2);
  prev_wr_cnt = __HAL_TIM_GET_COUNTER(&htim3);
  wheel_enc_tick = trace_start_tick = trace_sample_tick = now;
  camera_count = camera_tick = sample_tick = seen_any_valid = 0U;
  encoder_count = ball_encoder_tick = 0U;
  ball_control_tick = motor_tick = notice_until_tick = now;
  motor_monitor = 0U;
  motor_direction = backlash_direction = 0;
  uncompensated_target = backlash_offset = 0.0f;

  if (!ValidCalibration()) {
    ball_stage = BALL_WAIT_CALIBRATION;
    ball_error = BALL_BAD_CALIBRATION;
  } else {
    ball_stage = BALL_IDLE;
  }
}

void BallBeam_StopToIdle(uint32_t now)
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
  notice_until_tick = now;
  ball_no_ball_notice = 0U;
}

/* RUN key pressed: immediately latch the current ball position as target center
 * (no stillness wait required) and start dynamic disturbance-rejection control. */
void BallBeam_LockAndStart(uint32_t now)
{
  if (ball_stage == BALL_WAIT_CALIBRATION) return;
  if (ball_stage == BALL_FAULT) {
    Stepper_ClearFault();
    ball_error = BALL_OK;
    ball_stage = BALL_IDLE;
  }

  CameraSample sample;
  CameraSnapshot(&sample);
  float lock_cm = last_valid_x;
  uint32_t fresh_ball = seen_any_valid && (Age(now, sample_tick) <= BALL_LOCK_FRESH_MS);
  if (sample.count != 0U && sample.online && sample.valid && sample.quality >= QUALITY_MIN) {
    lock_cm = Clamp((float)sample.position * 0.01f - BALL_CAMERA_ZERO_OFFSET_CM,
                    -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
    estimate_x = lock_cm;
    estimate_v = 0.0f;
    prev_measured_x = lock_cm;
    last_valid_x = lock_cm;
    last_valid_v = 0.0f;
    ball_last_valid_cm = lock_cm;
    ball_position_cm = lock_cm;
    ball_velocity_cm_s = 0.0f;
    camera_count = sample.count;
    camera_tick = sample.camera_tick;
    sample_tick = sample.received_tick;
    seen_any_valid = 1U;
    fresh_ball = 1U;
  }

  if (!fresh_ball) {
    notice_until_tick = now + 1500U;
    ball_no_ball_notice = 1U;
    return;
  }

  if (!absolute_record_valid || !absolute_signal_valid) {
    Fail(BALL_ENCODER_LOST);
    return;
  }

  /* Latch current hand-adjusted beam angle as 0 deg reference so RUN never jerks the beam. */
  ball_level_offset_deg = absolute_relative_deg;
  ball_motor_angle_deg = 0.0f;
  previous_motor = 0.0f;
  encoder_count = absolute_frame_count;
  ball_encoder_tick = now;

  ball_locked_target_cm = Clamp(lock_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_cm = ball_locked_target_cm;
  ball_reference_velocity_cm_s = 0.0f;
  ball_target_locked = 1U;
  ball_no_ball_notice = 0U;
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
  trace_start_tick = now;
  trace_sample_tick = now;
  ball_stage = BALL_HOLD_TARGET;
  Stepper_EnableHold();
}

static uint32_t ClassifyLossSide(float x, float v)
{
  float edge = fabsf(ball_edge_loss_cm);
  float hint_limit = fabsf(ball_edge_hint_cm);
  float hint = x + Clamp(v * 0.12f, -4.0f, 4.0f);
  if (x >= edge || hint >= hint_limit) return BALL_VISION_LOST_RIGHT;
  if (x <= -edge || hint <= -hint_limit) return BALL_VISION_LOST_LEFT;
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
      estimate_v = 0.0f;
    } else {
      float dt = (float)delta * 0.001f;
      float prediction = estimate_x + estimate_v * dt;
      float residual = measured - prediction;
      float raw_v = Clamp((measured - prev_measured_x) / dt, -80.0f, 80.0f);
      if (fabsf(residual) > 3.5f + 25.0f * dt) {
        estimate_x = measured;
        estimate_v = raw_v * 0.45f;
      } else {
        /* Low-latency velocity estimation: reacts on the very first frame of acceleration. */
        estimate_x = prediction + 0.80f * residual;
        estimate_v += 0.55f * (raw_v - estimate_v);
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

  /* Active mode: never fault on camera dropout; remember left/right disappearance side. */
  uint32_t missing_now = (!got_valid) &&
      ((!s->online) || (s->count != camera_count && (!s->valid || s->quality < QUALITY_MIN)) ||
       (age_ms > BALL_LOSS_GRACE_MS));

  if (missing_now && age_ms >= BALL_LOSS_GRACE_MS) {
    uint32_t prev_lost = ball_vision_lost;
    uint32_t side = (prev_lost == BALL_VISION_LOST_RIGHT || prev_lost == BALL_VISION_LOST_LEFT)
        ? prev_lost
        : ClassifyLossSide(last_valid_x, last_valid_v);
    if (prev_lost == BALL_VISION_OK) ball_vision_lost_events++;
    ball_vision_lost = side;
    ball_lost_ms = age_ms;

    if (side == BALL_VISION_LOST_RIGHT) {
      ball_position_cm = (last_valid_x > 10.0f) ? last_valid_x : 10.0f;
      ball_velocity_cm_s = 0.0f;
    } else if (side == BALL_VISION_LOST_LEFT) {
      ball_position_cm = (last_valid_x < -10.0f) ? last_valid_x : -10.0f;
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
  ball_position_cm = Clamp(estimate_x + estimate_v * ((float)age_ms * 0.001f),
                           -BALL_MEAS_CLAMP_CM, BALL_MEAS_CLAMP_CM);
  ball_velocity_cm_s = estimate_v;
}

static uint32_t CheckEncoder(uint32_t now, uint32_t active)
{
  if (!absolute_record_valid || !absolute_signal_valid) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  /* Angle and travel limit are both relative to the RUN-latched horizontal pose. */
  float angle = WrapDeg180(absolute_relative_deg - ball_level_offset_deg);
  if (!isfinite(angle) || fabsf(angle) > calibration.motor_limit_deg) {
    if (active) Fail(BALL_TRAVEL_LIMIT);
    return 0U;
  }
  if (absolute_frame_count != encoder_count) {
    if (active && fabsf(angle - previous_motor) > 15.0f) {
      Fail(BALL_ENCODER_JUMP);
      return 0U;
    }
    encoder_count = absolute_frame_count;
    ball_encoder_tick = now;
    previous_motor = angle;
  } else if (Age(now, ball_encoder_tick) > 40U) {
    if (active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  ball_motor_angle_deg = angle;
  return 1U;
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

  float safe_limit = calibration.motor_limit_deg - 3.0f;
  ball_motor_target_deg = Clamp(goal + backlash_offset, -safe_limit, safe_limit);

  float error = ball_motor_target_deg - ball_motor_angle_deg;
  if (fabsf(error) <= 0.45f) {
    Stepper_EnableHold();
    motor_monitor = 0U;
    return;
  }
  int32_t direction = error > 0.0f ? 1 : -1;
  if (direction != motor_direction || !motor_monitor) {
    motor_direction = direction;
    motor_monitor = 0U;
    direction_motor = progress_motor = ball_motor_angle_deg;
    motor_tick = now;
  }
  /* Current wiring: DIR=1 increases permanent-reference motor angle. */
  Stepper_SetDirection(direction > 0 ? 1U : 0U);
  float gain = Clamp(ball_motor_servo_gain, 10.0f, 100.0f);
  uint32_t hz = (uint32_t)Clamp(fabsf(error) * gain, 200.0f, (float)calibration.max_step_hz);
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

void BallBeam_Task(uint32_t now)
{
  if (ball_request == 2U || ball_request == 3U) {
    ball_request = 0U;
    BallBeam_StopToIdle(now);
    return;
  }
  if (ball_request == 1U) {
    ball_request = 0U;
    BallBeam_LockAndStart(now);
    return;
  }
  if (ball_no_ball_notice && (int32_t)(now - notice_until_tick) >= 0) {
    ball_no_ball_notice = 0U;
  }
  if (ball_stage == BALL_WAIT_CALIBRATION || ball_stage == BALL_STOPPED || ball_stage == BALL_FAULT) return;

  if (Age(now, ball_control_tick) < CONTROL_MS) return;
  float dt = Clamp((float)Age(now, ball_control_tick) * 0.001f, 0.002f, 0.050f);
  ball_control_tick = now;

  /* Passive wheel encoder readback every 20 ms (motors stay off). */
  uint32_t w_dt = Age(now, wheel_enc_tick);
  if (w_dt >= 20U) {
    uint32_t wl = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t wr = __HAL_TIM_GET_COUNTER(&htim3);
    uint32_t ld = wl - prev_wl_cnt;
    uint32_t rd = (wr - prev_wr_cnt) & 0xffffU;
    int32_t dl = (ld <= 0x7fffffffU) ? (int32_t)ld : (int32_t)((int64_t)ld - 4294967296LL);
    int32_t dr = (rd <= 0x7fffU) ? (int32_t)rd : (int32_t)rd - 65536;
    ball_wheel_l_pos += dl;
    ball_wheel_r_pos += dr;
    ball_wheel_l_cps = (int32_t)((int64_t)dl * 1000LL / (int64_t)w_dt);
    ball_wheel_r_cps = (int32_t)((int64_t)dr * 1000LL / (int64_t)w_dt);
    prev_wl_cnt = wl;
    prev_wr_cnt = wr;
    wheel_enc_tick = now;
  }

  CameraSample sample;
  CameraSnapshot(&sample);

  if (ball_stage == BALL_IDLE) {
    /* Idle: stepper remains completely free/motionless; just track camera & encoder. */
    Stepper_Stop();
    (void)CheckEncoder(now, 0U);
    UpdateCamera(&sample, now, 0U);
    return;
  }

  /* Active dynamic disturbance-rejection control (BALL_HOLD_TARGET). */
  UpdateCamera(&sample, now, 1U);
  if (!CheckEncoder(now, 1U)) return;
  if (stepper_error) { Fail(BALL_DRIVE_ERROR); return; }

  ball_reference_cm = Clamp(ball_locked_target_cm, -BALL_TARGET_LIMIT_CM, BALL_TARGET_LIMIT_CM);
  ball_reference_velocity_cm_s = 0.0f;

  float error = ball_reference_cm - ball_position_cm;
  if (ball_vision_lost == BALL_VISION_OK) {
    float abs_err = fabsf(error);
    if (abs_err > ball_max_abs_err_cm) ball_max_abs_err_cm = abs_err;
  }

  float beam_lim = Clamp(fabsf(ball_beam_limit_deg), 1.0f, 4.8f);
  float beam_slew = Clamp(fabsf(ball_beam_slew_deg_s), 15.0f, 120.0f);
  float raw_tilt;

  if (ball_vision_lost == BALL_VISION_LOST_RIGHT) {
    /* Disappeared far right (+cm): gently tilt negative to roll it back left. */
    raw_tilt = -Clamp(fabsf(ball_loss_rescue_tilt_deg), 0.3f, beam_lim);
    ball_integral_cm_s2 *= Clamp(1.0f - 6.0f * dt, 0.0f, 1.0f);
  } else if (ball_vision_lost == BALL_VISION_LOST_LEFT) {
    /* Disappeared far left (-cm): gently tilt positive to roll it back right. */
    raw_tilt = +Clamp(fabsf(ball_loss_rescue_tilt_deg), 0.3f, beam_lim);
    ball_integral_cm_s2 *= Clamp(1.0f - 6.0f * dt, 0.0f, 1.0f);
  } else {
    float kp = Clamp(ball_kp, 0.5f, 6.0f);
    float kv = Clamp(ball_kv, 1.0f, 12.0f);
    float vlim = Clamp(ball_vel_limit_cm_s, 4.0f, 30.0f);
    float requested_velocity = kp * error;
    float velocity = Clamp(requested_velocity, -vlim, vlim);
    float velocity_error = velocity - ball_velocity_cm_s;

    /* Light anti-stiction integral only when ball is nearly stopped. */
    float ki = Clamp(ball_ki_dist, 0.0f, 30.0f);
    float ki_lim = Clamp(ball_ki_limit_cm_s2, 0.0f, 40.0f);
    if (ball_vision_lost != BALL_VISION_OK || (ball_integral_cm_s2 * error < -0.05f) ||
        fabsf(ball_velocity_cm_s) > 1.2f) {
      ball_integral_cm_s2 *= Clamp(1.0f - 10.0f * dt, 0.0f, 1.0f);
    } else if (fabsf(error) > 0.20f) {
      ball_integral_cm_s2 = Clamp(ball_integral_cm_s2 + ki * error * dt, -ki_lim, ki_lim);
    } else {
      ball_integral_cm_s2 *= Clamp(1.0f - 4.0f * dt, 0.0f, 1.0f);
    }

    float acceleration = kv * velocity_error + ball_integral_cm_s2;
    raw_tilt = acceleration * (RAD_TO_DEG / BALL_K_CM_S2_RAD);
  }

  float desired = Clamp(raw_tilt, -beam_lim, beam_lim);
  float next = Clamp(desired, ball_tilt_target_deg - beam_slew * dt,
                     ball_tilt_target_deg + beam_slew * dt);
  ball_tilt_target_deg = next;
  MotorServo(now);

  if (ball_trace_count < BALL_TRACE_CAPACITY && Age(now, trace_sample_tick) >= 20U) {
    trace_sample_tick = now;
    BallTraceSample *ts = &ball_trace[ball_trace_count];
    ts->t_ms = Age(now, trace_start_tick);
    ts->pos_cm = ball_position_cm;
    ts->vel_cm_s = ball_velocity_cm_s;
    ts->ref_cm = ball_reference_cm;
    ts->tilt_cmd_deg = ball_tilt_target_deg;
    ts->beam_actual_deg = ball_motor_angle_deg /
        (calibration.motor_deg_per_beam_deg * (float)calibration.motor_to_ball_sign);
    ts->wheel_l_cps = ball_wheel_l_cps;
    ts->wheel_r_cps = ball_wheel_r_cps;
    ts->stepper_hz = (uint16_t)stepper_actual_hz;
    ts->vision_lost = (uint8_t)ball_vision_lost;
    ts->vision_valid = (uint8_t)vision_valid;
    ball_trace_count++;
  }
}
