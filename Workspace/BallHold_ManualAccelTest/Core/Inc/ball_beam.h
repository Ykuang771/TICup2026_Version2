#ifndef BALL_BEAM_H
#define BALL_BEAM_H
#include <stdint.h>

/* Verified hardware calibration for this mechanism.
 * Positive beam angle accelerates the ball toward camera-positive centimetres. */
#define BALL_CALIBRATION_VERIFIED       15U
#define BALL_MOTOR_TO_BALL_SIGN         1
#define BALL_MOTOR_DEG_PER_BEAM_DEG     19.0f
#define BALL_BACKLASH_MOTOR_DEG         0.0f
#define BALL_MOTOR_LIMIT_DEG            110.0f
#define BALL_MAX_STEP_HZ                950U
#define BALL_LEVEL_MOTOR_OFFSET_DEG     53.00f
#define BALL_CAMERA_ZERO_OFFSET_CM      0.0f

typedef struct {
  uint32_t verified;
  int32_t motor_to_ball_sign;
  float motor_deg_per_beam_deg, backlash_motor_deg, motor_limit_deg;
  uint32_t max_step_hz;
} BallBeamCalibration;

enum {
  BALL_BOOT_WAIT=0, BALL_IDLE=0,
  BALL_HOLD_TARGET=5,
  BALL_FAULT=6, BALL_STOPPED=7, BALL_WAIT_CALIBRATION=8
};
enum {
  BALL_OK=0, BALL_BAD_CALIBRATION=1, BALL_CAMERA_LOST=2,
  BALL_ENCODER_LOST=3, BALL_TRAVEL_LIMIT=4, BALL_CAMERA_TIME=5,
  BALL_POSITION_JUMP=6, BALL_DRIVE_ERROR=7, BALL_WRONG_DIRECTION=8,
  BALL_NO_MOTOR_PROGRESS=9, BALL_STAGE_TIMEOUT=10,
  BALL_CONTROL_OVERRUN=11, BALL_ENCODER_JUMP=12
};
enum {
  BALL_VISION_OK=0,
  BALL_VISION_LOST_RIGHT=1,
  BALL_VISION_LOST_LEFT=2,
  BALL_VISION_LOST_CENTER=3
};

extern const BallBeamCalibration ball_calibration;
extern volatile uint32_t ball_stage, ball_error, ball_request;
extern volatile float ball_position_cm, ball_velocity_cm_s;
extern volatile float ball_reference_cm, ball_reference_velocity_cm_s;
extern volatile float ball_tilt_target_deg, ball_motor_target_deg;
extern volatile float ball_motor_angle_deg, ball_integral_cm_s2;

/* Lock state & vision telemetry. */
extern volatile uint32_t ball_target_locked, ball_has_valid_sample, ball_no_ball_notice;
extern volatile float ball_locked_target_cm, ball_level_offset_deg;
extern volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
extern volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Tunable dynamic disturbance-rejection parameters (read/write via ST-Link). */
extern volatile float ball_kp, ball_kv, ball_vel_limit_cm_s;
extern volatile float ball_ki_dist, ball_ki_limit_cm_s2;
extern volatile float ball_beam_limit_deg, ball_beam_slew_deg_s, ball_motor_servo_gain;
extern volatile float ball_edge_loss_cm, ball_edge_hint_cm, ball_loss_rescue_tilt_deg;
extern volatile int32_t ball_wheel_l_pos, ball_wheel_r_pos;
extern volatile int32_t ball_wheel_l_cps, ball_wheel_r_cps;

#define BALL_TRACE_CAPACITY 400U
typedef struct {
  uint32_t t_ms;
  float pos_cm;
  float vel_cm_s;
  float ref_cm;
  float tilt_cmd_deg;
  float beam_actual_deg;
  int32_t wheel_l_cps;
  int32_t wheel_r_cps;
  uint16_t stepper_hz;
  uint8_t vision_lost;
  uint8_t vision_valid;
} BallTraceSample;

extern volatile uint32_t ball_trace_count;
extern BallTraceSample ball_trace[BALL_TRACE_CAPACITY];

void BallBeam_Init(uint32_t now);
void BallBeam_LockAndStart(uint32_t now);
void BallBeam_StopToIdle(uint32_t now);
void BallBeam_Task(uint32_t now);
#endif
