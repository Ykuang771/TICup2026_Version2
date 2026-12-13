#ifndef BALL_BEAM_H
#define BALL_BEAM_H
#include <stdint.h>

/* Verified hardware calibration for this mechanism.
 * Positive beam angle accelerates the ball toward camera-positive centimetres.
 * 3-point physical travel measured 2026-12-13: -239.0 deg down, +592.4 deg up.
 * Asymmetric software hard safety bounds keep generous margin (-190..+520 deg)
 * while dynamic control stays gentle around the learned physical level bias. */
#define BALL_CALIBRATION_VERIFIED       15U
#define BALL_MOTOR_TO_BALL_SIGN         1
#define BALL_MOTOR_DEG_PER_BEAM_DEG     19.0f
#define BALL_BACKLASH_MOTOR_DEG         0.0f
#define BALL_MOTOR_MIN_LIMIT_DEG        (-190.0f)
#define BALL_MOTOR_MAX_LIMIT_DEG        520.0f
#define BALL_MOTOR_LIMIT_DEG            BALL_MOTOR_MAX_LIMIT_DEG
#define BALL_MAX_STEP_HZ                450U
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
extern volatile uint32_t ball_target_locked, ball_has_valid_sample;
extern volatile float ball_locked_target_cm, ball_level_offset_deg;
extern volatile uint32_t ball_vision_lost, ball_lost_ms, ball_vision_lost_events;
extern volatile float ball_last_valid_cm, ball_max_abs_err_cm;

/* Tunable low-latency PD gains (from verified BallHold_ManualAccelTest). */
extern volatile float ball_kp, ball_kv, ball_vel_limit_cm_s;
extern volatile float ball_ki_dist, ball_ki_limit_cm_s2;
extern volatile float ball_beam_limit_deg, ball_beam_slew_deg_s, ball_motor_servo_gain;
extern volatile uint32_t ball_motor_up_max_hz, ball_motor_down_max_hz;
extern volatile uint32_t ball_motor_slip_recoveries, ball_slip_reanchors;

/* Tunable launch feedforward parameters (read/write via ST-Link). */
extern volatile uint32_t ball_launch_comp_enable;
extern volatile float ball_launch_sign;
extern volatile float ball_launch_kick_deg;
extern volatile uint32_t ball_launch_pre_delay_ms;
extern volatile uint32_t ball_launch_ramp_ms, ball_launch_hold_ms, ball_launch_decay_ms;
extern volatile float ball_accel_ff_gain, ball_brake_ff_gain, ball_brake_pre_tilt_deg;
extern volatile float ball_accel_ff_deadband_cm_s2, ball_accel_ff_max_deg;
extern volatile float ball_wheel_counts_per_cm;
extern volatile float ball_edge_loss_cm, ball_edge_hint_cm;
extern volatile float ball_loss_rescue_tilt_deg, ball_loss_rescue_max_deg;

/* Live launch/compensation telemetry. */
extern volatile float ball_car_speed_cm_s, ball_car_accel_cm_s2;
extern volatile float ball_launch_ff_deg, ball_accel_ff_deg, ball_total_ff_deg;

#define BALL_TRACE_CAPACITY 400U
#define BALL_TRACE_FLASH_ADDR 0x080E0000U
#define BALL_TRACE_FLASH_SLOTS 8U
#define BALL_TRACE_FLASH_SLOT_SIZE 0x4000U /* 16 KB per lap inside 128 KB Sector 11 */
#define BALL_TRACE_FLASH_MAGIC 0x42545232U /* "BTR2" */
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

typedef struct {
  uint32_t magic;
  uint32_t firmware_version;
  uint32_t count;
  uint32_t lap_ms;
  uint32_t end_line_state;
  uint32_t end_line_fault;
  uint32_t end_ball_error;
  uint32_t lost_events;
  float locked_target_cm;
  float max_abs_err_cm;
  float level_offset_deg;
  uint32_t reserved;
} BallTraceHeader;

extern volatile uint32_t ball_trace_count, ball_trace_saved_ok, ball_trace_last_slot;
extern BallTraceSample ball_trace[BALL_TRACE_CAPACITY];

void BallBeam_Init(uint32_t now);
void BallBeam_Task(uint32_t now);
#endif
