#ifndef BALL_BEAM_H
#define BALL_BEAM_H
#include <stdint.h>

/* Fill only from measurements on this mechanism. No power-up re-zeroing.
 * verified bits: 1=ratio/travel, 2=direction, 4=camera cm, 8=backlash.
 * Positive beam angle means acceleration toward camera-positive centimetres.
 * Motor angle uses the permanent horizontal reference, not a per-run origin.
 * Unknown values deliberately prevent STEP output, including on power-up.
 */
#define BALL_CALIBRATION_VERIFIED       15U
#define BALL_MOTOR_TO_BALL_SIGN         1
#define BALL_MOTOR_DEG_PER_BEAM_DEG     19.0f
#define BALL_BACKLASH_MOTOR_DEG         0.0f
#define BALL_MOTOR_LIMIT_DEG            110.0f
#define BALL_MAX_STEP_HZ                500U
#define BALL_LEVEL_MOTOR_OFFSET_DEG     53.00f
#define BALL_CAMERA_ZERO_OFFSET_CM      -0.46f

typedef struct {
  uint32_t verified;
  int32_t motor_to_ball_sign;
  float motor_deg_per_beam_deg, backlash_motor_deg, motor_limit_deg;
  uint32_t max_step_hz;
} BallBeamCalibration;

enum {
  BALL_BOOT_WAIT=0, BALL_CENTER=1, BALL_TO_POSITIVE=2,
  BALL_TO_NEGATIVE=3, BALL_TO_ZERO=4, BALL_HOLD_ZERO=5,
  BALL_FAULT=6, BALL_STOPPED=7, BALL_WAIT_CALIBRATION=8
};
enum {
  BALL_OK=0, BALL_BAD_CALIBRATION=1, BALL_CAMERA_LOST=2,
  BALL_ENCODER_LOST=3, BALL_TRAVEL_LIMIT=4, BALL_CAMERA_TIME=5,
  BALL_POSITION_JUMP=6, BALL_DRIVE_ERROR=7, BALL_WRONG_DIRECTION=8,
  BALL_NO_MOTOR_PROGRESS=9, BALL_STAGE_TIMEOUT=10,
  BALL_CONTROL_OVERRUN=11, BALL_ENCODER_JUMP=12
};

extern const BallBeamCalibration ball_calibration;
extern volatile uint32_t ball_stage, ball_error, ball_request;
extern volatile float ball_position_cm, ball_velocity_cm_s;
extern volatile float ball_reference_cm, ball_reference_velocity_cm_s;
extern volatile float ball_tilt_target_deg, ball_motor_target_deg;
extern volatile float ball_motor_angle_deg, ball_integral_cm_s2;
void BallBeam_Init(uint32_t now);
void BallBeam_Task(uint32_t now);
#endif
