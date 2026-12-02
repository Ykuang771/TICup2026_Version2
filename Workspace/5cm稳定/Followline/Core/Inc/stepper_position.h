#ifndef STEPPER_POSITION_H
#define STEPPER_POSITION_H

#include <stdint.h>

enum {
  AXIS_CMD_NONE = 0, AXIS_CMD_FREE = 1, AXIS_CMD_ZERO = 2,
  AXIS_CMD_MOVE = 3, AXIS_CMD_STOP_HOLD = 4,
  AXIS_CMD_CAL_BEGIN = 5, AXIS_CMD_CAL_END = 6, AXIS_CMD_CLEAR = 7,
  AXIS_CMD_MOVE_RELATIVE = 11
};
enum {
  AXIS_FREE = 0, AXIS_READY = 1, AXIS_MOVING = 2,
  AXIS_HOLDING = 3, AXIS_CALIBRATING = 4, AXIS_FAULT = 5
};
enum {
  AXIS_OK = 0, AXIS_ARRIVED = 1, AXIS_ERR_ZERO = 10,
  AXIS_ERR_SCALE = 11, AXIS_ERR_TARGET = 12, AXIS_ERR_DRIVER = 13,
  AXIS_ERR_DIRECTION = 14, AXIS_ERR_NO_FEEDBACK = 15,
  AXIS_ERR_TIMEOUT = 16, AXIS_ERR_OVERSHOOT = 17,
  AXIS_ERR_COMMAND = 18, AXIS_ERR_CALIBRATION = 19,
  AXIS_ERR_CONFIG_CHANGED = 20, AXIS_ERR_REFERENCE_LOCKED = 21,
  AXIS_ERR_ABSOLUTE_SIGNAL = 22
};

/* Writable commands/settings in CubeIDE Expressions. Commands are consumed once. */
extern volatile uint32_t axis_command;
extern volatile float axis_target_deg;       /* Absolute target or signed relative travel for command 11. */
extern volatile uint32_t axis_speed_hz;      /* 20 by default; accepted range 20..100. */
extern volatile uint32_t axis_encoder_cpr;   /* 0 until measured/explicitly supplied. */
extern volatile int32_t axis_encoder_sign;   /* +1 or -1: chosen positive direction. */
extern volatile uint32_t axis_positive_dir;  /* DIR level for positive motion, 0/1. */
extern volatile float axis_calibration_degrees; /* Manual positive rotation, default 360. */

/* Source 2 uses the fixed Flash PWM reference. A/B calibration is source 1 only. */
extern volatile uint32_t axis_feedback_source; /* 1: incremental; 2: absolute PWM. */
extern volatile uint32_t axis_feedback_cpr; /* 4096 PWM units/turn in source 2. */
extern volatile uint32_t axis_state;
extern volatile uint32_t axis_result;
extern volatile uint32_t axis_zero_valid;
extern volatile uint32_t axis_scale_valid;
extern volatile int64_t axis_zero_count;
extern volatile int64_t axis_relative_count;
extern volatile int64_t axis_calibration_counts;
extern volatile float axis_angle_deg;

void StepperPosition_Init(void);
void StepperPosition_Task(void);

#endif
