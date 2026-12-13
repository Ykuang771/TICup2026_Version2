#ifndef WHEEL_TEST_H
#define WHEEL_TEST_H
#include <stdint.h>

/* Commands: 1=L+, 2=L-, 3=R+, 4=R-, 5=both+, 6=both-,
 * 7=stop, 8=zero software positions (idle only), 9=clear command fault.
 * State: 0=idle, 1=ramp up, 2=hold, 3=ramp down, 4=fault.
 * Fault: 1=interface unconfirmed, 2=HAL start, 3=timer configuration,
 * 4=invalid parameter/command, 5=command while busy.
 */
extern volatile uint32_t wheels_command, wheels_interface_confirmed;
extern volatile uint32_t wheels_pwm_permille, wheels_run_ms;
/* 1000=100%, 970=97% of the common duty; latched on test start. */
extern volatile uint32_t wheel_left_pwm_trim_permille, wheel_right_pwm_trim_permille;
extern volatile uint32_t wheels_state, wheels_fault, wheels_elapsed_ms;
extern volatile uint32_t wheels_task_tick, wheels_sample_ms, wheels_stby;
extern volatile int32_t wheel_left_motor_sign, wheel_right_motor_sign;
extern volatile int32_t wheel_left_encoder_sign, wheel_right_encoder_sign;
extern volatile uint32_t wheel_left_encoder_raw, wheel_right_encoder_raw;
extern volatile int32_t wheel_left_encoder_delta, wheel_right_encoder_delta;
extern volatile int64_t wheel_left_position, wheel_right_position;
extern volatile int32_t wheel_left_counts_per_second, wheel_right_counts_per_second;
extern volatile int32_t wheel_left_pwm, wheel_right_pwm;
extern volatile uint32_t wheels_trial_started, wheels_trial_done;

void Wheel_TestInit(void);
void Wheel_TestTask(void);
void Wheel_TestEmergencyStop(void);
/* Continuous forward-only control. Do not also call Wheel_TestTask(). */
#define WHEEL_DRIVE_MAX_PWM 550U
void Wheel_DriveInit(void);
void Wheel_DriveTask(void);
void Wheel_DriveForward(uint32_t left_permille, uint32_t right_permille);
void Wheel_DriveBrake(void);
#endif
