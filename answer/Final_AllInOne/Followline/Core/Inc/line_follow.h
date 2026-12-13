#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H
#include <stdint.h>
/* command: 1=start,2=stop,3=learn uniform reference,4=clear line fault.
 * state: 0=idle,1=running (includes braking),2=line fault,3=finished. fault: 1=uncalibrated,
 * 2=stale scan,3=lost,4=all black,5=parameters,6=motor,7=bad sample,
 * 8=lap timeout,9=failed to leave A,10=finish/brake timeout,11=no encoder evidence,
 * 12=passed the measured finish window without confirming A.
 */
extern volatile uint32_t line_command, line_state, line_fault;
extern volatile uint32_t line_calibrated, line_black_level, line_reverse_order;
/* 0=MODE learns white (default), 1=MODE learns black. Target remains black. */
extern volatile uint32_t line_learn_black;
extern volatile uint32_t line_mask, line_active_count, line_frame_count;
extern volatile int32_t line_error_x1000, line_correction;
extern volatile uint32_t line_base_pwm, line_max_pwm, line_kp, line_kd;
extern volatile uint32_t line_left_target, line_right_target;
extern volatile uint32_t line_race_enabled, line_race_phase, line_race_elapsed_ms;
extern volatile uint32_t line_race_lap_ms, line_race_lap_reference_counts;
extern volatile uint32_t line_race_min_lap_ms, line_race_stop_offset_counts;
extern volatile uint32_t line_race_fast_pwm, line_race_curve_pwm, line_race_finish_pwm;
extern volatile uint32_t line_race_return_curve_pwm;
extern volatile uint32_t line_race_first_pwm;
extern volatile uint32_t line_race_a_mask, line_race_a_ms, line_race_a_armed;
extern volatile uint32_t line_race_progress_counts, line_race_progress_permille;
extern volatile uint32_t line_race_estimated_counts;
extern volatile uint32_t line_race_last_lap_counts, line_race_approach_ms;
extern volatile uint32_t line_race_stop_advance_counts, line_race_brake_counts, line_race_stopped_counts;
extern volatile uint32_t line_race_odom_stop;
/* Unified All-In-One question mode (selected by pressing MODE button while idle):
 * - APP_MODE_Q2 (2): Fast lap <= 20 s, stop at A (<= 2 cm), stepper disabled.
 * - APP_MODE_Q3 (3): Stationary O -> +5 cm -> -5 cm settle <= 5 s, wheels disabled.
 * - APP_MODE_Q4 (4): A -> B straight <= 8 s ball hold + smooth stop & level return.
 * - APP_MODE_Q5 (5): Center O full lap <= 30 s ball hold + finish settle.
 * - APP_MODE_Q6 (6): Arbitrary locked position full lap <= 30 s ball hold + finish settle. */
enum {
  APP_MODE_Q2 = 2U,
  APP_MODE_Q3 = 3U,
  APP_MODE_Q4 = 4U,
  APP_MODE_Q5 = 5U,
  APP_MODE_Q6 = 6U
};
extern volatile uint32_t app_question_mode;
extern volatile uint32_t line_q3_running;
extern volatile uint32_t line_q4_mode;
extern volatile uint32_t line_q4_approach_counts, line_q4_pass_b_counts, line_q4_brake_after_b_counts;
extern volatile uint32_t line_q4_pass_b_ms, line_q4_timeout_ms;
void LineFollow_Init(void);
void LineFollow_Task(void);
void LineFollow_NotifyQ3Done(uint32_t elapsed_ms);
#endif
