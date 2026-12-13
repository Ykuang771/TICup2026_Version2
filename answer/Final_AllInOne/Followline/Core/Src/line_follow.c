#include "line_follow.h"
#include "gray_mux.h"
#include "wheel_test.h"
#include "main.h"

#define CONTROL_MS 20U
#define STALE_MS 60U
#define LOST_MS 100U
#define ALL_BLACK_MS 60U
#define PWM_STEP 4U
#define Q2_PWM_STEP 20U
#define LAUNCH_PRE_TILT_HOLD_MS 320U /* Hold chassis 320 ms on RUN: 160 ms stepper energize + 160 ms beam pre-tilt */
#define LAUNCH_SOFT_MS 3120U
#define LAUNCH_PRELOAD_PWM 120U
#define LAUNCH_BASE_STEP 2U
#define LAUNCH_STEER_STEP 20U
#define RACE_TRACK_MAX_PWM 360U
#define Q2_TRACK_MAX_PWM 500U
#define RACE_ACCEL_STEP 4U
#define Q2_ACCEL_STEP 30U
#define STRAIGHT_ACCEL_STEP 4U
#define Q2_STRAIGHT_ACCEL_STEP 45U
#define FIRST_STRAIGHT_COLD_BOOST_MS 3320U
#define RACE_DECEL_STEP 5U
#define Q2_DECEL_STEP 45U
#define APPROACH_DECEL_STEP 6U
#define Q2_APPROACH_DECEL_STEP 60U
#define RACE_ERROR_FAST_X1000 1500U
#define STRAIGHT_ERROR_FAST_X1000 2500U
#define RACE_ERROR_SLOW_X1000 4500U
#define FIRST_BEND_SEARCH_START_MS 2000U
#define FIRST_BEND_SEARCH_END_MS 8500U
#define BEND_CONFIRM_MS 160U
#define BEND_IMBALANCE_PERCENT 7U
/* Lap length (2 * 1.5 m + 2 * pi * 0.5 m) divided by the 1.5 m A-B straight. */
#define LAP_TO_FIRST_STRAIGHT_PERMILLE 4094U
/* Clockwise: B at 244, C at 500, D at 744. The D-A segment is a bend. */
#define SECOND_STRAIGHT_START_PERMILLE 520U
#define SECOND_STRAIGHT_END_PERMILLE 720U
#define MEASURED_APPROACH_PERMILLE 900U
#define Q2_MEASURED_APPROACH_PERMILLE 940U
#define ESTIMATED_APPROACH_PERMILLE 880U
#define Q2_ESTIMATED_APPROACH_PERMILLE 920U
#define APPROACH_START_PWM 215U
#define APPROACH_END_PWM 135U
#define MEASURED_A_ARM_PERMILLE 900U
#define A_IMMEDIATE_BRAKE_PERMILLE 920U
#define CALIBRATED_A_ARM_PERMILLE 980U
#define MAX_STOP_ADVANCE_PERCENT 15U
#define ESTIMATED_A_ARM_PERMILLE 820U
#define COLD_APPROACH_FALLBACK_MS 21000U
#define Q2_COLD_APPROACH_FALLBACK_MS 14000U
#define MISSED_A_STOP_PERMILLE 1030U
#define LAP_SAMPLE_TOLERANCE_PERCENT 5U
#define A_CONFIRM_FRAMES 2U
#define A_LEAVE_FRAMES 3U
#define RACE_TIMEOUT_MS 38000U
#define BRAKE_MIN_MS 120U
#define BRAKE_QUIET_MS 80U
#define BRAKE_TIMEOUT_MS 1800U
#define SOFT_BRAKE_STEP_PWM 6U
#define Q4_APPROACH_END_PWM 145U /* Keep brisk glide into stop so total run+stop stays ~7.1 s (<=8 s) */
#define Q4_SOFT_BRAKE_STEP_PWM 6U
#define SOFT_BRAKE_CUTOFF_CPS 180U

/* Leave at zero to estimate the course on the first timed run. */
#ifndef LINE_RACE_LAP_REFERENCE_COUNTS
#define LINE_RACE_LAP_REFERENCE_COUNTS 0U
#endif

enum { RACE_IDLE, RACE_LEAVE_A, RACE_TRACK, RACE_APPROACH,
       RACE_OFFSET, RACE_BRAKE, RACE_DONE };

volatile uint32_t line_command, line_state, line_fault;
volatile uint32_t line_calibrated = 1U, line_black_level = 1U, line_reverse_order;
volatile uint32_t line_learn_black = 0U;
volatile uint32_t line_mask, line_active_count, line_frame_count;
volatile int32_t line_error_x1000, line_correction;
volatile uint32_t line_base_pwm = 235U, line_max_pwm = 360U;
/* PD gains in PWM permille per sensor weight; start with P only. */
volatile uint32_t line_kp = 18U, line_kd = 0U;
volatile uint32_t line_left_target, line_right_target;
volatile uint32_t line_race_enabled = 1U, line_race_phase, line_race_elapsed_ms;
volatile uint32_t line_race_lap_ms;
volatile uint32_t line_race_lap_reference_counts = LINE_RACE_LAP_REFERENCE_COUNTS;
volatile uint32_t line_race_min_lap_ms = 16000U, line_race_stop_offset_counts;
volatile uint32_t line_race_fast_pwm = 265U, line_race_curve_pwm = 255U;
volatile uint32_t line_race_return_curve_pwm = 245U;
volatile uint32_t line_race_first_pwm = 320U; /* Smooth ~30.5 cm/s cruise: keeps <=1 cm tracking and ~7.4 s stop */
volatile uint32_t line_race_finish_pwm = 165U;
volatile uint32_t line_race_a_mask, line_race_a_ms, line_race_a_armed;
volatile uint32_t line_race_progress_counts, line_race_progress_permille;
volatile uint32_t line_race_estimated_counts;
volatile uint32_t line_race_last_lap_counts, line_race_approach_ms;
/* The 2600-count setting still overshot by about 30 cm on the measured lap. */
volatile uint32_t line_race_stop_advance_counts = 4900U;
volatile uint32_t line_race_brake_counts, line_race_stopped_counts, line_race_odom_stop;
/* Unified question mode selector: default Q2, press MODE while idle to cycle Q2->Q3->Q4->Q5->Q6. */
volatile uint32_t app_question_mode = APP_MODE_Q2;
volatile uint32_t line_q3_running = 0U;
volatile uint32_t line_q4_mode = 0U;
volatile uint32_t line_q4_approach_counts = 9000U;
volatile uint32_t line_q4_pass_b_counts = 11050U;
volatile uint32_t line_q4_brake_after_b_counts = 11200U;
volatile uint32_t line_q4_pass_b_ms = 0U;
volatile uint32_t line_q4_timeout_ms = 14000U;
static uint32_t control_tick, seen_frame, bad_tick, bad_kind, have_error;
static int32_t previous_error;
static uint32_t launch_base_pwm;
static uint32_t racing, race_start_tick, race_frame, ordinary_frames, a_frames;
static uint32_t lap_reference, a_first_counts, a_first_tick, a_first_mask, offset_counts;
static uint32_t calibrated_brake_at, calibrated_a_arm_at, measured_approach_at;
static uint32_t first_bend_ms, first_bend_counts;
static uint32_t lap_samples[3], lap_sample_count, next_lap_sample;
static uint32_t brake_tick, quiet_tick, brake_fault, brake_step_tick;
static uint32_t brake_left_pwm, brake_right_pwm;
static int64_t race_left_start, race_right_start, brake_left, brake_right;

typedef struct { uint32_t raw, stable, tick, released; } Key;
static Key run_key, mode_key;

static uint32_t pressed(Key *key, GPIO_TypeDef *port, uint16_t pin, uint32_t now)
{
  uint32_t raw = HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET;
  if (raw != key->raw) { key->raw = raw; key->tick = now; }
  if (raw != key->stable && (now - key->tick) >= 30U)
  {
    key->stable = raw;
    if (raw) key->released = 1U;
    else if (key->released) { key->released = 0U; return 1U; }
  }
  return 0U;
}

static void apply_mode_params(uint32_t mode)
{
  if (mode == APP_MODE_Q2)
  {
    /* Proven answer2 high-speed profile (<= 20 s lap, <= 2 cm stop at A). */
    line_q4_mode = 0U;
    line_base_pwm = 300U;
    line_max_pwm = 450U;
    line_race_fast_pwm = 500U;
    line_race_first_pwm = 530U;
    line_race_curve_pwm = 350U;
    line_race_return_curve_pwm = 310U;
    line_race_finish_pwm = 250U;
    line_race_min_lap_ms = 12000U;
  }
  else if (mode == APP_MODE_Q4)
  {
    /* Proven answer4 (2026120446) profile (AB <= 8 s, 91-96% <= 1 cm). */
    line_q4_mode = 1U;
    line_base_pwm = 235U;
    line_max_pwm = 360U;
    line_race_fast_pwm = 265U;
    line_race_first_pwm = 320U;
    line_race_curve_pwm = 255U;
    line_race_return_curve_pwm = 245U;
    line_race_finish_pwm = 165U;
    line_race_min_lap_ms = 16000U;
  }
  else
  {
    /* Proven answer5/answer6 (2026120431) full-lap ball-hold profile (<= 30 s, 89-97% <= 1 cm). */
    line_q4_mode = 0U;
    line_base_pwm = 235U;
    line_max_pwm = 360U;
    line_race_fast_pwm = 265U;
    line_race_first_pwm = 265U;
    line_race_curve_pwm = 255U;
    line_race_return_curve_pwm = 245U;
    line_race_finish_pwm = 165U;
    line_race_min_lap_ms = 16000U;
  }
}

static void stop(uint32_t fault)
{
  Wheel_DriveForward(0U, 0U);
  line_left_target = line_right_target = 0U;
  line_correction = 0;
  line_fault = fault;
  line_state = fault ? 2U : 0U;
  line_q3_running = 0U;
  bad_kind = have_error = 0U;
  racing = 0U;
  line_race_a_armed = 0U;
  line_race_phase = RACE_IDLE;
}

void LineFollow_NotifyQ3Done(uint32_t elapsed_ms)
{
  if (app_question_mode != APP_MODE_Q3 || !line_q3_running) return;
  line_race_lap_ms = elapsed_ms;
  line_state = 3U;
  /* Keep line_q3_running=1 so BallBeam continues actively holding at -5 cm until RUN/MODE stops it. */
}

static uint64_t magnitude(int64_t value)
{
  return value < 0 ? 0ULL - (uint64_t)value : (uint64_t)value;
}

static uint32_t race_track_base(uint32_t preferred, uint32_t limit,
                                uint32_t fast_error, int32_t error)
{
  if (preferred > limit) preferred = limit;
  uint32_t fallback = line_base_pwm < preferred ? line_base_pwm : preferred;
  uint32_t offset = (uint32_t)magnitude(error);
  if (offset <= fast_error) return preferred;
  if (offset >= RACE_ERROR_SLOW_X1000) return fallback;
  return fallback + (preferred - fallback) * (RACE_ERROR_SLOW_X1000 - offset) /
                    (RACE_ERROR_SLOW_X1000 - fast_error);
}

static uint32_t race_distance(void)
{
  uint64_t left = magnitude(wheel_left_position - race_left_start);
  uint64_t right = magnitude(wheel_right_position - race_right_start);
  uint64_t average = left / 2U + right / 2U + ((left & right) & 1U);
  return average > UINT32_MAX ? UINT32_MAX : (uint32_t)average;
}

static void race_estimate_lap(uint32_t count, uint32_t wide)
{
  uint32_t elapsed = line_race_elapsed_ms;
  if (elapsed < FIRST_BEND_SEARCH_START_MS || elapsed >= FIRST_BEND_SEARCH_END_MS)
    return;

  /* The left wheel is outside the first clockwise bend. Use magnitudes so
     opposite encoder signs do not affect the comparison. */
  uint64_t left = magnitude(wheel_left_counts_per_second);
  uint64_t right = magnitude(wheel_right_counts_per_second);
  if (count == 0U || wide || right == 0U || left <= right ||
      (left - right) * 100U < (left + right) * BEND_IMBALANCE_PERCENT)
  {
    first_bend_ms = 0U;
    return;
  }
  if (first_bend_ms == 0U)
  {
    first_bend_ms = elapsed;
    first_bend_counts = line_race_progress_counts;
  }
  if (elapsed - first_bend_ms >= BEND_CONFIRM_MS)
  {
    uint64_t estimate = (uint64_t)first_bend_counts * LAP_TO_FIRST_STRAIGHT_PERMILLE / 1000U;
    if (estimate <= UINT32_MAX) line_race_estimated_counts = (uint32_t)estimate;
  }
}

static void race_record_lap(void)
{
  if (LINE_RACE_LAP_REFERENCE_COUNTS != 0U || a_first_counts == 0U) return;
  if (lap_reference != 0U && magnitude((int64_t)a_first_counts - lap_reference) * 100U >
      (uint64_t)lap_reference * LAP_SAMPLE_TOLERANCE_PERCENT) return;

  lap_samples[next_lap_sample] = a_first_counts;
  next_lap_sample = (next_lap_sample + 1U) % 3U;
  if (lap_sample_count < 3U) lap_sample_count++;
  if (lap_sample_count == 1U) line_race_lap_reference_counts = a_first_counts;
  else if (lap_sample_count == 2U)
    line_race_lap_reference_counts = (uint32_t)(((uint64_t)lap_samples[0] + lap_samples[1]) / 2U);
  else
  {
    uint32_t low = lap_samples[0] < lap_samples[1] ? lap_samples[0] : lap_samples[1];
    uint32_t high = lap_samples[0] > lap_samples[1] ? lap_samples[0] : lap_samples[1];
    uint32_t last = lap_samples[2];
    line_race_lap_reference_counts = last < low ? low : (last > high ? high : last);
  }
}

static void race_start(uint32_t now)
{
  racing = line_race_enabled;
  if (!racing) return;
  line_race_phase = RACE_LEAVE_A;
  line_race_elapsed_ms = line_race_lap_ms = 0U;
  line_race_progress_counts = line_race_progress_permille = 0U;
  line_race_estimated_counts = first_bend_ms = 0U;
  line_race_last_lap_counts = line_race_approach_ms = 0U;
  line_race_brake_counts = line_race_stopped_counts = line_race_odom_stop = 0U;
  line_race_a_mask = line_race_a_ms = line_race_a_armed = 0U;
  line_q4_pass_b_ms = 0U;
  race_start_tick = now;
  race_frame = gray_scan_count;
  race_left_start = wheel_left_position;
  race_right_start = wheel_right_position;
  lap_reference = line_race_lap_reference_counts;
  uint32_t advance = line_race_stop_advance_counts;
  calibrated_brake_at = LINE_RACE_LAP_REFERENCE_COUNTS != 0U && advance != 0U &&
                        (uint64_t)advance * 100U <= (uint64_t)lap_reference * MAX_STOP_ADVANCE_PERCENT ?
                        lap_reference - advance : 0U;
  calibrated_a_arm_at = (uint32_t)(((uint64_t)calibrated_brake_at * CALIBRATED_A_ARM_PERMILLE + 999U) / 1000U);
  uint32_t approach_reference = calibrated_brake_at != 0U ? calibrated_brake_at : lap_reference;
  uint32_t app_pm = (app_question_mode == APP_MODE_Q2) ? Q2_MEASURED_APPROACH_PERMILLE : MEASURED_APPROACH_PERMILLE;
  measured_approach_at = (uint32_t)(((uint64_t)approach_reference * app_pm + 999U) / 1000U);
  offset_counts = line_race_stop_offset_counts;
  ordinary_frames = a_frames = a_first_mask = 0U;
}

static void race_brake(uint32_t now, uint32_t fault)
{
  line_race_brake_counts = line_race_progress_counts;
  line_race_a_armed = 0U;
  line_race_phase = RACE_BRAKE;
  brake_fault = fault;
  brake_tick = quiet_tick = brake_step_tick = now;
  brake_left = wheel_left_position;
  brake_right = wheel_right_position;
  if (fault != 0U || app_question_mode == APP_MODE_Q2)
  {
    /* Q2 fast race & faults use TB6612 short-brake for crisp <= 2 cm stop at A. */
    Wheel_DriveBrake();
    brake_left_pwm = brake_right_pwm = 0U;
    line_left_target = line_right_target = 0U;
  }
  else
  {
    /* Gentle ramp-down coast stop instead of TB6612 short-brake slam,
     * drastically cutting finish deceleration shock on the steel ball. */
    brake_left_pwm = line_left_target;
    brake_right_pwm = line_right_target;
  }
}

static void race_check_stopped(uint32_t now)
{
  if (brake_fault == 0U && (brake_left_pwm > 0U || brake_right_pwm > 0U))
  {
    uint64_t l_spd = magnitude(wheel_left_counts_per_second);
    uint64_t r_spd = magnitude(wheel_right_counts_per_second);
    if (l_spd <= SOFT_BRAKE_CUTOFF_CPS && r_spd <= SOFT_BRAKE_CUTOFF_CPS)
    {
      brake_left_pwm = brake_right_pwm = 0U;
      line_left_target = line_right_target = 0U;
      Wheel_DriveForward(0U, 0U);
    }
    else if ((now - brake_step_tick) >= CONTROL_MS)
    {
      uint32_t step = line_q4_mode ? Q4_SOFT_BRAKE_STEP_PWM : SOFT_BRAKE_STEP_PWM;
      brake_step_tick = now;
      brake_left_pwm = brake_left_pwm > step ? brake_left_pwm - step : 0U;
      brake_right_pwm = brake_right_pwm > step ? brake_right_pwm - step : 0U;
      line_left_target = brake_left_pwm;
      line_right_target = brake_right_pwm;
      Wheel_DriveForward(brake_left_pwm, brake_right_pwm);
    }
  }
  if (brake_left != wheel_left_position || brake_right != wheel_right_position)
  {
    brake_left = wheel_left_position;
    brake_right = wheel_right_position;
    quiet_tick = now;
  }
  if ((now - brake_tick) >= BRAKE_TIMEOUT_MS) { stop(10U); return; }
  if (brake_left_pwm > 0U || brake_right_pwm > 0U) return;
  if ((now - brake_tick) < BRAKE_MIN_MS || (now - quiet_tick) < BRAKE_QUIET_MS) return;
  line_race_stopped_counts = race_distance();
  if (brake_fault) { stop(brake_fault); return; }
  if (wheel_left_position == race_left_start || wheel_right_position == race_right_start)
  { stop(11U); return; }
  if (!line_q4_mode && !line_race_odom_stop) race_record_lap();
  /* For Q4, report full stop time (including deceleration) so displayed time is strictly conservative. */
  line_race_lap_ms = line_race_elapsed_ms;
  stop(0U);
  line_state = 3U;
  line_race_phase = RACE_DONE;
}

/* Return 1 after handling a stop/brake; otherwise supply the speed for this pass. */
static uint32_t race_update(uint32_t now, uint32_t mask, uint32_t count,
                            uint32_t wide, uint32_t *base, int32_t *error,
                            uint32_t *straight_boost)
{
  line_race_progress_counts = race_distance();
  uint32_t new_frame = race_frame != gray_scan_count;
  if (new_frame) race_frame = gray_scan_count;

  if (line_race_phase == RACE_LEAVE_A)
  {
    if (new_frame)
      ordinary_frames = count > 0U && count <= 3U ? ordinary_frames + 1U : 0U;
    if (ordinary_frames >= A_LEAVE_FRAMES) line_race_phase = RACE_TRACK;
    else if (line_race_elapsed_ms >= 4500U) { stop(9U); return 1U; }
    if (wide) *error = 0; /* Drive off the start bar without steering on its width. */
  }
  if (line_q4_mode)
  {
    /* Q4 (AB straight <= 8 s): brisk mid-straight cruise, then early airplane-landing
     * linear deceleration (290 -> 135 permille across the last ~48 cm) so the car glides
     * past B slowly and stops cleanly without pitching the steel ball forward. */
    if (line_q4_pass_b_ms == 0U && line_race_progress_counts >= line_q4_pass_b_counts)
    {
      line_q4_pass_b_ms = line_race_elapsed_ms;
      line_race_a_ms = line_q4_pass_b_ms;
      line_race_last_lap_counts = line_race_progress_counts;
    }
    if (line_race_progress_counts >= line_q4_brake_after_b_counts)
    {
      line_race_odom_stop = 1U;
      race_brake(now, 0U);
      return 1U;
    }
    if (line_race_progress_counts >= line_q4_approach_counts &&
        line_q4_brake_after_b_counts > line_q4_approach_counts + 100U)
    {
      line_race_phase = RACE_APPROACH;
      uint32_t span = line_q4_brake_after_b_counts - line_q4_approach_counts;
      uint32_t done = line_race_progress_counts - line_q4_approach_counts;
      if (done > span) done = span;
      uint32_t start_pwm = line_race_first_pwm;
      uint32_t end_pwm = Q4_APPROACH_END_PWM;
      *base = start_pwm > end_pwm
          ? start_pwm - (uint32_t)(((uint64_t)(start_pwm - end_pwm) * done) / span)
          : end_pwm;
      return 0U;
    }
    *straight_boost = (count > 0U && count <= 3U && magnitude(*error) <= STRAIGHT_ERROR_FAST_X1000);
    uint32_t preferred = *straight_boost ? line_race_first_pwm : line_race_curve_pwm;
    uint32_t limit = *straight_boost ? WHEEL_DRIVE_MAX_PWM : RACE_TRACK_MAX_PWM;
    uint32_t fast_error = *straight_boost ? STRAIGHT_ERROR_FAST_X1000 : RACE_ERROR_FAST_X1000;
    *base = race_track_base(preferred, limit, fast_error, *error);
    return 0U;
  }

  uint32_t elapsed = line_race_elapsed_ms;
  if (new_frame && line_race_phase == RACE_TRACK && lap_reference == 0U &&
      line_race_estimated_counts == 0U)
    race_estimate_lap(count, wide);

  uint32_t reference = lap_reference != 0U ? lap_reference : line_race_estimated_counts;
  if (reference != 0U)
  {
    uint64_t progress = (uint64_t)line_race_progress_counts * 1000U / reference;
    line_race_progress_permille = progress > 2000U ? 2000U : (uint32_t)progress;
  }
  uint32_t progress = line_race_progress_permille;
  if (line_race_phase == RACE_TRACK)
  {
    uint32_t est_app = (app_question_mode == APP_MODE_Q2) ? Q2_ESTIMATED_APPROACH_PERMILLE : ESTIMATED_APPROACH_PERMILLE;
    uint32_t cold_app = (app_question_mode == APP_MODE_Q2) ? Q2_COLD_APPROACH_FALLBACK_MS : COLD_APPROACH_FALLBACK_MS;
    uint32_t approach = lap_reference != 0U ? line_race_progress_counts >= measured_approach_at :
        progress >= est_app || elapsed >= cold_app;
    if (approach)
    {
      line_race_phase = RACE_APPROACH;
      line_race_approach_ms = elapsed;
    }
    else
    {
      uint32_t first_straight = progress >= 20U && progress <= 220U;
      /* Without distance, use the fast profile only in the early A-B window. */
      if (reference == 0U)
        first_straight = elapsed < FIRST_STRAIGHT_COLD_BOOST_MS && first_bend_ms == 0U;
      /* A rough B estimate is enough for approach, but can extend C-D into D-A. */
      uint32_t second_straight = lap_reference != 0U && progress >= SECOND_STRAIGHT_START_PERMILLE &&
                                 progress <= SECOND_STRAIGHT_END_PERMILLE;
      uint32_t straight = first_straight || second_straight;
      *straight_boost = first_straight && count > 0U && count <= 3U &&
                        magnitude(*error) <= STRAIGHT_ERROR_FAST_X1000;
      uint32_t return_curve = lap_reference != 0U && progress > SECOND_STRAIGHT_END_PERMILLE;
      uint32_t curve_pwm = return_curve ? line_race_return_curve_pwm : line_race_curve_pwm;
      uint32_t preferred = straight ? line_race_fast_pwm : curve_pwm;
      if (*straight_boost) preferred = line_race_first_pwm;
      uint32_t track_cap = (app_question_mode == APP_MODE_Q2) ? Q2_TRACK_MAX_PWM : RACE_TRACK_MAX_PWM;
      uint32_t limit = *straight_boost ? WHEEL_DRIVE_MAX_PWM : track_cap;
      uint32_t fast_error = *straight_boost ? STRAIGHT_ERROR_FAST_X1000 : RACE_ERROR_FAST_X1000;
      *base = race_track_base(preferred, limit, fast_error, *error);
    }
  }
  if (line_race_phase == RACE_APPROACH || line_race_phase == RACE_OFFSET)
  {
    if (app_question_mode == APP_MODE_Q2)
    {
      *base = line_race_finish_pwm;
    }
    else
    {
      /* Smooth airplane-landing ramp-down from 215 -> 135 permille across the
       * final ~10% of the lap so the car arrives at A slowly with minimal shock. */
      uint32_t target_stop = calibrated_brake_at != 0U ? calibrated_brake_at : reference;
      uint32_t start_at = lap_reference != 0U ? measured_approach_at :
          (uint32_t)(((uint64_t)reference * ESTIMATED_APPROACH_PERMILLE + 999U) / 1000U);
      if (target_stop > start_at + 100U && line_race_progress_counts >= start_at)
      {
        uint32_t span = target_stop - start_at;
        uint32_t done = line_race_progress_counts - start_at;
        if (done > span) done = span;
        *base = APPROACH_START_PWM -
                (uint32_t)(((uint64_t)(APPROACH_START_PWM - APPROACH_END_PWM) * done) / span);
      }
      else
      {
        *base = line_race_finish_pwm;
      }
    }
  }

  uint32_t measured_a_window = calibrated_brake_at != 0U ?
      line_race_progress_counts >= calibrated_a_arm_at : progress >= MEASURED_A_ARM_PERMILLE;
  line_race_a_armed = (line_race_phase == RACE_TRACK || line_race_phase == RACE_APPROACH) &&
      elapsed >= line_race_min_lap_ms &&
      (lap_reference != 0U ? measured_a_window :
       reference == 0U || progress >= ESTIMATED_A_ARM_PERMILLE ||
       elapsed >= COLD_APPROACH_FALLBACK_MS);
  /* An early bar candidate should request approach speed while it is confirmed. */
  if (line_race_a_armed && wide) *base = line_race_finish_pwm;
  if (new_frame && line_race_a_armed && wide)
  {
    if (a_frames++ == 0U)
    {
      a_first_counts = line_race_progress_counts;
      a_first_tick = now;
      a_first_mask = mask;
    }
    /* In the measured finish zone, a continuous bar across both center channels
       is sufficient on the first frame. Other candidates still need confirmation. */
    uint32_t centered_bar = (mask & 0x1eU) == 0x1eU || (mask & 0x3cU) == 0x3cU ||
                            (mask & 0x78U) == 0x78U;
    uint32_t immediate = lap_reference != 0U &&
                         (calibrated_brake_at != 0U || progress >= A_IMMEDIATE_BRAKE_PERMILLE) &&
                         line_race_phase == RACE_APPROACH && offset_counts == 0U &&
                         count < 8U && centered_bar;
    if (immediate || a_frames >= A_CONFIRM_FRAMES)
    {
      line_race_a_mask = a_first_mask;
      line_race_a_ms = a_first_tick - race_start_tick;
      line_race_last_lap_counts = a_first_counts;
      line_race_phase = RACE_OFFSET;
      line_race_a_armed = 0U;
      *base = line_race_finish_pwm;
    }
  }
  else if (new_frame) a_frames = 0U;

  /* A valid marker wins. If it was missed, limit travel using a measured lap. */
  if (lap_reference != 0U && line_race_phase == RACE_APPROACH &&
      progress >= MISSED_A_STOP_PERMILLE && a_frames == 0U)
  { race_brake(now, 12U); return 1U; }

  if (line_race_phase == RACE_OFFSET)
  {
    if (offset_counts == 0U || (line_race_progress_counts >= a_first_counts &&
        line_race_progress_counts - a_first_counts >= offset_counts))
    { race_brake(now, 0U); return 1U; }
    if ((now - a_first_tick) >= 800U) { stop(10U); return 1U; }
  }
  if (calibrated_brake_at != 0U && line_race_progress_counts >= calibrated_brake_at &&
      (line_race_phase == RACE_APPROACH || line_race_phase == RACE_OFFSET))
  {
    line_race_odom_stop = 1U;
    race_brake(now, 0U);
    return 1U;
  }
  if (wide && (line_race_phase == RACE_APPROACH || line_race_phase == RACE_OFFSET || line_race_a_armed))
    *error = have_error ? previous_error : 0;
  return 0U;
}

static uint32_t clamp(int32_t value, uint32_t maximum)
{
  if (value < 0) return 0U;
  return (uint32_t)value > maximum ? maximum : (uint32_t)value;
}

static uint32_t slew(uint32_t current, uint32_t target, uint32_t up, uint32_t down)
{
  if (target > current) return target - current > up ? current + up : target;
  return current - target > down ? current - down : target;
}

void LineFollow_Init(void)
{
  Wheel_DriveInit();
  control_tick = HAL_GetTick();
  run_key.raw = run_key.stable = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  mode_key.raw = mode_key.stable = HAL_GPIO_ReadPin(KEY_MODE_GPIO_Port, KEY_MODE_Pin);
  run_key.released = run_key.raw;
  mode_key.released = mode_key.raw;
  run_key.tick = mode_key.tick = control_tick;
  apply_mode_params(app_question_mode);
  stop(0U);
}

void LineFollow_Task(void)
{
  uint32_t now = HAL_GetTick();
  Wheel_DriveTask();
  uint32_t command = line_command;
  line_command = 0U;
  uint32_t active_run = (line_state == 1U) || (line_q3_running != 0U);
  if (pressed(&run_key, KEY_START_GPIO_Port, KEY_START_Pin, now))
    command = active_run ? 2U : 1U;
  if (pressed(&mode_key, KEY_MODE_GPIO_Port, KEY_MODE_Pin, now))
  {
    /* While actively running (line_state == 1), MODE acts as safe emergency stop.
     * Once idle/done/faulted (including Q3_OK holding at -5 cm), MODE immediately cycles Q2..Q6. */
    if (line_state == 1U)
    {
      command = 2U;
    }
    else
    {
      app_question_mode = (app_question_mode >= APP_MODE_Q6) ? APP_MODE_Q2 : (app_question_mode + 1U);
      apply_mode_params(app_question_mode);
      stop(0U);
      return;
    }
  }

  uint32_t fresh = gray_scan_count != 0U && (now - gray_frame_tick) <= STALE_MS;
  uint32_t track_cap_check = (app_question_mode == APP_MODE_Q2) ? Q2_TRACK_MAX_PWM : RACE_TRACK_MAX_PWM;
  if (line_black_level > 1U || line_learn_black > 1U || line_reverse_order > 1U || line_base_pwm == 0U ||
      line_base_pwm > line_max_pwm || line_max_pwm > 500U || line_kp > 100U || line_kd > 100U)
  { stop(5U); return; }
  if (line_race_enabled > 1U || ((line_race_enabled || racing) &&
      (line_race_finish_pwm == 0U || line_race_fast_pwm == 0U || line_race_curve_pwm == 0U ||
       line_race_return_curve_pwm == 0U || line_race_return_curve_pwm > track_cap_check ||
       line_race_first_pwm == 0U || line_race_first_pwm > WHEEL_DRIVE_MAX_PWM ||
       line_race_min_lap_ms < 2000U || line_race_min_lap_ms >= RACE_TIMEOUT_MS)))
  { stop(5U); return; }

  /* gray_raw_bits is published only after all eight channels are sampled. */
  uint32_t mask = line_black_level ? gray_raw_bits : (~gray_raw_bits & 0xffU);
  int32_t sum = 0;
  uint32_t count = 0U;
  for (uint32_t i = 0U; i < 8U; i++)
    if ((mask & (1U << i)) != 0U)
    {
      uint32_t position = line_reverse_order ? 7U - i : i;
      sum += (int32_t)position * 2 - 7;
      count++;
    }
  line_mask = mask;
  line_active_count = count;
  line_frame_count = gray_scan_count;
  uint32_t wide = count >= 4U && (mask & 0x18U) != 0U;
  if (count > 0U && count < 8U) line_error_x1000 = sum * 1000 / (int32_t)count;

  if (command == 2U || command == 4U) { stop(0U); return; }
  if (command == 1U && !active_run)
  {
    apply_mode_params(app_question_mode);
    if (app_question_mode == APP_MODE_Q3)
    {
      /* Q3 stationary ball task: wheels stay completely off, no black-line requirement. */
      Wheel_DriveForward(0U, 0U);
      line_left_target = line_right_target = 0U;
      line_fault = 0U;
      line_state = 1U;
      line_q3_running = 1U;
      racing = 0U;
      race_start_tick = now;
      line_race_elapsed_ms = 0U;
      line_race_lap_ms = 0U;
      return;
    }
    if (!fresh) { stop(2U); return; }
    if (count == 0U || (count == 8U && !line_race_enabled))
    { stop(count == 0U ? 3U : 4U); return; }
    if (wheels_fault != 0U) { stop(6U); return; }
    line_fault = 0U;
    line_state = 1U;
    control_tick = now;
    seen_frame = gray_scan_count;
    previous_error = line_error_x1000;
    have_error = 0U;
    bad_kind = 0U;
    launch_base_pwm = LAUNCH_PRELOAD_PWM;
    race_start(now);
  }
  if (app_question_mode == APP_MODE_Q3 && line_q3_running)
  {
    Wheel_DriveForward(0U, 0U);
    if (line_state == 1U) line_race_elapsed_ms = now - race_start_tick;
    return;
  }
  if (line_state != 1U) return;
  if (wheels_fault != 0U) { stop(6U); return; }
  if (racing)
  {
    line_race_elapsed_ms = now - race_start_tick;
    if (line_race_phase == RACE_BRAKE) { race_check_stopped(now); return; }
    uint32_t timeout_ms = line_q4_mode ? line_q4_timeout_ms : RACE_TIMEOUT_MS;
    if (line_race_elapsed_ms >= timeout_ms) { stop(8U); return; }
    if (app_question_mode != APP_MODE_Q2 && line_race_elapsed_ms < LAUNCH_PRE_TILT_HOLD_MS)
    {
      /* Keep wheels stationary while stepper energizes (160 ms) and pre-tilts beam (160 ms). */
      line_left_target = line_right_target = 0U;
      Wheel_DriveForward(0U, 0U);
      control_tick = now;
      seen_frame = gray_scan_count;
      return;
    }
  }
  if (!fresh) { stop(2U); return; }

  uint32_t base = line_base_pwm;
  int32_t error = line_error_x1000;
  uint32_t straight_boost = 0U;
  if (racing && race_update(now, mask, count, wide, &base, &error, &straight_boost)) return;
  uint32_t accept_bar = racing && wide && (line_race_phase == RACE_LEAVE_A ||
      line_race_a_armed || line_race_phase == RACE_OFFSET);
  if (count == 0U || (count == 8U && !accept_bar))
  {
    uint32_t kind = count == 0U ? 3U : 4U;
    if (bad_kind == 0U) bad_tick = now;
    bad_kind = kind;
    if ((now - bad_tick) >= (kind == 3U ? LOST_MS : ALL_BLACK_MS)) stop(kind);
    /* Briefly hold the last output; never treat missing/all-black as centered. */
    return;
  }
  bad_kind = 0U;
  if ((now - control_tick) < CONTROL_MS || seen_frame == gray_scan_count) return;
  uint32_t elapsed = now - control_tick;
  control_tick = now;
  seen_frame = gray_scan_count;
  uint32_t q2 = (app_question_mode == APP_MODE_Q2);
  uint32_t fast_track = racing && line_race_phase == RACE_TRACK;
  uint32_t launch_soft = (!q2) && racing && line_race_elapsed_ms < LAUNCH_SOFT_MS;
  uint32_t track_cap = q2 ? Q2_TRACK_MAX_PWM : RACE_TRACK_MAX_PWM;
  uint32_t limit = fast_track ? track_cap : line_max_pwm;
  if (straight_boost) limit = WHEEL_DRIVE_MAX_PWM;
  if (base > limit) base = limit;
  /* Decouple soft launch ramp onto common base speed only, so differential
   * steering can still respond at full speed if the car drifts left on launch. */
  if (launch_soft)
  {
    launch_base_pwm = slew(launch_base_pwm, base, LAUNCH_BASE_STEP, RACE_DECEL_STEP);
    if (base > launch_base_pwm) base = launch_base_pwm;
  }
  int32_t derivative = have_error ? (int32_t)((int64_t)(error - previous_error) * CONTROL_MS / elapsed) : 0;
  int32_t correction = (int32_t)(((int64_t)line_kp * error + (int64_t)line_kd * derivative) / 1000);
  /* While driving off the wide A start bar (grayscale error masked to 0),
   * lightly balance left/right wheel speeds via encoders to cancel motor asymmetry. */
  if (!q2 && racing && line_race_phase == RACE_LEAVE_A && wide)
  {
    int32_t l_spd = (int32_t)magnitude(wheel_left_counts_per_second);
    int32_t r_spd = (int32_t)magnitude(wheel_right_counts_per_second);
    int32_t sync_corr = (r_spd - l_spd) / 6;
    if (sync_corr > 45) sync_corr = 45;
    if (sync_corr < -45) sync_corr = -45;
    correction += sync_corr;
  }
  previous_error = error;
  have_error = 1U;
  if (fast_track)
  {
    /* Reduce common drive before clipping either wheel's steering correction. */
    int32_t steering_limit = (int32_t)(limit / 2U);
    if (correction > steering_limit) correction = steering_limit;
    if (correction < -steering_limit) correction = -steering_limit;
    uint32_t headroom = limit - (uint32_t)magnitude(correction);
    if (base > headroom) base = headroom;
  }
  line_correction = correction;
  uint32_t left = clamp((int32_t)base + correction, limit);
  uint32_t right = clamp((int32_t)base - correction, limit);
  uint32_t up = fast_track ? (q2 ? Q2_ACCEL_STEP : RACE_ACCEL_STEP) : (q2 ? Q2_PWM_STEP : PWM_STEP);
  if (straight_boost) up = q2 ? Q2_STRAIGHT_ACCEL_STEP : STRAIGHT_ACCEL_STEP;
  if (launch_soft) up = LAUNCH_STEER_STEP;
  uint32_t down = racing ? (q2 ? Q2_DECEL_STEP : RACE_DECEL_STEP) : (q2 ? Q2_PWM_STEP : PWM_STEP);
  if (launch_soft && down < LAUNCH_STEER_STEP) down = LAUNCH_STEER_STEP;
  if (racing && line_race_phase == RACE_APPROACH) down = q2 ? Q2_APPROACH_DECEL_STEP : APPROACH_DECEL_STEP;
  line_left_target = slew(line_left_target, left, up, down);
  line_right_target = slew(line_right_target, right, up, down);
  Wheel_DriveForward(line_left_target, line_right_target);
}
