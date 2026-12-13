#include "absolute_reference.h"
#include "horizontal_calibration.h"

const uint32_t horizontal_reference_record[8] = HORIZONTAL_RECORD_WORDS;
volatile uint32_t absolute_reference_configured = 1U;
volatile uint32_t absolute_record_valid, absolute_signal_valid, absolute_status;
volatile uint32_t absolute_pwm_period_ticks, absolute_pwm_high_ticks, absolute_frame_count;
volatile int32_t absolute_phase_q16, absolute_relative_q16, absolute_relative_counts;
volatile float absolute_relative_deg, absolute_sensor_deg;
static volatile uint32_t serial, good_frames, last_tick;
static volatile int32_t captured_phase;
static volatile uint32_t captured_period, captured_high;

#define BARRIER() __asm volatile ("" ::: "memory")
uint32_t AbsoluteReference_CheckRecord(const uint32_t r[8], const uint32_t uid[3])
{
  uint32_t crc = 0xFFFFFFFFU;
  if ((r[0] != 0x485A5231U) || (r[1] != 1U)
      || (r[2] >= (uint32_t)ABS_Q16_TURN)) return ABS_BAD_RECORD;
  for (uint32_t n=0; n<7; n++)
    for (uint32_t b=0; b<4; b++)
    {
      crc ^= (r[n] >> (8U*b)) & 255U;
      for (uint32_t bit=0; bit<8; bit++)
        crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
  if ((crc ^ 0xFFFFFFFFU) != r[7]) return ABS_BAD_RECORD;
  for (uint32_t n=0; n<3; n++) if (r[3+n] != uid[n]) return ABS_WRONG_BOARD;
  return ABS_WAITING;
}

uint32_t AbsoluteReference_Decode(uint32_t period, uint32_t high, int32_t *phase)
{
  int32_t q;
  /* TIM8 ticks at 8 MHz. Both documented 971/486-Hz frame rates fit. */
  if ((period < 6400U) || (period > 24000U) || (high >= period)) return 0U;
  q = (int32_t)(((uint64_t)high * 4119U * 65536U + period/2U) / period)
      - 16L * 65536L;
  /* At most 2 cells of edge quantization at the valid frame endpoints. */
  if ((q < -2L*65536L) || (q > 4097L*65536L)) return 0U;
  if (q < 0) q = 0;
  if (q > 4095L*65536L) q = 4095L*65536L;
  *phase = q;
  return 1U;
}

int32_t AbsoluteReference_Delta(int32_t phase, int32_t zero)
{
  int32_t d = phase-zero;
  if (d >= ABS_Q16_TURN/2) d -= ABS_Q16_TURN;
  if (d < -ABS_Q16_TURN/2) d += ABS_Q16_TURN;
  return d;
}

void AbsoluteReference_Init(const uint32_t uid[3])
{
  absolute_status = AbsoluteReference_CheckRecord(horizontal_reference_record, uid);
  absolute_record_valid = absolute_status == ABS_WAITING;
  absolute_signal_valid = 0U;
  absolute_frame_count = 0U;
  absolute_pwm_period_ticks = absolute_pwm_high_ticks = 0U;
  absolute_phase_q16 = absolute_relative_q16 = absolute_relative_counts = 0;
  absolute_relative_deg = absolute_sensor_deg = 0.0f;
  serial = good_frames = last_tick = 0U;
  captured_phase = 0;
  captured_period = captured_high = 0U;
}

void AbsoluteReference_AcceptCapture(uint32_t period, uint32_t high, uint32_t now)
{
  int32_t phase;
  serial++; BARRIER();
  if (AbsoluteReference_Decode(period, high, &phase))
  {
    captured_phase = phase;
    captured_period = period;
    captured_high = high;
    last_tick = now;
    if (good_frames < 32U) good_frames++;
  }
  else if (good_frames > 0U)
  {
    /* Single EMI glitch decrements streak gently instead of dropping signal for 32+ frames. */
    good_frames = (good_frames > 4U) ? (good_frames - 4U) : 0U;
  }
  BARRIER(); serial++;
}

void AbsoluteReference_Task(uint32_t now)
{
  uint32_t a=0, b=1, streak=0, tick=0, p=0, h=0;
  int32_t phase=0;
  if (!absolute_record_valid) { absolute_signal_valid = 0U; return; }
  for (uint32_t tries=0; tries<4U; tries++)
  {
    a = serial; BARRIER();
    phase = captured_phase; streak = good_frames; tick = last_tick;
    p = captured_period; h = captured_high;
    BARRIER(); b = serial;
    if ((a == b) && !(a & 1U)) break;
  }
  absolute_frame_count = b/2U;
  absolute_signal_valid = ((a == b) && !(a & 1U)
      && (streak >= 32U) && (((uint32_t)(now-tick) <= 20U)
          || ((uint32_t)(tick-now) <= 1U))); /* ISR may tick after caller sampled now. */
  absolute_status = absolute_signal_valid ? ABS_TRACKING : (b ? ABS_BAD_SIGNAL : ABS_WAITING);
  if (!absolute_signal_valid) return; /* Values freeze; the validity flag is authoritative. */
  absolute_pwm_period_ticks = p; absolute_pwm_high_ticks = h;
  absolute_phase_q16 = phase;
  absolute_relative_q16 = AbsoluteReference_Delta(phase, (int32_t)horizontal_reference_record[2]);
  absolute_relative_counts = absolute_relative_q16 >= 0
      ? (absolute_relative_q16+32768L)/65536L : -((-absolute_relative_q16+32768L)/65536L);
  absolute_relative_deg = (float)absolute_relative_q16 * (360.0f/(float)ABS_Q16_TURN);
  absolute_sensor_deg = (float)phase * (360.0f/(float)ABS_Q16_TURN);
}
