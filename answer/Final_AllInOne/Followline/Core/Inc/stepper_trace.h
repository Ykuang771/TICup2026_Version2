#ifndef STEPPER_TRACE_H
#define STEPPER_TRACE_H
#include <stdint.h>
#define STEPPER_TRACE_CAPACITY 1024U
#define STEPPER_TRACE_SAMPLE_MS 50U
typedef struct {
  uint32_t tick, state, fault, stop_reason, run_ms, encoder_raw;
  int32_t encoder_delta, encoder_position, move_counts, angle_mdeg, error_counts;
  uint32_t actual_hz, peak_hz, target_counts, enable_level, direction, encoder_ab;
  uint32_t feedback_age_ms;
  int32_t encoder_direction;
  uint32_t limits, move_done;
  int32_t origin, delta_peak;
  uint32_t delta_abs_sum, interface_confirmed, task_tick;
} StepperTraceSample;
typedef struct {
  uint32_t magic, version, capacity, count, write_index, run_id, finished;
  uint32_t sample_ms, record_bytes, firmware_tag;
  StepperTraceSample samples[STEPPER_TRACE_CAPACITY];
} StepperTraceBuffer;
extern volatile StepperTraceBuffer stepper_trace;
void Stepper_TraceTask(void);
void Stepper_TraceRunFinished(void);
#endif
