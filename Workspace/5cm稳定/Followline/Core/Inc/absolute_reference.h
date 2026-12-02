#ifndef ABSOLUTE_REFERENCE_H
#define ABSOLUTE_REFERENCE_H
#include <stdint.h>
enum { ABS_WAITING=0, ABS_TRACKING=1, ABS_BAD_SIGNAL=2, ABS_WRONG_BOARD=3, ABS_BAD_RECORD=4 };
#define ABS_COUNTS_PER_TURN 4096U
#define ABS_Q16_TURN (4096L * 65536L)
extern const uint32_t horizontal_reference_record[8];
extern volatile uint32_t absolute_reference_configured;
extern volatile uint32_t absolute_record_valid, absolute_signal_valid, absolute_status;
extern volatile uint32_t absolute_pwm_period_ticks, absolute_pwm_high_ticks, absolute_frame_count;
extern volatile int32_t absolute_phase_q16, absolute_relative_q16, absolute_relative_counts;
extern volatile float absolute_relative_deg, absolute_sensor_deg;
void AbsoluteReference_Init(const uint32_t uid[3]);
void AbsoluteReference_AcceptCapture(uint32_t period, uint32_t high, uint32_t now);
void AbsoluteReference_Task(uint32_t now);
uint32_t AbsoluteReference_Decode(uint32_t period, uint32_t high, int32_t *phase);
int32_t AbsoluteReference_Delta(int32_t phase, int32_t zero);
uint32_t AbsoluteReference_CheckRecord(const uint32_t record[8], const uint32_t uid[3]);
uint32_t AbsoluteReference_HardwareInit(void);
#endif
