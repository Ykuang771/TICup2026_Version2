#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H
#include <stdint.h>
/* Trial assumption: verify the real OUT polarity on the module. */
#define LINE_ACTIVE_LEVEL 0U   /* OUT level when a sensor sees the line */
#define LINE_CHANNEL_1_ON_LEFT 1U
extern volatile uint32_t line_state, line_fault, line_mask, line_left_duty, line_right_duty;
extern volatile int32_t line_error;
void LineFollow_Init(void);
void LineFollow_Task(void);
#endif
