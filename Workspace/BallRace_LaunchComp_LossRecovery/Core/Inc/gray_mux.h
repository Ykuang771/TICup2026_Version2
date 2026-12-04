#ifndef GRAY_MUX_H
#define GRAY_MUX_H
#include <stdint.h>
/* Raw OUT levels indexed by address 0..7; black/white polarity is uncalibrated. */
extern volatile uint32_t gray_raw[8], gray_raw_bits, gray_scan_count;
extern volatile uint32_t gray_frame_tick;
void GrayMux_Init(void);
void GrayMux_Task(void);
#endif
