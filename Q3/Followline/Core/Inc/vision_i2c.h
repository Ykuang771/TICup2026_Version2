#ifndef VISION_I2C_H
#define VISION_I2C_H
#include <stdint.h>
#define VISION_I2C_ADDRESS 0x12U /* 7-bit address, HAL OwnAddress1 is shifted. */
#define VISION_FRAME_BYTES 13U
extern volatile uint32_t vision_frame_count, vision_bad_frames, vision_bus_errors;
extern volatile uint32_t vision_restarts, vision_online, vision_valid;
extern volatile uint32_t vision_quality, vision_camera_tick, vision_received_tick;
extern volatile int32_t vision_position_cmx100, vision_velocity_pixel_sx10;
void VisionI2C_Init(void);
void VisionI2C_Suspend(void);
void VisionI2C_Resume(void);
void VisionI2C_Task(void);
#endif
