#ifndef STEPPER_H
#define STEPPER_H

#include "main.h"

/* Wiring: PE6/TIM9_CH2=ST, PE4=DIR, PE2=EN; use one D36A channel. */
/* Default assumption until the exact D36A revision is checked on hardware. */
#define STEPPER_EN_ACTIVE_LEVEL    GPIO_PIN_SET
#define STEPPER_EN_INACTIVE_LEVEL  ((STEPPER_EN_ACTIVE_LEVEL == GPIO_PIN_SET) \
                                   ? GPIO_PIN_RESET : GPIO_PIN_SET)
#define STEPPER_MIN_HZ             20U
#define STEPPER_MAX_HZ             2000U
/* Conservative loaded-track startup; current/microstepping stay on D36A. */
#define STEPPER_DEFAULT_HZ         100U
#define STEPPER_START_HZ           140U
#define STEPPER_ACCEL_HZ_PER_S     3600U
#define STEPPER_MAX_ACCEL_HZ_PER_S 6000U
#define STEPPER_ENABLE_WAIT_MS     60U
#define STEPPER_HELD_DIR_WAIT_MS   2U
#define STEPPER_USE_LIMITS         0U  /* PG3/PG4 are not wired on the carrier. */

typedef enum
{
  STEPPER_STOPPED = 0,
  STEPPER_ENABLING = 1,
  STEPPER_RUNNING = 2,
  STEPPER_FAULT = 3
} StepperState;

/* Writable in CubeIDE Expressions. Frequency is STEP pulses/s, not RPM. */
extern volatile uint32_t stepper_run_request;
extern volatile uint32_t stepper_direction;
extern volatile uint32_t stepper_target_hz;
/* Read-only diagnostics. 0=no error, 1=encoder start, 2=PWM start, 3=limit. */
extern volatile uint32_t stepper_state;
extern volatile uint32_t stepper_error;
extern volatile uint32_t stepper_actual_hz;
extern volatile uint32_t stepper_driver_enabled;
extern volatile uint32_t stepper_encoder_count;
extern volatile int32_t stepper_encoder_delta;
extern volatile int64_t stepper_encoder_position;

HAL_StatusTypeDef Stepper_Init(void);
void Stepper_Task(void);  /* Call regularly from main; about every 1..2 ms. */
void Stepper_Start(void);
void Stepper_Stop(void);  /* Immediate pulse stop and driver disable. */
void Stepper_Hold(void);  /* Stop pulses, keeping an already enabled driver on. */
void Stepper_EnableHold(void); /* Energize at the current angle without STEP. */
int64_t Stepper_ReadEncoder(void); /* Fresh signed cumulative raw count. */
void Stepper_SetSpeed(uint32_t pulse_hz);  /* 0 stops; otherwise 20..2000 Hz. */
void Stepper_SetAcceleration(uint32_t hz_per_s);
void Stepper_SetDirection(uint32_t direction); /* A change stops motion. */
void Stepper_ClearFault(void);
void Stepper_EmergencyStop(void); /* Also safe before Stepper_Init(). */

#endif
