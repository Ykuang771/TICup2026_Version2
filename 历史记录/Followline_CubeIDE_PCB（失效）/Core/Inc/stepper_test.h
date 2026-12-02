#ifndef STEPPER_TEST_H
#define STEPPER_TEST_H
#include <stdint.h>

/* Debugger mailbox: 1=forward, 2=reverse, 3=stop, 4=clear fault. */
extern volatile uint32_t stepper_command;
extern volatile uint32_t stepper_interface_confirmed; /* Auto-trial preset=1; not hardware verification. */
extern volatile uint32_t stepper_enable_active_high;  /* 1=high enable; 0=low enable. */
extern volatile uint32_t stepper_target_hz;           /* Peak 100..1000, default 200; latched on start. */
extern volatile uint32_t stepper_actual_hz;
extern volatile uint32_t stepper_state;              /* 0=idle/hold,1=setup,2=move,3=approach,4=fault. */
extern volatile uint32_t stepper_fault;              /* 1=interface,2=limit,3=HAL,4=params,5=clock,
                                                      6=no feedback,7=timeout,8=opposite motion. */
extern volatile uint32_t stepper_direction;
extern volatile uint32_t stepper_enable_level;
extern volatile uint32_t stepper_run_ms;
extern volatile uint32_t stepper_task_tick;
extern volatile int32_t stepper_encoder_position; /* Signed accumulated TIM4 quadrature count. */
extern volatile int32_t stepper_move_counts;      /* Relative progress in commanded direction. */
extern volatile int32_t stepper_angle_mdeg;       /* Relative motor-shaft angle; 90000=90deg. */
extern volatile int32_t stepper_error_counts;
extern volatile uint32_t stepper_target_counts;  /* Fixed 1024=90deg at 4096 counts/rev. */
extern volatile uint32_t stepper_move_done;      /* 1=target reached, EN stays enabled. */
extern volatile uint32_t stepper_encoder_raw;    /* TIM4 CNT, 0..65535. */
extern volatile int32_t stepper_encoder_delta;   /* Last signed sample delta. */
extern volatile uint32_t stepper_encoder_ab;     /* bit0=PB6/A, bit1=PB7/B. */
extern volatile uint32_t stepper_feedback_age_ms; /* Time since >=4 new forward counts. */
extern volatile uint32_t stepper_stop_reason;    /* 1=target,2=command,3=key,100+fault. */
extern volatile int32_t stepper_encoder_direction; /* 0=learning, +/-1=latched feedback sign. */
void Stepper_TestInit(void);
void Stepper_TestTask(void);
void Stepper_TestEmergencyStop(void);
#endif
