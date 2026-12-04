#include "ball_beam.h"
#include "stepper.h"
#include "absolute_reference.h"
#include "vision_i2c.h"
#include <math.h>

#define CONTROL_MS 10U
#define CAMERA_TIMEOUT_MS 400U
#define QUALITY_MIN 30U
#define BEAM_LIMIT_DEG 2.8f
#define BALL_LIMIT_CM 11.5f
#define BALL_K_CM_S2_RAD 950.0f /* Calibrated from live acceleration traces. */
#define RAD_TO_DEG 57.2957795f

volatile uint32_t ball_stage, ball_error, ball_request;
volatile float ball_position_cm, ball_velocity_cm_s;
volatile float ball_reference_cm, ball_reference_velocity_cm_s;
volatile float ball_tilt_target_deg, ball_motor_target_deg;
volatile float ball_motor_angle_deg, ball_integral_cm_s2;

typedef struct {
  uint32_t count, online, valid, quality, camera_tick, received_tick;
  int32_t position;
} CameraSample;
static BallBeamCalibration calibration;
static uint32_t ball_control_tick, stage_tick, stable_tick, stable;
static uint32_t camera_count, camera_tick, sample_tick, camera_ready;
static uint32_t encoder_count, ball_encoder_tick;
static uint32_t motor_monitor, motor_tick;
static int32_t motor_direction, backlash_direction;
static float estimate_x, estimate_v, trajectory_start, trajectory_end, trajectory_seconds;
static float previous_motor, progress_motor, direction_motor;
static float uncompensated_target, backlash_offset;

static float Clamp(float x,float lo,float hi) {return x<lo?lo:(x>hi?hi:x);}
static float WrapDeg180(float deg)
{
  while(deg>180.0f) deg-=360.0f;
  while(deg<=-180.0f) deg+=360.0f;
  return deg;
}
static uint32_t Age(uint32_t now,uint32_t then)
{
  /* An I2C ISR can publish just after the caller sampled HAL_GetTick(). */
  return (uint32_t)(then-now)<=1U ? 0U : now-then;
}
static void Fail(uint32_t reason)
{
  Stepper_Stop(); ball_error=reason; ball_stage=BALL_FAULT;
  ball_integral_cm_s2=0.0f; motor_monitor=0U;
}
static void CameraSnapshot(CameraSample *s)
{
  uint32_t mask=__get_PRIMASK(); __disable_irq();
  s->count=vision_frame_count; s->online=vision_online;
  s->valid=vision_valid; s->quality=vision_quality;
  s->camera_tick=vision_camera_tick; s->received_tick=vision_received_tick;
  s->position=vision_position_cmx100;
  __set_PRIMASK(mask);
}
static uint32_t ValidCalibration(void)
{
  const BallBeamCalibration *c=&calibration;
  return c->verified==15U && (c->motor_to_ball_sign==1 || c->motor_to_ball_sign==-1) &&
    isfinite(c->motor_deg_per_beam_deg) && c->motor_deg_per_beam_deg>=0.05f &&
    c->motor_deg_per_beam_deg<=30.0f && isfinite(c->backlash_motor_deg) &&
    c->backlash_motor_deg>=0.0f && c->backlash_motor_deg<=10.0f &&
    isfinite(c->motor_limit_deg) && c->motor_limit_deg>0.0f && c->motor_limit_deg<=170.0f &&
    BEAM_LIMIT_DEG*c->motor_deg_per_beam_deg+c->backlash_motor_deg*0.5f<c->motor_limit_deg &&
    c->max_step_hz>=20U && c->max_step_hz<=2000U;
}

void BallBeam_Init(uint32_t now)
{
  Stepper_Stop(); calibration=ball_calibration;
  ball_error=BALL_OK; ball_request=0U;
  ball_position_cm=ball_velocity_cm_s=0.0f;
  ball_reference_cm=ball_reference_velocity_cm_s=0.0f;
  ball_tilt_target_deg=ball_motor_target_deg=0.0f;
  ball_motor_angle_deg=ball_integral_cm_s2=0.0f;
  estimate_x=estimate_v=0.0f;
  camera_count=camera_tick=sample_tick=camera_ready=0U;
  encoder_count=ball_encoder_tick=0U;
  ball_control_tick=stage_tick=stable_tick=motor_tick=now;
  stable=motor_monitor=0U; motor_direction=backlash_direction=0;
  uncompensated_target=backlash_offset=0.0f;
  if(!ValidCalibration()) {
    ball_stage=BALL_WAIT_CALIBRATION; ball_error=BALL_BAD_CALIBRATION;
  } else ball_stage=BALL_BOOT_WAIT;
}

static void BeginStage(uint32_t stage,float start,float end,float seconds,uint32_t now)
{
  ball_stage=stage; stage_tick=now; stable=0U;
  ball_integral_cm_s2=0.0f;
  trajectory_start=start; trajectory_end=end; trajectory_seconds=seconds;
}

/* Quintic trajectory has zero velocity AND acceleration at both endpoints. */
static float Reference(uint32_t now)
{
  float t=(float)(now-stage_tick)*0.001f;
  float s=Clamp(t/trajectory_seconds,0.0f,1.0f);
  float s2=s*s,s3=s2*s,s4=s3*s,s5=s4*s,d=trajectory_end-trajectory_start;
  ball_reference_cm=trajectory_start+d*(10.0f*s3-15.0f*s4+6.0f*s5);
  ball_reference_velocity_cm_s=d*(30.0f*s2-60.0f*s3+30.0f*s4)/trajectory_seconds;
  return d*(60.0f*s-180.0f*s2+120.0f*s3)/(trajectory_seconds*trajectory_seconds);
}

static uint32_t UpdateCamera(const CameraSample *s,uint32_t now,uint32_t active)
{
  uint32_t healthy=s->count && s->online &&
    Age(now,s->received_tick)<=CAMERA_TIMEOUT_MS;
  if(!healthy) {
    if(active) Fail(BALL_CAMERA_LOST);
    else camera_ready=0U;
    return 0U;
  }
  if(s->count!=camera_count && s->valid && s->quality>=QUALITY_MIN) {
    float measured=(float)s->position*0.01f - BALL_CAMERA_ZERO_OFFSET_CM;
    if(fabsf(measured)>BALL_LIMIT_CM) {
      if(active) Fail(BALL_TRAVEL_LIMIT); else camera_ready=0U;
      return 0U;
    }
    uint32_t delta=s->camera_tick-camera_tick;
    if(camera_ready && (delta==0U || delta>CAMERA_TIMEOUT_MS ||
        Age(s->received_tick,sample_tick)>CAMERA_TIMEOUT_MS)) {
      if(active) {Fail(BALL_CAMERA_TIME);return 0U;}
      camera_ready=0U;
    }
    if(!camera_ready) {
      estimate_x=measured; estimate_v=0.0f;
    } else {
      float dt=(float)delta*0.001f;
      float prediction=estimate_x+estimate_v*dt;
      float residual=measured-prediction;
      if(fabsf(residual)>3.0f+20.0f*dt) {
        if(active) Fail(BALL_POSITION_JUMP); else camera_ready=0U;
        return 0U;
      }
      /* Alpha-beta filter, driven by physical cm and camera sample time.
       * The protocol velocity is pixels/s and is intentionally NOT used. */
      estimate_x=prediction+0.65f*residual;
      estimate_v+=0.15f*residual/dt;
      if(!isfinite(estimate_v) || fabsf(estimate_v)>60.0f) {
        if(active) Fail(BALL_POSITION_JUMP); else camera_ready=0U;
        return 0U;
      }
    }
    if(camera_ready<3U) camera_ready++;
    camera_count=s->count; camera_tick=s->camera_tick; sample_tick=s->received_tick;
  }
  if(Age(now,sample_tick)>CAMERA_TIMEOUT_MS) {
    if(active) Fail(BALL_CAMERA_LOST); else camera_ready=0U;
    return 0U;
  }
  ball_position_cm=estimate_x+estimate_v*((float)Age(now,sample_tick)*0.001f);
  ball_velocity_cm_s=estimate_v;
  if(fabsf(ball_position_cm)>BALL_LIMIT_CM) {
    if(active) Fail(BALL_TRAVEL_LIMIT); else camera_ready=0U;
    return 0U;
  }
  return camera_ready>=3U;
}

static uint32_t CheckEncoder(uint32_t now,uint32_t active)
{
  if(!absolute_record_valid || !absolute_signal_valid) {
    if(active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  float angle=WrapDeg180(absolute_relative_deg - BALL_LEVEL_MOTOR_OFFSET_DEG);
  if(!isfinite(angle) || fabsf(angle)>calibration.motor_limit_deg) {
    if(active) Fail(BALL_TRAVEL_LIMIT);
    return 0U;
  }
  if(absolute_frame_count!=encoder_count) {
    if(active && fabsf(angle-previous_motor)>10.0f) {Fail(BALL_ENCODER_JUMP);return 0U;}
    encoder_count=absolute_frame_count; ball_encoder_tick=now; previous_motor=angle;
  } else if(Age(now,ball_encoder_tick)>20U) {
    if(active) Fail(BALL_ENCODER_LOST);
    return 0U;
  }
  ball_motor_angle_deg=angle;
  return 1U;
}

static void MotorServo(uint32_t now)
{
  float goal=ball_tilt_target_deg*calibration.motor_deg_per_beam_deg*(float)calibration.motor_to_ball_sign;
  float change=goal-uncompensated_target;
  /* Calibrated play model: offset switches sides, never accumulates per tick.
   * Motor encoder cannot detect a slipping belt or measure the pipe directly. */
  if(fabsf(change)>=0.05f) {
    int32_t direction=change>0.0f?1:-1;
    if(direction!=backlash_direction) {
      backlash_direction=direction;
      backlash_offset=(float)direction*calibration.backlash_motor_deg*0.5f;
    }
    uncompensated_target=goal;
  }
  ball_motor_target_deg=goal+backlash_offset;
  if(fabsf(ball_motor_target_deg)>calibration.motor_limit_deg) {Fail(BALL_TRAVEL_LIMIT);return;}
  float error=ball_motor_target_deg-ball_motor_angle_deg;
  if(fabsf(error)<=1.0f) {Stepper_EnableHold();motor_monitor=0U;return;}
  int32_t direction=error>0.0f?1:-1;
  if(direction!=motor_direction || !motor_monitor) {
    motor_direction=direction; motor_monitor=0U;
    direction_motor=progress_motor=ball_motor_angle_deg; motor_tick=now;
  }
  /* Current wiring: DIR=1 increases permanent-reference motor angle. */
  Stepper_SetDirection(direction>0?1U:0U);
  uint32_t hz=(uint32_t)Clamp(fabsf(error)*28.0f,120.0f,(float)calibration.max_step_hz);
  Stepper_SetSpeed(hz); Stepper_Start();
  if(stepper_state!=STEPPER_RUNNING) return;
  if(!motor_monitor) {
    motor_monitor=1U; motor_tick=now;
    progress_motor=direction_motor=ball_motor_angle_deg;
  }
  if((ball_motor_angle_deg-direction_motor)*(float)direction < -1.5f) {
    Fail(BALL_WRONG_DIRECTION);return;
  }
  if(fabsf(ball_motor_angle_deg-progress_motor)>=0.09f) {
    progress_motor=ball_motor_angle_deg; motor_tick=now;
  } else if(Age(now,motor_tick)>=2000U) Fail(BALL_NO_MOTOR_PROGRESS);
}

void BallBeam_Task(uint32_t now)
{
  if(ball_request==2U || ball_request==3U) {
    ball_request=0U; Stepper_Stop(); ball_stage=BALL_STOPPED;
    ball_error=BALL_OK; ball_integral_cm_s2=0.0f; return;
  }
  if(ball_request==1U) {BallBeam_Init(now);return;}
  if(ball_stage==BALL_WAIT_CALIBRATION || ball_stage==BALL_STOPPED || ball_stage==BALL_FAULT) return;
  uint32_t active=ball_stage!=BALL_BOOT_WAIT;
  if(active && Age(now,ball_control_tick)>50U) {Fail(BALL_CONTROL_OVERRUN);return;}
  if(Age(now,ball_control_tick)<CONTROL_MS) return;
  float dt=(float)Age(now,ball_control_tick)*0.001f; ball_control_tick=now;
  CameraSample sample; CameraSnapshot(&sample);
  if(!active) {
    if(!CheckEncoder(now,0U)) return;
    if(stepper_error) {Fail(BALL_DRIVE_ERROR);return;}
    ball_tilt_target_deg=0.0f;
    MotorServo(now);
    if(ball_stage==BALL_FAULT) return;
    if(!UpdateCamera(&sample,now,0U)) return;
    if(fabsf(ball_motor_angle_deg)>2.0f) return;
    BeginStage(BALL_CENTER,ball_position_cm,0.0f,(fabsf(ball_position_cm)<1.0f)?0.5f:0.9f,now);
    Stepper_EnableHold();
  } else {
    if(!UpdateCamera(&sample,now,1U)) return;
    if(!CheckEncoder(now,1U)) return;
    if(stepper_error) {Fail(BALL_DRIVE_ERROR);return;}
  }
  uint32_t at_endpoint=Age(now,stage_tick)>=(uint32_t)(trajectory_seconds*1000.0f);
  float feedforward=Reference(now);
  float error=ball_reference_cm-ball_position_cm;
  float kp=1.55f;
  float requested_velocity=ball_reference_velocity_cm_s+kp*error;
  float velocity=Clamp(requested_velocity,-11.0f,11.0f);
  float velocity_error=velocity-ball_velocity_cm_s;
  float acceleration=feedforward+4.0f*velocity_error+ball_integral_cm_s2;
  float raw_tilt=acceleration*(RAD_TO_DEG/BALL_K_CM_S2_RAD);
  float desired=Clamp(raw_tilt,-BEAM_LIMIT_DEG,BEAM_LIMIT_DEG);
  float next=Clamp(desired,ball_tilt_target_deg-35.0f*dt,ball_tilt_target_deg+35.0f*dt);
  float motor_error=fabsf(ball_motor_target_deg-ball_motor_angle_deg)/calibration.motor_deg_per_beam_deg;
  /* Anti-stiction ramp when stuck; fast 125ms bleed once rolling so it stops without rebound. */
  if(fabsf(ball_velocity_cm_s)>1.0f || (ball_integral_cm_s2*error<-0.01f)) {
    ball_integral_cm_s2*=Clamp(1.0f-8.0f*dt,0.0f,1.0f);
  } else if(fabsf(error)>0.22f && fabsf(ball_velocity_cm_s)<0.45f &&
      fabsf(raw_tilt-desired)<0.001f && fabsf(next-desired)<0.001f && motor_error<1.0f) {
    float step=(fabsf(error)<0.8f) ? (4.5f*velocity_error*dt) : ((error>0.0f?1.0f:-1.0f)*9.0f*dt);
    ball_integral_cm_s2=Clamp(ball_integral_cm_s2+step,-20.0f,20.0f);
  }
  ball_tilt_target_deg=next;
  MotorServo(now);
  if(ball_stage==BALL_FAULT) return;
  if(ball_stage!=BALL_HOLD_ZERO && Age(now,stage_tick)>20000U) {Fail(BALL_STAGE_TIMEOUT);return;}
  if(at_endpoint && fabsf(ball_position_cm-trajectory_end)<0.35f && fabsf(ball_velocity_cm_s)<1.5f) {
    if(!stable) {stable=1U;stable_tick=now;}
    if(Age(now,stable_tick)>=80U) {
      if(ball_stage==BALL_CENTER) BeginStage(BALL_TO_NEGATIVE,0.0f,-5.0f,1.3f,now);
      else if(ball_stage==BALL_TO_NEGATIVE) BeginStage(BALL_TO_POSITIVE,-5.0f,5.0f,2.1f,now);
      else if(ball_stage==BALL_TO_POSITIVE) BeginStage(BALL_TO_ZERO,5.0f,0.0f,1.3f,now);
      else if(ball_stage==BALL_TO_ZERO) ball_stage=BALL_HOLD_ZERO;
    }
  } else stable=0U;
}



