#ifndef BALL_OBSERVER_H
#define BALL_OBSERVER_H

#include <stdint.h>

#define BALL_INPUT_HISTORY 64U

typedef struct {
  float position, velocity, disturbance;
} BallEstimate;

typedef struct {
  uint32_t tick;
  float acceleration, angle;
} BallInput;

typedef struct {
  BallInput input[BALL_INPUT_HISTORY];
  uint32_t first, count, estimate_tick;
  BallEstimate estimate;
} BallObserver;

void BallObserver_Reset(BallObserver *observer);
void BallObserver_RecordInput(BallObserver *observer, uint32_t now,
                              float angle_deg, float acceleration);
uint32_t BallObserver_AngleAt(const BallObserver *observer, uint32_t tick, float *angle);
void BallObserver_Measure(BallObserver *observer, uint32_t tick, float position,
                          float bandwidth, float disturbance_limit, uint32_t reacquire);
BallEstimate BallObserver_Predict(const BallObserver *observer, uint32_t now);
float BallObserver_CorrectProjection(float apparent_cm, float angle_deg, float pivot_cm,
                                     float optical_center_cm, float height_cm);

#endif
