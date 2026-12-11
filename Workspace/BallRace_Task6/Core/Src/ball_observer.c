#include "ball_observer.h"
#include <math.h>

static float Limit(float value, float magnitude)
{
  return fmaxf(-magnitude, fminf(value, magnitude));
}

static const BallInput *InputAt(const BallObserver *observer, uint32_t index)
{
  return &observer->input[(observer->first + index) % BALL_INPUT_HISTORY];
}

void BallObserver_Reset(BallObserver *observer)
{
  observer->first = observer->count = observer->estimate_tick = 0U;
  observer->estimate = (BallEstimate){0};
}

void BallObserver_RecordInput(BallObserver *observer, uint32_t now,
                              float angle_deg, float acceleration)
{
  if (observer->count == BALL_INPUT_HISTORY) {
    observer->first = (observer->first + 1U) % BALL_INPUT_HISTORY;
    observer->count--;
  }
  uint32_t index = (observer->first + observer->count) % BALL_INPUT_HISTORY;
  observer->input[index] = (BallInput){now, acceleration, angle_deg};
  observer->count++;
}

uint32_t BallObserver_AngleAt(const BallObserver *observer, uint32_t tick, float *angle)
{
  if (observer->count == 0U || (int32_t)(tick - InputAt(observer, 0)->tick) < 0) return 0U;
  for (uint32_t i = 1; i < observer->count; i++) {
    const BallInput *next = InputAt(observer, i);
    if ((int32_t)(tick - next->tick) < 0) {
      const BallInput *previous = InputAt(observer, i - 1U);
      float fraction = (float)(tick - previous->tick) / (float)(next->tick - previous->tick);
      *angle = previous->angle + fraction * (next->angle - previous->angle);
      return 1U;
    }
  }
  *angle = InputAt(observer, observer->count - 1U)->angle;
  return 1U;
}

static void Advance(BallEstimate *estimate, float input, uint32_t elapsed_ms)
{
  float dt = (float)elapsed_ms * 0.001f;
  float acceleration = input + estimate->disturbance;
  estimate->position += dt * (estimate->velocity + 0.5f * dt * acceleration);
  estimate->velocity += dt * acceleration;
}

BallEstimate BallObserver_Predict(const BallObserver *observer, uint32_t now)
{
  BallEstimate estimate = observer->estimate;
  uint32_t elapsed = now - observer->estimate_tick;
  if (elapsed == 0U || elapsed > 250U || observer->count == 0U) return estimate;
  uint32_t tick = observer->estimate_tick;
  float input = InputAt(observer, 0)->acceleration;
  for (uint32_t i = 1; i < observer->count; i++) {
    const BallInput *sample = InputAt(observer, i);
    if ((int32_t)(sample->tick - now) > 0) break;
    if ((int32_t)(sample->tick - tick) > 0) {
      Advance(&estimate, input, sample->tick - tick);
      tick = sample->tick;
    }
    input = sample->acceleration;
  }
  Advance(&estimate, input, now - tick);
  return estimate;
}

void BallObserver_Measure(BallObserver *observer, uint32_t tick, float position,
                          float bandwidth, float disturbance_limit, uint32_t reacquire)
{
  uint32_t elapsed = tick - observer->estimate_tick;
  if (!reacquire && (int32_t)elapsed <= 0) return;
  if (reacquire || elapsed > 180U) {
    float disturbance = elapsed <= 400U ? observer->estimate.disturbance : 0.0f;
    observer->estimate = (BallEstimate){.position = position,
                                       .disturbance = Limit(disturbance, disturbance_limit)};
  } else {
    BallEstimate estimate = BallObserver_Predict(observer, tick);
    float dt = (float)elapsed * 0.001f;
    float beta = expf(-bandwidth * dt);
    float one_minus_beta = 1.0f - beta;
    float l3 = one_minus_beta * one_minus_beta * one_minus_beta / (dt * dt);
    /* Correction after prediction with exact held-input double integration. */
    float l2 = one_minus_beta * one_minus_beta * (2.0f + beta) / dt - 0.5f * dt * l3;
    float residual = Limit(position - estimate.position, 2.0f);
    estimate.position += (1.0f - beta * beta * beta) * residual;
    estimate.velocity = Limit(estimate.velocity + l2 * residual, 45.0f);
    estimate.disturbance = Limit(estimate.disturbance + l3 * residual, disturbance_limit);
    observer->estimate = estimate;
  }
  observer->estimate_tick = tick;
}

float BallObserver_CorrectProjection(float apparent_cm, float angle_deg, float pivot_cm,
                                     float optical_center_cm, float height_cm)
{
  if (!(height_cm >= 8.0f) || !isfinite(pivot_cm) || !isfinite(optical_center_cm) ||
      !isfinite(angle_deg) || fabsf(angle_deg) > 15.0f) return apparent_cm;
  float angle = angle_deg * 0.01745329252f;
  float denominator = cosf(angle) + (optical_center_cm - apparent_cm) / height_cm * sinf(angle);
  return denominator > 0.5f ? pivot_cm - (pivot_cm - apparent_cm) / denominator : apparent_cm;
}
