#pragma once
/* PID controller with integral anti-windup (clamping) and output limits.
   Header-only so it can be unit-tested on a host and included in STM32 firmware. */
typedef struct { float kp, ki, kd; float integral; float prev_error; float out_min, out_max; } pid_t;
static inline float pid_clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline void pid_init(pid_t *p, float kp, float ki, float kd, float out_min, float out_max) {
  p->kp = kp; p->ki = ki; p->kd = kd; p->integral = 0.0f; p->prev_error = 0.0f;
  p->out_min = out_min; p->out_max = out_max;
}
static inline float pid_update(pid_t *p, float setpoint, float measured, float dt) {
  if (dt <= 0.0f) return 0.0f;
  float error = setpoint - measured;
  float derivative = (error - p->prev_error) / dt;
  float candidate_integral = p->integral + error * dt;
  float output = p->kp * error + p->ki * candidate_integral + p->kd * derivative;
  float clamped = pid_clamp(output, p->out_min, p->out_max);
  if (clamped == output) p->integral = candidate_integral;
  p->prev_error = error;
  return clamped;
}
