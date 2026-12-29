/**
 * pid.h -- PID controller, derivative-on-measurement, filtered derivative,
 * output clamping, conditional-integration anti-windup.
 * Pure C (no HAL dependency) so it is host-testable; algorithm identical
 * to simulation/motor_sim.py PID class.
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float dt;              /* sample period [s]                          */
    float out_min, out_max;
    float d_filter_alpha;  /* 0..1, derivative low-pass                  */
    /* state */
    float integral;
    float prev_meas;
    float d_filt;
    int   initialized;
} pid_t;

void  pid_init(pid_t *p, float kp, float ki, float kd, float dt,
               float out_min, float out_max, float d_filter_alpha);
void  pid_reset(pid_t *p);
/** One step. feedforward is added before clamping (e.g. back-EMF). */
float pid_step(pid_t *p, float setpoint, float measurement, float feedforward);

#endif /* PID_H */
