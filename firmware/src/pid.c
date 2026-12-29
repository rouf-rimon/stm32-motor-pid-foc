#include "pid.h"

void pid_init(pid_t *p, float kp, float ki, float kd, float dt,
              float out_min, float out_max, float d_filter_alpha)
{
    p->kp = kp; p->ki = ki; p->kd = kd; p->dt = dt;
    p->out_min = out_min; p->out_max = out_max;
    p->d_filter_alpha = d_filter_alpha;
    pid_reset(p);
}

void pid_reset(pid_t *p)
{
    p->integral = 0.0f;
    p->prev_meas = 0.0f;
    p->d_filt = 0.0f;
    p->initialized = 0;
}

float pid_step(pid_t *p, float setpoint, float measurement, float feedforward)
{
    float err = setpoint - measurement;

    /* Derivative on measurement: no setpoint kick on step changes. */
    float d_raw = p->initialized
                ? (measurement - p->prev_meas) / p->dt : 0.0f;
    p->prev_meas = measurement;
    p->initialized = 1;
    p->d_filt += p->d_filter_alpha * (d_raw - p->d_filt);

    float trial_integral = p->integral + err * p->dt;
    float u = p->kp * err + p->ki * trial_integral
            - p->kd * p->d_filt + feedforward;

    float u_clamped = u;
    if (u_clamped > p->out_max) u_clamped = p->out_max;
    if (u_clamped < p->out_min) u_clamped = p->out_min;

    /* Conditional integration anti-windup: accept the integral update
     * only if it does not drive the output further into saturation.
     * Critical here because the speed loop saturates at the current
     * limit on every large step. */
    if (u == u_clamped || (u > p->out_max && err < 0.0f)
                       || (u < p->out_min && err > 0.0f)) {
        p->integral = trial_integral;
    }
    return u_clamped;
}
