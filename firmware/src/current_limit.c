#include "current_limit.h"
#include "config.h"
#include <math.h>

#define I_RATED_A        2.5f    /* continuous rating for I2t model     */
#define I2T_LIMIT        60.0f   /* A^2 s above rated before trip       */

void current_limit_init(current_limit_t *cl)
{
    cl->i_max_a = MOTOR_I_MAX_A;
    cl->i2t_accum = 0.0f;
    cl->stall_timer_s = 0.0f;
    cl->fault = MOTOR_OK;
}

float current_limit_clamp_ref(current_limit_t *cl, float i_ref_a)
{
    if (i_ref_a >  cl->i_max_a) return  cl->i_max_a;
    if (i_ref_a < -cl->i_max_a) return -cl->i_max_a;
    return i_ref_a;
}

motor_fault_t current_limit_update(current_limit_t *cl, float i_meas_a,
                                   float rpm, float temp_c, float dt_s)
{
    if (cl->fault != MOTOR_OK) return cl->fault;

    float i_abs = fabsf(i_meas_a);

    /* Instantaneous software trip (hardware comparator trips faster). */
    if (i_abs > MOTOR_I_TRIP_A) {
        cl->fault = MOTOR_FAULT_OVERCURRENT;
        return cl->fault;
    }

    /* I2t: allow short overloads (acceleration), trip on sustained. */
    cl->i2t_accum += (i_meas_a * i_meas_a - I_RATED_A * I_RATED_A) * dt_s;
    if (cl->i2t_accum < 0.0f) cl->i2t_accum = 0.0f;
    if (cl->i2t_accum > I2T_LIMIT) {
        cl->fault = MOTOR_FAULT_I2T;
        return cl->fault;
    }

    /* Stall: high current, no rotation -> locked rotor heating. */
    if (i_abs > STALL_CURRENT_A && fabsf(rpm) < STALL_RPM_THRESHOLD) {
        cl->stall_timer_s += dt_s;
        if (cl->stall_timer_s * 1000.0f > (float)STALL_TIME_MS) {
            cl->fault = MOTOR_FAULT_STALL;
            return cl->fault;
        }
    } else {
        cl->stall_timer_s = 0.0f;
    }

    /* Thermal derating, then hard trip. */
    if (temp_c > OVERTEMP_TRIP_C) {
        cl->fault = MOTOR_FAULT_OVERTEMP;
        return cl->fault;
    }
    if (temp_c > OVERTEMP_DERATE_C) {
        float scale = 1.0f - (temp_c - OVERTEMP_DERATE_C)
                     / (OVERTEMP_TRIP_C - OVERTEMP_DERATE_C);
        cl->i_max_a = MOTOR_I_MAX_A * (0.3f + 0.7f * scale);
    } else {
        cl->i_max_a = MOTOR_I_MAX_A;
    }
    return MOTOR_OK;
}

void current_limit_trip(current_limit_t *cl, motor_fault_t fault)
{
    if (cl->fault == MOTOR_OK) cl->fault = fault;
}

void current_limit_clear(current_limit_t *cl)
{
    /* Only call after the cause is removed and setpoint is zero. */
    current_limit_init(cl);
}
