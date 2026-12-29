/**
 * current_limit.h -- layered current protection.
 *
 * Layer 1 (software, this module): clamp current reference, I2t thermal
 *          model, stall detection, temperature derating.
 * Layer 2 (hardware, board design): shunt + comparator -> TIM1 BKIN
 *          break input kills PWM in <1 us without CPU involvement.
 * Layer 3: fuse + supply current limit. Software alone is never the
 *          only protection -- see docs/safety-and-bringup.md.
 */
#ifndef CURRENT_LIMIT_H
#define CURRENT_LIMIT_H

typedef enum {
    MOTOR_OK = 0,
    MOTOR_FAULT_OVERCURRENT,
    MOTOR_FAULT_STALL,
    MOTOR_FAULT_OVERTEMP,
    MOTOR_FAULT_I2T,
    MOTOR_FAULT_ESTOP,
    MOTOR_FAULT_ENCODER
} motor_fault_t;

typedef struct {
    float i_max_a;          /* active (possibly derated) limit        */
    float i2t_accum;        /* integral of (i^2 - i_rated^2) dt       */
    float stall_timer_s;
    motor_fault_t fault;    /* latched until motor_fault_clear()      */
} current_limit_t;

void  current_limit_init(current_limit_t *cl);
/** Clamp a current reference to the active limit. */
float current_limit_clamp_ref(current_limit_t *cl, float i_ref_a);
/** Call at current-loop rate with measured current, speed, heatsink temp.
 *  Returns latched fault; caller must disable PWM on any fault.        */
motor_fault_t current_limit_update(current_limit_t *cl, float i_meas_a,
                                   float rpm, float temp_c, float dt_s);
void  current_limit_trip(current_limit_t *cl, motor_fault_t fault);
void  current_limit_clear(current_limit_t *cl);

#endif /* CURRENT_LIMIT_H */
