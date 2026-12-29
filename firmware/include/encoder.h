/**
 * encoder.h -- quadrature encoder speed/position estimation.
 *
 * Hardware: TIM2 in encoder mode (x4), 32-bit counter on G4/F4.
 * Speed: M method (count difference over fixed 1 ms window) + low-pass.
 * At 2048 CPR one count per ms = 29.3 rpm resolution, so below ~200 rpm
 * switch to the T method (period between edges, TIM input capture) --
 * see LEARNING_NOTES.md. M/T hybrid is a roadmap item.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct {
    int32_t  prev_count;
    int64_t  total_count;     /* unwrapped position [counts]          */
    float    omega_rad_s;     /* filtered speed estimate              */
    float    meas_alpha;      /* low-pass coefficient                 */
    int      initialized;
} encoder_t;

void  encoder_init(encoder_t *e, float meas_alpha);
/** Call at SPEED_LOOP_HZ with the raw timer counter value. */
float encoder_update(encoder_t *e, int32_t raw_count, float dt_s);
float encoder_rpm(const encoder_t *e);
float encoder_angle_rad(const encoder_t *e);  /* mechanical, unwrapped */

#endif /* ENCODER_H */
