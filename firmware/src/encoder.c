#include "encoder.h"
#include "config.h"

#define TWO_PI 6.283185307179586f
#define RAD_S_TO_RPM 9.54929658551372f

void encoder_init(encoder_t *e, float meas_alpha)
{
    e->prev_count = 0;
    e->total_count = 0;
    e->omega_rad_s = 0.0f;
    e->meas_alpha = meas_alpha;
    e->initialized = 0;
}

float encoder_update(encoder_t *e, int32_t raw_count, float dt_s)
{
    if (!e->initialized) {
        e->prev_count = raw_count;
        e->initialized = 1;
        return 0.0f;
    }
    /* Signed difference handles 32-bit counter wrap automatically. */
    int32_t delta = raw_count - e->prev_count;
    e->prev_count = raw_count;
    e->total_count += delta;

    float omega_raw = ((float)delta / (float)ENCODER_CPR) * TWO_PI / dt_s;
    e->omega_rad_s += e->meas_alpha * (omega_raw - e->omega_rad_s);
    return e->omega_rad_s;
}

float encoder_rpm(const encoder_t *e)
{
    return e->omega_rad_s * RAD_S_TO_RPM;
}

float encoder_angle_rad(const encoder_t *e)
{
    return ((float)e->total_count / (float)ENCODER_CPR) * TWO_PI;
}
