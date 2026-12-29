#include "foc.h"
#include <math.h>

#define SQRT3      1.7320508075688772f
#define TWO_THIRDS 0.6666666666666666f

alpha_beta_t foc_clarke(float ia, float ib, float ic)
{
    alpha_beta_t ab;
    ab.alpha = TWO_THIRDS * (ia - 0.5f * ib - 0.5f * ic);
    ab.beta  = TWO_THIRDS * (SQRT3 * 0.5f) * (ib - ic);
    return ab;
}

dq_t foc_park(alpha_beta_t ab, float theta_e)
{
    float c = cosf(theta_e), s = sinf(theta_e);
    dq_t dq = { ab.alpha * c + ab.beta * s,
               -ab.alpha * s + ab.beta * c };
    return dq;
}

alpha_beta_t foc_inverse_park(dq_t dq, float theta_e)
{
    float c = cosf(theta_e), s = sinf(theta_e);
    alpha_beta_t ab = { dq.d * c - dq.q * s,
                        dq.d * s + dq.q * c };
    return ab;
}

abc_t foc_inverse_clarke(alpha_beta_t ab)
{
    abc_t abc;
    abc.a = ab.alpha;
    abc.b = -0.5f * ab.alpha + (SQRT3 * 0.5f) * ab.beta;
    abc.c = -0.5f * ab.alpha - (SQRT3 * 0.5f) * ab.beta;
    return abc;
}

abc_t foc_svpwm_duties(alpha_beta_t v_ab, float v_bus)
{
    abc_t v = foc_inverse_clarke(v_ab);
    float vmax = fmaxf(v.a, fmaxf(v.b, v.c));
    float vmin = fminf(v.a, fminf(v.b, v.c));
    /* Min-max (third-harmonic) injection: centres the three phase
     * voltages in the bus, giving ~15% more linear voltage than SPWM. */
    float offset = -0.5f * (vmax + vmin);
    abc_t duty;
    duty.a = 0.5f + (v.a + offset) / v_bus;
    duty.b = 0.5f + (v.b + offset) / v_bus;
    duty.c = 0.5f + (v.c + offset) / v_bus;
    duty.a = fminf(1.0f, fmaxf(0.0f, duty.a));
    duty.b = fminf(1.0f, fmaxf(0.0f, duty.b));
    duty.c = fminf(1.0f, fmaxf(0.0f, duty.c));
    return duty;
}

dq_t foc_limit_voltage(dq_t v_dq, float v_bus)
{
    float v_max = v_bus / SQRT3;
    float mag = sqrtf(v_dq.d * v_dq.d + v_dq.q * v_dq.q);
    if (mag > v_max && mag > 0.0f) {
        float scale = v_max / mag;
        v_dq.d *= scale;
        v_dq.q *= scale;
    }
    return v_dq;
}
