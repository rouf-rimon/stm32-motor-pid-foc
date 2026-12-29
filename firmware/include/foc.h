/**
 * foc.h -- field-oriented control transforms + SVPWM (BLDC/PMSM concept).
 *
 * Amplitude-invariant Clarke, rotor-flux-aligned Park, inverse transforms,
 * min-max injection SVPWM. Pure C, host-testable; identical maths to
 * simulation/foc_sim.py. On STM32G4 use CORDIC for sin/cos or a lookup
 * table; arm_sin_cos_f32 (CMSIS-DSP) on F4.
 *
 * Status: concept module, validated in simulation only. Needs a 3-phase
 * power stage, 2-3 phase current sensing and rotor angle sensing
 * (encoder/Hall) + alignment procedure before any hardware claim.
 */
#ifndef FOC_H
#define FOC_H

typedef struct { float alpha, beta; } alpha_beta_t;
typedef struct { float d, q; } dq_t;
typedef struct { float a, b, c; } abc_t;

alpha_beta_t foc_clarke(float ia, float ib, float ic);
dq_t         foc_park(alpha_beta_t ab, float theta_e);
alpha_beta_t foc_inverse_park(dq_t dq, float theta_e);
abc_t        foc_inverse_clarke(alpha_beta_t ab);
/** SVPWM duties in [0,1] for TIM1 CCR registers. Linear |v| <= Vbus/sqrt3. */
abc_t        foc_svpwm_duties(alpha_beta_t v_ab, float v_bus);
/** Clamp a dq voltage vector to the SVPWM linear range, preserving angle. */
dq_t         foc_limit_voltage(dq_t v_dq, float v_bus);

#endif /* FOC_H */
