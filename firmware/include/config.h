/**
 * config.h -- single source of truth for motor, limits and loop rates.
 *
 * Target: STM32G4 / STM32F4 Nucleo + external power stage.
 * Values match simulation/motor_sim.py and simulation/foc_sim.py so the
 * simulated tuning transfers to hardware as a starting point only --
 * re-tune on the real motor (see docs/safety-and-bringup.md).
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- DC motor (brushed, H-bridge drive) ------------------------------- */
#define MOTOR_V_BUS_V          12.0f   /* supply voltage [V]              */
#define MOTOR_R_OHM            1.2f    /* armature resistance [ohm]       */
#define MOTOR_L_H              0.8e-3f /* armature inductance [H]         */
#define MOTOR_KT_NM_PER_A      0.045f  /* torque constant [N m/A]         */
#define MOTOR_KE_V_PER_RAD_S   0.045f  /* back-EMF constant [V/(rad/s)]   */
#define MOTOR_I_MAX_A          4.0f    /* software current limit [A]      */
#define MOTOR_I_TRIP_A         5.5f    /* hardware/comparator trip [A]    */
#define MOTOR_RATED_RPM        2200.0f

/* ---- Encoder ----------------------------------------------------------- */
#define ENCODER_PPR            512     /* pulses/rev, one channel         */
#define ENCODER_CPR            (ENCODER_PPR * 4)  /* x4 quadrature = 2048 */
#define ENCODER_INDEX_PRESENT  0       /* set 1 if Z channel wired        */

/* ---- Loop rates -------------------------------------------------------- */
#define PWM_FREQ_HZ            20000   /* TIM1 centre-aligned             */
#define CURRENT_LOOP_HZ        10000   /* ADC-triggered, every 2nd PWM    */
#define SPEED_LOOP_HZ          1000    /* decimated from current loop     */
#define TELEMETRY_HZ           100     /* UART CSV to host                */

/* ---- Speed PID (output = current reference [A]) ------------------------ */
/* Grid-search auto-tune result from simulation; MANUAL alternative was
 * Kp=0.060 Ki=0.250 Kd=0.0002. Re-tune on hardware, start manual.        */
#define SPEED_PID_KP           0.120f  /* A per (rad/s)                   */
#define SPEED_PID_KI           0.800f  /* A per (rad/s) per s             */
#define SPEED_PID_KD           0.0003f /* A per (rad/s^2), on measurement */
#define SPEED_D_FILTER_ALPHA   0.2f
#define SPEED_MEAS_ALPHA       0.3f    /* encoder speed low-pass          */
#define SPEED_RAMP_RPM_PER_S   3000.0f /* setpoint slew limit             */

/* ---- Current PI (output = armature voltage [V]) ------------------------ */
/* Pole cancellation: Kp = L*wc, Ki = R*wc with wc = 2*pi*800 Hz.         */
#define CURRENT_PI_KP          4.02f   /* V/A                             */
#define CURRENT_PI_KI          6032.0f /* V/(A s)                         */

/* ---- BLDC / FOC concept (3-phase stage, e.g. DRV8316) ------------------ */
#define FOC_V_BUS_V            24.0f
#define FOC_POLE_PAIRS         4
#define FOC_R_OHM              0.35f
#define FOC_LD_H               0.35e-3f
#define FOC_LQ_H               0.35e-3f
#define FOC_PSI_F_WB           0.012f
#define FOC_I_MAX_A            6.0f    /* peak phase current limit        */
#define FOC_CURRENT_WC_RAD_S   6283.0f /* 2*pi*1000 Hz current-loop bw    */
#define FOC_SPEED_KP           0.12f   /* A iq per (rad/s)                */
#define FOC_SPEED_KI           0.70f

/* ---- Safety ------------------------------------------------------------ */
#define STALL_RPM_THRESHOLD    50.0f   /* |rpm| below this + high I ...   */
#define STALL_CURRENT_A        3.5f    /* ... for STALL_TIME_MS = fault   */
#define STALL_TIME_MS          500
#define OVERTEMP_DERATE_C      80.0f   /* start derating I_max            */
#define OVERTEMP_TRIP_C        100.0f  /* hard fault                      */
#define WATCHDOG_TIMEOUT_MS    100     /* IWDG; fed only from healthy loop*/

#endif /* CONFIG_H */
