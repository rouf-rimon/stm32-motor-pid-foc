#!/usr/bin/env python3
"""
BLDC / PMSM field-oriented control (FOC) concept simulation.

Implements the full transform chain used in firmware/src/foc.c:
  Clarke (abc -> alpha/beta, amplitude-invariant)
  Park   (alpha/beta -> d/q, rotor-flux aligned)
  inverse Park, inverse Clarke, and space-vector PWM duty calculation
  (min-max injection form).

Plant: surface PMSM in the rotor d/q frame
  vd = R id + Ld did/dt - we Lq iq
  vq = R iq + Lq diq/dt + we Ld id + we psi_f
  Te = 1.5 * p * (psi_f iq + (Ld - Lq) id iq)     (Ld = Lq -> Te ~ iq)
  J domega/dt = Te - B omega - T_load,   we = p * omega

Control: id_ref = 0 (maximum torque per ampere for a surface PMSM),
dual PI current loops @ 10 kHz with cross-coupling + back-EMF
feedforward decoupling, outer speed PI @ 1 kHz producing iq_ref
(clamped = torque/current limit).

Simulation only -- parameters are typical of a small 24 V BLDC servo
motor, not measured from hardware.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from motor_sim import PID, PIDGains, RPM, RAD_S

SQRT3 = math.sqrt(3.0)


# ---------------------------------------------------------------- transforms
def clarke(ia: float, ib: float, ic: float) -> tuple[float, float]:
    """Amplitude-invariant Clarke: abc -> alpha/beta."""
    alpha = (2.0 / 3.0) * (ia - 0.5 * ib - 0.5 * ic)
    beta = (2.0 / 3.0) * (SQRT3 / 2.0) * (ib - ic)
    return alpha, beta


def park(alpha: float, beta: float, theta_e: float) -> tuple[float, float]:
    """Park: alpha/beta -> d/q (theta_e = electrical rotor angle)."""
    c, s = math.cos(theta_e), math.sin(theta_e)
    return alpha * c + beta * s, -alpha * s + beta * c


def inverse_park(vd: float, vq: float, theta_e: float) -> tuple[float, float]:
    c, s = math.cos(theta_e), math.sin(theta_e)
    return vd * c - vq * s, vd * s + vq * c


def inverse_clarke(alpha: float, beta: float) -> tuple[float, float, float]:
    ia = alpha
    ib = -0.5 * alpha + (SQRT3 / 2.0) * beta
    ic = -0.5 * alpha - (SQRT3 / 2.0) * beta
    return ia, ib, ic


def svpwm_duties(valpha: float, vbeta: float, v_bus: float) -> tuple[float, float, float]:
    """Space-vector PWM via min-max (third-harmonic) injection.
    Returns phase duties in [0, 1]. Linear range |v| <= Vbus/sqrt(3)."""
    va, vb, vc = inverse_clarke(valpha, vbeta)
    v_offset = -0.5 * (max(va, vb, vc) + min(va, vb, vc))
    duties = tuple(min(1.0, max(0.0, 0.5 + (v + v_offset) / v_bus))
                   for v in (va, vb, vc))
    return duties  # type: ignore[return-value]


# --------------------------------------------------------------------- plant
@dataclass(frozen=True)
class PMSMParams:
    R: float = 0.35           # phase resistance [ohm]
    Ld: float = 0.35e-3       # d-axis inductance [H]
    Lq: float = 0.35e-3       # q-axis inductance [H] (surface magnets)
    psi_f: float = 0.012      # magnet flux linkage [Wb]
    pole_pairs: int = 4
    J: float = 6.0e-4         # rotor + load inertia [kg m^2]
    B: float = 2.0e-4         # viscous friction [N m / (rad/s)]
    V_bus: float = 24.0
    I_max: float = 6.0        # peak phase current limit [A]

    @property
    def Kt(self) -> float:
        """Torque per ampere of iq (peak): 1.5 * p * psi_f."""
        return 1.5 * self.pole_pairs * self.psi_f


def simulate_foc(params: PMSMParams = PMSMParams(), duration: float = 1.6,
                 ref_rpm: float = 2000.0, load_torque: float = 0.15,
                 load_step: float = 0.15, load_step_time: float = 1.0,
                 decoupling: bool = True,
                 speed_gains: PIDGains = PIDGains(kp=0.12, ki=0.7),
                 angle_offset_deg: float = 0.0) -> dict:
    """Closed-loop FOC speed control. Current loops + plant at 10 kHz,
    speed loop at 1 kHz."""
    dt = 1e-4
    n = int(duration / dt)
    ref = ref_rpm * RAD_S
    # Current PI, pole cancellation at wc = 2*pi*1000 Hz: Kp = L*wc, Ki = R*wc
    wc = 2 * math.pi * 1000.0
    id_pi = PID(PIDGains(params.Ld * wc, params.R * wc), dt,
                -params.V_bus, params.V_bus)
    iq_pi = PID(PIDGains(params.Lq * wc, params.R * wc), dt,
                -params.V_bus, params.V_bus)
    speed_pi = PID(speed_gains, dt * 10, -params.I_max, params.I_max)
    theta_offset = math.radians(angle_offset_deg)  # encoder misalignment

    id_ = iq = omega = theta_e = 0.0
    iq_ref = 0.0
    log = {k: [] for k in ("t", "rpm", "id", "iq", "iq_ref", "torque",
                           "duty_a", "duty_b", "duty_c")}

    for k in range(n):
        t = k * dt
        load = load_torque + (load_step if t >= load_step_time else 0.0)
        if k % 10 == 0:
            iq_ref = speed_pi.step(ref, omega)

        we = params.pole_pairs * omega
        # Controller-frame currents (encoder angle offset rotates the frame
        # the controller believes in relative to the true rotor frame).
        co, so = math.cos(theta_offset), math.sin(theta_offset)
        id_meas = id_ * co + iq * so
        iq_meas = -id_ * so + iq * co
        # Feedforward decoupling: cancel cross-coupling + back-EMF so each
        # PI sees a simple R-L plant.
        ff_d = -we * params.Lq * iq_meas if decoupling else 0.0
        ff_q = we * (params.Ld * id_meas + params.psi_f) if decoupling else 0.0
        vd_cmd = id_pi.step(0.0, id_meas, feedforward=ff_d)
        vq_cmd = iq_pi.step(iq_ref, iq_meas, feedforward=ff_q)
        # Voltage-vector limit (SVPWM linear range)
        v_mag = math.hypot(vd_cmd, vq_cmd)
        v_max = params.V_bus / SQRT3
        if v_mag > v_max:
            vd_cmd, vq_cmd = vd_cmd * v_max / v_mag, vq_cmd * v_max / v_mag
        # Rotate commanded voltage into the true rotor frame for the plant.
        vd = vd_cmd * co - vq_cmd * so
        vq = vd_cmd * so + vq_cmd * co

        # Duties through the real transform chain (what firmware outputs)
        valpha, vbeta = inverse_park(vd_cmd, vq_cmd, theta_e + theta_offset)
        da, db, dc = svpwm_duties(valpha, vbeta, params.V_bus)

        # Plant
        did = (vd - params.R * id_ + we * params.Lq * iq) / params.Ld
        diq = (vq - params.R * iq - we * params.Ld * id_
               - we * params.psi_f) / params.Lq
        torque = 1.5 * params.pole_pairs * (
            params.psi_f * iq + (params.Ld - params.Lq) * id_ * iq)
        domega = (torque - params.B * omega - load) / params.J
        id_ += did * dt
        iq += diq * dt
        omega += domega * dt
        theta_e = (theta_e + we * dt) % (2 * math.pi)

        if k % 10 == 0:
            log["t"].append(t); log["rpm"].append(omega * RPM)
            log["id"].append(id_); log["iq"].append(iq)
            log["iq_ref"].append(iq_ref); log["torque"].append(torque)
            log["duty_a"].append(da); log["duty_b"].append(db)
            log["duty_c"].append(dc)

    return {k: np.asarray(v) for k, v in log.items()}


def foc_metrics(res: dict, ref_rpm: float = 2000.0,
                load_step_time: float = 1.0) -> dict:
    t, rpm = res["t"], res["rpm"]
    pre, post = t < load_step_time, t >= load_step_time
    steady = (t > load_step_time - 0.2) & pre
    out = np.where(pre & (np.abs(rpm - ref_rpm) > 0.02 * ref_rpm))[0]
    return {
        "peak_rpm": float(rpm[pre].max()),
        "overshoot_pct": float(max(0.0, (rpm[pre].max() - ref_rpm) / ref_rpm * 100)),
        "settling_time_s": float(t[out[-1]]) if len(out) else 0.0,
        "steady_rpm": float(rpm[steady].mean()),
        "id_steady_a": float(res["id"][steady].mean()),
        "id_max_abs_a": float(np.abs(res["id"]).max()),
        "id_rms_a": float(np.sqrt(np.mean(res["id"] ** 2))),
        "iq_steady_a": float(res["iq"][steady].mean()),
        "iq_max_a": float(res["iq"].max()),
        "torque_steady_nm": float(res["torque"][steady].mean()),
        "load_dip_rpm": float(ref_rpm - rpm[post].min()),
        "final_rpm": float(rpm[-50:].mean()),
    }


def main() -> None:
    p = PMSMParams()
    print(f"PMSM/BLDC: {p.V_bus:.0f} V bus, p={p.pole_pairs} pole pairs, "
          f"R={p.R} ohm, Ld=Lq={p.Ld*1e3:.2f} mH, psi_f={p.psi_f} Wb, "
          f"Kt={p.Kt:.3f} N m/A(peak iq), I_max={p.I_max:.0f} A")
    print("Scenario: 0 -> 2000 rpm, id_ref = 0, +0.15 N m load step at t=1.0 s\n")
    for label, kw in (("FOC with decoupling FF", dict(decoupling=True)),
                      ("FOC without decoupling", dict(decoupling=False)),
                      ("FOC, 15 deg elec. offset",
                       dict(decoupling=True, angle_offset_deg=15.0))):
        m = foc_metrics(simulate_foc(**kw))
        print(f"{label:<26} overshoot {m['overshoot_pct']:.1f}% | "
              f"settle {m['settling_time_s']:.2f}s | steady {m['steady_rpm']:.0f} rpm | "
              f"id {m['id_steady_a']:+.3f} A (max |id| {m['id_max_abs_a']:.3f} A) | "
              f"iq {m['iq_steady_a']:.2f} A (peak {m['iq_max_a']:.2f} A) | "
              f"T {m['torque_steady_nm']:.3f} N m | dip {m['load_dip_rpm']:.0f} rpm | "
              f"final {m['final_rpm']:.0f} rpm")
    # Transform sanity, printed for the report
    a, b = clarke(1.0, -0.5, -0.5)
    d, q = park(a, b, 0.0)
    print(f"\nTransform check: ia=1, ib=ic=-0.5 -> alpha={a:.3f}, beta={b:.3f}; "
          f"Park(theta=0) -> id={d:.3f}, iq={q:.3f}")
    print(f"SVPWM duties for v_alpha=6 V, v_beta=0, Vbus=24 V: "
          f"{tuple(round(x, 3) for x in svpwm_duties(6.0, 0.0, 24.0))}")


if __name__ == "__main__":
    main()
