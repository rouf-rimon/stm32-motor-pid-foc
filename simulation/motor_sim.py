#!/usr/bin/env python3
"""
DC motor cascade-control simulation (speed PID -> current limit -> current PI).

Model (SI units throughout)
---------------------------
Electrical : L di/dt   = V - R i - Ke * omega
Mechanical : J domega/dt = Kt i - B omega - T_load
Encoder    : quadrature counts, floor(theta / 2pi * CPR); speed estimated
             from count difference over the 1 ms speed-loop period (M method)
             plus a first-order filter -- this is where quantisation noise
             enters, exactly as on the STM32 firmware.

Control structure (mirrors firmware/):
  speed PID @ 1 kHz   output = current reference, clamped to +/- I_MAX
  current PI @ 10 kHz output = armature voltage, clamped to +/- V_BUS,
                      back-EMF feedforward, conditional-integration anti-windup

This is a *simulation*. Parameters are datasheet-typical values for a small
12 V brushed DC motor + load disc, not measurements of a specific motor.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

RPM = 60.0 / (2.0 * math.pi)          # rad/s -> rpm
RAD_S = 2.0 * math.pi / 60.0          # rpm -> rad/s


@dataclass(frozen=True)
class DCMotorParams:
    R: float = 1.2            # armature resistance [ohm]
    L: float = 0.8e-3         # armature inductance [H]
    Kt: float = 0.045         # torque constant [N m / A]
    Ke: float = 0.045         # back-EMF constant [V / (rad/s)] (= Kt in SI)
    J: float = 3.5e-4         # rotor + load inertia [kg m^2]
    B: float = 1.5e-4         # viscous friction [N m / (rad/s)]
    V_bus: float = 12.0       # supply [V]
    I_max: float = 4.0        # software current limit [A]
    encoder_cpr: int = 2048   # counts/rev after x4 quadrature (512 PPR disc)

    @property
    def tau_e(self) -> float:
        return self.L / self.R

    @property
    def no_load_rpm(self) -> float:
        return self.V_bus / self.Ke * RPM

    @property
    def stall_current(self) -> float:
        return self.V_bus / self.R


@dataclass(frozen=True)
class PIDGains:
    kp: float
    ki: float
    kd: float = 0.0


# Hand-tuned starting point (conservative, tuned by eye on the step response)
MANUAL_GAINS = PIDGains(kp=0.06, ki=0.25, kd=0.0002)
# Current-loop PI from pole cancellation: Kp = L*wc, Ki = R*wc, wc = 2*pi*800 Hz
CURRENT_GAINS = PIDGains(kp=4.02, ki=6032.0)


class PID:
    """PID with derivative-on-measurement, filtered derivative,
    output clamping and conditional-integration anti-windup.
    Same algorithm as firmware/src/pid.c."""

    def __init__(self, gains: PIDGains, dt: float, out_min: float,
                 out_max: float, d_filter_alpha: float = 0.2):
        self.g, self.dt = gains, dt
        self.out_min, self.out_max = out_min, out_max
        self.alpha = d_filter_alpha
        self.integral = 0.0
        self.prev_meas: float | None = None
        self.d_filt = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_meas = None
        self.d_filt = 0.0

    def step(self, setpoint: float, measurement: float,
             feedforward: float = 0.0) -> float:
        err = setpoint - measurement
        if self.prev_meas is None:
            d_raw = 0.0
        else:
            d_raw = (measurement - self.prev_meas) / self.dt
        self.prev_meas = measurement
        self.d_filt += self.alpha * (d_raw - self.d_filt)

        trial_integral = self.integral + err * self.dt
        u = (self.g.kp * err + self.g.ki * trial_integral
             - self.g.kd * self.d_filt + feedforward)
        u_clamped = min(self.out_max, max(self.out_min, u))
        # Conditional integration: only accept the integral update if it
        # does not push further into saturation.
        if u == u_clamped or (u > self.out_max and err < 0) \
                or (u < self.out_min and err > 0):
            self.integral = trial_integral
        return u_clamped


@dataclass(frozen=True)
class Scenario:
    duration: float = 4.0          # s
    ref_rpm: float = 1500.0
    load_torque: float = 0.05      # N m, constant part
    load_step: float = 0.07        # extra N m applied at load_step_time
    load_step_time: float = 2.5    # s
    encoder_quantisation: bool = True
    speed_filter_alpha: float = 0.3


def simulate_dc(gains: PIDGains = MANUAL_GAINS,
                params: DCMotorParams = DCMotorParams(),
                scenario: Scenario = Scenario(),
                current_gains: PIDGains = CURRENT_GAINS) -> dict:
    """Run the cascade simulation. Plant + current loop at 10 kHz,
    speed loop + encoder estimation at 1 kHz."""
    dt = 1e-4                       # 10 kHz plant / current loop
    speed_decimation = 10           # -> 1 kHz speed loop
    n = int(scenario.duration / dt)
    ref = scenario.ref_rpm * RAD_S

    speed_pid = PID(gains, dt * speed_decimation, -params.I_max, params.I_max)
    current_pi = PID(current_gains, dt, -params.V_bus, params.V_bus)

    omega = current = theta = 0.0
    i_ref = 0.0
    prev_count = 0
    omega_meas = 0.0
    log = {k: [] for k in
           ("t", "rpm", "rpm_meas", "current", "i_ref", "voltage", "load")}

    for k in range(n):
        t = k * dt
        load = scenario.load_torque + (
            scenario.load_step if t >= scenario.load_step_time else 0.0)

        if k % speed_decimation == 0:
            if scenario.encoder_quantisation:
                count = math.floor(theta / (2 * math.pi) * params.encoder_cpr)
                if k > 0:
                    raw = ((count - prev_count) / params.encoder_cpr
                           * 2 * math.pi / (dt * speed_decimation))
                    a = scenario.speed_filter_alpha
                    omega_meas = (1 - a) * omega_meas + a * raw
                prev_count = count
            else:
                omega_meas = omega
            i_ref = speed_pid.step(ref, omega_meas)

        voltage = current_pi.step(i_ref, current,
                                  feedforward=params.Ke * omega_meas)
        # Plant (forward Euler at 10 kHz; tau_e = 0.67 ms, well resolved)
        di = (voltage - params.R * current - params.Ke * omega) / params.L
        domega = (params.Kt * current - params.B * omega - load) / params.J
        current += di * dt
        omega += domega * dt
        theta += omega * dt

        if k % speed_decimation == 0:
            log["t"].append(t)
            log["rpm"].append(omega * RPM)
            log["rpm_meas"].append(omega_meas * RPM)
            log["current"].append(current)
            log["i_ref"].append(i_ref)
            log["voltage"].append(voltage)
            log["load"].append(load)

    return {k: np.asarray(v) for k, v in log.items()}


def step_metrics(res: dict, scenario: Scenario = Scenario()) -> dict:
    """Step-response + disturbance metrics from a simulate_dc() result."""
    t, rpm = res["t"], res["rpm"]
    ref = scenario.ref_rpm
    pre = t < scenario.load_step_time
    post = t >= scenario.load_step_time

    peak = rpm[pre].max()
    overshoot_pct = max(0.0, (peak - ref) / ref * 100.0)
    # 10-90 % rise time (first crossings)
    def first_cross(level: float) -> float:
        idx = np.where(pre & (rpm >= level))[0]
        return float(t[idx[0]]) if len(idx) else float("nan")
    rise = first_cross(0.9 * ref) - first_cross(0.1 * ref)
    # 2 % settling time before the disturbance
    out = np.where(pre & (np.abs(rpm - ref) > 0.02 * ref))[0]
    settling = float(t[out[-1]]) if len(out) else 0.0
    steady = (t > scenario.load_step_time - 0.3) & pre
    sse = float(ref - rpm[steady].mean())
    meas_noise_std = float(res["rpm_meas"][steady].std())
    # Disturbance: dip and 2 % recovery after the load step
    dip = float(ref - rpm[post].min())
    out_post = np.where(post & (np.abs(rpm - ref) > 0.02 * ref))[0]
    recovery = float(t[out_post[-1]] - scenario.load_step_time) \
        if len(out_post) else 0.0
    itae = float(np.sum(t[pre] * np.abs(ref - rpm[pre])) * (t[1] - t[0]))
    return {
        "peak_rpm": float(peak),
        "overshoot_pct": float(overshoot_pct),
        "rise_time_s": float(rise),
        "settling_time_s": settling,
        "steady_state_error_rpm": sse,
        "meas_noise_std_rpm": meas_noise_std,
        "load_dip_rpm": dip,
        "load_recovery_s": recovery,
        "max_current_a": float(np.abs(res["current"]).max()),
        "itae": itae,
    }


def pole_placement_gains(params: DCMotorParams = DCMotorParams(),
                         omega_n: float = 8.0, zeta: float = 1.1) -> PIDGains:
    """Analytic speed-PI design. With a fast current loop the plant from
    i_ref to omega is Kt/(J s + B); matching J s^2 + (B + Kt Kp) s + Kt Ki
    to s^2 + 2 zeta wn s + wn^2 gives the gains below."""
    kp = (2 * zeta * omega_n * params.J - params.B) / params.Kt
    ki = params.J * omega_n ** 2 / params.Kt
    return PIDGains(kp=kp, ki=ki, kd=0.0)


def grid_search_autotune(params: DCMotorParams = DCMotorParams(),
                         scenario: Scenario = Scenario(),
                         kp_grid=None, ki_grid=None,
                         kd_grid=(0.0, 0.0003, 0.0006)) -> tuple[PIDGains, dict]:
    """Model-based auto-tune: grid search on the identified model minimising
    ITAE + penalties for overshoot > 5 %, load dip and measurement-noise
    amplification. Gain ranges are capped for robustness margin (encoder
    noise and inertia uncertainty punish very aggressive gains on hardware
    even when the nominal simulation rewards them)."""
    if kp_grid is None:
        kp_grid = np.arange(0.03, 0.125, 0.01)
    if ki_grid is None:
        ki_grid = np.arange(0.10, 0.85, 0.05)
    best, best_cost, best_metrics = None, math.inf, None
    for kp in kp_grid:
        for ki in ki_grid:
            for kd in kd_grid:
                g = PIDGains(float(kp), float(ki), float(kd))
                m = step_metrics(simulate_dc(g, params, scenario), scenario)
                cost = (m["itae"]
                        + 40.0 * max(0.0, m["overshoot_pct"] - 5.0)
                        + 0.5 * m["load_dip_rpm"]
                        + 2.0 * m["meas_noise_std_rpm"])
                if cost < best_cost:
                    best, best_cost, best_metrics = g, cost, m
    return best, best_metrics


def robustness_check(gains: PIDGains,
                     base: DCMotorParams = DCMotorParams()) -> dict:
    """Same gains, perturbed plant: hot windings (R +40 %), doubled load
    inertia, weaker magnet (Kt/Ke -15 %)."""
    cases = {
        "nominal": base,
        "R +40% (hot)": replace(base, R=base.R * 1.4),
        "J x2 (heavier load)": replace(base, J=base.J * 2),
        "Kt/Ke -15%": replace(base, Kt=base.Kt * 0.85, Ke=base.Ke * 0.85),
    }
    return {name: step_metrics(simulate_dc(gains, p)) for name, p in cases.items()}


def _fmt(name: str, g: PIDGains, m: dict) -> str:
    return (f"{name:<22} Kp={g.kp:.3f} Ki={g.ki:.3f} Kd={g.kd:.4f} | "
            f"overshoot {m['overshoot_pct']:4.1f}% | rise {m['rise_time_s']:.2f}s | "
            f"settle(2%) {m['settling_time_s']:.2f}s | SSE {m['steady_state_error_rpm']:+.1f}rpm | "
            f"dip {m['load_dip_rpm']:.0f}rpm rec {m['load_recovery_s']:.2f}s | "
            f"Imax {m['max_current_a']:.2f}A | ITAE {m['itae']:.0f}")


def main() -> None:
    p = DCMotorParams()
    print(f"DC motor: {p.V_bus:.0f} V, R={p.R} ohm, L={p.L*1e3:.1f} mH "
          f"(tau_e={p.tau_e*1e3:.2f} ms), Kt=Ke={p.Kt}, J={p.J:.1e}")
    print(f"No-load {p.no_load_rpm:.0f} rpm, stall {p.stall_current:.0f} A "
          f"(software limit {p.I_max:.0f} A), encoder {p.encoder_cpr} CPR")
    print("Scenario: 0 -> 1500 rpm step, +0.07 N m load step at t=2.5 s\n")

    manual_m = step_metrics(simulate_dc(MANUAL_GAINS))
    print(_fmt("Manual", MANUAL_GAINS, manual_m))

    pp = pole_placement_gains()
    print(_fmt("Pole placement", pp, step_metrics(simulate_dc(pp))))

    auto, auto_m = grid_search_autotune()
    print(_fmt("Grid-search auto-tune", auto, auto_m))

    print("\nRobustness of auto-tuned gains:")
    for name, m in robustness_check(auto).items():
        print(f"  {name:<22} overshoot {m['overshoot_pct']:4.1f}% | "
              f"settle {m['settling_time_s']:.2f}s | dip {m['load_dip_rpm']:.0f}rpm | "
              f"SSE {m['steady_state_error_rpm']:+.1f}rpm")

    # Encoder quantisation: ideal vs quantised measurement, same gains
    ideal = step_metrics(simulate_dc(
        auto, scenario=Scenario(encoder_quantisation=False)))
    print(f"\nEncoder quantisation effect (auto-tuned gains): "
          f"meas noise std {auto_m['meas_noise_std_rpm']:.1f} rpm quantised "
          f"vs {ideal['meas_noise_std_rpm']:.1f} rpm ideal; "
          f"one count/ms = {60_000 / p.encoder_cpr:.1f} rpm resolution")


if __name__ == "__main__":
    main()
