# Learning Notes — PID, Cascade Control & FOC

Personal study notes for this project. Numbers refer to the simulation
in this repo (labelled simulated — hardware phase will test them).

## 1. Why cascade control? (current loop inside speed loop)
Torque ∝ current (T = Kt·i), so the current loop is really a
**torque loop**. Structure: speed PID outputs a *current reference*,
clamped to ±4 A; the current PI turns that into voltage.
- Current limit = torque limit = acceleration limit, enforced
  structurally, not by hoping the PID behaves.
- Inner loop fast (10 kHz, ~800 Hz bandwidth), outer slow (1 kHz) —
  rule of thumb: ≥5–10× bandwidth separation so loops don't fight.
- Electrical time constant L/R = 0.67 ms vs mechanical ~100s of ms:
  the plant itself is two-time-scale, cascade matches it.
- In the sim every large step rides the 4 A limit (peak 4.01 A);
  rise time is then set by J and the limit, not by Kp.

## 2. PID details that actually matter
- **Anti-windup (conditional integration):** while saturated at the
  current limit, stop integrating in the saturating direction.
  Without it, the integrator keeps charging during acceleration and
  you get large overshoot. This was the single biggest effect.
- **Derivative on measurement**, not error: a setpoint step would
  otherwise cause a derivative "kick". Filter the derivative
  (α = 0.2) because encoder quantisation makes raw dω/dt spiky.
- **Feedforward:** back-EMF Ke·ω added to the current PI output, so
  the PI only corrects the R–L drop. Same idea in FOC decoupling.
- **Setpoint ramp** (3000 rpm/s in firmware): real drives never step
  the reference; the step test here is for metrics only.
- Tuning comparison (sim): manual Kp=0.06/Ki=0.25 → settle 1.02 s,
  dip 153 rpm. Pole placement (match J s²+(B+KtKp)s+KtKi to
  s²+2ζωn s+ωn²) → 0.62 s, 84 rpm. Grid-search auto-tune minimising
  ITAE + overshoot/dip/noise penalties → 0.52 s, 82 rpm. Lesson:
  analytic design gets 90 % of the benefit and explains itself;
  optimisation squeezes the rest but can overfit the model — hence
  gain caps + robustness checks (R +40 %, J ×2, Kt −15 % all stable).

## 3. Encoder & speed estimation
- 512 PPR disc ×4 quadrature = 2048 CPR. M method: counts per 1 ms
  window → 1 count = 29.3 rpm resolution. At 1500 rpm that's ~51
  counts/window, quantisation noise σ ≈ 2.9 rpm after low-pass.
- Below ~200 rpm the M method gets coarse (few counts/window) →
  T method (measure period between edges) or M/T hybrid.
- Filter trade-off: more filtering = less noise but phase lag in the
  speed loop = less phase margin. α = 0.3 at 1 kHz ≈ 55 Hz cutoff.
- 32-bit timer counter + signed difference = free wrap handling.

## 4. PWM & power stage
- 20 kHz centre-aligned PWM: above audibility, symmetric sampling
  point at the centre = current ripple crosses its average there →
  sample ADC at PWM centre for clean current measurement.
- Dead time prevents shoot-through; too much dead time distorts
  voltage at low duty (FOC voltage error, 6th harmonic torque ripple).
- Duty clamp 98 % keeps bootstrap gate supplies charged.
- Hardware trip (comparator → TIM1 BKIN) acts in <1 µs; an ISR
  cannot be the first line of defence. Layers: software clamp/I²t/
  stall/thermal → comparator → fuse.

## 5. FOC in one page
Goal: make a 3-phase BLDC behave like a DC motor — one current
component makes torque, the other does nothing.
- **Clarke:** ia, ib, ic → iα, iβ (fixed 2-axis frame).
- **Park:** rotate by rotor electrical angle θe → id (aligned with
  magnet flux), iq (90° ahead). Torque = 1.5·p·(ψf·iq + (Ld−Lq)·id·iq);
  surface PMSM Ld=Lq → torque ∝ iq only, so **id_ref = 0** (MTPA).
- In d/q frame the AC quantities become DC in steady state → plain
  PI controllers give zero steady-state error. That's the whole trick.
- **Decoupling feedforward:** vd_ff = −ωe·Lq·iq,
  vq_ff = ωe·(Ld·id + ψf) cancels cross-coupling/back-EMF.
  Sim finding: negligible at 2000 rpm / 0.35 mH (PI rejects it),
  important at high speed/inductance — know *when* a technique pays.
- **SVPWM:** min-max injection centres phase voltages in the bus,
  linear range Vbus/√3 ≈ 15 % more than sine PWM.
- **Angle is everything:** 15° electrical offset → id = −0.70 A of
  pure heating current in sim. Alignment procedure + encoder index
  calibration are not optional on hardware.
- Field weakening (id < 0 deliberately) extends speed above base
  speed by opposing magnet flux — roadmap, not implemented.
- Sensorless (observer/PLL on back-EMF) replaces the encoder above
  ~5–10 % rated speed; needs open-loop start-up. Roadmap.

## 6. Current loop vs speed loop — cheat sheet
| | Current (inner) | Speed (outer) |
|---|---|---|
| Rate / bandwidth | 10 kHz / ~800 Hz–1 kHz | 1 kHz / ~5–20 Hz |
| Plant | R–L, τ = 0.67 ms | inertia J, integrator-like |
| Design | pole cancellation Kp=L·ωc, Ki=R·ωc | pole placement / ITAE tuning |
| Output limit | ±Vbus | ±Imax (torque limit) |
| Failure if badly tuned | oscillation, MOSFET stress | overshoot, sluggish disturbance rejection |

## 7. Interview questions to be ready for
1. *Why cascade instead of one PID on voltage?* → torque limiting,
   disturbance rejection, bandwidth separation (§1).
2. *Your integrator winds up during saturation — fix?* → conditional
   integration / clamping / back-calculation (§2).
3. *Derivative on error vs measurement?* → setpoint kick (§2).
4. *How do you measure speed at 50 rpm with this encoder?* → T method (§3).
5. *Why sample current at PWM centre?* → ripple average, noise (§4).
6. *Explain Park transform physically.* → rotating frame, AC→DC (§5).
7. *Why id = 0? When not?* → MTPA surface PMSM; field weakening,
   IPM reluctance torque (§5).
8. *What breaks first on real hardware vs your sim?* → friction/
   cogging, dead-time distortion, angle offset, current-sense offset,
   ground noise — and the bring-up plan tests each (docs/).
9. *How did you auto-tune, and why trust it?* → ITAE grid search on
   identified model + penalties + robustness sweep; hardware decides (§2).
10. *Overcurrent at 3 a.m. with CPU hung?* → comparator + BKIN +
    watchdog + fuse, no software in the critical path (§4).

## 8. What I'd measure first on hardware
R (4-wire or V/I at locked rotor, current-limited), L (step response
/ LCR), Ke (spin, measure back-EMF vs rpm), J (accel time at known
current), encoder counts/rev, current-sense gain/offset. Then compare
measured step response against the sim table in README and update the
model — the model is a hypothesis, hardware is the exam.
