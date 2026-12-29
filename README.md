# STM32 Motor Control — Cascaded PID + FOC Concept

Industrial-style motor drive design: cascaded speed-PID / current-PI
control of a DC motor on STM32 (HAL), with a field-oriented control
(FOC) extension for BLDC/PMSM — Clarke/Park transforms, dual current
loops, SVPWM — plus a Python simulation that mirrors the firmware
algorithm-for-algorithm.

> **Status: simulation + hardware-ready design phase.**
> Firmware modules, simulation, auto-tuning study and tests are complete.
> The pure-C control modules compile clean on host (`gcc -Wall -Wextra`);
> `main.c` is written against STM32 HAL but **not yet compiled/flashed
> on hardware**. Every number below is **simulated** and labelled as
> such — no hardware performance is claimed. Bring-up plan:
> [docs/safety-and-bringup.md](docs/safety-and-bringup.md).

![DC step response](data/dc_step_response.png)
![FOC response](data/foc_response.png)

## Simulated results

### DC motor — 0 → 1500 rpm step, +0.07 N·m load step at t = 2.5 s
12 V motor (R = 1.2 Ω, L = 0.8 mH, Kt = Ke = 0.045, J = 3.5·10⁻⁴ kg·m²,
no-load 2546 rpm, stall 10 A), software current limit 4 A,
2048 CPR quadrature encoder with quantisation modelled.

| Controller | Kp | Ki | Kd | Overshoot | Rise | Settle (2 %) | SSE | Load dip | Recovery | ITAE |
|---|---|---|---|---|---|---|---|---|---|---|
| Manual (by eye) | 0.060 | 0.250 | 0.0002 | 3.6 % | 0.42 s | 1.02 s | −0.1 rpm | 153 rpm | 0.60 s | 80 |
| Pole placement (ωn=8, ζ=1.1) | 0.134 | 0.498 | 0 | 0.0 % | 0.39 s | 0.62 s | 0.0 rpm | 84 rpm | 0.41 s | 63 |
| Grid-search auto-tune | 0.120 | 0.800 | 0.0003 | 1.2 % | 0.39 s | **0.52 s** | 0.0 rpm | **82 rpm** | **0.29 s** | **58** |

Peak current 4.01 A in all cases — the drive accelerates on the
current limit, which is exactly why anti-windup matters.
Encoder quantisation: 1 count/ms = 29.3 rpm resolution; after the
speed low-pass the measurement noise is σ ≈ 2.9 rpm, which sets a
practical ceiling on usable derivative gain.

**Robustness of auto-tuned gains (simulated):** R +40 % (hot windings)
→ overshoot 1.3 %, settle 0.52 s; inertia ×2 → 3.3 %, 1.30 s;
Kt/Ke −15 % → 1.4 %, 0.64 s. No instability, SSE ≤ 0.5 rpm.

### BLDC/PMSM FOC — 0 → 2000 rpm, id_ref = 0, +0.15 N·m at t = 1.0 s
24 V bus, 4 pole pairs, R = 0.35 Ω, Ld = Lq = 0.35 mH, ψf = 0.012 Wb
(Kt = 0.072 N·m/A), iq limit 6 A.

| Case | Overshoot | Settle | id steady | iq steady | Load dip |
|---|---|---|---|---|---|
| FOC with decoupling feedforward | 0.9 % | 0.55 s | 0.000 A | 2.62 A | 110 rpm |
| FOC without decoupling | 0.9 % | 0.55 s | −0.000 A | 2.62 A | 110 rpm |
| FOC, 15° electrical encoder offset | 0.9 % | 0.58 s | **−0.70 A** | 2.61 A | 112 rpm |

Honest findings: at this speed/inductance the decoupling feedforward
barely matters (max |id| 0.000 A vs 0.002 A — the 1 kHz-bandwidth
current PI rejects the coupling); its value grows with speed and
inductance. Encoder misalignment, however, immediately wastes current
as parasitic id (−0.70 A producing heat, not torque) — alignment
procedure is critical in the hardware phase.

## Architecture
```mermaid
flowchart LR
  REF[Speed ref<br/>+ ramp 3000 rpm/s] --> SPID[Speed PID<br/>1 kHz]
  SPID -- i_ref, clamped ±4 A --> CL[Current limit<br/>clamp · I²t · stall · thermal]
  CL --> CPI[Current PI<br/>10 kHz + back-EMF FF]
  CPI -- voltage --> PWM[TIM1 PWM 20 kHz<br/>H-bridge / 3-phase stage]
  PWM --> M[DC motor / BLDC]
  M --> ENC[Encoder 2048 CPR<br/>TIM2 x4 quadrature]
  ENC -- omega_meas --> SPID
  M --> CS[Current sense<br/>shunt + INA240]
  CS -- i_meas --> CPI
  CS -- comparator --> BKIN[TIM1 BKIN<br/>hardware trip]
  BKIN --> PWM
```
FOC path replaces the single current PI with Clarke → Park →
id/iq PI (+ decoupling) → inverse Park → SVPWM; see
`firmware/src/foc.c` and `simulation/foc_sim.py`.

## Repository layout
```
firmware/include/  config.h (all parameters/limits), pid.h, encoder.h,
                   current_limit.h, foc.h
firmware/src/      main.c (HAL: ISR architecture, UART, faults),
                   pid.c, encoder.c, current_limit.c, foc.c (pure C)
simulation/        motor_sim.py (DC cascade + tuning), foc_sim.py
                   (transforms + dq plant), make_plots.py
tests/             20 unit tests (PID, transforms, SVPWM, sim metrics)
docs/              safety-and-bringup.md (B-01..B-12 test sequence)
data/              simulated plots + results_summary.csv
```

## Run the simulation (no hardware)
```bash
cd simulation
python3 motor_sim.py     # manual vs pole-placement vs auto-tune + robustness
python3 foc_sim.py       # FOC, decoupling + encoder-offset study
python3 make_plots.py    # regenerate ../data plots + CSV (~40 s, grid search)
cd .. && python3 -m unittest discover -s tests -v   # 20 tests
```
Requires Python 3.10+ and numpy (matplotlib only for plots).

## Firmware (hardware phase)
1. CubeMX project for STM32G474/F446 Nucleo: TIM1 centre-aligned PWM
   20 kHz + dead-time + BKIN, TIM2 encoder mode, ADC injected trigger
   from TIM1, UART2, IWDG. Example pins (verify in CubeMX/datasheet):
   TIM1_CH1/CH2 = PA8/PA9, TIM2_CH1/CH2 = PA0/PA1, ADC current = PA3.
2. Copy `firmware/include` + `firmware/src` into the project; fill the
   marked CubeMX init sections in `main.c`.
3. Follow [docs/safety-and-bringup.md](docs/safety-and-bringup.md)
   B-01 → B-12. Start with **manual gains** and a current-limited
   supply; the auto-tuned gains are a simulation result, not a promise.

## Wiring (DC phase)
| Signal | From → To | Notes |
|---|---|---|
| PWM IN1/IN2 | TIM1_CH1/CH2 → DRV8871/BTS7960 | duty clamped 98 % (bootstrap) |
| Motor | H-bridge OUT → motor terminals | fuse in supply lead |
| Current sense | shunt + INA240 → ADC | sample at PWM centre |
| Overcurrent | comparator → TIM1_BKIN | hardware trip < 1 µs |
| Encoder A/B | motor encoder → TIM2_CH1/CH2 | 3.3 V, twisted pair |
| UART | PA2/PA3 (USART2) → USB | `EN`, `DIS`, `RPM <v>`, `CLR` |
| Supply | 12 V bench PSU → driver + bulk cap | common/star ground |

## BOM (approx.)
| Item | Qty | € |
|---|---|---|
| STM32G474 Nucleo | 1 | 25 |
| 12 V DC gearmotor with encoder (512 PPR) | 1 | 25 |
| H-bridge module (DRV8871 / BTS7960) | 1 | 12 |
| INA240 current-sense + shunt, comparator | 1 | 7 |
| 12 V 5 A bench supply / PSU, fuse, bulk caps | — | 18 |
| Cables, terminals, mounting, coupling | — | 10 |
| **DC phase total** | | **~97** |
| BLDC motor + DRV8316 3-phase stage (FOC phase) | 1 | ~70 |

## Limitations (honest)
- All results are simulation with datasheet-typical parameters, not
  measurements; friction is viscous-only (no cogging/stiction/backlash).
- `main.c` needs CubeMX init code and has not been compiled against
  HAL or run on a board; pure-C modules are host-compiled + tested.
- FOC assumes perfect rotor angle (except the offset study), no
  sensorless observer, no field weakening, no dead-time distortion.
- Speed estimation is M-method only; low-speed (<200 rpm) needs the
  T method / M/T hybrid.
- Auto-tune optimises the model it was tuned on — robustness checks
  mitigate, hardware re-tuning decides.

## Roadmap
Hardware bring-up B-01..B-12 → measured step response vs simulation →
system ID (measure R, L, J, Kt) → re-tune → BLDC + DRV8316 FOC with
alignment → sensorless observer (SMO/PLL) → position loop →
CAN/Modbus interface for PLC integration.
