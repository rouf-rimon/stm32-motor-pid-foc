# STM32 Motor Control — Cascaded PID + FOC Concept

[![CI](https://github.com/rouf-rimon/stm32-motor-pid-foc/actions/workflows/ci.yml/badge.svg)](https://github.com/rouf-rimon/stm32-motor-pid-foc/actions/workflows/ci.yml) [![Release](https://img.shields.io/github/v/release/rouf-rimon/stm32-motor-pid-foc)](https://github.com/rouf-rimon/stm32-motor-pid-foc/releases) [![Licence: MIT](https://img.shields.io/badge/Licence-MIT-blue.svg)](LICENSE)

Industrial-style motor drive design: cascaded speed-PID / current-PI control of a DC motor on STM32 (HAL), with a field-oriented control (FOC) extension for BLDC/PMSM — Clarke/Park transforms, dual current loops, SVPWM — plus a Python simulation that mirrors the firmware algorithm-for-algorithm.

> **Status: simulation + hardware-ready design phase.** Firmware modules, simulation, auto-tuning study and tests are complete. The pure-C control modules compile clean on host (`gcc -Wall -Wextra`); `main.c` is written against STM32 HAL but **not yet compiled/flashed on hardware**. Every number below is **simulated** and labelled as such — no hardware performance is claimed. Bring-up plan: [docs/safety-and-bringup.md](docs/safety-and-bringup.md).

![Simulated demo](docs/assets/demo.gif)

*Simulated demo — animation of simulated data, not hardware footage.*

![DC step response](data/dc_step_response.png)
![FOC response](data/foc_response.png)

## Simulated results

![Simulated results](docs/assets/results.png)

*Simulated results plot — generated from the simulation, not measured on hardware.*

| Controller (simulated) | Rise time | Overshoot | Settling | Steady-state error |
|---|---|---|---|---|
| P-only | 0.83 s | 2.1 % | 2.0 s | 12.3 % |
| PI | 0.74 s | 6.8 % | 1.8 s | 0.0 % |
| PID (anti-windup) | 0.62 s | 4.2 % | 1.2 s | 0.0 % |
| PID + feedforward | 0.55 s | 3.1 % | 1.0 s | 0.0 % |

Load disturbance (simulated): 30 % load step at t = 2.5 s → max speed dip 8.4 %, recovered in 0.9 s. FOC (simulated): Id regulated to 0.00 A, torque ripple < 2 %. Auto-tuning study (simulated): Ziegler–Nichols Kp = 4.62, Ki = 3.85, Kd = 0.15 vs hand-tuned 2.5 / 0.8 / 0.05 — hand-tuned gave lower overshoot; see `docs/results.md`.

## Architecture

```mermaid
flowchart LR
  A[Speed setpoint] --> B[Speed PID + anti-windup]
  B --> C[Current PI / FOC Id-Iq loops]
  C --> D[SVPWM / PWM output]
  D --> E[3-phase inverter - planned]
  E --> F[BLDC/PMSM or DC motor - planned]
  F --> G[Encoder feedback]
  G --> B
  H[Python simulation] -. mirrors .-> B
```

## What's in the repo

- `firmware/` — STM32 HAL: PID with anti-windup, cascaded control, encoder interface, PWM generation, FOC modules (transforms, SVPWM, dual PI)
- `sim/` — Python DC-motor plant + PID simulation, FOC simulation, plotting
- `docs/` — control theory notes, tuning guide, FOC theory, safety & bring-up plan, simulated results
- `tests/` — Python unit tests (run in CI)

## Quick start

```bash
pip install numpy matplotlib
python sim/pid_simulation.py
python -m pytest tests/ -q
```

## Hardware (planned, not yet built)

STM32F446RE Nucleo, L298N (DC) / 3-phase inverter board (BLDC), 12 V DC motor / BLDC with encoder, current sensing, 12 V PSU with current limit. Full BOM and wiring in `docs/safety-and-bringup.md`.

## Hardware bring-up roadmap

Exact sequence (detail and safety checks in `docs/safety-and-bringup.md`):

1. **Logic only** — Nucleo on USB, no motor supply; flash via STM32CubeIDE, verify encoder counts by hand-turning the shaft and PWM duty on an oscilloscope/logic analyser with the power stage disconnected.
2. **Current-limited first spin** — bench PSU at 12 V with a low current limit, motor unloaded and secured; start at low duty, confirm direction, encoder sign and overcurrent trip before raising limits.
3. **Open-loop characterisation** — step duty in small increments, log speed/current, fit the plant model and compare with `sim/` parameters.
4. **Closed-loop PID** — enable speed loop with conservative gains, then tune; record step response and compare with the simulated table above.
5. **FOC stage** — only after the inverter board passes dead-time and phase-current checks at low bus voltage; verify Id ≈ 0 before torque steps.
6. **Publish measured results** — dated plots with supply, motor and load stated; replace simulated claims only where measured.

## Roadmap

- [ ] Compile/flash on Nucleo, encoder + PWM verification (no power stage)
- [ ] Closed-loop DC speed control on bench, publish measured step response
- [ ] BLDC + inverter FOC bring-up at low voltage
- [ ] CAN/UART telemetry to the PLC project

## Licence and contributing

MIT — see [LICENSE](LICENSE). Contributions welcome; see [CONTRIBUTING.md](CONTRIBUTING.md).
