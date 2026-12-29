# Safety & Hardware Bring-Up Plan

> Status: **not yet run on hardware.** This is the procedure to follow
> when the parts arrive. A 12–24 V motor drive can still burn wiring,
> destroy MOSFETs and throw a loose coupling across the room.

## Safety rules (non-negotiable)
1. **Current-limited bench supply first**, limit set low (0.5 A) and
   raised in steps. Fuse in series with the motor supply, always.
2. **Motor clamped** to the bench, shaft clear, no loose coupling/
   propeller/load disc until control is proven at low speed.
3. **E-stop / supply switch within reach** before enabling PWM.
   Firmware starts disabled and needs an explicit `EN` command.
4. **Never hot-plug** motor or encoder while powered. Common ground
   between MCU, driver and supply; check polarity twice.
5. Hardware overcurrent (shunt + comparator → TIM1 BKIN) must be
   tested **before** trusting software limits. Software is layer 1
   of 3, never the only protection (see `current_limit.h`).
6. Watch MOSFET/driver temperature by touch/IR at every step;
   stop if >60 °C during bring-up.
7. LiPo batteries only after bench-supply validation, with fuse and
   low-voltage cutoff. No mains anywhere in this project.

## Bring-up sequence (each step must pass before the next)
| Step | Test | Pass criterion |
|------|------|----------------|
| B-01 | MCU alone, USB power, UART telemetry | 100 Hz CSV, fault = 0, drive disabled |
| B-02 | Encoder by hand, motor unpowered | rpm sign/magnitude correct, 2048 counts/rev |
| B-03 | Current-sense offset calibration | offset ≈ mid-rail, noise < ±0.05 A |
| B-04 | Driver powered, PWM at 5 % duty open loop, supply limit 0.5 A | motor creeps, current reading sane vs multimeter |
| B-05 | Hardware trip: force comparator threshold | PWM killed by BKIN, fault latched, no restart without `CLR` |
| B-06 | Current loop only: i_ref steps 0.5/1/2 A, shaft loaded | tracking <5 % error, no oscillation on scope |
| B-07 | Speed loop, **manual gains**, 500 rpm, ramp on | stable, overshoot <10 %, current ≤ limit |
| B-08 | Speed steps 500→1500 rpm, load step by hand brake | metrics logged vs simulation table in README |
| B-09 | Stall test (brief, supply limited) | stall fault trips ≤500 ms, driver survives |
| B-10 | Auto-tuned gains, repeat B-08 | compare; keep the better *on hardware*, not in sim |
| B-11 | 30 min thermal run at rated load | temps stable, I²t model validated |
| B-12 | FOC stage: alignment, id/iq loops at low bus voltage (6 V) | id ≈ 0, smooth rotation, then raise voltage |

## Known hardware risks / design notes
- **Back-EMF / regeneration:** fast deceleration pumps energy into the
  bus; add bulk capacitance (≥1000 µF low-ESR) and consider a brake
  resistor/chopper if bus voltage rises >15 % in B-08.
- **Ground bounce:** star ground, motor current loop kept off the
  MCU ground path; ADC sampling at PWM centre (quiet point).
- **Dead time:** TIM1 hardware dead-time ≥500 ns for discrete MOSFETs;
  integrated drivers (DRV8871/DRV8316) manage shoot-through internally.
- **Encoder noise:** twisted pair, 3.3 V logic, RC filter on A/B if
  counts jump at high PWM duty.
- **Bootstrap refresh:** duty clamped to 98 % in firmware.
