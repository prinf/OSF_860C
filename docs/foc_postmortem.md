# Real FOC — post-mortem (2026-07-08)

**Scope:** the reverted real-FOC implementation (commits `e0d00f3` + `015ffbc`, reverted by `714ec22`..`aac029d`) plus the uncommitted work preserved in JetBrains shelf `Real_FOC_V2`.
**Method:** four parallel investigations — line-by-line audit of the reverted code, chronology reconstruction from `docs/`, hall-PLL/ADC timing analysis, and external comparison against EBiCS, VESC, and Infineon AP32370.

## Executive summary

The FOC attempt never reached a road test: the bench behavior (surge-to-max on any input, jerky starts, E7 on release, ~halved top speed) never cleared the test log's own release bar. The failure was architectural, not arithmetic — the transforms, PI math, and current sampling were verified correct. The three dominant causes, in order:

1. **The rotor angle source is unusable in the ride-start regime.** A dq current loop was closed on an angle that is frozen/six-stepped below ~300 motor rpm.
2. **The torque setpoint was never the rider's request** (`iq_ref = duty >> 3`) — fixed only in the never-committed shelf work.
3. **Formula PI gains failed because the loop lacked the infrastructure that makes them valid** (decoupling, BEMF/dead-time feed-forward, good angle) — not because of a "25 rad/s plant limit," which turned out to be circular reasoning.

## What actually happened (condensed chronology)

- **2026-04-20:** first clean spin after a V/W output swap + Clarke Iβ sign-flip (phase-sequence fix). Open loop, Vq=+200, OFFSET=128, residual Id ≈ +50 counts never nulled.
- **2026-04-20/21 (hex-by-hex):** closed-loop bring-up — PI_d saturation, jerky starts, E7 on release (snap-Vq-to-zero dumped back-EMF into the DC bus), partial fixes via halved Ik cap and soft-start caps.
- **2026-04-21/23:** research pause (AP32370 → `docs/foc_research/`); state machine + PRE_POSITION + BREAK landed (`e0d00f3`); R and dead-time measured in-situ; formula gains Kp≈30000 flashed → whine/thrash/no-spin → reverted to empirical Kp=500/Ki=5 (`015ffbc`).
- **2026-04-23/24 (uncommitted, shelf `Real_FOC_V2`):** Stage A rider-intent iq_ref implemented; dead-time sweep run (≈60 SVM units ≈ 2 V); dead-time feed-forward written but left disabled; Kp sweep 500–3000 revealed **load-dependent ~5 Hz constant-rate ticks scaling linearly with Kp**; gains rolled back to 500/6 pending diagnosis.
- **2026-04-24:** honest review (`real_foc_next_steps.md`) concluded the build was "a stack of empirical band-aids papering over missing plant measurements"; all four commits reverted; working tree shelved as `Real_FOC_V2`; lead-angle path shipping again.

## Root causes, ranked

### 1. Angle source unusable at ride start (HIGH confidence)

The hall→PLL pipeline has three regimes (`motor.c`, RPM thresholds 300/500):
- **< ~300 motor rpm:** angle *frozen* between hall edges, stepping 60° per edge (six-step).
- **300–500 rpm:** extrapolation from previous-sector speed, no PLL correction.
- **> ~500 rpm (~33 erps):** full PI PLL.
- Additionally, the **first 10 hall transitions after every motor enable** are forced into the frozen hall-centered mode regardless of speed, and any 50 ms hall timeout resets to it.

A dq current loop on an angle with ±30° sawtooth error and 60° jumps sees torque gain vary as cos(err) and Id/Iq cross-coupling as sin(err) — the plant becomes violently time-varying exactly where a loaded start lives. Bench no-load hid this (the motor accelerates through the bad regime in a fraction of a second). The FOC code's one-step angle feed-forward also self-disables there (PLL step = 0 in the frozen regimes).

### 2. iq_ref from the legacy duty ramp (CONFIRMED; fixed in shelf, never committed)

`i16_iq_ref = ui16_g_duty_cycle >> 3` (`systick.c:297` at `015ffbc`). ebike_app sets the duty *target* to 255 whenever assist is active, so any input ramped iq_ref toward `FOC_IQ_REF_MAX = 3500` counts ≈ 17.8 A. The rider-intent signal (`ui8_adc_battery_current_target`) never reached the PI, and two nested current regulators (1 kHz battery-current duty loop feeding the 19 kHz iq loop) fought each other. The shelf's Stage A replaces this with a scaled rider-intent target + up/down ramps + startup kick.

### 3. The "25 rad/s plant limit" was circular (HIGH confidence)

The number was derived *from* the empirical Kp=500 that happened to be stable, then used to justify keeping it. The formula-gain failure (Kp≈30000) proved only that ωc=1500 rad/s is impossible **without** dq decoupling, BEMF feed-forward, dead-time compensation, and a trustworthy angle. VESC uses the same formula (`kp = L·ωc`, `ki = R·ωc`, default ωc ≈ 1000 rad/s) successfully because it also applies:
- decoupling feed-forward: `dec_vd = iq·ωe·Lq`, `dec_vq = id·ωe·Ld`, `dec_bemf = ωe·ψm`;
- priority anti-windup (Vd clamped first, Vq gets `sqrt(Vmax² − Vd²)`);
- center-synchronized current sampling with half-PWM `dt`;
- no hall interpolation below ~100 rpm, observer blend above.

No step-response or frequency measurement of actual closed-loop bandwidth was ever made; tuning was by ear.

### 4. E7 overcurrent chain (CONFIRMED)

Three compounding causes: (a) no fast battery/phase current limit inside the 19 kHz loop — only the 1 kHz outer loop and hard trips; (b) the soft magnitude clamp snapped Vd=Vq=0 on a spinning rotor, dumping back-EMF through the body diodes (the documented hex-2347 mechanism); (c) iq_ref overshoot from cause #2 supplying the demand. The halved Ik cap suppressed the symptom at the cost of ~half the top speed. EBiCS's pattern: battery current ≈ Iq × modulation depth, enforced by rolling back the *setpoint*, never by snapping voltage.

### 5. Angle offset never validly calibrated

`FOC_ANGLE_OFFSET = 120` came from an open-loop DC standstill sweep — a method the docs themselves note cannot work (at standstill the offset cancels out of the measurement). True optimum was bracketed only to 120–128 (≥11° uncertainty); residual Id ≈ +50 counts at first spin was never nulled.

### 6. No trusted plant constants

L was a forum guess (150 µH), later replaced by a VESC detection on a *different* (identical-model) motor (210 µH, Ld≈150/Lq≈270, Ψ_PM=14.57 mWb); in-situ R (68 mΩ) and VESC R (51.4 mΩ) disagree by 25 %, unresolved. Every retune rested on borrowed numbers.

### 7. Wrong reference architecture

AP32370 is a *sensorless, single-shunt* design; this hardware is hall-sensored with **3 synchronous shunts** sampled at the PWM-center zero vector (better than most hobby hardware). EBiCS_Firmware (stancecoke; hall PLL + ±30° sector centering + clamped extrapolation + fixed low integer gains + BEMF integrator pre-seeding at PWM enable + battery limit inside the loop) was the closer template all along.

## A contested finding (recorded so it isn't re-litigated)

A code audit claimed the V/W swap + Clarke Iβ flip left the dq frame *reflected* (det = −1) and therefore broken. Evaluated and **rejected as overstated**: a consistent two-phase swap on both measurement and output paths is equivalent to swapping two motor wires, and the observed near-constant Id while spinning proves the frame was stationary. Cheap discriminating test if ever in doubt: open loop, constant Vq, log Id (Mode 11) at 2–3 steady speeds — a healthy frame nulls Id at all speeds with a single offset.

## The unexplained ~5 Hz tick (from shelf `Real_FOC_V2`, 2026-04-24)

With rider-intent iq_ref in place, the Kp sweep (500→3000) showed periodic ticks at a **constant ~5 Hz rate independent of speed**, magnitude scaling linearly with Kp — a periodic *setpoint or plant disturbance amplified by the loop*, not a PI oscillation. Constant rate independent of speed ⇒ software-timed, not mechanical. Prime suspect (untested): `ui8_adc_battery_current_target` updates at the ebike_app rate with coarse (1-count ≈ 0.16 A) quantization — each step change is a torque step the PI tracks sharply at high Kp. Worth checking the target's update cadence and adding smoothing before any retune.

## What was verified sound (reusable)

3-shunt synchronous PWM-center current sampling and ADC bias capture; Park/inverse-Park pair; PI fixed-point (no overflow; clamps match ±840 SVM range); one-step angle feed-forward structure; PRE_POSITION alignment with Ik preload; state machine and BREAK ramp; debug telemetry modes 10–21; hall auto-calibration.

## What's preserved where

| Artifact | Location | Content |
|---|---|---|
| Final committed FOC | `git show 015ffbc:motor.c` etc. | State machine, Kp=500/Ki=5, halved Ik, duty-based iq_ref |
| **Uncommitted final work** | shelf `Real_FOC_V2` (base `44b4691`) | Stage A rider-intent iq_ref + ramps + kick, dead-time sweep infra, dead-time feed-forward (disabled), `FOC_UNHALVE_IK_ENABLE` toggle, KP sweep table {500..3000}, 5 Hz tick observation |
| Earlier FOC scaffolding | shelf `Real_FOC` (base `eabfeda`) | Pre-`e0d00f3` bring-up work (subsumed by the commits) |
| Research | `docs/foc_research/`, `docs/real_foc_next_steps.md`, `docs/tsdz8_motor_knowledge.md` | AP32370 distillation, roadmap, plant constants |

## Community context

No TSDZ2/TSDZ8 open-source firmware runs a true dq current loop. mstrens tested one and abandoned it ("the current signal on the oscilloscope was not better"); stancecoke (author of EBiCS, a real FOC firmware) noted on Endless Sphere that OSF's "FOC" is advance-angle sine commutation; one user destroyed a controller on a first on-bike FOC test. The barrier is not the MCU or shunt count — it is closed-loop dq control from hall-only position at loaded standstill, the hardest operating point in motor control. Sine + lead-angle (working, with FW to 45°) captures most of the efficiency benefit without that fragility.

## If FOC is retried — prerequisite order

1. **Rider-intent iq_ref** (unshelve/port Stage A from `Real_FOC_V2`) + a battery-current limiter around the loop (EBiCS Iq×modulation pattern). Also diagnose the 5 Hz tick source first — likely setpoint quantization.
2. **Angle strategy for < ~33 erps** — the make-or-break item. Either EBiCS-style hall-center ±30° with clamped extrapolation and gains *designed* for that error, or extend the PLL into the start regime. Design for angle error; don't pretend it's zero.
3. **Decoupling + BEMF feed-forward + dead-time feed-forward** (dead-time ≈ 60 SVM units already measured; comp code exists disabled in the shelf). Pre-seed the Iq integrator with estimated BEMF at motor enable (EBiCS pattern).
4. **Priority anti-windup** (Vd first, Vq gets the remainder) instead of halved integrator caps; never snap voltage to zero on a spinning rotor — ramp the setpoint.
5. Only then are formula gains meaningful — validate with a measured step response (log Iq vs time at a setpoint step), not by ear. Then calibrate the angle offset closed-loop under load by minimizing Id.

## Key external references

- EBiCS_Firmware: https://github.com/EBiCS/EBiCS_Firmware (`Src/FOC.c`, `Src/main.c` — hall PLL, ±30° centering, BEMF seeding, battery limit)
- VESC: https://github.com/vedderb/bldc (`motor/mcpwm_foc.c` — decoupling, anti-windup); gain formula in vesc_tool `widgets/detectfoc.cpp`
- Infineon AP32370 (sensorless, single-shunt — architecture mismatch for this hardware)
- Endless Sphere TSDZ8 OSF threads: https://endless-sphere.com/sphere/threads/tsdz8-osf-open-source-firmware.126904/
