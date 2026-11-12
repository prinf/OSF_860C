# feel_sim — host-side checks for the 2026-10-04 rider-feel bug hunt

Built for the read-only bug-hunt round on `f53c619` (`ebike-docs/active/motor/log.md`,
entry of 2026-10-04). Four programs (`limit_sim` added 2026-11-04, `slip_sim` 2026-11-12); `make run` builds and runs all four.

## What is real firmware code (compiled, not re-typed)

- **`systick.c` and `common.c` compiled whole** against stub hardware headers
  (`stubs/`, ADC and GPIO reads routed to the harness): `SysTick_Handler()`
  (cadence and wheel capture with their timeouts, the torque ADC filter),
  `update_duty_cycle()`, `filter()`, `map_ui16()`, `map_ui8()`.
- **Three blocks of `ebike_app.c`, extracted verbatim at build time**: the torque
  chain (`new_torque_sample()`, `torque_report_linearize()`,
  `torque_assist_linearize()`, `get_pedal_torque()` — Spider v3 path), the assist
  modes (`set_motor_ramp()` … `apply_hybrid_assist()`, including
  `apply_smooth_start()`), and `calc_wheel_speed()` / `calc_cadence()`.
- **`pll_sim`: the hall PLL of `motor.c`** (defines + `pll_init()`,
  `pll_on_pwm_tick()`, `pll_on_hall_event()`, `pll_get_erps()`) and the hall-event
  block of `CCU80_0_IRQHandler()` (duplicate drop, sequence check, timestamps)
  and the hall tables, extracted verbatim.

The build fails if an extracted block moves or changes shape.

## What is modeled or re-typed

- The rider: pedal force over crank angle (two strokes per revolution), cadence,
  bike speed. Force is converted to raw torque ADC counts through the inverse of
  the firmware's own calibration map, with Ivan's config snapshot (offset 205,
  range 265, boot idle 236).
- PAS quadrature edges (80 per crank revolution) and wheel pulses, written into
  the same variables the PWM interrupt writes.
- `pll_harness.c` re-types the POSIF hall capture (timestamp + pattern + pending
  flag) and the ISR0 lines around the extracted block (flag clear, sample copy);
  the rotor is pure kinematics (constant or exponential deceleration, or steady
  with one injected hall glitch), no electrical model.
- E4 uses a crude motor speed (follows the chainring, reads 0 under 20 erps) and
  illustrative level factors; it shows the *shape* of the smooth-start ramp, not
  Ivan's amps.

## Experiments

| | What it shows |
|---|---|
| E1 | `ui16_g_duty_cycle` does not return to exactly 0 after a ramp-down at the default rates, so the PWM-off condition in `ebike_control_motor()` is never met — unless the brake input or a non-zero idle current reading keeps the ramp going |
| E2 | Duty ramp-down rate per inverse step (links the `pll_sim` deceleration cases to ramp settings) |
| E3 | Assist input on a hard press and on easing off while the cranks keep turning: the rotation-average and the instantaneous filter alternate within one crank revolution |
| E4 | Hybrid mode: the smooth-start ramp re-arms on every coast; with assist-without-rotation a standing start gets full assist, then ~0, then the ramp |
| E5 | Slowest cadence that still reads as pedalling, per wheel speed |
| E6 | Wheel-speed reading: how long it lingers after the bike has stopped; pulling away after a stop longer than ~13 s (reads ~1 km/h for several seconds, odometer drops revolutions); a single noise pulse or missed magnet pulse at 25 km/h |
| E7 | One PAS edge crossed forward-back-forward (A: once while pedalling; B: cranks rocking at rest; C: every edge while pedalling slowly; D: rocking across two edges). On `f53c619` the second crossing was timed as a full magnet period — a cadence spike, a phantom cadence. Since the 2026-10-06 fix A-C read clean (A covers re-crossings 2-7 ms after the edge, including one landing in the same SysTick ms as the next edge); D is a known residual, not fixed. E (2026-11-04): fast uneven pedalling (60-140 rpm, +-15 % stroke ripple, 60/40 edges, a random 25 % of edges dithered) - must never read 0 |
| pll_sim | Fraction of stops after which the speed estimate stays latched non-zero, per deceleration rate (0 % since the 2026-10-06 fix); one glitch on a hall line — erps and angle excursion it causes, both when ISR0 sees it as one duplicate event (clean since the 2026-10-06 fix) and when an ISR0 run falls inside it (a known residual, not fixed); a hall edge chattering with the rotor at rest (phantom erps, finding N3 — not fixed); slow steady rotation 5-80 erps with ripple and contact bounce, including a bounce that settles only after an ISR0 run (2026-11-04: edges dropped, erps 0 while turning); a stale previous pattern at motor enable through the real `motor_just_starting` block (review finding 7: first front dropped before the 2026-11-04 reseed) |
| limit_sim | The M-10 watt-limit re-conversion (`get_battery_voltage()` and the periodic-frame power-limit block of `ebike_app.c`, extracted verbatim) on a modelled pack (Voc ramp, 0.15 ohm, +-0.15 V noise) under full demand, pedal strokes and 3 s bursts: cap range vs configured amps, step size and conversions per minute (chatter), E07 threshold, phase max (2026-11-04). Also the real enable / disable decision of `ebike_control_motor()`: latched errors and unfolded ISR1 trips keep the motor off, E02/E03/E08 do not |
| slip_sim | Rear wheel slip -> regrip under drive (2026-11-12, E07 on Ivan's snow ride): a q-axis motor + one-way-clutch drivetrain plant at the PWM rate under the real 1 kHz duty controller (`systick.c` whole, including the battery-current overshoot cutback), the real 64-sample battery-current average and Idc fast trip (`motor.c`), and the real throttle / speed-limit / E07 latch / control hand-over of `ebike_app.c`. Sweeps mode x cap x speed x gear x slip x regrip time: which E07 path fires, peak filtered / raw current, cutback ms, drive recovery. Ordinary rides (cutback ms must be 0) and cap drops under load at overcurrent delay 2 and 1. Every case runs in a fresh child process. `SLIP_NOISE_A` sets the shunt noise. Not modelled: PWM ripple on the shunt, lead angle / d-axis; the regrip is imposed as a linear drag-down. Note: `feel_sim` links the cutback but never drives the raw sample, so it cannot count cutback activations; `slip_sim`'s rides are the only activation count |

## n1_cal (separate, `n1_cal/run.sh [runs_per_case]`)

Finding N1 (2026-10-06, read-only investigation): the once-per-boot hall calibration
armed during a launch. Extracts the real ISR0 hall block, `hall_calibrate()`, the PLL
and the hall tables from `motor.c`, runs launch profiles (gear, acceleration, crawl,
power-on while rolling, stop mid-calibration) on modelled rotor kinematics with the
default table as the true hall positions, and reports the calibrated base-angle error,
the published-angle ripple and cos(error) losses. Variants 1/2 are candidate arming
rules (dt != 0; gate ~100 erps + 12 consecutive fronts), for comparison only.

## Run

    make run

Console tables on stdout; traces in `out/e3_torque.csv` and `out/e4_*.csv`.

## Known limits

- No electrical or thermal model. Whether the rotor really decelerates as fast as
  the `pll_sim` cases assume, and whether the battery-current ADC idles at exactly
  0, are bench questions — each has an on-glass check in the log entry.
- The pedal-force shape is a sine-squared stroke; real strokes differ, but the
  mode switch E3 shows depends only on a ≥100-count change at the same crank
  position one revolution apart.
