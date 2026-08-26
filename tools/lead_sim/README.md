# lead_sim — host-side simulation of the lead-angle / FW control loop

Built for the 2026-08-26 investigation "lead angle STILL capped at ~10–15
(counts)". Full findings: `ebike-docs/research/lead-angle-regime-map-2026-08-26.md`.

## What is real firmware code (compiled, not re-typed)

- **`systick.c` compiled whole** against stub hardware headers (`stubs/`):
  `update_lead_angle()`, `update_duty_cycle()`, `systick_security_checks()`,
  with every constant, table and filter they pull from `main.h` / `common.h`.
- **The FW arm gate from `ebike_app.c`** — extracted verbatim at build time
  into `fw_gate_extract.inc` (see Makefile; the build fails if the block
  changes shape).

## What is modeled (the plant, `harness.c`)

- Quasi-static PMSM in dq coordinates, measured parameters (R 51.4 mΩ,
  L 210 µH, Ψ 14.57 mWb, 4 pole pairs — VESC detection 2026-04-23,
  `ebike-docs/docs/tsdz8_motor_knowledge.md`). The applied voltage vector
  leads the q-axis by `lead_total − delta0`; Id/Iq from the phasor solve;
  battery current = electrical power / Vdc (one-quadrant), moving-average
  filtered like motor.c's 64-PWM-cycle window.
- **delta0** is the commutation-reference calibration (the angle between the
  firmware's lead reference and the true q-axis is unknown): calibration A =
  0° (raw), calibration B = 12° (chosen so duty pins at ~100 % around
  erps 200–210 under load with 5–15 A, matching Ivan's field reports). Only
  conclusions that hold under both calibrations are quoted in the report.
- Motor speed is a **state**: the sprag clutch lets the rotor freewheel below
  chainring speed (erps ≈ 2.72 × cadence rpm; 245 erps = the code's "90 rpm"
  comment); it is speed-locked to the chainring only while pushing.
- The 25 ms controller tick sets the battery-current target (scenario value,
  standing in for the assist computation) and runs the real FW gate.
- `g_nogate` runs a WHAT-IF (sim only): the erps condition removed from the
  arm flag, per the 2026-08-26 addendum-2 question.

## Run

    make run          # ≈ 4000 sim-seconds, a few seconds wall clock

Outputs in `out/`: `grid_calA.csv` / `grid_calB.csv` (erps × target regime
map, steady state + dominant binding condition), `grid_nogate.csv` (what-if),
`traces.csv` (time-domain scenarios), console summary.

Binding-condition labels re-state the firmware's comparisons for reporting
(ERPS_GATE / CURRENT_OVER / CURRENT_MARGIN / DUTY_DOWN / DUTY_HOLD /
RAMP_UP / AT_MAX / TARGET_ZERO); behavior itself comes from the compiled
firmware code.

## Known limits

- Quantitative duty/current values are calibration-dependent; the regime
  *structure* (which condition binds where) is what the sim establishes.
  Bench truth for the duty-pin boundary comes from a ride with debug mode 15.
- Iron/PWM losses, saturation and inverter drops are not modeled; freewheel
  transients are simplified (no regen, friction-only spin-down).
