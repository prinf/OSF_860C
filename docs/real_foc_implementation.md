# Real FOC Implementation for TSDZ8 OSF

## Overview

Real field-oriented control (FOC) running at 19kHz in the ISR, behind compile switch `USE_REAL_FOC` in `main.h`. When disabled (default), the firmware behaves identically to the existing lead-angle system.

### Old system vs Real FOC

**Old (lead-angle):** Open-loop forward path. Sine LUT x single duty_cycle scalar, shifted by a lead angle computed from RPM/current tables + slow 200Hz Id correction.

**Real FOC:** Closed-loop in the d-q rotating frame at 19kHz. PI controllers on Id and Iq produce voltage commands Vd/Vq. Inverse Park + center-clamp SVPWM produces 3 independent PWM duty cycles.

```
Old:   angle + lead_angle → sine_LUT × duty → same amplitude all 3 phases
FOC:   Id_err → PI_d → Vd ──┐
       Iq_err → PI_q → Vq ──┤→ inverse Park → inverse Clarke + center-clamp → 3 independent PWMs
                  rotor θ ───┘
```

## Enable

In `main.h`, change:
```c
#define USE_REAL_FOC  (1)
```

Build with `build.sh` (Release, -Os). Flash via J-Link.

## Files Changed

| File | What |
|------|------|
| `main.h` | `USE_REAL_FOC`, `USE_FULL_FOC_OUTPUT` compile switches |
| `motor.h` | `ui8_adc_battery_current_target` extern (rider-intent signal for BREAK), `irq1_max` extern. FOC-internal types (`FOC_PI_t`, motor-state enum, sweep hooks) now live entirely in `motor.c`. |
| `motor.c` | PI infrastructure, inverse Park, SVPWM, FOC ISR path, motor state machine (IDLE/PRE_POSITION/CLOSED_LOOP/BREAK), PRE_POSITION alignment, Stage 5 BREAK handler, soft current clamp, R/Kp sweep diagnostic infrastructure behind compile flags |
| `systick.c` | Skip `update_lead_angle()` under FOC, convert duty_cycle to iq_ref, dispatch to sweep ticks |
| `ebike_app.c` | Display debug modes 10–21 via `foc_debug_value()` |

## Control Loop Architecture

### ISR0 (CCU80_0_IRQHandler, 19kHz, at PWM peak)
- Hall sensor processing (unchanged)
- PLL rotor angle estimation (unchanged)
- Publishes `ui16_angle_for_id_prev_q8_8` (rotor electrical angle)
- **FOC change:** skips sine LUT forward path and CR1S writes

### ISR1 (CCU80_1_IRQHandler, 19kHz, ~5us after midpoint)
Existing code (runs regardless of FOC mode):
1. Read 3-phase ADC
2. Battery current moving average
3. Phase peak protection → hard PWM disable if exceeded
4. IDC fast trip → hard PWM disable if exceeded
5. Clarke transform: (Iu, Iv, Iw) → (Ialpha, Ibeta)
6. Park transform: (Ialpha, Ibeta, θ) → (Id, Iq)

FOC additions (after step 6):
7. Stage 5 BREAK entry check + handler (before flush / PI) — see "Motor state machine" below
8. Flush integrators when `iq_ref == 0 && id_ref == 0` (drains Ik smoothly; BREAK ramp arrives here at near-zero iq_ref)
9. PI controller on Id: `foc_pi_anti_windup(id_ref=0, id_measured, &PI_id)` → Vd
10. PI controller on Iq: `foc_pi_anti_windup(iq_ref, iq_measured, &PI_iq)` → Vq
11. Soft current clamp: if Id²+Iq² > FOC_IQ_SOFT_LIMIT² (~20 A), zero output and reset integrators
12. Stage 4 PRE_POSITION override: if `motor_state == PRE_POSITION`, replace Vd/Vq with aligned-axis Vd ramp
13. Inverse Park: (Vd, Vq, θ + pll_step_feedforward) → (Valpha, Vbeta)
14. SVPWM center-clamp: (Valpha, Vbeta) → 3 PWM compare values
15. Write PHASE_U/V/W_TIMER_HW->CR1S
16. Trigger shadow transfer (GCSS)
17. Accumulate Id/Iq for display debug

### Systick (1kHz)
- `update_lead_angle()` skipped under FOC
- `systick_security_checks()` runs (unchanged)
- `update_duty_cycle()` runs (maintains duty_cycle for display, safety, ebike_app)
- **FOC conversion:** `i16_iq_ref = ui16_g_duty_cycle >> 3` (capped at `FOC_IQ_REF_MAX`)
- Dispatches `foc_auto_sweep_tick()` and `foc_kp_sweep_tick()` (no-ops unless respective compile flag is set)

## Motor state machine

Defined as `motor_state_t` enum in `motor.c`. Transitions happen in the CCU8 ISR.

```
IDLE ──motor_enable_pwm()──► PRE_POSITION ──alignment done──► CLOSED_LOOP ──release──► BREAK ──ramp done──► CLOSED_LOOP ──...──► (IDLE via motor_disable_pwm)
                                                                                  ▲────rider re-engaged────┘
```

- **PRE_POSITION** (~150 ms): holds rotor on d-axis with ramped Vd = 0 → `FOC_ALIGN_VREF_MAX = 100`. At end, preloads `PI_id.Ik = foc_align_vref << Scale` so the first CLOSED_LOOP Uk_d matches the alignment voltage (smooth handoff). Soft-current clamp active during alignment.
- **CLOSED_LOOP**: normal PI operation on Id and Iq. BREAK entry watched for rider release.
- **BREAK**: entered when `ui8_adc_battery_current_target == 0` in CLOSED_LOOP with `iq_ref > 8`. Snapshots `iq_ref` at entry; linearly ramps `iq_ref → 0` over `FOC_BREAK_CYCLES` (3800 cycles ≈ 200 ms). PI keeps tracking the ramped setpoint. If rider re-engages mid-ramp, returns to CLOSED_LOOP with Ik retained. At ramp end, `iq_ref = 0` flush fires; back to CLOSED_LOOP for eventual IDLE via the assist logic's disable path.

## PI Controller

```c
typedef struct {
    int32_t  error, Uk, Ik;
    int32_t  Ik_limit_min, Ik_limit_max;
    int32_t  Uk_limit_min, Uk_limit_max;  // ±840 (MIDDLE_SVM_TABLE)
    uint16_t Kp, Ki;
    int16_t  Scale_KpKi;
    uint8_t  Uk_limit_status;             // anti-windup flag
} FOC_PI_t;
```

Shipping gains (empirical, Stage 6-validated, 2026-04-22):
- `Kp = 500`, `Ki = 5`, `Scale_KpKi = 17`
- Measured plant: R = 68 mΩ, L = 150 µH (estimate), Ts = 1/19000 s
- Corresponds to effective ωc ≈ 25 rad/s (plant's real limit — dead-time + angle quantization + PWM delay)
- Formula Kp would be ~30000 at ωc = 1500, but that thrashes the soft clamp on startup (verified by bench sweep)
- Output limits: ±840 (MIDDLE_SVM_TABLE)
- Integrator limits: ±840 << 16 = ±55 M (**halved** from formula — `Ik_limit_max = Uk_limit << (Scale-1)`). Prevents Ik-alone saturating Uk at 840 and causing regen E7 on release.

Anti-windup: **plain Ik-clamping** — Ik accumulates every cycle, clamped to `Ik_limit_*`. Simpler than conditional integration; avoids the stranded-Ik failure mode of conditional integration when the loop recovers from saturation.

## SVPWM Center-Clamp

Inverse Clarke with center-clamp offset:
```
Va = Valpha
Vb = -Valpha/2 + sqrt(3)/2 * Vbeta
Vc = -Valpha/2 - sqrt(3)/2 * Vbeta
offset = MIDDLE_SVM_TABLE - (max + min) / 2
PWM_x = clamp(V_x + offset, 0, PWM_COUNTER_MAX)
```

At zero reference: all three phases = 840 (50% duty, zero differential voltage).

## Safety Layers

| Layer | Rate | Threshold | Action |
|-------|------|-----------|--------|
| VADC hardware ISR | Immediate | ~1000 ADC | Hard PWM disable |
| Phase peak (ISR1) | 19kHz | 2.8x nominal | Hard PWM disable |
| IDC fast trip (ISR1) | 19kHz | 39A DC | Hard PWM disable |
| ISR soft clamp (ISR1) | 19kHz | 30A dq-vector | Zero output + reset integrators |
| Low-RPM iq_ref cap (systick) | 1kHz | 7.5A below 50 ERPS | Limits reference |
| Phase RMS soft limit (systick) | 1kHz | 1.8x nominal | Ramps duty down → reduces iq_ref |
| Battery current feedback (systick) | 1kHz | Configurable | Ramps duty down → reduces iq_ref |
| Voltage cutoff (systick) | 1kHz | ~30V | Ramps duty to 0 |
| Brake (systick) | 1kHz | GPIO | Ramps duty to 0 |
| Motor disable | Continuous | Various | Zeros PI integrators + iq_ref |

All existing safety mechanisms remain active. FOC code runs AFTER all ISR1 safety checks.

## Display Debug Modes

Set via 860C display menu (byte 81 of config frame). Modes 10–21 defined in `foc_debug_value()` in `ebike_app.c`.

**Display encoding quirk:** the 860C subtracts 128 from the raw byte and renders a negative signed result as a huge unsigned number (e.g. 4294967xxx). For modes 10/11/12/13/16/17/20, "display = 64" means decoded +64, not raw 64. See `reference_860c_display_encoding.md` in auto-memory for the full decode table.

| Mode | Meaning | Encoding |
|------|---------|----------|
| 10 (default) | Iq measured | `(debug_iq >> 7) + 128` |
| 11 | Id measured | `(debug_id >> 7) + 128` |
| 12 | Vq (PI_iq.Uk) | Uk × 9953/65536 + 128 |
| 13 | Vd (PI_id.Uk, or PRE_POSITION Vref) | same encoding |
| 14 | ISR1 max time, µs (rolling) | raw — expect ~22–28 (budget 52) |
| 15 | Motor state enum | raw (0=IDLE … 6=STOP) |
| 16 | PI_iq.Ik (integrator) | Ik >> Scale × 9953/65536 + 128 |
| 17 | PI_id.Ik | same encoding |
| 18 | PRE_POSITION progress 0..255 | raw |
| 19 | Rotor angle (high byte) | raw |
| 20 | iq_ref | `(i16_iq_ref >> 5) + 128` |
| 21 | PI saturation flags | bit0=Uq sat, bit1=Ud sat |

## Tuning

Shipping gains in `motor.c`:
```c
#define FOC_PI_KP       500   // proportional
#define FOC_PI_KI       5     // integral (5× faster than strict pole-zero @ ωc=25, compromise)
#define FOC_PI_SCALE    17    // output = (Kp*error + Ik) >> Scale
```

Before changing these, read:
- `docs/real_foc_status.md` "Measured plant constants" — the formula gains do *not* apply here.
- `motor.c` comment block above `FOC_PI_KP` — explains the 60× gap vs AP32370 formula.

For diagnostic re-tuning, two compile flags are in place:
- `FOC_R_SWEEP` — Vd sweep during held PRE_POSITION for in-situ R measurement (reads Mode 11 Id at each Vd step). Step number on km/h field.
- `FOC_KP_SWEEP` — cycles PI gains through a (Kp, Ki) table at 1 kHz while CLOSED_LOOP runs. Step number on km/h field. Used to find plant's tolerable bandwidth.

Both OFF in production. Enable in `motor.c`, rebuild, run bench procedure (see `real_foc_status.md`), read debug modes, disable, rebuild.

## What's NOT Implemented Yet

- **Field weakening (Stage 7):** Negative `id_ref` scheduled on ERPS to partially cancel rotor flux and extend top speed. Primary path to close the pre-FOC top-speed gap. Currently `id_ref = 0` always.
- **Active Ik drain in BREAK:** Would eliminate the small jerk at release end (Ik-snap). Attempted and reverted after E01 correlation; mechanism never confirmed. Retry with int32 math (avoid libgcc int64 linkage) is viable.
- **L measurement in-situ:** Replace the 150 µH forum estimate with a step-response measurement.
- **Dead-time compensation:** ~2 V feed-forward on phase voltages. Would linearize the low-duty region and allow higher Kp without soft-clamp thrash.
- **Per-axis PI tuning:** Both PI_id and PI_iq share gains. Iq could run hotter.
- **dq cross-decoupling** (AP32370 §2.3.5 / v1.6 Figure 14): feed-forward of ωL·Id into Vq and ωL·Iq into Vd. Matters at high speed under load.
