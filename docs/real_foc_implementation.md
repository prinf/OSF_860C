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
| `main.h` | `USE_REAL_FOC` compile switch |
| `motor.h` | `FOC_PI_t` struct, externs for PI_iq/PI_id/i16_iq_ref/i16_id_ref, `irq1_max` extern |
| `motor.c` | PI infrastructure, inverse Park, SVPWM, FOC ISR path, PI init/reset, soft current clamp |
| `systick.c` | Skip `update_lead_angle()`, convert duty_cycle to iq_ref, low-RPM iq_ref cap |
| `ebike_app.c` | Display debug modes 10-14 repurposed for FOC variables |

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
7. PI controller on Id: `foc_pi_anti_windup(id_ref=0, id_measured, &PI_id)` → Vd
8. PI controller on Iq: `foc_pi_anti_windup(iq_ref, iq_measured, &PI_iq)` → Vq
9. Soft current clamp: if Id²+Iq² > FOC_IQ_SOFT_LIMIT² (≈20A), zero Vd/Vq and reset both integrators
10. Inverse Park: (Vd, Vq, θ₁) → (Valpha, Vbeta). θ₁ = θ₀ + pll_step is the angle that will be active when the new CR1S values take effect (~1 PWM cycle later); θ₀ is the angle used for Park. At 6000 ERPM the gap is ~7°.
11. SVPWM center-clamp: (Valpha, Vbeta) → 3 PWM compare values
12. Write PHASE_U/V/W_TIMER_HW->CR1S
13. Trigger shadow transfer (GCSS)
14. Accumulate Id/Iq for display debug

### Systick (1kHz)
- `update_lead_angle()` skipped under FOC
- `systick_security_checks()` runs (unchanged)
- `update_duty_cycle()` runs (maintains duty_cycle for display, safety, ebike_app)
- **FOC conversion:** `i16_iq_ref = ui16_g_duty_cycle >> 3`, then clamped to `FOC_IQ_REF_MAX`
- **Low-RPM cap:** below `FOC_LOW_ERPS_THRESHOLD` = 50 ERPS, iq_ref capped at `FOC_LOW_ERPS_IQ_MAX` = 600 (~3A), safe for standstill startup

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

Current gains in code (`motor.c` FOC defines block):
- Kp = 2000, Ki = 10, Scale = 14 (rough bandwidth estimate ≈ 1 kHz — verify on bench before trusting)
- Output limits: ±MIDDLE_SVM_TABLE (half of PWM_COUNTER_MAX)
- Integrator limits: ±MIDDLE_SVM_TABLE << 14

Anti-windup: conditional integration — integrator freezes when PI output is saturated.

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
| ISR soft clamp (ISR1) | 19kHz | Id²+Iq² > FOC_IQ_SOFT_LIMIT² (≈20A) | Zero Vd/Vq + reset both PI integrators |
| Low-RPM iq_ref cap (systick) | 1kHz | < FOC_LOW_ERPS_THRESHOLD (50 ERPS) → FOC_LOW_ERPS_IQ_MAX ≈ 3A | Limits reference |
| Phase RMS soft limit (systick) | 1kHz | 1.8x nominal | Ramps duty down → reduces iq_ref |
| Battery current feedback (systick) | 1kHz | Configurable | Ramps duty down → reduces iq_ref |
| Voltage cutoff (systick) | 1kHz | ~30V | Ramps duty to 0 |
| Brake (systick) | 1kHz | GPIO | Ramps duty to 0 |
| Motor disable | Continuous | Various | Zeros PI integrators + iq_ref |

All existing safety mechanisms remain active. FOC code runs AFTER all ISR1 safety checks.

## Display Debug Modes

Set via 860C display menu (byte 81 of config frame). Under FOC, the "FOC angle" field shows:

| Mode | Value | Meaning |
|------|-------|---------|
| 10 (default) | Iq | Torque current. Centered at 128 = zero. |
| 11 | Id | Field current. Should stay near 128. |
| 12 | Vq | PI_q output (voltage effort). Near 255 = saturated. |
| 13 | Vd | PI_d output. Deviates from 128 during field weakening. |
| 14 | ISR1 time | Execution time in 125ns ticks. Must stay below ~168 (=21us). |

The display applies a x1.4 ratio and labels it "degrees" — ignore the unit, read the raw number.

## Tuning

Initial PI gains are conservative. To tune:

1. **Bench test (wheel free):** Monitor Id/Iq via ucProbe or display modes 10/11
2. **Increase Kp** if current response is sluggish (Id doesn't converge to zero quickly)
3. **Increase Ki** if there's steady-state error (Id drifts from zero under load)
4. **Watch mode 14** (ISR timing) — if it exceeds 168, the gains or code are too heavy
5. **Watch for oscillation** — audible whine or display values oscillating = Kp too high

Gains are defined in `motor.c` (FOC defines block):
```c
#define FOC_PI_KP       2000  // proportional
#define FOC_PI_KI       10    // integral
#define FOC_PI_SCALE    14    // output = (Kp*error + Ik) >> Scale
```

## What's NOT Implemented Yet

- **Field weakening (Phase 5):** Negative Id injection when PI_q saturates. Currently Id_ref is always 0.
- **Per-axis PI tuning:** Both PI_id and PI_iq use the same gains. Iq could benefit from higher bandwidth.
- **Direct Iq reference:** Currently Iq_ref is derived from duty_cycle (which comes from ebike_app's battery current target). A direct current-mode reference would be cleaner.

## Bench verification after changes

After modifying any FOC code path, re-verify on the bench:

1. Flash with `USE_REAL_FOC=1` and `USE_FULL_FOC_OUTPUT=1` (both in `main.h`).
2. **Display mode 14** (ISR1 execution time): must stay ≤ 168 (≈ 21 µs). That's the hard ISR1 budget.
3. **Display modes 10/11** (Iq/Id): with pedal load, Iq should respond; Id should stay near 128 (zero) across the full speed range. A persistent Id offset usually means the θ₀/θ₁ or `FOC_ANGLE_OFFSET` is wrong.
4. **Free-spinning, no load, over full RPM range:** with the Park/inverse-Park angle split in place, `irq1_max` (mode 14 peak) must not grow vs. baseline, and Id should stay *closer* to 0 at high RPM than before the change.
5. Scope the phase currents (see `Oscilloscope_Record` CSVs in the repo for reference) — waveforms should remain sinusoidal and center-clamp should be unchanged.
6. Road test: at the top of the RPM range, confirm no audible whine / no oscillation on modes 10/11, and `irq1_max` stays well below 168.
