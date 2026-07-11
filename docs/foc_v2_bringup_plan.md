# FOC V2 — what changed and how to bench-test it

**Branch:** `foc_v2` (built on the restored April FOC state + `Real_FOC_V2` shelf).
**Rollback:** `git checkout local_test6_with_pll` → working lead-angle firmware.
**Background:** `docs/foc_postmortem.md`. All V2 changes are `#define`-gated in `motor.c` (block "V2 improvements") so any single item can be switched off for A/B testing.

## What changed (all on by default)

| Flag | What it does | Post-mortem item it fixes |
|---|---|---|
| (from shelf) rider-intent `iq_ref` | Torque setpoint from `ui8_adc_battery_current_target`, ramped, with startup kick | #2 "any signal → max drive" |
| `FOC_BEMF_FF_ENABLE` | Adds ωe·Ψ_PM to Vq *after* the PI. The integrator no longer holds back-EMF | E7-on-release root cause; top-speed loss from halved Ik cap |
| `FOC_DECOUPLING_ENABLE` | −ωe·Lq·iq on Vd, +ωe·Ld·id on Vq (VESC `dec_vd`/`dec_vq`) | Missing plant decoupling that invalidated formula gains |
| `FOC_PRIORITY_AW_ENABLE` | Vd priority; PI_iq window = ±√(840²−Vd²) minus feed-forward | Proper anti-windup instead of halved-cap band-aid |
| `FOC_DEADTIME_COMP_ENABLE=1` | ±60 SVM units per phase by current sign (was written, disabled) | ~2 V inverter dead-zone |
| `FOC_LOWSPEED_INTERP` | 50–300 rpm regime: extrapolate angle from hall edge (was: frozen at hall-center, ±30° sawtooth) | #1 root cause — angle unusable at ride start |
| `FOC_HALL_STARTUP_TRANSITIONS=3` | Forced hall-centered window after enable/timeout: 3 transitions (was 10 = 1.7 elec revs) | #1, start transient |
| `FOC_ALIGN_ABORT_ON_SPIN` | PRE_POSITION aborts to CLOSED_LOOP once the re-initialized PLL reports >20 erps (~4 ms at speed) | Ride-killer: 150 ms DC alignment pulse at every re-engagement up to 160 erps |
| Soft clamp → latched setpoint kill | Over-current envelope latches 50 ms of forced `iq_ref = 0` (ISR regulates to zero reference; systick enforces + decrements — no ISR↔systick race, no voltage snap) | hex-2347 E7 mechanism (di/dt into bus) |
| Battery envelope (systick) | 1 kHz integrating limiter, authoritative (−35/ms directly on `i16_iq_ref`, not ramp-limited) while battery current > max | No fast battery limit inside FOC |
| `prev_seq_ok` trust gate | Low-speed extrapolation only after two consecutive in-sequence hall edges; rocking starts fall back to frozen hall-center | Rocking across a hall boundary fabricated forward speed |
| Timeout clears `hall_step` | 50 ms hall timeout now zeroes reported speed | Restores E04 blocked-motor detection (regression caught in review) |
| Dynamic Ik window | PI_iq integrator limits tied to min(voltage window, half-cap) each cycle | Ik windup past a collapsed Vq window → torque dump when it reopens |
| Mode 21 (extended) | bits 0-1: Uq/Ud saturation flags; bits 2-7: over-current **episode** count (read episodes = displayed value / 4, saturates at 63) | telemetry that is guaranteed selectable on the 860C |
| Mode 22 (new) | Same episode count, raw low byte — only if your display build can select modes above 21 | telemetry |
| Mode 18 = 254 | Alignment was **aborted** because the rotor was already spinning (255 = alignment completed normally) | distinguishes abort-at-re-engagement from a normal start |

**Review note (2026-07-08):** an 18-agent adversarial review of the first V2 commit found 10 defects (3 of them dangerous: stale-speed align-skip, E04 defeat, Ik windup-dump); all are fixed in the follow-up commit. The original align-skip-at-enable design was scrapped — `motor_just_starting` forces `pll_init()` on the first ISR0 after enable, so any enable-time PLL speed check reads stale data. The abort now lives inside PRE_POSITION where the data is fresh.

**Gains unchanged:** Kp=500, Ki=6, Scale=17, OFFSET=120, Ik cap still halved. Retuning comes only after V2 validates (step 8).

## Key scaling facts (for reading the display)

- Display decodes signed modes by subtracting 128; negatives render as huge unsigned numbers (see memory note on 860C encoding).
- Mode 16 (Ik): **this is the headline V2 validation.** Old build: pinned at +64 (= half-cap saturation) at any speed. V2 expectation: **small** at steady speed — BEMF is carried by feed-forward, Ik only holds R·i (~2 A drop ≈ a few display counts).
- Mode 12 (Vq): at steady free-wheel coast ≈ BEMF; sanity: ~+48 decoded at 100 erps on a 48 V pack (420 Uk × 9953/65536 ≈ 64 = cap).
- Mode 14 (ISR time): V2 adds ~2 µs (isqrt + feed-forward math). Should stay ≤ ~30 µs, budget 52.

## V2.1 trip-snapshot diagnostic build (2026-07-11)

Bench result 2026-07-11: walk-assist/throttle from standstill produced ~2 Hz jerks; Mode 21
climbed ~1 episode per jerk, Mode 15 stayed 2, Mode 20 sawtoothed 0→30 (iq_ref ≈ 4.8 A),
Mode 16 reached ~20 (Ik ≈ 4 V), Mode 10 mostly 0 with brief positive and **negative**
excursions. Diagnosis so far: over-current latch fires each jerk at |I| > 20 A while the
setpoint is only ~5 A — integrator winds up (current not following), then dumps. To see
*where* the 20 A lands, four modes are temporarily remapped to values **frozen at the exact
ISR cycle each episode latches** (refreshed on the next episode):

| Mode | Old meaning | Now (label unchanged on display) | How to read |
|---|---|---|---|
| 13 | Vd | **angle_cmd at trip** (Vd again when FOC_ALIGN_SKIP=0 for sweeps) | reading × 2 = angle byte (256 = 1 elec rev; ×1.4 = degrees) |
| 14 | ISR time | **iq at trip** | subtract 128; each unit ≈ 0.64 A (128 counts) |
| 17 | Id_I | **LIVE erps ÷ 2** (since build 2027; trip-erps removed) | reading × 2 = erps |
| 18 | align progress | **ISR1 max µs** in FOC_ALIGN_SKIP builds (align progress otherwise) | read directly; budget ≈ 52 |
| 19 | angle | **id at trip** | subtract 128; each unit ≈ 0.64 A |

What the patterns would mean:
- **|id| ≫ |iq| at trip** → the current lands on the d-axis → angle is ~90° off in that
  regime (offset / hall-mapping / frame problem).
- **iq large positive, id small** → true q-axis overshoot → the PI (Kp=500 is nearly
  integrator-only) is too slow for the current slew; gains, not angle.
- **iq large NEGATIVE** → current driven against the reference → sign/direction inversion
  in that angle regime (positive feedback through the loop).
- ~~erps at trip~~ (removed in build 2027 — mode 17 is live erps now).

Modes 10, 11, 12, 15, 16, 18, 20, 21 are unchanged. Restore the original 13/14/17/19
mappings once this is diagnosed.

### Trip-snapshot verdict (2026-07-11 evening) and the V2.1 fix

Readings: Mode 17 = 16–60 (every trip DURING spin-up, never at standstill), Mode 14 =
130–160 (iq at trip always positive, +1 to +20 A — no sign inversion), Mode 19 = 100–157
(id at trip swings ±18 A — angle off during the transient, differently each time — not a
fixed offset), Mode 13 spread over the circle (no poisoned rotor position).

**Mechanism (fits every number): BEMF double-count during speed-estimate lag.** The rotor
accelerates faster than the hall/PLL estimate tracks; while it lags, vq_ff is too small
and the integrator winds up covering the missing BEMF volts (Mode 16 → ~20 ≈ 4 V). A hall
edge then steps the estimate up, vq_ff jumps to full BEMF ON TOP of the wound integrator
→ ~2× BEMF applied → >20 A within ~1 ms → latch → 50 ms hold → ramp rebuild → 2 Hz limit
cycle. With Kp=500/Ki=6 the loop needs ~30 ms to unwind a BEMF-sized error — it never had
a chance. Keeping the April band-aid gains while adding feed-forward was internally
inconsistent: a feed-forward requires a loop fast enough to absorb its errors.

**V2.1 changes (commit after 33c7bdb):**
1. `FOC_GAINS_FORMULA 1` → Kp=1336, Ki=17 (measured R/L, pole-zero cancellation,
   ωc≈500 rad/s — the pair already derived in motor.c comments). Set to 0 → April 500/6.
2. `FOC_BEMF_FF_SLEW_Q4 4` → vq_ff rate-limited to ≈4.75 Uk/ms (≈0.15 V/ms). Real BEMF
   slews ≲0.1 Uk/ms even in a violent jerk, so tracking is unaffected; estimate JUMPS are
   spread over ~tens of ms of PI authority instead of dumping instantly. ff state is
   zeroed during PRE_POSITION and the OC hold, so it always re-approaches BEMF from 0.
   Set to 0 → unlimited (old behavior).

Known risk to watch: the April Kp sweep saw load-dependent ~5 Hz ticks scaling with Kp
(observed WITHOUT dead-time comp, which is now on). If ticks reappear under load, run the
step-6 Mode 20 vs Mode 10 discrimination before touching gains.

### Evening session verdicts (2026-07-11, flashes 2003→2204)

- ff at 75% (384) still limit-cycled → scaling theory dead. Measurement flash (ff off,
  live erps on mode 17): 140 erps @ Ik pinned 420 Uk @ 51.1 V, no-load iq ≈ 0 →
  **Ψ ≈ 15.6 mWb (assumed 14.57 fine), angle offset healthy, halved Ik cap WAS the
  ceiling.** BEMF ff ABANDONED for bring-up: correct constant, but it tracks the speed
  ESTIMATE and start-transient estimate dynamics destabilize it. Instead:
  `FOC_UNHALVE_IK_ENABLE 1` — the integrator carries BEMF to full speed.
- Start/stop jerks fingerprinted via trip snapshots: start (id,iq) ≈ (−0.87,+0.5)·22 A,
  stop mirrored — **exactly a ±60° frame step at ~20 A** (hall-center jumps). Fixes:
  - **V2.3 `FOC_ANGLE_STEP_ROTATE`**: PI integrators rotated across angle steps >11°;
    stator voltage stays continuous, PI re-steers current at its own bandwidth.
  - **V2.4 `FOC_ALIGN_SKIP`**: no PRE_POSITION alignment; closed loop directly from the
    hall-center angle (the legacy path proves ±30° starts are smooth on this motor —
    it never aligns and just ramps amplitude, which our iq_ref ramp reproduces).
    In FOC_ALIGN_SKIP builds **mode 18 carries ISR1 max µs instead** (align progress is
    a constant 253 there); with ALIGN_SKIP=0, mode 18 = align progress (255 done /
    254 abort) and mode 13 = live Vd again. R/deadtime sweeps require `FOC_ALIGN_SKIP 0`.
  - **Post-review additions (same session):** unhalve fix (per-cycle Ik window no longer
    re-clamps to the hardcoded half cap — flash 2125's unchanged ceiling is explained:
    the flag was silently defeated); rolling re-engagement seeds PI_iq.Ik with the
    calibrated BEMF estimate (`FOC_BEMF_FF_NUM 553`, in-situ) so re-throttle while
    rolling doesn't brake-jolt; 180° angle-step wrap fixed; rotation precision ×32.
- Live config: gains 1336/17, ff OFF, decoupling OFF, unhalved Ik, interp ON, step-rotate
  ON, align-skip ON. Mode 17 = live erps/2; modes 13/14/19 = trip snapshots.

## Bench sequence (in order, stop on any failure)

1. **Power-on, wheel free.** No error codes. Mode 15 = 0 (IDLE).
2. **Walk-assist from standstill.** PRE_POSITION should still run (Mode 15: 1→2, Mode 18 ramps to 255). Expect the usual soft start, no new jerk. Startup should reach smooth rotation *faster* than April (3 hall transitions of six-step instead of 10, then interpolated angle).
3. **Throttle, low, free-wheel.** Watch Mode 10 (Iq) and Mode 11 (Id near 0 ± noise). **Then Mode 16: Ik must NOT pin at +64.** If Ik sits near zero at steady speed, BEMF feed-forward is working — the single most important V2 observation.
4. **Top speed, free-wheel.** Should exceed the April build's ceiling (~150-160 erps) despite the still-halved Ik cap, because feed-forward bypasses the cap. If it's dramatically wrong (runaway or much slower), set `FOC_BEMF_FF_NUM` sanity: halve it, reflash, compare — a factor error in my Ψ_PM/ADC scaling would show as proportional over/under-voltage.
5. **Release from speed.** Clean stop via BREAK, **no E7**. Mode 21 must stay ≤ 3 (episodes = value/4 must stay 0; normal standstill alignment does NOT count — the latch is gated out of PRE_POSITION). Repeat 5×. Also check: no end-of-stop jerk (feed-forward keeps carrying BEMF while iq_ref ramps out).
6. **Load test** (brake the wheel by hand/brake gently while throttling). Battery current on display must respect the configured max (envelope active). No E7. **5 Hz tick check:** if periodic ticks appear, compare Mode 20 (iq_ref) vs Mode 10 (Iq): steps visible in Mode 20 → setpoint-side disturbance (quantization/ebike_app); steps only in Mode 10 → plant/angle side. Note which.
7. **Re-enable at speed.** Spin up, release fully (motor disables after BREAK + timeout), re-throttle while the wheel still spins fast. Expect near-immediate smooth pickup, **no brake pulse**: PRE_POSITION runs only ~4 ms (a handful of hall edges) before the abort-on-spin hands off to CLOSED_LOOP. Mode 15: 1 flashes by → 2; Mode 18 jumps to 255. Also try a **rocking start** (rock the pedals back and forth at standstill with assist on): expect the old gentle hall-centered behavior, no violent jerks.
8. **Only after 1–7 pass:** gains. `FOC_KP_SWEEP=1` walks {500/6, 900/11, 1336/17, 2000/25, 3000/38}. With dead-time comp + decoupling + good angle now in place, the derived 1336/17 has a real chance. Best-sounding step wins; record Mode 16/12 per step.

## A/B isolation if something is off

- Rougher under load at speed → suspect decoupling sign (our V/W-swapped frame): `FOC_DECOUPLING_ENABLE 0`, compare. If 0 is smoother, the cross-term signs need flipping — report, don't guess-flip both.
- Chatter/buzz at very low current → dead-time hysteresis: raise `FOC_DEADTIME_I_THRESHOLD` 1500 → 2500.
- Startup worse than April → `FOC_LOWSPEED_INTERP 0` alone now fully restores the pre-V2 PLL (frozen hall-center below 300 rpm AND the 10-transition startup window — the window define is gated on the same flag).
- Any weirdness at re-engagement → `FOC_ALIGN_ABORT_ON_SPIN 0`.

## Known-unverified items (by design, need this bench data)

1. Ψ_PM (14.57 mWb) and Ld/Lq are from a VESC run on a *different* unit — step 3/4 validates Ψ_PM in-situ via Mode 16/12.
2. Decoupling signs assume the V/W-swapped frame behaves right-handed (post-mortem argues it does; step 6 A/B confirms).
3. The 5 Hz tick source — step 6 discriminates.
4. In-situ R disagreement (68 vs 51.4 mΩ) — only matters for gain formula at step 8.
