# lube_sim — host-side plausibility check of the chain-lubrication mode

Built for the 2026-09-13 chain-lube task (latched ~30 erps walk-assist variant,
motor-side only); moved to the v2 trigger on 2026-09-19 (the display requests the mode
explicitly with rx[8] = 9, contract §Chain-lube v2). Log entries:
`ebike-docs/active/motor/log.md`, 2026-09-13 and 2026-09-19.

## What is real firmware code (compiled, not re-typed)

The chain-lube block of `ebike_app.c` — `walk_assist_regulate_duty()`,
`apply_chain_lube()`, `chain_lube_blocked()`, `chain_lube_latch()`,
`chain_lube_stop()`, `chain_lube_frame_update()`, `chain_lube_held()`,
`chain_lube_control_update()` — is extracted verbatim at
build time between the `// --- chain-lube begin ---` / `// --- chain-lube end ---`
markers into `chain_lube_extract.inc` (the build fails if the markers move), together
with every `CHAIN_LUBE_*` / `WALK_ASSIST_*` constant from `main.h` / `common.h`.

## What is modeled (`harness.c`) — deliberately crude

This checks the **logic** of the lock / unlock / auto-stop rules against the
firmware's own frame and tick scheduling. It is not a motor model:

- motor speed: first-order (τ 0.15 s) toward a no-load speed linear in duty
  (30 erps at duty ≈ 28, the BEMF estimate behind `CHAIN_LUBE_DUTY_CYCLE_MIN`),
  minus a load term; a "hand on the wheel" pins it at 0. The PLL reading 0 below
  ~20 erps (`motor.c` `RPM_LOW_SPEED`) is modeled, optional ±3 erps jitter too.
- |Iq|: 1 A no-load plus 2.5 A per unit of load, x5 on the wire.
- display stand-in: a periodic frame every 4 ticks with the walk bit and rx[8] (9 while
  the display's lube request is latched, else the normal riding mode), and the
  lube → walk → last-normal-rx[8] riding-mode decision of the periodic case (its
  cruise arm is not replicated; the last-normal tracking itself is in the real block); the
  gesture is "walk bit set, request set while it is, walk bit cleared".

Bench truth (does 30 erps need duty ~28? what is the real no-load |Iq|?) comes from
the wheel-lifted checklist in the log entry, not from here.

## Run

    make run        # < 1 s; exits non-zero on any failed check

Scenarios: nominal run to the 180 s timeout with no false trip; no latch without the
request; an unexpected 9 (no walk, since boot, rising together with the walk bit) is
inert and the last normal riding mode applies; every unlock trigger from a settled
state (brake, cadence, virtual + ADC throttle, error, PWM off, request dropped, walk
re-engaged, rolling, test mode) with no error bit set by the stop; a held 9 never
re-latches after a motor-side stop while a fresh rising edge does; request-drop unlock
timing; a request rising while an unlock input is active (cadence, brake) is refused
for good and only a fresh edge latches; stall after settle and during the approach;
partial load and light drag after settle; wheel already loaded at latch; approach
from below; descent time. `out/traces.csv` has the per-tick trace of each scenario.
