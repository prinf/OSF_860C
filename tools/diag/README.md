# tools/diag — diagnostics (branch `diag_round1`)

Host tools for the measurement build (`DIAG_BUILD` in `main.h`). Not part of the
firmware image (`.cyignore` excludes `tools/`). Hub task and contract: ebike-docs
`active/motor/tasks.md` ("Diagnostics round 1") and `specs/display-motor-contract.md`
("DIAG frame, type 5").

| file | what |
|---|---|
| `harness.c` | compiles the firmware's `diag_analysis.c` unchanged (`-DDIAG_HOST`), feeds it synthetic three-phase currents and checks: right frame \|mean\| well above ripple, mirrored frame mean ≈ 0, for both senses of the current vector, both rotation directions, 40–250 erps, decimation 1–16, amplitude 25–1500 raw counts (+ a clipping case), with noise; integer results = a double recomputation (no overflow); slice size does not change results; a dead channel shows in P4 / P1.9; quality flags. Writes a region image. |
| `decode.py` | a flash dump of the capture region → per slot: header, validity (magic + CRC), CSV of the samples, the page values recomputed from the samples with the firmware's integer arithmetic and compared with the stored (photographed) ones. Plain Python 3. |
| `balance.py` | saved slots → the voltage the daily drive applied (rebuilt from `motor.c`'s table, arithmetic and timing) against the measured current and a motor model: means over whole electrical periods in the firmware's frame, all six channel-to-leg assignments, tables for the two possible ones (A, B), the residual without rotation, and with `--fit` the rotation δ, counts/A, resistance and dead-time loss fitted over several captures. Its assumptions are printed at the top of its output. Plain Python 3. `balance.py --help` has the command that reproduces table 1.3 of the hub's `research/foc/shadow-second-analysis-2026-12-04`. |
| `outstage.c` | host test of a FOC output stage: for every angle, lead and duty, "Park the daily vector → inverse Park → SVM → leg assignment" against the daily table's compare values. Park code from this branch's `motor.c`, inverse Park and SVM from branch `foc_v2`, all extracted verbatim; the leg assignment is derived for A and B. Nothing of it is in the firmware. |
| `peak_test.c` | host test of the observe-only logic, firmware files unchanged: phase-current peak-hold and level counters (`diag_peak.h` / `.c`: never counts at or below a level, two in a row only on the same channel, rail rule, 2 million random samples against the plain rule), the release detector (`diag_trig.h`), the ring rotation (`diag_analysis.c`), and the interrupt-side trigger code extracted from `diag.c`, run end to end. |
| `ident.py` | which build an image is, without hardware: prints the identity string of a `.hex` / `.elf` (build id, variant, wheel-speed source) and checks it against the variant in the file name. Builds 1–4 carry no string. |
| `glue_test.c` | (M19f) `systick.c` compiled whole on the host with the reg-hold image's regulator (stubs of `tools/lead_sim/stubs`) and `foc_act.c`'s ride objects: the fast-cut window of `foc_rec_tick` at every phase of its roll-over, M19a (a session latch puts the lead trim in mode 1, against the same run in mode 1 and without the latch), the `act_in` glue of `update_lead_angle` and the start rule's caller. No grep guards: it tests by behaviour. |
| `Makefile` | `make test` = output-stage test + peak / trigger test + harness + a format 2 and a format 1 region image through `decode.py --check` + `balance.py` on the format 2 image. `sin_table`, the SVM table and the Park code (motor.c), `crc16` (common.c), the trigger code (diag.c) and the `foc_v2` functions are extracted verbatim. The two `foc_v2` extracts are also kept as `foc_v2_park.ref` / `foc_v2_inverse_park.ref` (M19f): without git or the branch (a `git archive` export) those are used and the run prints a NOTE; with the branch, a stale copy is named (`make foc_v2_refs` refreshes it). |

## Reading the dump at the laptop

Battery disconnected, J-Link powering the controller as for flashing. Device name to be
confirmed in J-Link's list (log it):

```
JLinkExe -device XMC1302-0064 -if SWD -speed 400 -autoconnect 1
halt
savebin full_flash.bin 0x10001000 0x10000
savebin capture.bin 0x1000C000 0x5000
exit
```

That address is for builds 111 / 112 / 114 and later (M16: the region is
0x1000C000–0x10010FFF, the end of the flash). **Builds up to 107 / 108 / 110:
`savebin capture.bin 0x1000A000 0x5000`** (region 0x1000A000–0x1000EFFF). `decode.py`
reads either dump and prints the flash addresses of the layout the dump's newest build
used. A build with the new layout does not find what an older build saved (it lies
0x2000 lower): read the old region out before flashing across the change.

Always dump before reflashing anything: whether the flashing tool erases the
diagnostics region is unverified.

```
python3 tools/diag/decode.py capture.bin --out decoded
```

Dump formats (header field `version`; `decode.py` and `balance.py` read both):

- **1** — builds 1 and 2 (`DIAG_BUILD_ID`). Duty and lead only at both ends of the window.
- **2** — build 3. Each record also carries the duty step ISR0 used in that PWM cycle
  (256 = 100 %), in the 8 bits that are 0 in format 1: word 0 bit 15 = duty bit 7,
  word 1 bits 13–15 = duty bits 4–6, word 2 bits 12–15 = duty bits 0–3. Header bytes
  160–199: `ui16_lead_total_q8_8` at records 0, 64 … 960 (16 × uint16), pack voltage
  (mV, uint16), lead trim `ui16_lead_corr_q8_8` (uint16) and battery current (ADC
  steps, uint8) at the end of the window, 3 bytes 0. Everything else as format 1.

From build 5 / 6 on, header bytes 198–199 (`trig_aux`, 0 before): for trigger 2 the delay
in ms between the motor start and record 0; for trigger 4 (throttle release, a ring
capture put in chronological order before it is analysed or saved) the index of the
first record after the trigger. Header version stays 2.

## Build variants and identity (from build 5 / 6)

```
make build CONFIG=Release                 # ride:  build id 10, real speed sensor, present lead trim
make build CONFIG=Release VARIANT=stand   # stand: build id 9, wheel speed from the motor - STAND ONLY
make build CONFIG=Release VARIANT=trim    # trim:  build id 12, as ride but starts with the CORRECTED lead trim
python3 tools/diag/ident.py build/tsdz8_for_GPIO_TEST/Release/<file>.hex
```

The variant is written to the generated `diag_variant.h` (rewritten only when it
changes, so the objects that depend on it are rebuilt exactly then), is part of the
artifact name (`…-ride.hex` / `…-stand.hex`) and of a string inside the image.
`DEFINES=DIAG_DERIVED_WHEEL_SPEED=…` is refused at compile time.

## Peak-hold table and trigger configuration (RAM, by address from the map file)

- `lead_trim_mode` (1 byte) and `lead_trim_obs` (`lead_trim_obs_t`, 16 bytes, `lead_trim.h`):
  the lead-trim mode (0 present trim, 1 none, 2 corrected) and what the corrected trim
  sees. Constants, envelope and "why not" codes: `lead_trim.h`. Host proof:
  `tools/lead_sim`, `make trim_proof && ./trim_proof`.
- `foc_shadow` (`foc_shadow_t`, 132 bytes, `foc_shadow.h`; builds 47 / 48 / 50 and later, not in the ride images from image 1: `DIAG_SHADOW_OUT`): the
  FOC shadow, observe only. Once per millisecond one sample latched by ISR1 is turned
  into the rotor frame with the vector the drive applied; recorded is the value a current
  regulator's integrator would have to hold (I_f). `enable` (offset 4) is the switch: 0 =
  off, and ISR1 then no longer fills the latch. `last_in` (offset 16, 28 bytes) and
  `last_out` (44, 16 bytes) are one sample with everything it was computed from:
  `./shadow_test <the 28 bytes as 56 hex digits>` prints what the host computes from it,
  to compare with `last_out` bit for bit. Window means of 1024 samples at offset 60.
  Per speed x load cell the sums go into the ride record. Host test: `shadow_test.c`.
- `diag_peak` (`diag_peak_t`, 240 bytes, `diag_peak.h`; 168 bytes before build 47): per channel the
  largest |raw − zero|, samples by band (above 650 / 800 / 1200 / 1400 / 1600 / 1800 counts)
  and at a rail, and how many followed one of the same kind on the same channel. Observe
  only: ISR1 only tests, the update runs in PendSV. Cleared by every accepted Rest,
  Capture or Arm start. Off (`refill`, offset 238, = 0) until the firmware has left "not
  initialised"; then at most `refill` = 2 updates between two 1 ms ticks, for any input.
  `ringed` (24) counts every sample that was not quiet, `updated` (28) those that are in
  the peaks and counters: with `ringed − updated` large the table is a sample of 2 per
  millisecond, not a complete count.
- `diag_ride` (`diag_ride_t`, 512 bytes, `diag_ride.h`; builds 31 / 32 / 34 and later): the
  ride summary - sums since power-on of time, battery reading, reading x voltage, speed
  and duty, lead-trim states, the corrected-frame Id / Iq in a 4 x 3 grid of speed and
  battery bands, health, and (from 35 / 36 / 38) the reset reason of this start-up.
  Stepped at 200 Hz, observe only. From builds 35 / 36 / 38 (`diag_store.h`): one record
  per save in one of seven places of 512 bytes, offset 0x4200-0x4FFF of the region - from builds 47 /
  48 / 50 four places of 768 bytes (the record also holds the FOC shadow's cells and the
  phase-peak totals for six bands) - each with its power-on session and a save number; written by itself after 5 s at a stop (first after 2 s of drive-on
  time, then after every 10 s more) and before the capture by the display's Save. A save
  never writes over the running session's newest record, so power may fail at any page.
  Read 0x5000 bytes from the start of the region (above) to have all places in the dump; `decode.py` lists
  them newest first (also a 512-byte file read from RAM at `diag_ride`). Host tests:
  `ride_test.c` (the sums), `store_test.c` (the store: power loss and page failures at
  every page, command replay after a reset, the rider starting during a save).
- `diag_trig_cfg` (`diag_trig_cfg_t`, 8 bytes, `diag.h`): what Arm start arms. All
  defaults = the contract. `arm_mode` 1 = ring capture around a throttle release;
  `start_delay_ms` = delayed start window; `decimation` overrides the display's value.

Region layout: two slots of 33 pages × 256 bytes. Page 0 of a slot is the header
(`diag_header_fields_t` in `diag_analysis.h`; CRC16 of `common.c` over header bytes
0..253 and the 8192 data bytes, stored in bytes 254..255), pages 1..32 are 1024
records of 8 bytes: raw I1 (Iu) + hall pattern in bits 12–14, raw I2 (Iv) + drive
enabled in bit 12, raw I3 (Iw), angle `ui16_angle_for_id_prev_q8_8` (no lead, no
`cordic_offset`). The stored angle is one PWM step newer than the voltage behind the
sampled current.
