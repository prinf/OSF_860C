# OSF_860C for TSDZ8: a personal, experimental fork

This is a personal fork of [mstrens/OSF_860C](https://github.com/mstrens/OSF_860C). That project is the open-source
firmware for the Tongsheng TSDZ8 mid-drive motor controller (Infineon XMC1302), used with an 860C display. This fork
is developed for one bike.

**Upstream's own README, with the full instructions for flashing, wiring the J-Link and setting the parameters on the
display, is kept unchanged in [README.upstream.md](README.upstream.md).** Read it first. Parts of it do not apply to
this fork's working branch; this page says which.

## What this fork is about

The aim is a smoother and quieter drive, built in small steps that are each measured on the bike. The long-term
goal is real field-oriented control. A first attempt at it is parked on branch `foc_v2`. The current work instead
adds measurement and control step by step on top of upstream's controller, and keeps only what a ride record shows
to work.

What exists today on the working branch `diag_round1`, beyond upstream:

- **Diagnostics in the controller:**
  - ride records and trip pages saved to flash (`diag_*.c`);
  - an identity string in every image;
  - a diagnostics frame (type 5) for a display that asks for it;
  - host tools under [`tools/diag`](tools/diag/README.md): a dump decoder, unit and integration tests run on a PC
    against the firmware's own source, and a mutation test of the control code.
- **Control, chosen per build variant (see below):**
  - an Id current regulator (`foc_act.h`);
  - a "release" regime above the motor's base speed (`foc_rel.h`);
  - a phase-current trip with a session latch (`phase_trip.c`);
  - a torque law (`tq_lim.h`): a ceiling on the q-axis current with a stall rule, and a recording-only mode;
  - the pedals' demand in Power mode as an input to that law. It is in the code; acting on it (mode 3) has **not**
    been ridden yet.
- **From the earlier daily branch `local_test6_with_pll`:**
  - a linearized torque-sensor reading;
  - a chain-lubrication mode (requested from the fork's display);
  - several fixes: hall sensor and PLL handling, motor enable after errors, cruise, the throttle range, battery
    current and E07 handling.
  - Commit messages give the details.

Not done: real field-oriented control, the acting pedal-assist mode of the torque law, and a calibration of motor
current against an independent meter.

## Status and warnings

- **Experimental.** It is tested on one bike only: a TSDZ8 with a 48 V pack (13S, 54.6 V full) and an 860C display. No
  other motor, controller revision, battery or display has been tried.
- **It changes how motor current is controlled and where the limits act.** A wrong build or setting can damage the
  motor, the controller or the battery, or cut assist while riding.
- **No binaries are published from this fork's branches, on purpose.** The `.hex` files in `files_to_flash/` are
  upstream's, from upstream's code. They are not builds of this fork.
- To use it you build it yourself, flash it with a J-Link (see upstream's README for the wiring and the warning about
  powering the controller from two sources), and you must be able to flash a known-good image again.
- No warranty: see the licence. Riding with modified motor firmware is your own risk and may not be legal where you
  ride.

## Display firmware

The fork's own display firmware (a fork of mbrusa's 860C firmware) is **not published yet**. With mbrusa's stock 860C
display firmware **20.1C.5-1**, the version upstream's README links, this motor firmware runs and can be ridden:

- The display accepts it. The motor reports firmware 0.21.61, and the stock display requires 0.21.x with patch 43 or
  later. The frame lengths and checksums are unchanged.
- **Some numbers are different:**
  - battery current, power and Wh read about 7 % lower, because the motor reports measured amps (a corrected scale);
  - human power comes from the linearized torque reading.
- **Some fields of the Technical menu are wrong:**
  - "ADC torque boost" and "ADC battery current" show values that mean something else now;
  - the "Motor FOC" field is misleading when "Coast brake ADC" is set to 15.
- **Not available with the stock display:**
  - the chain-lubrication mode;
  - switching the debug telemetry live;
  - the active-limit, motor-current and stress readouts;
  - the diagnostics screens and records.
- The newer stock release **20.1C.5-2** reads several bytes differently for this motor's version number. It is
  untested with this fork and will most likely show wrong values. Use 20.1C.5-1.
- The SW102 display has not been tried with this fork.

## Branches

| branch | what it is |
|---|---|
| `diag_round1` | **the working branch.** The name is historical: it began as the first round of diagnostics and became the line all work continues on |
| `local_test6_with_pll` | the previous daily branch (to 2026-11-14), on which `diag_round1` is built |
| `foc_v2` | a parked field-oriented-control experiment, kept for reference |
| `main`, `test6_with_pll`, `test6_with_pll_for_pull` | already on this fork before: upstream's branches with the owner's first changes on top (`main` 4 commits, 2026-01-04; `test6_with_pll` 10, to 2026-04-16, continued in `local_test6_with_pll`; `test6_with_pll_for_pull` 6, prepared for a pull request to upstream) |

## Building

See [BUILD_INSTRUCTIONS.md](BUILD_INSTRUCTIONS.md) (Linux, ModusToolbox). Choose the image with `VARIANT=`:

- `make build CONFIG=Release` builds `ride`.
- `VARIANT=reg-rel-limit-on` is the image ridden on the author's bike (build id 373).
- The other variants, `stand` among them (stand only, never for the road), are listed at the top of the
  [Makefile](Makefile).
- Every image carries its build id and variant in an identity string; `tools/diag/ident.py` prints it from a `.hex`.

The build stops when the board's generated configuration sources (`bsps/.../config/GeneratedSource`) are not the
committed ones, as can happen on the first build of a fresh clone; run the two commands its message prints, then build
again.

The host tests run with `make -C tools/diag test`. They need gcc and Python 3, no hardware.

## How this was built

This fork is developed by its owner together with AI coding agents. The code, the tests and most commit messages were
written through them. Changes are reviewed by a second, independent agent and checked on the owner's test stand
before they are ridden.

Comments and commit messages refer to task ids (M…, "M34") and to "the hub" or "ebike-docs". That is the owner's
private notes repository, where the tasks, measurements and reviews are kept. Those references are left as they are;
the notes themselves are not public.

## History note

On 2026-12-08 the local repository was lost by accident before its newer work had ever been pushed. It was rebuilt the
same day from an older clone (history up to 2026-11-16), the surviving source trees and the recorded commands:

- the work from 2026-11-16 to 2026-12-07 is in four snapshot commits;
- each later commit is a replay that names the lost commit id ("was …").

Every firmware image recorded before the loss was rebuilt from the new history and is bit-identical.

## Licence

The firmware is free software under the **GNU General Public License version 3** ([LICENSE](LICENSE); the lineage and
the third-party licences are also in [NOTICE](NOTICE)). It descends from:

1. the TSDZ2 Open Source Firmware by casainho and contributors ("Copyright (C) Casainho, Leon, MSpider65 2020 …
   Released under the GPL License, Version 3", kept in the headers of `main.c`, `motor.c`, `ebike_app.c`,
   `common.c` and their headers);
2. mbrusa's TSDZ2 firmware for the 860C display;
3. mstrens' port to the TSDZ8 (upstream of this fork);
4. this fork.

Code files added by this fork carry `SPDX-License-Identifier: GPL-3.0-only`, matching the "Version 3" of the original
headers.

Third-party code in this repository keeps its own licence:

- the Infineon / Cypress board support package in `bsps/`: Apache-2.0 (`bsps/.../LICENSE`; the linker scripts are
  under the Boost Software License, as their headers say);
- SEGGER RTT (`SEGGER_RTT*`): SEGGER's BSD-style licence in the file headers;
- ModusToolbox libraries: not in this repository; `make getlibs` fetches them under their own licences.

The following came with upstream and state no open licence:

- `ProbeScope/` ("Copyright 2016 Micrium, All rights reserved");
- the `uc_probe_*.wspx` workspace files;
- the PDF manuals in `Doc/`.

## Credits and support

- **mstrens**: the TSDZ8 port this fork is built on. If this work is useful to you, support him:
  [![](https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/donate/?hosted_button_id=AD6HTLE53YDXW)
  This fork takes no donations.
- **mbrusa (emmebrusa)**: the TSDZ2 860C firmware and the display firmware.
- **casainho and the TSDZ2 OSF contributors**: the original open-source firmware.
- The Endless Sphere forum threads named in upstream's README.

**Problems with this fork:** please open an issue on this repository
([prinf/OSF_860C](https://github.com/prinf/OSF_860C/issues)), not on upstream's tracker or the forum threads.
mstrens is not responsible for this fork's changes.
