# tools/: which checks run when

**Every change: `make -j14 test` in tools/diag.** About 55 s; it must exit 0. It covers:

- the diag host tests;
- lube_sim's rx[8] check;
- `feel_smoke`, which builds and runs once feel_sim, pll_sim, limit_sim, slip_sim and thr_guard;
- `tools_smoke`, which:
  - runs hall_cure_sim and trim_proof, each with its own verdict;
  - runs lead_sim to its end, with output in build/tools_test/lead_sim, cleared each run;
  - builds mode_trace and foc_host's l1w.

**When the code they mutate changes (one mutant per core):**

| Suite | Where |
|---|---|
| `mutate_rel`, `l2_mut`, `l2_glue_mut`, `fv_race_mut` | tools/diag |
| `hall_cure_mut`, `hall_shadow_mut` | tools/feel_sim |

These take minutes, so they are not in `make test`.

**By hand, never in `make test`:**

- **`foc_v2_refs`** (tools/diag) refreshes the vendored foc_v2 references.
- **`isr_path.py`** (tools/diag) gives the longest ISR path of one .elf.
- **`shiftproof.py`** (tools/diag) proves two .hex files differ only by a shift.
- **The tools/foc_host `*.py` scripts** are capture analyses and model studies that need captured data; they have nothing to assert.
- **Running mode_trace and l1w:** mode_trace compares one trace across commits, and l1w is a model study. The test only builds them.

**Image identity:** every image id must rebuild bit-identical for a change that is meant to leave images alone. Build them in parallel, one fresh tree per image, on disk; see the motor log for M45.
