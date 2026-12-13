# The throwaway sketches of H (NEVER FLASH, never offer, never merge)

Counted on the emulator for the proper-structure plan; the numbers are in the acting plan's 16e (sketch 1), 16l
(sketch 2) and 16n (sketch 3) (`ebike-docs/research/foc/l2-acting-plan-2026-12-13.md`).

All three diffs are against `motor.c` (and `rec_ring.h`) of act-1 at 2178381 (step 5, `act1-step5-staged`).

- `hsk1-motor.c.diff`: sketch 1. ISR1 becomes H: ISR1's head, then ISR0's body inlined, the transfer request, the
  wheel, the rest, and the flash pass every 4th period at the tail. Made by `hsk_edit.py`, counted by
  `hsk_count.py`: the trips at 258, the transfer at 455 (605 at the start path).
- `hsk2-motor.c.diff`: sketch 2, H in its real order (16g):
  - the tick first;
  - the edge work and the slow work after the transfer;
  - labels in the tail.

  Made by `hsk2_edit.py` + `hsk2_labels.py` on sketch 1, counted by `hsk2_count.py`: the trips at 161, the transfer
  at 347 plain / 369 hall-edge / 497 start path.
- `hsk3-over-hsk2.diff`: sketch 3, H at -O2 (`optimize("O2")`). The recorder's ring is cut by 1,000 B ONLY so that
  it links. Counted by `hsk2_count.py`: the transfer at 371 / 395, so slower than -Os.

**To rerun:**
1. Check out 2178381 in a scratch tree.
2. Make `libs/mtb.mk`'s shared path absolute.
3. Apply a diff.
4. Build with:

   ```
   make build CONFIG=Release VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1 LATCH373=1 CAP_PHASE_OUT=1 LOOP=1 ACT=1 CY_GETLIBS_SHARED_PATH=<dir holding mtb_shared>
   ```
5. Run `python3 -I hsk2_count.py <the -m44-act elf>`. The scripts import `tools/diag/isr_cycles.py` from a fixed
   path: edit `sys.path` to your tree.

The counted trees were built from the step-5 index before the `frozen` -> `held` rename and the FV-block nesting
(token-neutral; not in `motor.c`).
