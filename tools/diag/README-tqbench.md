# The pedal-torque replay bench (tools/diag; ebike-docs active/proposals/pedal-torque-ripple.md)

1. Build: `make tqbench_replay tqbench_gen` (today's torque code is extracted verbatim from ebike_app.c / common.c / systick.c at build time); `make tqbench` runs the bench's own checks and mutants.
2. A recording goes in as the recorder's dump (hubmon2's `tqrec dump`, or the pitstop's region file): `python3 -I tqbench.py DUMP --block N --scen steady|step|root|stoppush|stop|ramp --rpm R --events push=MS,ev=MS,end=MS` (block ms, read from `tqrec_decode.py --out`'s CSV; the block holds no road speed - the events are named by the session's order).
3. STROKES is the kind for the bench (10 ms means, edges to 1 ms, the 25 ms live values); EDGES gives the ring's own samples (exact from the 21st) but no live value and nothing between edges.
4. First line: the replayed live norm against the block's own (NOT exact by construction: the block holds 10 ms means of the unfiltered ADC, not the 1 ms filter at the call's ms; the residual is printed). Then the table: one row per candidate (REF = today's code replayed; T / W / A / B = tqbench_cand.h).
5. Columns: the mean against the true mean (no truth: the block's own t8, linearised [est]), the ripple peak to peak / mean, the first stroke 50 / 90 %, and per scenario the step's 50 / 90 %, the root's height / delay / linger, the drop to 10 % for good (Part A's bounds beside it), the 35-65 rpm bump.
6. Modelled rides (MODEL, NOT HIS LEGS): `./tqbench_gen strokes|edges SCEN OUT.img TRUTH.txt`, then `tqbench.py OUT.img --truth TRUTH.txt`: adds the full-input check (must read EXACT), the firmware's own row (FW) and the true Nm.
7. A candidate is a set of four functions in tqbench_cand.h (reset, ms, out); the readings chosen for each are written at its top.
8. Doubles, no cost model: for comparing designs, not for flashing.
