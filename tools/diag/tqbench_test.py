#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqbench_test.py - the replay bench's own plumbing tested (README-tqbench.md), on modelled rides recorded by the real
recorder (tqbench_gen: Part A's wave through today's torque code and tq_rec.c).

    python3 -I tqbench_test.py ./tqbench_gen ./tqbench_replay [--mutants]

THE CHECKS, on four blocks (STROKES steady 60 rpm from the dead spot, stop at 60, step x2 at 30; EDGES step x2 at 60):
- the full input (every ms's ADC, edge, reset and call at its ms) through the engine equals the firmware's own live
  norm, noExpo and delta at EVERY call (the reference is today's code, verbatim);
- STROKES, from the block alone: the call phase fitted equals the true one; no period's call count differs; the
  replayed live norm equals the block's own at >= 80 % of the calls, within 1 at 99 %, within 6 at every call; the
  replayed delta equals the firmware's at >= 95 % of the calls; the stop's drop (REF) equals the firmware's;
- EDGES: the ring's samples given (>= 370), the full input exact; the ring (its sum and count) after EVERY sample
  from the 21st equals the firmware's at the same ms (EDGES holds the ring's own samples, but not the block's first
  edge's: the first turn is rebuilt); the replayed delta equals the firmware's (nearest call) at >= 85 %;
- the candidates: T's steady mean equals the firmware's to 0.2 Nm; at 60 rpm W's ripple is below T's + 25 points and
  A / B ride above the true mean (> 1.15: the literal "rise wins" and the uncorrected envelope - a property the bench
  must show, not a pass mark for them).
THE MUTANTS (--mutants): the reference mutated (the live norm's range target, the >= 100 branch's threshold, the 1 ms
filter) - the exact-replay check must FAIL; the bench's plumbing mutated (the call period 25 ms, the reset at the 10 ms's
first ms, the edge's ms dropped, the phase not fitted, EDGES' sample one edge late). Each must be killed.
The mutants' copies live under ~/.cache/osf-mutate and are removed through safe_rm (the one way).
"""
import contextlib, importlib.util, io, os, shutil, subprocess, sys, tempfile, time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402

BLOCKS = [("strokes", "steady:60:20:160"), ("strokes", "stop:60:20"), ("strokes", "step:30:20"), ("edges", "step:60:20")]


def load(path):
    spec = importlib.util.spec_from_file_location("tqb_%d" % id(path), path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def run_one(mod, img, truth, replay):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            mod.main([img, "--truth", truth, "--replay", replay])
        except SystemExit as e:
            return None, "exit: %s" % e
    return dict(mod.LAST), buf.getvalue()


def checks(mod, files, replay, quiet=False):
    bad = []
    for (kind, scen), (img, truth) in zip(BLOCKS, files):
        r, out = run_one(mod, img, truth, replay)
        tag = "%s %s" % (kind, scen)
        if r is None:
            bad.append("%s: %s" % (tag, out))
            continue
        if not r.get("full_exact"):
            bad.append("%s: the full input is not exact (the reference differs from the firmware)" % tag)
        m = r.get("metrics", {})
        fw, ref = m.get("FW (today, the firmware)"), m.get("REF (today, replayed)")
        same, n = r.get("ref_same", (0, 0))
        if kind == "strokes":
            lv = r["live"]
            if r["phase"] != r.get("true_phase"):
                bad.append("%s: the fitted phase %d, not the true %s" % (tag, r["phase"], r.get("true_phase")))
            if lv["bad"]:
                bad.append("%s: %d periods' call counts differ" % (tag, lv["bad"]))
            if lv["exact"] < 0.80 * lv["calls"] or lv["p99"] > 1 or lv["max"] > 6:
                bad.append("%s: the live residual: exact %d of %d, 99 %% <= %d, max %d" % (tag, lv["exact"], lv["calls"], lv["p99"], lv["max"]))
            if same < 0.95 * n:
                bad.append("%s: the replayed delta equals the firmware's at %d of %d" % (tag, same, n))
            if scen.startswith("stop") and fw and ref and fw.get("drop") != ref.get("drop"):
                bad.append("%s: the drop replayed %s, the firmware's %s" % (tag, ref.get("drop"), fw.get("drop")))
        else:
            if r.get("samples", 0) < 370:
                bad.append("%s: %s of the ring's samples given" % (tag, r.get("samples")))
            if same < 0.85 * n:
                bad.append("%s: the replayed delta equals the firmware's at %d of %d" % (tag, same, n))
            rs, rn = r.get("ring_same", (0, 0))
            if not rn or rs != rn:
                bad.append("%s: the ring after each sample equals the firmware's at %d of %d (must be all)" % (tag, rs, rn))
        if scen.startswith("steady") and fw:
            t, w, a, b = (m[k] for k in ("T full-turn mean", "W cadence window", "A crossfade", "B envelope"))
            if abs(t["mean"] - fw["mean"]) > 0.2:
                bad.append("%s: T's mean %.2f, the firmware's %.2f" % (tag, t["mean"], fw["mean"]))
            if w["ripple"] is None or w["ripple"] > t["ripple"] + 25:
                bad.append("%s: W's ripple %s" % (tag, w["ripple"]))
            if a["ratio"] < 1.15 or b["ratio"] < 1.15:
                bad.append("%s: A / B do not ride the peaks (%.2f / %.2f)" % (tag, a["ratio"], b["ratio"]))
        if not quiet:
            print("tqbench_test: %-22s %s" % (tag, "ok" if not [x for x in bad if x.startswith(tag)] else "FAIL"))
    return bad


# (name, file, old, new, nth occurrence or 0 = the only one)
C_MUTANTS = [
    ("the reference: the live norm's range target 159", "m47w_torque_extract.inc",
     "ui16_TorqueDeltaADC_norm = ((uint32_t)(ui16_adc_torque - ui16_adc_pedal_torque_offset) * ADC_TORQUE_SENSOR_RANGE_TARGET) /ui16_adc_pedal_torque_range ;",
     "ui16_TorqueDeltaADC_norm = ((uint32_t)(ui16_adc_torque - ui16_adc_pedal_torque_offset) * 159u) /ui16_adc_pedal_torque_range ;", 2),
    ("the reference: the >= 100 branch at 40", "m47w_torque_extract.inc",
     "#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX 100", "#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX 40", 0),
    ("the reference: the 1 ms filter 1:1", "m47w_adcf_extract.inc",
     "( ui16_adc_torque_raw + (ui16_adc_torque_filtered<<1) + ui16_adc_torque_filtered) >> 2",
     "( ui16_adc_torque_raw + ui16_adc_torque_filtered) >> 1", 0),
]
PY_MUTANTS = [
    ("the bench: the call period 25 ms", "CALL_MS = 26", "CALL_MS = 25"),
    ("the bench: the reset at the 10 ms's first ms", "reset.add(pi * 100 + w * 10 + 9)", "reset.add(pi * 100 + w * 10)"),
    ("the bench: the edge's ms dropped", "edge[pi * 100 + w * 10 + (b & 15)] = 1", "edge[pi * 100 + w * 10] = 1"),
    ("the bench: the phase not fitted", "    for ph in range(CALL_MS):", "    for ph in range(1):"),
    ("the bench: EDGES' sample one edge early", "                samples[t] = smp", "                samples[t - dt] = smp"),
]


def nth_replace(s, old, new, nth):
    if nth == 0:
        if s.count(old) != 1:
            return None
        return s.replace(old, new)
    i = -1
    for _ in range(nth):
        i = s.find(old, i + 1)
        if i < 0:
            return None
    return s[:i] + new + s[i + len(old):]


def main(argv):
    gen, replay = os.path.abspath(argv[1]), os.path.abspath(argv[2])
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="tqbench-%s-" % time.strftime("%Y%m%d-%H%M%S"), dir=base)
    rc = 1
    try:
        files = []
        for i, (kind, scen) in enumerate(BLOCKS):
            img, tr = os.path.join(root, "b%d.img" % i), os.path.join(root, "b%d.txt" % i)
            r = subprocess.run([gen, kind, scen, img, tr], capture_output=True, text=True, timeout=120)
            if r.returncode:
                print("tqbench_test: the generator failed:\n" + r.stdout + r.stderr)
                return 1
            files.append((img, tr))
        print("tqbench_test: modelled rides (MODEL, NOT HIS LEGS) recorded by the real tq_rec.c, replayed")
        mod = load(os.path.join(HERE, "tqbench.py"))
        bad = checks(mod, files, replay)
        for b in bad:
            print("FAIL " + b)
        if bad:
            return 1
        if "--mutants" in argv:
            alive, n = [], 0
            repo = os.path.realpath(os.path.join(HERE, "..", ".."))
            for mi, (name, fn, old, new, nth) in enumerate(C_MUTANTS):
                n += 1
                d = os.path.join(root, "c%d" % mi)
                os.makedirs(d)
                src = open(os.path.join(HERE, fn)).read()
                m = nth_replace(src, old, new, nth)
                if m is None:
                    print("tqbench_test: mutant '%s': its text is not found - the list is stale" % name)
                    return 2
                open(os.path.join(d, fn), "w").write(m)
                for f in ("tqbench_replay.c", "tqbench_ref.h", "tqbench_cand.h"):     # a quoted include looks in the
                    shutil.copyfile(os.path.join(HERE, f), os.path.join(d, f))         # includer's folder first
                exe = os.path.join(d, "tqbench_replay")
                cc = subprocess.run(["gcc", "-O1", "-w", "-DDIAG_HOST", "-I", d, "-I", os.path.join(HERE, "..", "lead_sim", "stubs"),
                                     "-I", repo, "-I", HERE, "-o", exe, os.path.join(d, "tqbench_replay.c"), "-lm"],
                                    capture_output=True, text=True, timeout=120)
                why = ["did not build: %s" % cc.stderr[:80]] if cc.returncode else checks(mod, files, exe, quiet=True)
                print("tqbench_test: mutant %-52s %s" % (name, ("killed (%s)" % why[0][:90]) if why else "ALIVE"))
                if not why:
                    alive.append(name)
            src = open(os.path.join(HERE, "tqbench.py")).read()
            for mi, (name, old, new) in enumerate(PY_MUTANTS):
                n += 1
                if src.count(old) != 1:
                    print("tqbench_test: mutant '%s': its text is not found exactly once - the list is stale" % name)
                    return 2
                p = os.path.join(root, "mut%d.py" % mi)
                open(p, "w").write(src.replace(old, new))
                try:
                    why = checks(load(p), files, replay, quiet=True)
                except Exception as e:
                    why = ["raised %s" % e.__class__.__name__]
                print("tqbench_test: mutant %-52s %s" % (name, ("killed (%s)" % why[0][:90]) if why else "ALIVE"))
                if not why:
                    alive.append(name)
            print("tqbench_test: %d mutants, %d killed" % (n, n - len(alive)))
            if alive:
                return 1
        print("tqbench_test: ALL OK")
        rc = 0
    finally:
        if not safe_rm.remove_tree(root, base):
            print("tqbench_test: the removal of %s was REFUSED or failed (above)" % root)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
