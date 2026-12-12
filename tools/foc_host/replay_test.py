#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""replay_test.py - replay.c and replay.py tested on records whose answer is known (no bike data needed):

THE MODEL'S OWN RECORDS (l1w with L1W_PWMRAW: today's drive on plant 0, a load step at 100 and at 200 erps), three
windows of 256 records each (before, at and after the step). Lines, written before the first run:
  1. the replay's Id / Iq of every record equal the model's own in the loop's frame within 0.10 A (12-bit counts);
  2. with no fault, neither rule fires, and the voltage stays under half its level from record 40 on;
  3. the loop's duty, asked for what it measures, within 8 steps of the record's on average, 12 rms (a fit, not a
     pass line for the bike: here it catches a wrong scale or frame);
  3b. (2026-12-12, the hub's ruling (b') of 14:36, written before its run) the fit's own swing: each window started at
     41 points, -400 ... +400 cycles in steps of 20 about its start: the sd of a single window's mean at most 2.5 steps
     (measured 0.81 / 1.24 at 100 / 200 erps on the scratch fix). Line 3's meaning changed with it: until then
     replay.c started its loop at record 0's current, which the open-loop replay kept for the whole window (sd about 5
     steps with the start; line 3 passed on where its windows fell). It now starts at the window's mean current
     (research/foc/l1-duty-fit-shift-2026-12-12.md);
  4. a dead reading or a turned sign from record 50: the sum fires within 1 ms; the voltage is not needed for it;
  5. the angle 30 degrees wrong from record 10: the voltage fires within 13 ms (2 ms filter + 10 ms hold), the sum never.
  5b. the lead known only where a 553 block holds it (records 54-128 and 149-223): no firing either way (a stretch is
     3.9 ms, under the hold); with no fault the voltage under half its level, with the angle 30 degrees wrong over it.
THE ENGINE'S OWN BLOCK (rec_card_test's rec_pwm.img, PWM-RAW in its real form, made by 553's code):
  6. replay.py reads 2 windows x 256 records, each row equal to rec_decode's table, its lead column too (150 records a
     window with a lead); replay.c checks the voltage on them; the same bytes as a block of 549: no lead in any row, the
     voltage NOT CHECKABLE. (Its readings are the engine test's patterns, not a motor's: their fit means nothing.)
--mutants: replay.c's frame, polarity, Clarke, lead and speed broken one at a time: each must fail a line above.
A file that is missing is a failure, by name."""
import os
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "diag"))
import replay as R          # noqa: E402
import rec_decode as D      # noqa: E402

IMG = os.path.join(HERE, "..", "diag", "rec_pwm.img")
fails = []


def check(ok, what):
    if not ok:
        fails.append(what)
    return ok


def model(erps):
    """the model's records at this speed: (the dump's lines by cycle, the rows of three windows)"""
    path = os.path.join(OUT, "replay_model_%d.txt" % erps)
    env = dict(os.environ, L1W_DIST="0", L1W_CTL="0", L1W_PLANTS="0", L1W_PWMRAW=path)
    p = subprocess.run([os.path.join(OUT, "l1w"), "dist", str(erps)], env=env, capture_output=True, text=True)
    if p.returncode or not os.path.isfile(path):
        raise SystemExit("replay_test: the model did not run (%d): %s" % (p.returncode, p.stderr[-300:]))
    n_d = int(1.00 * 19047.6)
    starts = [n_d - 2000, n_d - 50, n_d + 2000]
    lines = {int(x.split()[0]): x.split() for x in open(path)}
    return lines, starts, R.model_rows(path, starts)


def replay(exe, rows, *args):
    p = subprocess.run([exe, *args], input="".join("%d %d %d %d %d %d %d %d %d %d %d %.3f\n" % r for r in rows),
                       capture_output=True, text=True)
    if p.returncode:
        raise RuntimeError("replay exit %d: %s" % (p.returncode, p.stderr[-300:]))
    return p.stdout


def windows(out):
    """[{'sum': 'never' or ms, 'volt': ..., 'vr': ratio, 'mean': , 'rms': }] a window each"""
    ws = []
    for ln in out.splitlines():
        if ln.startswith("window "):
            ws.append({})
        elif "the sum:" in ln:
            ws[-1]["sum"] = "never" if "fires never" in ln else float(ln.rsplit("(", 1)[1].split(" ms")[0])
        elif "the voltage:" in ln:
            ws[-1]["volt"] = ("na" if "NOT CHECKABLE" in ln else "never" if "fires never" in ln
                              else float(ln.rsplit("(", 1)[1].split(" ms")[0]))
            ws[-1]["vr"] = float(ln.rsplit("(", 1)[1].split(" of")[0]) if "fires never (" in ln else None
        elif "the loop" in ln:
            t = ln.split("record's ")[1]
            ws[-1]["mean"], ws[-1]["rms"] = float(t.split(" mean")[0]), float(t.split(", ")[1].split(" rms")[0])
    return ws


def tests(exe, quiet=False):
    global fails
    fails = []
    for erps in (100, 200):
        lines, starts, rows = model(erps)
        what = "%d erps" % erps
        try:
            per = replay(exe, rows, "--rows")
            ok = replay(exe, rows)
            faults = {f: replay(exe, rows, "--fault", f, "--at", str(at)) for f, at in (("dead", 50), ("sign", 50), ("angle", 10))}
        except RuntimeError as e:
            check(False, "%s: %s" % (what, e)); continue
        # 1
        worst = 0.0
        recs = [ln.split() for ln in per.splitlines() if ln.startswith("  ") and ln.split()[0].isdigit()]
        check(len(recs) == 3 * 256, "%s: %d records replayed, want 768" % (what, len(recs)))
        for x in recs:
            k, i = int(x[0]), int(x[1])
            m = lines[starts[k] + i]
            worst = max(worst, abs(float(x[2]) - float(m[9])), abs(float(x[3]) - float(m[10])))
        check(worst <= 0.10, "%s: line 1: Id / Iq differ from the model's by %.3f A" % (what, worst))
        # 2, 3
        for k, w in enumerate(windows(ok)):
            check(w.get("sum") == "never" and w.get("volt") == "never" and (w.get("vr") or 9) < 0.5,
                  "%s window %d: line 2: a rule fires with no fault (%s)" % (what, k, w))
            check(abs(w.get("mean", 99)) <= 8 and w.get("rms", 99) <= 12, "%s window %d: line 3: the loop's duty %s" % (what, k, w))
        # 3b: a single window's swing with its start
        path = os.path.join(OUT, "replay_model_%d.txt" % erps)
        sds = []
        for k, s0 in enumerate(starts):
            starts_k = [s0 + d for d in range(-400, 401, 20)]
            slid = [(n,) + tuple(r[1:]) for n, s in enumerate(starts_k) for r in R.model_rows(path, [s])]
            try:
                m = [w.get("mean", 99) for c in range(0, len(starts_k), 25)
                     for w in windows(replay(exe, [r for r in slid if c <= r[0] < c + 25]))]
            except RuntimeError as e:
                check(False, "%s window %d: line 3b: %s" % (what, k, e)); continue
            sds.append(statistics.pstdev(m) if len(m) == len(starts_k) else 99)
            check(len(m) == len(starts_k) and sds[-1] <= 2.5,
                  "%s window %d: line 3b: the fit's sd over %d starts %.2f steps (%d windows), bound 2.5" % (what, k, len(starts_k), sds[-1], len(m)))
        # 4, 5
        for f in ("dead", "sign"):
            for k, w in enumerate(windows(faults[f])):
                check(w.get("sum") != "never" and w["sum"] <= 1.0, "%s window %d: line 4: %s: the sum %s" % (what, k, f, w.get("sum")))
        for k, w in enumerate(windows(faults["angle"])):
            check(w.get("sum") == "never" and w.get("volt") not in ("never", "na", None) and w["volt"] <= 13.0,
                  "%s window %d: line 5: angle: the sum %s, the voltage %s" % (what, k, w.get("sum"), w.get("volt")))
        # 5b
        span = [(k, i, *rest[:8], rest[8] if (54 <= i <= 128 or 149 <= i <= 223) else -1, rest[9]) for (k, i, *rest) in rows]
        try:
            b_ok, b_ang = windows(replay(exe, span)), windows(replay(exe, span, "--fault", "angle", "--at", "10"))
        except RuntimeError as e:
            check(False, "%s: line 5b: %s" % (what, e)); b_ok = b_ang = []
        check(len(b_ok) == 3 and all(w.get("volt") == "never" and w["vr"] < 0.5 for w in b_ok)
              and len(b_ang) == 3 and all(w.get("volt") == "never" and w["vr"] > 1.0 for w in b_ang),
              "%s: line 5b: the block's stretches: no fault %s, the angle %s" % (what, [w.get("vr") for w in b_ok], [w.get("vr") for w in b_ang]))
        if not quiet:
            print("replay_test: %s: Id / Iq within %.3f A of the model's; %s" % (what, worst, "; ".join(
                "window %d duty %+.1f / %.1f rms, voltage %.2f of its level" % (k, w["mean"], w["rms"], w["vr"]) for k, w in enumerate(windows(ok)))))
            print("replay_test: %s: line 3b: a single window's fit over 41 starts, sd %s steps (bound 2.5)" % (
                what, " / ".join("%.2f" % x for x in sds)))
            print("replay_test: %s: the block's stretches only: the voltage %s of its level, the angle 30 deg wrong %s" % (
                what, " / ".join("%.2f" % w["vr"] for w in b_ok), " / ".join("%.2f" % w["vr"] for w in b_ang)))
    # 6
    if check(os.path.isfile(IMG), "line 6: %s is missing (make -C ../diag tqrec_run makes it)" % IMG):
        rows = R.block_rows(IMG)
        img, _ = D.locate(open(IMG, "rb").read())
        h = [b for b in D.walk(img, D.area(img)[0]["epoch"])[0] if D.name(b) == "PWM-RAW"][0]
        cols, table = D.table(h)
        c = {n: cols.index(n) for n in ("I1 (u)", "I2 (v)", "I3 (w)", "angle", "duty", "lead")}
        same = len(rows) == len(table) == 512 and all(
            (r[0], r[1], r[2], r[3], r[4], r[8], r[9], r[10]) == (t[0], t[1], t[c["I1 (u)"]], t[c["I2 (v)"]], t[c["I3 (w)"]], t[c["angle"]],
                                                              t[c["duty"]], -1 if t[c["lead"]] == "" else t[c["lead"]])
            for r, t in zip(rows, table))
        led = sum(1 for r in rows if r[10] >= 0)
        check(same and led == 2 * 150, "line 6: replay.py's rows are not rec_decode's table (%d / %d rows; %d with a lead, want 300)"
              % (len(rows), len(table), led))
        r549 = R.rows_of(dict(h, build=549))
        check(len(r549) == 512 and all(r[10] == -1 and r[11] == 49.0 for r in r549), "line 6: read as 549's, a row has a lead or its bus")
        try:
            ws, w549 = windows(replay(exe, rows)), windows(replay(exe, r549))
            check(len(ws) == 2 and all(w.get("volt") not in ("na", None) for w in ws) and len(w549) == 2 and all(w.get("volt") == "na" for w in w549),
                  "line 6: the engine's block: %s; as 549's: %s" % (ws, w549))
        except RuntimeError as e:
            check(False, "line 6: %s" % e)
    return list(fails)


MUTANTS = [
    ("the frame at 0 deg", "33.0 * DEG };", "0.0 * DEG };"),
    ("the polarity turned", "cplx ab = -((2 * cu", "cplx ab = ((2 * cu"),
    ("Clarke's beta turned", "I * (cv - cw) / sqrt(3.0)", "I * (cw - cv) / sqrt(3.0)"),
    ("the lead left out", "((q->ang + q->lead) / 65536.0", "((q->ang) / 65536.0"),
    ("a record with no lead taken as lead 0", "run = (q->lead >= 0) ? run + 1 : 0;", "run = run + 1;"),
    ("the speed twice", "double we = TWO_PI * (int16_t)", "double we = 2 * TWO_PI * (int16_t)"),
    ("the sum's level 50 A", "#define SUM_A   5.0", "#define SUM_A   50.0"),
    ("the loop started at record 0", "cplx i0 = sm / (b - a);", "cplx i0 = idq;"),
]


def mutants():
    src = open(os.path.join(HERE, "replay.c")).read()
    exe = os.path.join(OUT, "replay_mut")
    alive = []
    for name, a, b in MUTANTS:
        if src.count(a) != 1:
            print("replay_test: mutant %s: its text is found %d times: the list is stale" % (name, src.count(a)))
            return 2
        open(os.path.join(OUT, "replay_mut.c"), "w").write(src.replace(a, b))
        p = subprocess.run(["make", "-s", "-C", HERE, "out/replay_mut", "REPLAY_SRC=out/replay_mut.c", "REPLAY_EXE=out/replay_mut"],
                           capture_output=True, text=True)
        if p.returncode:
            print("replay_test: mutant %s does not build: %s" % (name, p.stderr[-300:])); alive.append(name); continue
        f = tests(exe, quiet=True)
        print("replay_test: mutant %-24s %s" % (name, "killed (%s)" % f[0] if f else "ALIVE"))
        if not f:
            alive.append(name)
    print("replay_test: %d mutants, %d killed%s" % (len(MUTANTS), len(MUTANTS) - len(alive), (", ALIVE: " + ", ".join(alive)) if alive else ""))
    return 1 if alive else 0


def main(argv):
    f = tests(os.path.join(OUT, "replay"))
    for x in f:
        print("  FAIL " + x)
    if f:
        print("replay_test: %d FAILURES" % len(f))
        return 1
    print("replay_test: ALL OK")
    return mutants() if "--mutants" in argv else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
