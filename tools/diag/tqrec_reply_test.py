#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_reply_test.py - M48: tqrec_decode.py --reply (M47's catch read from the road) on STROKES blocks written by the
REAL recorder (tqrec_reply_gen: tq_rec.c, a scripted ride whose reply is known).

    python3 -I tqrec_reply_test.py GEN            GEN: the built tqrec_reply_gen
    python3 -I tqrec_reply_test.py GEN --mutants  also every mutant of tqrec_decode.py's reply code (each must fail)

The scripted reply (tqrec_reply_gen.c): the target 0 -> 80 at t0; q 0 until t0 + LAG, then linear to 200 over RISE ms;
the true catch T = LAG + 0.95 RISE. On the statuses' 100 ms grid a catch T must read floor(T / 100) or ceil(T / 100) x
100 [calc]; over the grid's phases its mean must be T (unbiased): 10 blocks at phases 0, 10, ... 90 ms with T = 269.85
(between two grid points), the mean within 15 ms of T.
  image 1: a 0.2 s start (T = 200.5), a 2 s start (T = 2000.35), a start and a re-push after a 3 s coast (200.5, 315),
           a start whose q is still rising when the push ends (rise 3.5 s, held 3 s: flagged), a push of 1.5 s (no
           plateau), 3 s of pedalling with the target never leaving 0 (no event);
  the mean over image 1's events with a plateau (the rising one left out): N = 4;
  image 2: the phase sweep.
The copies of the mutants live under ~/.cache/osf-mutate and are removed through safe_rm (the one way).
"""
import importlib.util, math, os, shutil, subprocess, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402
sys.dont_write_bytecode = True      # each mutant from its own source: no stale bytecode of an earlier one

SPECS1 = ["start:20:190:0", "start:50:2053:0", "repush:20:190:3000:30:300:0", "start:50:3500:0", "start:20:190:0:1500",
          "none:3000"]
TRUE1 = [[200.5], [2000.35], [200.5, 315.0], [None], [None], []]
SPECS2 = ["start:20:263:%d" % ph for ph in range(0, 100, 10)]
T2 = 20 + 0.95 * 263       # 269.85: between two grid points, so the phase decides

MUTANTS = [
    ("the 95 % threshold at 90", "s[col] >= pl * f / 100.0", "s[col] >= pl * (90 if f == 95 else f) / 100.0", None, None),
    ("t0 at the last status with the target 0", 'x = {"t0": t, ', 't -= 100\n            x = {"t0": t, ', None, None),
    ("the plateau from the push's first second", "win = run[-REPLY_WIN:]", "win = run[10:20]", None, None),
    ("a coast of 3 s not an event", "REPLY_ZERO = 5 ", "REPLY_ZERO = 40 ", None, None),
    ("no rising flag", "> 0.05 * pl", "> 5 * pl", None, None),
    ("a short push gets a plateau", "REPLY_MIN_RUN = 20 ", "REPLY_MIN_RUN = 10 ", None, None),
    ("the mean takes the rising events", 'and x["q_plateau"] and not x["q_rising"]]', 'and x["q_plateau"]]', None, None),
    ("the catch from the first current", 'x["catch"] = x["q_t95"]', 'x["catch"] = x["q_t95"] - (x["first_q"] or 0) if x["q_t95"] is not None else None', None, None),
]


def load(path):
    spec = importlib.util.spec_from_file_location("tqd_%d" % id(path), path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def events(mod, img_path):
    img = open(img_path, "rb").read()
    img = img[mod.AREA_BASE - mod.REGION_BASE:][:mod.AREA_PAGES * mod.PAGE]
    ar, probs = mod.area(img)
    blocks, probs, _ = mod.walk(img, ar["epoch"])
    return [mod.reply_events(h) for h in blocks], [mod.reply_lines(h) for h in blocks]


def grid_ok(m, T):
    return m in (math.floor(T / 100.0) * 100, math.ceil(T / 100.0) * 100)


def run_checks(mod, img1, img2, quiet=False):
    bad = []
    say = (lambda *a: None) if quiet else print
    ev, lines = events(mod, img1)
    if len(ev) != len(SPECS1):
        return ["image 1: %d blocks, not %d" % (len(ev), len(SPECS1))]
    for k, (e, tr, sp) in enumerate(zip(ev, TRUE1, SPECS1)):
        if len(e) != len(tr):
            bad.append("%s: %d events, not %d" % (sp, len(e), len(tr)))
            continue
        for x, T in zip(e, tr):
            if T is None:
                continue
            if not (x["q_plateau"] and abs(x["q_plateau"] - 200) <= 2 and not x["q_rising"]):
                bad.append("%s: plateau %s (rising %s), not 200" % (sp, x["q_plateau"], x.get("q_rising")))
            elif x["catch"] is None or not grid_ok(x["catch"], T):
                bad.append("%s: catch %s, not floor / ceil of %.1f to 100 ms" % (sp, x["catch"], T))
    if len(ev[2]) == 2 and ev[2][1]["zero_ms"] < 3000:
        bad.append("the re-push's zero run %d ms, not >= 3000 (the coast)" % ev[2][1]["zero_ms"])
    if len(ev[0]) == 1 and len(ev[1]) == 1 and ev[0][0]["catch"] is not None and ev[1][0]["catch"] is not None \
            and not (ev[0][0]["catch"] <= 300 and ev[1][0]["catch"] >= 1900):
        bad.append("the 0.2 s and the 2 s catch not separated: %s / %s" % (ev[0][0]["catch"], ev[1][0]["catch"]))
    if len(ev[3]) == 1 and not (ev[3][0]["q_plateau"] and ev[3][0]["q_rising"]):
        bad.append("rise 3.5 s held 3 s: not flagged STILL RISING")
    if len(ev[4]) == 1 and ev[4][0]["q_plateau"] is not None:
        bad.append("a 1.5 s push: a plateau %s (must be none)" % ev[4][0]["q_plateau"])
    n, m, sg = mod.reply_mean([x for e in ev for x in e])
    if n != 4:
        bad.append("image 1's mean: N = %d, not 4 (the rising start and the short push left out)" % n)
    for e in ev:
        for x in e:
            if x.get("catch_est") is not None and not (x["catch"] - 100 < x["catch_est"] < x["catch"] + 100):
                bad.append("[est] %.0f outside its reading's +-100 (%d)" % (x["catch_est"], x["catch"]))
    for l in lines:
        for s in l:
            say("  " + s)
    ev2, _ = events(mod, img2)
    c = [e[0]["catch"] for e in ev2 if len(e) == 1]
    if len(c) != len(SPECS2) or None in c:
        bad.append("the phase sweep: %d catches of %d" % (len([x for x in c if x is not None]), len(SPECS2)))
    else:
        n2, mean, sg2 = mod.reply_mean([e[0] for e in ev2])
        say("  the phase sweep (T = %.1f ms, phases 0 ... 90 ms): catches %s; %s" % (T2, c, mod.reply_mean_line([e[0] for e in ev2], "the sweep")))
        if n2 != len(SPECS2) or abs(sg2 - 50.0 / len(SPECS2) ** 0.5) > 0.1:
            bad.append("the sweep's mean: N = %d, sigma bound %s" % (n2, sg2))
        if abs(mean - T2) > 15:
            bad.append("the phase sweep's mean %.1f, not within 15 ms of %.1f (biased)" % (mean, T2))
        if not all(grid_ok(x, T2) for x in c):
            bad.append("the phase sweep: a catch off the floor / ceil: %s" % c)
    return bad


def main(argv):
    gen = os.path.abspath(argv[1])
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="tqrecreply-%s-" % time.strftime("%Y%m%d-%H%M%S"), dir=base)
    rc = 1
    try:
        img1, img2 = os.path.join(root, "r1.img"), os.path.join(root, "r2.img")
        for img, sp in ((img1, SPECS1), (img2, SPECS2)):
            r = subprocess.run([gen, img] + sp, capture_output=True, text=True, timeout=120)
            if r.returncode:
                print("tqrec_reply_test: the generator failed:\n" + r.stdout + r.stderr)
                return 1
        print("tqrec_reply_test: tqrec_decode.py --reply on blocks written by the real tq_rec.c")
        bad = run_checks(load(os.path.join(HERE, "tqrec_decode.py")), img1, img2)
        for b in bad:
            print("FAIL " + b)
        if bad:
            return 1
        if "--mutants" in argv:
            src = open(os.path.join(HERE, "tqrec_decode.py")).read()
            alive = []
            for mi, (name, o1, n1, o2, n2) in enumerate(MUTANTS):
                if src.count(o1) != 1 or (o2 and src.count(o2) != 1):
                    print("tqrec_reply_test: mutant '%s': its text is not found exactly once - the list is stale" % name)
                    return 2
                m = src.replace(o1, n1)
                if o2:
                    m = m.replace(o2, n2)
                p = os.path.join(root, "mut%d.py" % mi)
                open(p, "w").write(m)
                try:
                    why = run_checks(load(p), img1, img2, quiet=True)
                except Exception as e:      # a mutant that breaks the code is caught too
                    why = ["raised %s" % e.__class__.__name__]
                print("tqrec_reply_test: mutant %-44s %s" % (name, ("killed (%s)" % why[0][:90]) if why else "ALIVE"))
                if not why:
                    alive.append(name)
            print("tqrec_reply_test: %d mutants, %d killed" % (len(MUTANTS), len(MUTANTS) - len(alive)))
            if alive:
                return 1
        print("tqrec_reply_test: ALL OK")
        rc = 0
    finally:
        if not safe_rm.remove_tree(root, base):
            print("tqrec_reply_test: the removal of %s was REFUSED or failed (above)" % root)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
