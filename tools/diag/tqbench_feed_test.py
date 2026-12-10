#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqbench_feed_test.py - a block read out of the bike goes STRAIGHT into the replay bench (the hub, 2026-12-10).

    python3 -I tqbench_feed_test.py ./tqrec_reply_gen ./tqbench_gen ./tqbench_replay [--mutants]

The blocks are written by the REAL recorder (tq_rec.c, DIAG_HOST) and handed over as the hub's `tqrec dump` writes them
(the area alone, 0x3E00 bytes). For each: tqrec_decode.py's CLI (--out, --reply) as the hub runs it, then tqbench.py's
main() on the same file; the bench's input must be the decoder's, on the decoder's clock:
  S0  a STROKES block (a start from rest; period 0 kept, p0 = 0);
  S1  a STROKES block that is a wrapped ring starting inside a 35 s push (period 0 dropped by the decoder, p0 = 1);
  SM  tqbench_gen's modelled STROKES ride (Part A's wave, steady 60 rpm);
  E   tqbench_gen's modelled EDGES ride.
Checks: STROKES - every CSV row's raw10 equals the bench's held input over its 10 ms (recon hold) at the CSV's t_ms
minus the bench's ms0, and ms0 is the CSV's first t_ms; the PAS edges the same set (10 ms windows with a reset left
out: the bench moves such an edge to the reset's ms, as the firmware's order requires). EDGES - the bench's edge ms
are 0 (the block's first edge, which has no CSV row: a record is written at edge k + 1) followed by the CSV's edge
rows' t_ms exactly. --reply's t0 of the last event, given as --events push=t0, lands on the bench's
sample of that ms (S0, S1). --mutants: the bench without the p0 shift (ms0 = 0) must FAIL S1, so the check can fail.
Scratch under ~/.cache/osf-mutate (not /tmp), removed through safe_rm.
"""
import contextlib, csv, importlib.util, io, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
import safe_rm
import tqrec_decode as D

SCRATCH = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")


def load_bench(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def area_file(region, out):
    img = open(region, "rb").read()
    if len(img) == D.REGION_LEN:
        img = img[D.AREA_BASE - D.REGION_BASE:]
    with open(out, "xb") as f:
        f.write(img[:D.AREA_PAGES * D.PAGE])


def csv_rows(d, seq, kind):
    with open(os.path.join(d, "block%d_%s.csv" % (seq, kind.lower()))) as f:
        r = list(csv.reader(f))
    return r[0], r[1:]


def check_case(B, name, dump, outdir, replay, fails, want_p0=None, reply=False):
    r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "tqrec_decode.py"), dump, "--out", outdir],
                       capture_output=True, text=True)
    if r.returncode:
        fails.append("%s: tqrec_decode.py exited %d: %s" % (name, r.returncode, r.stdout[-200:])); return
    img = open(dump, "rb").read()
    a, _ = D.area(img)
    blocks = D.walk(img, a["epoch"])[0]
    if not blocks:
        fails.append("%s: no block" % name); return
    h = blocks[-1]
    kind = D.KINDS[h["kind"]]
    p0 = h.get("p0", 0)
    if want_p0 is not None and p0 != want_p0:
        fails.append("%s: p0 %d, the case needs %d" % (name, p0, want_p0))
    ev = ""
    t0 = None
    if reply:
        evs = D.reply_events(h)
        evs = [x for x in evs if isinstance(x, dict) and "t0" in x]
        if not evs:
            fails.append("%s: --reply found no event" % name); return
        t0 = evs[-1]["t0"]
        ev = "push=%d" % t0
    with contextlib.redirect_stdout(io.StringIO()):
        B.main([dump, "--block", str(h["seq"]), "--replay", replay, "--recon", "hold"] + (["--events", ev] if ev else []))
    L = B.LAST
    head, rows = csv_rows(outdir, h["seq"], kind)
    bad = []
    if kind == "STROKES":
        ms0, raw = L["ms0"], L["raw"]
        tcol, rcol, ecol, xcol = head.index("t_ms"), head.index("raw10"), head.index("edge_ms"), head.index("reset")
        if int(rows[0][tcol]) != ms0:
            bad.append("the bench's ms0 %d, the CSV's first t_ms %s" % (ms0, rows[0][tcol]))
        csv_edges, reset_win = set(), set()
        for row in rows:
            t = int(row[tcol])
            for j in range(10):
                i = t - ms0 + j
                if not (0 <= i < len(raw)) or raw[i] != int(row[rcol]):
                    bad.append("t_ms %d: the CSV's raw10 %s, the bench's %s" % (t, row[rcol], raw[i] if 0 <= i < len(raw) else "none"))
                    break
            if row[xcol] == "1":
                reset_win.add(t)
            if row[ecol] != "":
                csv_edges.add(t + int(row[ecol]))
        bench_edges = {e + ms0 for e in L["edge_ms"]}
        keep = lambda s: {e for e in s if (e // 10) * 10 not in reset_win}
        if keep(csv_edges) != keep(bench_edges):
            bad.append("the PAS edges differ: CSV only %s, bench only %s" % (sorted(keep(csv_edges) - keep(bench_edges))[:3],
                                                                             sorted(keep(bench_edges) - keep(csv_edges))[:3]))
        if t0 is not None:
            got = L.get("events", {}).get("push")
            if got != t0 - ms0:
                bad.append("--reply's t0 %d given as push: the bench's event at its ms %s, want %d" % (t0, got, t0 - ms0))
            else:
                row = next(r_ for r_ in rows if int(r_[tcol]) == (t0 // 10) * 10)
                if raw[got] != int(row[rcol]):
                    bad.append("at the event: the bench's raw %d, the CSV's %s at t_ms %s" % (raw[got], row[rcol], row[tcol]))
    else:
        tcol, kcol = head.index("t_ms"), head.index("rec")
        # the CSV's t_ms counts from the block's first edge, which has no row of its own (a record is written at edge
        # k + 1); the bench marks that first edge at its ms 0 and every later one at the CSV's t_ms
        csv_edges = [int(r_[tcol]) for r_ in rows if r_[kcol] == "edge"]
        if [0] + csv_edges != list(L["edge_ms"]):
            bad.append("the edge ms differ: 0 + CSV %s ... bench %s ..." % (csv_edges[:4], L["edge_ms"][:4]))
    print("%s %-3s %s block %d (p0 %d%s): %s" % ("ok  " if not bad else "FAIL", name, kind, h["seq"], p0,
                                               ", --reply t0 %d" % t0 if t0 is not None else "", "; ".join(bad[:2]) or
                                               "the bench's input is the decoder's, on its clock"))
    if bad:
        fails.append(name)


def run(gen, bgen, replay, bench_path, tag):
    d = os.path.join(SCRATCH, "tqfeed-%d-%s" % (os.getpid(), tag))
    os.makedirs(d)
    fails = []
    try:
        B = load_bench(bench_path, "tqbench_" + tag)
        specs = [("S0", [gen, "R", "start:40:300:0"], 0, True), ("S1", [gen, "R", "inpush:35000:1000:20:190"], 1, True),
                 ("SM", [bgen, "strokes", "steady:60:20", "R", "T"], None, False),
                 ("E", [bgen, "edges", "steady:60:20", "R", "T"], None, False)]
        for name, cmd, p0, reply in specs:
            cd = os.path.join(d, name)
            os.makedirs(cd)
            reg = os.path.join(cd, "region.img")
            cmd = [os.path.abspath(c) if c in (gen, bgen) else c for c in cmd]
            cmd = [reg if c == "R" else os.path.join(cd, "truth.txt") if c == "T" else c for c in cmd]
            r = subprocess.run(cmd, capture_output=True, text=True, cwd=cd)
            if r.returncode:
                fails.append("%s: the generator exited %d: %s" % (name, r.returncode, r.stderr[-200:])); continue
            dump = os.path.join(cd, "tqrec-dump.bin")         # the hub's file: the area alone
            area_file(reg, dump)
            check_case(B, name, dump, os.path.join(cd, "csv"), replay, fails, p0, reply)
    finally:
        if not safe_rm.remove_tree(d, SCRATCH):
            print("tqbench_feed_test: %s NOT removed (safe_rm refused; above): report it" % d)
            fails.append("scratch")
    return fails


def main(argv):
    gen, bgen, replay = (os.path.abspath(x) for x in argv[1:4])
    fails = run(gen, bgen, replay, os.path.join(HERE, "tqbench.py"), "real")
    rc = 0 if not fails else 1
    print("tqbench_feed_test: %s" % ("ALL OK" if not fails else "FAILED: %s" % ", ".join(fails)))
    if "--mutants" in argv:
        src = open(os.path.join(HERE, "tqbench.py")).read()
        old = 'ms0 = 100 * h.get("p0", 0)'
        if src.count(old) != 1:
            print("tqbench_feed_test: mutant: %r not found once" % old); return 1
        d = os.path.join(SCRATCH, "tqfeed-%d-mutsrc" % os.getpid())
        os.makedirs(d)
        try:
            mp = os.path.join(d, "tqbench_mut.py")
            with open(mp, "x") as f:
                f.write(src.replace(old, "ms0 = 0"))
            with contextlib.redirect_stdout(io.StringIO()):
                mf = run(gen, bgen, replay, mp, "mut")
        finally:
            if not safe_rm.remove_tree(d, SCRATCH):
                print("tqbench_feed_test: %s NOT removed" % d); rc = 1
        killed = "S1" in mf and "S0" not in mf      # the shift is what S1 needs, and only S1 (p0 = 0 elsewhere)
        print("tqbench_feed_test: mutant no-p0-shift %s (failed: %s)" % ("killed (S1 only)" if killed else "NOT AS EXPECTED", ", ".join(mf) or "none"))
        if not killed:
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
