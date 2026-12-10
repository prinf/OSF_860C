#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqbench.py - the pedal-torque REPLAY BENCH (hub, 2026-12-09; ebike-docs active/proposals/pedal-torque-ripple.md).
A recorded block (465's recorder, read by tqrec_decode.py) is replayed through TODAY'S torque code (extracted verbatim:
tqbench_ref.h) and through the candidates (tqbench_cand.h, one interface); a table of metrics comes out. See
README-tqbench.md.

    python3 -I tqbench.py DUMP [--block N] [--truth TRUTH.txt] [--events push=MS,ev=MS,end=MS] [--scen NAME]
                               [--recon hold|interp] [--replay ./tqbench_replay] [--calls]

THE INPUT (the block): STROKES - the 10 ms means t8 (raw10 = t8 + base), the PAS reference edges to 1 ms (the first in
each 10 ms), the resets (to 10 ms), get_pedal_torque's live norms (up to 4 a 100 ms period); EDGES - per edge the ring's
own sample (exact), the mean and the minimum t8 of the interval, its ms.
THE STREAM the engine gets is one raw10 a ms: STROKES - from the 10 ms means (--recon interp: linear between the means'
centres, the default; hold: each mean held 10 ms); EDGES - each interval's mean held, the edge's sample given exactly.
The call times (every 26 ms: main.c calls the controller when more than 25 ms passed): STROKES - the phase whose call
count per period matches the block's live count in the most periods, and among those the least live residual (said);
EDGES - phase 0 (the block holds no live value: unknown).
THE EXACT-REPLAY CHECK (STROKES): the replayed live norm against the block's own, call by call. It CANNOT be exact
from a block, and the residual is printed: the live norm is systick.c's 1 ms filter of the ADC at the call's ms, and the
block holds only the 10 ms means (floored) of the unfiltered ADC and not the call's ms. With --truth (a modelled ride:
tqbench_gen) the engine is also run on the full input (every ms's ADC, every edge and call at its ms): there the live
norm, today's output (noExpo) and its delta must equal the firmware's own, every call ("full input: EXACT").
THE METRICS (Nm at the crank: the delta x 0.669, the linear unit), per candidate; the events from --truth's marks or
--events (block ms on the DECODER'S clock: its CSV's ms column, --reply's t0; the bench subtracts the dropped period 0):
  steady / every block: the mean output against the true mean (truth: the model's Nm; else the block's own t8 through
  the report path's linearisation [est]), the ripple peak to peak / mean, over the pedalling before the event (or 8 s
  from the push on); the first stroke from rest: ms from the push to 50 % / 90 % of that mean (the first crossing:
  a candidate that follows the wave crosses at a peak);
  step: ms from the event to 50 % / 90 % of the way to the new level; root (one stroke at twice the push): how much above
  the steady maximum, how late its peak, how long it stays above the steady maximum + 10 % of the mean after the
  stroke; stoppush / stop: ms from the event to the first call after which the output stays under 10 % of the mean
  (to 3 s after the event; a dead spot's dip does not count) (Part A's bounds: spinning 267-1,787 at 30 rpm,
  180-903 at 60, 167-603 at 90; stopping 149-285: those are the CURRENT's, through the loop; this is the demand's);
  ramp: the output's mean over the last turn / the true one while the cadence is 35-65 rpm: its range (the bump).
"""
import argparse, os, subprocess, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tqrec_decode as D

NM_UNIT = 9.81 * 0.17 * 67.0 / 167.0       # one linear unit (delta) in Nm at the crank (ebike_app.c: 0.67 Nm)
CALL_MS = 26
NAMES = ["T full-turn mean", "W cadence window", "A crossfade", "B envelope"]
PARTA_DROP = {30: (267, 1787), 60: (180, 903), 90: (167, 603)}
PARTA_STOP = (149, 285)
LAST = {}           # the last run's results, for tqbench_test.py
RING = []           # the engine's last run: (t, ring sum, count) after every sample


def blocks_of(path):
    img = open(path, "rb").read()
    if len(img) == D.REGION_LEN:
        img = img[D.AREA_BASE - D.REGION_BASE:]
    img = img[:D.AREA_PAGES * D.PAGE]
    a, probs = D.area(img)
    if a is None:
        raise SystemExit("tqbench: %s" % "; ".join(probs))
    return D.walk(img, a["epoch"])[0]


def read_truth(path):
    t = {"M": [], "C": [], "E": {}, "S": None, "R": []}
    for l in open(path):
        f = l.split()
        if f[0] == "M":
            t["M"].append((int(f[1]), int(f[2]), float(f[3]), int(f[4])))
        elif f[0] == "C":
            t["C"].append(tuple(int(x) for x in f[1:5]))
        elif f[0] == "E":
            t["E"][f[1]] = int(f[2])
        elif f[0] == "R":
            t["R"].append(tuple(int(x) for x in f[1:4]))
        elif f[0] == "S":
            t["S"] = f[1:]
    return t


def strokes_input(h, recon):
    """per ms: raw10 (reconstructed), flags (1 edge, 2 reset); the periods' live lists; base"""
    d, base = h["data"], max(h["off_clamp"] - 16, 0)
    n = len(d) // D.PERIOD
    means, edge, reset, lives = [], {}, set(), []
    for pi in range(n):
        p = d[pi * D.PERIOD:(pi + 1) * D.PERIOD]
        for w in range(10):
            t8, b = p[2 * w], p[2 * w + 1]
            means.append(t8 + base)
            if (b & 15) != 15:
                edge[pi * 100 + w * 10 + (b & 15)] = 1
            if (b >> 6) & 1:                        # the reset's ms in the 10 ms is not held: its last ms
                reset.add(pi * 100 + w * 10 + 9)
        cnt = p[20] >> 5
        lives.append([p[24 + i] for i in range(cnt)])
    raw = []
    for k, m in enumerate(means):
        for j in range(10):
            if recon == "hold":
                raw.append(m)
            else:                                   # the means' centres at 10 k + 4.5; +0.5: the floor's expectation
                x = k + (j - 4.5) / 10.0
                k0 = min(max(int(x // 1), 0), len(means) - 1)
                k1 = min(k0 + 1, len(means) - 1)
                f = min(max(x - k0, 0.0), 1.0)
                raw.append(int(means[k0] + f * (means[k1] - means[k0]) + 0.5 + 0.5))
    flags = [0] * len(raw)
    for t in edge:
        flags[t] |= 1
    for t in reset:
        flags[t] |= 2
        for e in range(t - 9, t + 1):               # an edge in the same 10 ms comes after the reset (a back-pedal)
            if flags[e] & 1:
                flags[e] &= ~1
                flags[t] |= 1
    return raw, flags, lives, base


def run_engine(exe, hdr, raw, flags, calls, samples=None, t0=0):
    lines = ["H %d %d %d %d" % hdr]
    cs = set(calls)
    for i, r in enumerate(raw):
        fl = flags[i] | (4 if (t0 + i) in cs else 0)
        if samples is not None and (t0 + i) in samples:
            lines.append("M %d %d %d %d" % (t0 + i, r, fl | 8, samples[t0 + i]))
        else:
            lines.append("M %d %d %d" % (t0 + i, r, fl))
    p = subprocess.run([exe], input="\n".join(lines) + "\n", capture_output=True, text=True, timeout=120)
    if p.returncode:
        raise SystemExit("tqbench: the engine failed: %s" % p.stderr.strip())
    out = []
    RING[:] = []
    for l in p.stdout.splitlines():
        f = l.split()
        if f[0] == "R":
            RING.append(tuple(int(x) for x in f[1:4]))
            continue
        row = {"t": int(f[1]), "live": int(f[2]), "noexpo": int(f[3]), "ref": int(f[4])}
        row["cand"] = [int(f[6 + 2 * c]) for c in range(len(NAMES))]
        out.append(row)
    return out


def live_check(rows, lives):
    """the replayed live norms against the block's, call by call: (compared, exact, max |res|, mean |res|, periods
    whose call count differs)"""
    byp = {}
    for r in rows:
        byp.setdefault(r["t"] // 100, []).append(r["live"])
    cmp_, exact, mx, sm, bad, errs = 0, 0, 0, 0, 0, []
    for pi, rec in enumerate(lives):
        rep = byp.get(pi, [])
        if len(rec) != len(rep):
            bad += 1
            continue
        for a, b in zip(rep, rec):
            e = abs(a - b)
            errs.append(e)
            cmp_ += 1
            exact += (e == 0)
            mx = max(mx, e)
            sm += e
    errs.sort()
    p99 = errs[int(0.99 * (len(errs) - 1))] if errs else 0
    return cmp_, exact, mx, (sm / float(cmp_) if cmp_ else 0.0), bad, p99


def fit_phase(exe, hdr, raw, flags, lives):
    best = None
    for ph in range(CALL_MS):
        calls = list(range(ph, len(raw), CALL_MS))
        rows = run_engine(exe, hdr, raw, flags, calls)
        c, ex, mx, mean, bad, p99 = live_check(rows, lives)
        key = (bad, mean)
        if best is None or key < best[0]:
            best = (key, ph, rows, (c, ex, mx, mean, bad, p99))
    return best[1], best[2], best[3]


def series(rows):
    s = {"REF (today, replayed)": [(r["t"], r["ref"] * NM_UNIT) for r in rows]}
    for c, n in enumerate(NAMES):
        s[n] = [(r["t"], r["cand"][c] * NM_UNIT) for r in rows]
    return s


def win(s, a, b):
    return [v for t, v in s if a <= t < b]


def first_at(s, t0, thr, up=True):
    for t, v in s:
        if t >= t0 and ((v >= thr) if up else (v < thr)):
            return t - t0
    return None


def metrics(s, ev, scen, true_nm, cad_of, rpm):
    """one dict of metrics for one output series s [(t, Nm)]"""
    m = {}
    push = ev.get("push", 0)
    if "ev" in ev:
        a, b = ev["ev"] - 4000, ev["ev"]
    else:
        a, b = push + 8000, ev.get("stop", push + 20000)
    w = win(s, a, b)
    tw = [v for t, v in true_nm if a <= t < b]
    mean = sum(w) / len(w) if w else 0.0
    tmean = sum(tw) / len(tw) if tw else 0.0
    m["mean"] = mean
    m["true"] = tmean
    m["ratio"] = mean / tmean if tmean else None
    m["ripple"] = (max(w) - min(w)) / mean * 100.0 if mean else None
    ok = mean and s and s[0][0] <= push               # the push inside the block (EDGES starts at its first edge)
    m["first50"] = first_at(s, push, 0.5 * mean) if ok else None
    m["first90"] = first_at(s, push, 0.9 * mean) if ok else None
    if scen == "step":
        l0 = mean
        l1w = win(s, ev["ev"] + 4000, ev.get("stop", ev["ev"] + 8000))
        l1 = sum(l1w) / len(l1w)
        m["step50"] = first_at(s, ev["ev"], l0 + 0.5 * (l1 - l0))
        m["step90"] = first_at(s, ev["ev"], l0 + 0.9 * (l1 - l0))
    if scen == "root":
        mx = max(w)
        aft = [(t, v) for t, v in s if ev["ev"] <= t < ev["end"] + 2000]
        tp, vp = max(aft, key=lambda x: x[1])
        m["root_extra"] = vp - mx
        m["root_late"] = tp - ev["ev"]
        lin = [t for t, v in s if ev["end"] <= t < ev["end"] + 3000 and v > mx + 0.1 * mean]
        m["root_linger"] = (lin[-1] - ev["end"]) if lin else 0
    if scen in ("stoppush", "stop"):                # under 10 % of the mean FOR GOOD (to 3 s after the event)
        aft = [(t, v) for t, v in s if ev["ev"] <= t < ev["ev"] + 3000]
        above = [t for t, v in aft if v >= 0.1 * mean]
        nxt = [t for t, v in aft if above and t > above[-1]]
        m["drop"] = (nxt[0] - ev["ev"]) if nxt else (None if above else 0)
    if scen == "ramp":
        rs = []
        for t, v in s:
            c = cad_of(t)
            if c is None or not (35.0 <= c <= 65.0):
                continue
            turn = int(60000.0 / c)
            o = win(s, t - turn, t + 1)
            tr = [x for tt, x in true_nm if t - turn <= tt <= t]
            if o and tr and sum(tr):
                rs.append(sum(o) / len(o) / (sum(tr) / len(tr)))
        m["ramp_lo"], m["ramp_hi"] = (min(rs), max(rs)) if rs else (None, None)
    return m


def fmt(v, f="%.0f"):
    return "-" if v is None else f % v


def table(series_, ev, scen, true_nm, cad_of, rpm, label):
    print("TABLE %s" % label)
    cols = ["mean Nm", "true Nm", "mean/true", "ripple p-p/mean %", "first stroke 50/90 ms"]
    if scen == "step":
        cols.append("step x2 50/90 ms")
    if scen == "root":
        cols += ["root: above steady max Nm", "peak at ms", "lingers ms"]
    if scen in ("stoppush", "stop"):
        b = PARTA_STOP if scen == "stop" else PARTA_DROP.get(int(round(rpm)))
        cols.append("drop to 10 %% ms (Part A: %s)" % ("%d-%d" % b if b else "-"))
    if scen == "ramp":
        cols.append("turn mean / true at 35-65 rpm (bump)")
    print("  %-22s | %s" % ("candidate", " | ".join(cols)))
    for name, s in series_.items():
        m = metrics(s, ev, scen, true_nm, cad_of, rpm)
        v = [fmt(m["mean"], "%.1f"), fmt(m["true"], "%.1f"), fmt(m["ratio"], "%.2f"), fmt(m["ripple"]),
             "%s / %s" % (fmt(m["first50"]), fmt(m["first90"]))]
        if scen == "step":
            v.append("%s / %s" % (fmt(m["step50"]), fmt(m["step90"])))
        if scen == "root":
            v += [fmt(m["root_extra"], "%+.1f"), fmt(m["root_late"]), fmt(m["root_linger"])]
        if scen in ("stoppush", "stop"):
            v.append(fmt(m["drop"]))
        if scen == "ramp":
            v.append("%s ... %s (%s pts)" % (fmt(m["ramp_lo"], "%.2f"), fmt(m["ramp_hi"], "%.2f"),
                                             fmt(None if m["ramp_lo"] is None else 100 * (m["ramp_hi"] - m["ramp_lo"]))))
        print("  %-22s | %s" % (name, " | ".join(v)))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--block", type=int, default=1)
    ap.add_argument("--truth")
    ap.add_argument("--events", default="")
    ap.add_argument("--scen", default="steady")
    ap.add_argument("--rpm", type=float, default=60.0)
    ap.add_argument("--recon", choices=("hold", "interp"), default="interp")
    ap.add_argument("--replay", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "tqbench_replay"))
    ap.add_argument("--label", default="")
    a = ap.parse_args(argv)
    LAST.clear()
    bl = [b for b in blocks_of(a.dump) if b["seq"] == a.block]
    if not bl:
        raise SystemExit("tqbench: no block %d" % a.block)
    h = bl[0]
    kind = D.KINDS[h["kind"]]
    hdr = (h["off_set"], h["range"], h["off_raw"], 20)
    tr = read_truth(a.truth) if a.truth else None
    rc = 0
    if kind == "STROKES":
        raw, flags, lives, base = strokes_input(h, a.recon)
        t0 = h["end_ms"] - len(raw)                 # the block's ms 0 on the recorder's clock (the header's end)
        ph, rows, (c, ex, mx, mean, bad, p99) = fit_phase(a.replay, hdr, raw, flags, lives)
        run_engine(a.replay, hdr, raw, flags, list(range(ph, len(raw), CALL_MS)))
        LAST.update(kind=kind, phase=ph, live=dict(calls=c, exact=ex, max=mx, mean=mean, bad=bad, p99=p99))
        print("block %d STROKES %.1f s: the replayed live norm against the block's own, %d calls (phase %d of 26, fitted"
              " [the count per period, then the least residual]): exact %d (%.0f %%), |residual| mean %.2f, 99 %% <= %d,"
              " max %d norm; periods whose call count differs %d"
              % (h["seq"], len(raw) / 1000.0, c, ph, ex, 100.0 * ex / max(c, 1), mean, p99, mx, bad))
        print("  NOT EXACT BY CONSTRUCTION: the live norm is the 1 ms filter of the ADC at the call's ms; the block holds"
              " the 10 ms floored means of the unfiltered ADC (recon %s) and not the call's ms" % a.recon)
        ev_off = t0
        ms0 = 100 * h.get("p0", 0)                  # the decoder's ms of the bench's sample 0 (2026-12-10): a wrapped,
        if ms0:                                     # uncut block's period 0 is dropped by tqrec_decode.walk (p0 = 1);
            print("  period 0 dropped by the decoder (p0 = 1): the bench's ms 0 is the decoder's (--out / --reply) ms %d;"
                  " --events are given on the decoder's clock" % ms0)
    else:
        d = D.edges_rows(h)
        raw, flags, samples, t = [], [], {}, 0
        base = max(h["off_clamp"] - 16, 0)
        for r in d:
            if r[3] != "edge":
                continue
            dt, smp, mn = r[4], r[5], r[6]         # the record written at edge k + 1: the ms from k to k + 1, the
            if not raw:                             # interval's mean, and the ring's sample OF EDGE k + 1 (the one
                raw, flags = [mn + base], [1]       # staged before the edge's ms is formatted: tq_rec.c tqrec_edges;
            raw += [mn + base] * dt                 # tq_rec.h's "stored for edge k" reads otherwise). The block's
            flags += [0] * dt                       # first edge (ms 0) has no sample in the block: rebuilt from the
            t += dt                                 # mean, so the ring is exact from its 21st sample on
            flags[t] |= 1
            if smp != "":
                samples[t] = smp
        rows = run_engine(a.replay, hdr, raw, flags, list(range(0, len(raw), CALL_MS)), samples)
        LAST.update(kind=kind, samples=len(samples))
        print("block %d EDGES: %d edges; the ring's samples given exactly; the live norm NOT in the block (the interval's"
              " mean held; the call phase unknown: 0)" % (h["seq"], len(samples)))
        ev_off = None
        ms0 = 0                                     # EDGES: both count from the block's first edge (edges_rows' t)
    ring = list(RING)
    if tr:
        # the full input: every ms's ADC, edge, reset and call at its ms -> must equal the firmware's own, call by call
        M = tr["M"]
        tt0 = M[0][0]
        calls = [c[0] for c in tr["C"] if c[0] >= tt0]
        full = run_engine(a.replay, hdr, [m[1] for m in M], [m[3] for m in M], calls, t0=tt0)
        fw = {c[0]: c[1:] for c in tr["C"]}
        diff = [r["t"] for r in full if fw.get(r["t"]) != (r["live"], r["noexpo"], r["ref"])]
        print("full input (the model's every ms): %d calls against the firmware's own live / noExpo / delta: %s"
              % (len(full), "EXACT" if not diff and full else "DIFFERS at %d calls (first %s)" % (len(diff), diff[:3])))
        LAST["full_exact"] = bool(full) and not diff
        if diff or not full:
            rc = 1
        if kind == "STROKES":                       # the block's ms 0 on the model's clock: by the first edge
            t0 = next(m[0] for m in M if m[3] & 1) - next(i for i, f in enumerate(flags) if f & 1)
            tp = [c[0] - t0 for c in tr["C"] if c[0] >= t0]
            print("  the true call phase in the block: %d (fitted %d)" % (tp[0] % CALL_MS if tp else -1, ph))
            LAST["true_phase"] = tp[0] % CALL_MS if tp else -1
    # the metrics
    scen = a.scen
    ev = {}
    if tr:
        scen = tr["S"][1]
        rpm = float(tr["S"][2])
        off = (t0 if kind == "STROKES" else None)
        if kind == "EDGES":                         # EDGES: its time from its first edge: the model's first sample
            first = next(m[0] for m in tr["M"] if m[3] & 1)
            off = first - (next(i for i, f in enumerate(flags) if f & 1))
        ev = {k: v - off for k, v in tr["E"].items()}
        # the ring after every sample, the replay's against the firmware's at the same ms (the block's samples)
        fr = {t - off: (s_, n_) for t, s_, n_ in tr["R"]}
        skip = 20 if kind == "EDGES" else 0         # EDGES: the first edge's sample is not in the block
        eq = sum(1 for t, s_, n_ in ring[skip:] if fr.get(t) == (s_, n_))
        LAST["ring_same"] = (eq, len(ring) - skip)
        print("the ring (its sum and count) after each of the block's samples%s equals the firmware's at %d of %d (%s)"
              % (" from the 21st" if skip else "", eq, len(ring) - skip,
                 "EXACT" if eq == len(ring) - skip and ring else "not exact: STROKES rebuilds the samples from the 10 ms"
                 " means" if kind == "STROKES" else "NOT EXACT"))
        true_nm = [(m[0] - off, m[2]) for m in tr["M"]]
        fw_s = [(c[0] - off, c[3] * NM_UNIT) for c in tr["C"]]
    else:
        rpm = a.rpm
        for kv in filter(None, a.events.split(",")):    # on the decoder's clock (its CSV's ms, --reply's t0)
            k, v = kv.split("=")
            ev[k] = int(v) - ms0
        LAST.update(events=dict(ev), ms0=ms0)
        oc = h["off_clamp"]
        true_nm = [(i, D.nm_of(D.kg_of(r - oc))) for i, r in enumerate(raw)]   # [est]: the block's own, linearised
        fw_s = None
    edge_t = [i for i, f in enumerate(flags) if f & 1]
    LAST.update(edge_ms=list(edge_t), ms0=ms0, raw=list(raw))   # tqbench_feed_test: the bench's input on its own clock

    def cad_of(t):
        k = sum(1 for e in edge_t if e <= t)
        if k < 21:
            return None
        return 60000.0 / (edge_t[k - 1] - edge_t[k - 21])
    s = series(rows)
    if fw_s is not None:
        s = dict([("FW (today, the firmware)", fw_s)] + list(s.items()))
    label = a.label or "%s %s block %d" % (os.path.basename(a.dump), kind, h["seq"])
    LAST["metrics"] = {n: metrics(v, ev, scen, true_nm, cad_of, rpm) for n, v in s.items()}
    if fw_s is not None:                            # the replayed reference's delta against the firmware's, call by call
        fwd = dict(fw_s)
        fts = sorted(fwd)
        near = lambda t: min(fts, key=lambda x: abs(x - t))     # EDGES: the calls' phase is not the firmware's
        same = [abs(fwd[t if t in fwd else near(t)] - v) < 1e-9 for t, v in s["REF (today, replayed)"] if t >= 0]
        LAST["ref_same"] = (sum(same), len(same))
        print("the replayed reference's delta equals the firmware's at %d of %d calls" % LAST["ref_same"])
    table(s, ev, scen, true_nm, cad_of, rpm, label)
    return rc


if __name__ == "__main__":
    sys.exit(main())
