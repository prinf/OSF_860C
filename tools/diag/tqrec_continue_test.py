#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_continue_test.py - STROKES goes on as the bike's recorder (473) writes it, and 473's area met by this one.

  python3 -I tqrec_continue_test.py GEN473 GEN GEN_PART

GEN473: tqrec_reply_gen473 (tqrec473/, the bike's, frozen); GEN: the repo's recorder (area form 3); GEN_PART: GEN with
the record written into the ring while it is being made (the mutant).
  (473 pauses at a standstill and keeps the last second before the ride; GEN records it all: its block ends with 473's.)
  1. Rides below the ring's size (473's 291 periods, GEN's 283): GEN's data ends with 473's, byte for byte. The control:
     one ride changed by 1 ms must differ.
  2. A ride of EXACTLY 283 periods in 473: byte-identical (nothing half written).
  3. Past it (G1-0's review, H3: the common case of a long recording): GEN's 283 periods are 473's newest 283, byte for
     byte (473's own period 0, which its ring may hold half written, is older than these, or is the one its decoder drops).
  4. GEN_PART fails 2 or 3.
  5. 473's area as GEN's flash: an old block at the new base = not ready, no Save, nothing written; a short old block (pages
     1 ... 4): an empty area, and GEN's own blocks verify.
The images live under ~/.cache/osf-mutate, removed through safe_rm (the one way).
"""
import os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm                  # noqa: E402
import rec_decode as N          # noqa: E402
import tqrec_decode as O        # noqa: E402

RIDES = ["start:120:400:0", "repush:60:300:1500:80:250:0:300", "none:4000", "start:90:250:7:12000", "repush:30:150:2000:60:200:3:0"]
OTHER = RIDES[:-1] + ["repush:30:150:2000:60:200:4:0"]
EXACT = "start:100:350:0:26500"     # 283 periods
PAST = ["start:100:350:0:%d" % h for h in (26600, 26900, 27200, 27300, 27400, 28000, 31000, 40000)]
PER = O.PERIOD
fails = []


def check(c, msg):
    print(("ok   " if c else "FAIL ") + msg)
    if not c:
        fails.append(msg)


def data(D, gen, root, specs):
    """the data of the blocks a generator writes for the rides (D: its decoder)"""
    p = os.path.join(root, "x.img")
    r = subprocess.run([gen, p] + specs, capture_output=True, text=True, timeout=300)
    if r.returncode:
        raise SystemExit("tqrec_continue_test: %s failed: %s" % (gen, r.stdout + r.stderr))
    img = open(p, "rb").read()
    if D is N:
        img = img[N.AREA_BASE - N.REGION_BASE:]
        return [h["data"] for h in N.walk(img, N.area(img)[0]["epoch"])[0]]
    img = img[O.AREA_BASE - O.REGION_BASE:]
    ar = O.area(img)[0]
    return [img[h["page"] * 256 + O.HDR: h["page"] * 256 + O.HDR + h["len"]] for h in O.walk(img, ar["epoch"])[0]]


def long_rides(g473, gen, root):
    """what is wrong with the exact fill and past it, as a list"""
    bad = []
    a, b = data(O, g473, root, [EXACT])[0], data(N, gen, root, [EXACT])[0]
    if a != b or len(a) != 283 * PER:
        bad.append("the exact fill: %d and %d periods, %s" % (len(a) // PER, len(b) // PER, "equal" if a == b else "different"))
    for s in PAST:
        a, b = data(O, g473, root, [s])[0], data(N, gen, root, [s])[0]
        if len(b) != 283 * PER or len(a) <= len(b) or a[-len(b):] != b:
            bad.append("%s: %d and %d periods, not 473's newest" % (s, len(a) // PER, len(b) // PER))
    return bad


def runs(g473, gen, part, root):
    each = lambda D, g, rides: [data(D, g, root, [s])[0] for s in rides]     # (an image a ride: the area holds 56 pages)
    a, b = each(O, g473, RIDES), each(N, gen, RIDES)
    ends = lambda b: [len(x) >= 10 * PER and len(y) > len(x) and y.endswith(x) for x, y in zip(a, b)]
    check(len(a) == len(b) == len(RIDES) and all(ends(b)), "below the ring's size: %d rides, each block ends with 473's: %s" % (len(a), ends(b)))
    check(ends(each(N, gen, OTHER)) == [True] * (len(RIDES) - 1) + [False], "the control: one ride changed by 1 ms differs")
    bad = long_rides(g473, gen, root)
    check(not bad, "the exact fill and %d rides past it: 473's newest 283 periods %s" % (len(PAST), bad))
    check(bool(long_rides(g473, part, root)), "the mutant (half-written records in the ring) fails there")
    old, out = os.path.join(root, "old.img"), os.path.join(root, "out.img")
    for spec, ready in (("start:100:350:0", False), ("none:500", True)):
        subprocess.run([g473, old, spec], check=True, capture_output=True)
        o = open(old, "rb").read()
        used = O.walk(o[0x400:], 1)[2]
        r = subprocess.run([gen, "--from", old, out, "start:100:350:0"], capture_output=True, text=True)
        if not ready:
            check(used > 5 and r.returncode == 1 and "the Save of" in r.stdout and not os.path.exists(out),
                  "an old block at the base (old pages to %d): no Save: %s" % (used - 1, r.stdout.strip()))
        else:
            n = open(out, "rb").read() if r.returncode == 0 else o
            img = n[0x900:][:N.AREA_PAGES * 256]
            check(used <= 5 and r.returncode == 0 and n[0x400:0x900] == o[0x400:0x900] and N.area(img)[0] is not None
                  and len(N.walk(img, 1)[0]) == 1 and not N.walk(img, 1)[1], "a short old block (old pages to %d): an empty area, one block" % (used - 1))


def main(argv):
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="tqreccont-", dir=base)
    try:
        runs(*([os.path.abspath(a) for a in argv[1:4]] + [root]))
    finally:
        gone = safe_rm.remove_tree(root, base)
    print("tqrec_continue_test: %s" % ("ALL OK" if not fails else "%d FAILED" % len(fails)))
    return 1 if fails or not gone else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
