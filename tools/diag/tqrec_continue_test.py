#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_continue_test.py - an area made by the bike's recorder (473), with blocks, is walked by a newer recorder B,
appended to, and every block decoded (485, the hub's ruling of 2026-12-10; G1-0 on guided-rec: B = the STROKES-only
recorder, the hub's ruling (a) of 2026-12-10).

  python3 -I tqrec_continue_test.py GEN473 GENB IDB [GENB_GT]

GEN473: tqrec_reply_gen473 (tqrec473/, the bike's recorder, frozen); GENB: a generator on recorder B built with
DIAG_BUILD_ID IDB. B is given 473's area as its flash at power-on (--from).
  1. 473 writes two STROKES blocks into an empty area (the area page: build 473).
  2. B boots on it (the boot walk finds the append point) and writes two more.
  3. tqrec_decode.py --verify: OK, 4 blocks, one epoch. Every byte of the area page and of 473's two blocks unchanged.
     The blocks numbered 1 ... 4 in order, B's two from the page after 473's last. The decoder's text: the area made
     by build 473, and the sentence that a block does not record its build. --reply reads every push of all four.
  4. B into an empty area: the area page says IDB.
  5. The control (the check can fail): B NOT given 473's area (an erased flash at power-on): 473's blocks are gone.
  6. STROKES unchanged (G1-0, the hub's condition (3)): 473 and B, each into an empty area with the same rides (none
     longer than B's ring: 473's is 29.1 s, G1-0's 28.3 s), write byte-identical blocks (pages 1 ... end; the area
     page differs by its build id alone). The control: one ride changed must make them differ.
  7. The exact fill (the hub's ruling of 2026-12-10, a named exception): a ride that fills B's ring EXACTLY (283
     periods, start HOLD 26,500 ms) - B flags it wrapped, 473 (whose ring is 291) does not; the block's bytes differ
     in the flag bit, the header's crc and period 0 ALONE (B's period 0 is the slot the newest period was being
     written into - the ring's size, not the flag - and it is the period the decoder drops), and the decoder drops
     period 0 of B's block only. GENB_GT (B built
     with tqrec_grow's `>` put back, 473's form) must fail this step.
The images live under ~/.cache/osf-mutate, removed through safe_rm (the one way).
"""
import os, re, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402

DEC = os.path.join(HERE, "tqrec_decode.py")
AREA_OFF = 0x1000C400 - 0x1000C000         # the area in the region file
PAGE = 256
fails = []


def check(c, msg):
    print(("ok   " if c else "FAIL ") + msg)
    if not c:
        fails.append(msg)


def sh(args):
    r = subprocess.run(args, capture_output=True, text=True, timeout=300)
    return r.returncode, r.stdout + r.stderr


def dec(img, *flags):
    return sh([sys.executable, "-I", DEC] + list(flags) + [img])


EXACT = "start:100:350:0:26500"     # B's ring (283 periods) filled exactly: found by the period count, 2026-12-10
HOLE_OFF = (5, 30, 31) + tuple(range(32, 32 + 28))  # the header's flags and crc (tq_rec.h tqrec_hdr_t), period 0


def exact_fill(g473, gb, root, say):
    """step 7: True when B's exact-fill block differs from 473's in the flag bit and the crc alone"""
    x, y = os.path.join(root, "x.img"), os.path.join(root, "y.img")
    r1, _ = sh([g473, x, EXACT])
    r2, _ = sh([gb, y, EXACT])
    ix, iy = open(x, "rb").read(), open(y, "rb").read()
    hx = AREA_OFF + PAGE
    ln = ix[hx + 10] | (ix[hx + 11] << 8)
    diff = [i - hx for i in range(hx, hx + 32 + ln) if ix[i] != iy[i]]
    _, ox = dec(x)
    _, oy = dec(y)
    res = [r1 == 0 and r2 == 0 and ln == 283 * 28,
           ix[hx + 5] & 3 == 0 and iy[hx + 5] & 3 == 1 and (ix[hx + 5] ^ iy[hx + 5]) == 1,
           set(diff) <= set(HOLE_OFF) and 5 in diff,
           "period 0 dropped" in oy and "period 0 dropped" not in ox]
    if say:
        check(res[0], "the exact fill: both blocks 283 periods (%d B)" % ln)
        check(res[1], "the exact fill: B flags it wrapped (flags %#x), 473 does not (%#x)" % (iy[hx + 5], ix[hx + 5]))
        check(res[2], "the exact fill: the bytes differ at block offsets %s only (allowed: 5, 30, 31, period 0 32-59)" % diff)
        check(res[3], "the exact fill: the decoder drops period 0 of B's block, keeps 473's")
    return all(res)


def main(argv):
    g473, gb, idb = os.path.abspath(argv[1]), os.path.abspath(argv[2]), argv[3]
    ggt = os.path.abspath(argv[4]) if len(argv) > 4 else None
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="tqreccont-%s-" % time.strftime("%Y%m%d-%H%M%S"), dir=base)
    rc = 1
    try:
        a, b, c, d, e, f, g = (os.path.join(root, n) for n in ("a.img", "b.img", "c.img", "d.img", "e.img", "f.img", "g.img"))
        r1, o1 = sh([g473, a, "start:120:400:0", "repush:60:300:1500:80:250:0"])
        r2, o2 = sh([gb, "--from", a, b, "start:100:350:0", "repush:40:200:1200:90:300:0"])
        check(r1 == 0 and "(build 473): 2 blocks" in o1, "473 writes 2 blocks into an empty area: " + o1.strip().split("\n")[-1][:60])
        check(r2 == 0 and "(build %s): 2 blocks" % idb in o2, "B boots on 473's area and writes 2 more: " + o2.strip().split("\n")[-1][:60])
        if fails:
            return 1
        rv, ov = dec(b, "--verify")
        check(rv == 0 and re.search(r"^verify: OK epoch (\d+) blocks 4 pages (\d+)$", ov, re.M) is not None,
              "--verify on the continued area: %s" % ov.strip().split("\n")[-1])
        _, oa = dec(a)
        _, ob = dec(b)
        ua = re.search(r"^area: epoch (\d+), build (\d+), form \d+; (\d+) blocks, pages 1 \.\.\. (\d+) used", oa, re.M)
        ub = re.search(r"^area: epoch (\d+), build (\d+), form \d+; (\d+) blocks, pages 1 \.\.\. (\d+) used", ob, re.M)
        check(ua is not None and ub is not None and ua.group(1) == ub.group(1) and ub.group(2) == "473" and ub.group(3) == "4",
              "one epoch, the area made by 473, 4 blocks: %s" % (ub.group(0) if ub else "-"))
        check("the area was made by build 473; a block does not record its build (if the image was changed without making "
              "the area ready again, blocks after the change come from the newer build)" in ob, "the decoder's sentence on the build")
        ia, ib = open(a, "rb").read(), open(b, "rb").read()
        end_a = int(ua.group(4)) + 1 if ua else 1
        check(ia[AREA_OFF:AREA_OFF + end_a * PAGE] == ib[AREA_OFF:AREA_OFF + end_a * PAGE],
              "the area page and 473's blocks (pages 0 ... %d) byte-identical after B's Saves" % (end_a - 1))
        blk = re.findall(r"^block (\d+) page (\d+) (\w+) epoch (\d+)", ob, re.M)
        check([x[0] for x in blk] == ["1", "2", "3", "4"] and len(blk) == 4 and int(blk[2][1]) == end_a,
              "blocks 1 ... 4 in order, B's first at page %d (the page after 473's last): %s" % (end_a, blk))
        rr, orr = dec(b, "--reply")
        ev = re.findall(r"CATCH reads", orr)
        check(rr == 0 and len(ev) >= 6, "--reply reads every push of the four blocks (%d CATCH lines; 6 pushes)" % len(ev))
        r3, _ = sh([gb, c, "start:100:350:0"])
        _, oc = dec(c)
        check(r3 == 0 and re.search(r"^area: epoch \d+, build %s," % idb, oc, re.M) is not None
              and "the area was made by build %s" % idb in oc, "B into an empty area: the area page says %s" % idb)
        r4, _ = sh([gb, d, "start:100:350:0", "repush:40:200:1200:90:300:0"])
        idd = open(d, "rb").read()
        check(r4 == 0 and idd[AREA_OFF:AREA_OFF + end_a * PAGE] != ia[AREA_OFF:AREA_OFF + end_a * PAGE],
              "the control: B not given 473's area keeps none of it (the byte check can fail)")
        rides = ["start:120:400:0", "repush:60:300:1500:80:250:0:300", "none:4000", "start:90:250:7:12000",
                 "repush:30:150:2000:60:200:3:0"]
        r5, _ = sh([g473, e] + rides)
        r6, _ = sh([gb, f] + rides)
        _, oe = dec(e)
        ue = re.search(r"^area: epoch (\d+), build (\d+), form \d+; (\d+) blocks, pages 1 \.\.\. (\d+) used", oe, re.M)
        end_e = int(ue.group(4)) + 1 if ue else 1
        ie, iff = open(e, "rb").read(), open(f, "rb").read()
        check(r5 == 0 and r6 == 0 and ue is not None and ue.group(3) == str(len(rides))
              and ie[AREA_OFF + PAGE:AREA_OFF + end_e * PAGE] == iff[AREA_OFF + PAGE:AREA_OFF + end_e * PAGE],
              "STROKES unchanged: 473 and B write byte-identical blocks for %d rides (pages 1 ... %d)" % (len(rides), end_e - 1))
        r7, _ = sh([gb, g] + rides[:-1] + ["repush:30:150:2000:60:200:4:0"])
        ig = open(g, "rb").read()
        check(r7 == 0 and ie[AREA_OFF + PAGE:AREA_OFF + end_e * PAGE] != ig[AREA_OFF + PAGE:AREA_OFF + end_e * PAGE],
              "the control: one ride changed (PHASE 3 -> 4 ms) and the blocks differ (the comparison can fail)")
        ok7 = exact_fill(g473, gb, root, True)
        if ggt:
            check(not exact_fill(g473, ggt, root, False), "the mutant: B with `>` put back fails the exact-fill step")
        check(ok7, "the exact fill: B flags it; the flag bit, the crc and the dropped period 0 the only difference")
        print("tqrec_continue_test: %s" % ("ALL OK" if not fails else "%d FAILED" % len(fails)))
        rc = 1 if fails else 0
    finally:
        if not safe_rm.remove_tree(root, base):
            print("tqrec_continue_test: the removal of %s was REFUSED or failed (above)" % root)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
