#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_continue_test.py - 485 (the hub's ruling of 2026-12-10): an area made by 473's recorder, with blocks, is walked
by 485's, appended to, and every block decoded.

  python3 -I tqrec_continue_test.py GEN473 GEN485

GEN473 / GEN485: tqrec_reply_gen built with tq_rec.c's DIAG_BUILD_ID 473 / 485 (the real tq_rec.c, unchanged: the build
id is the only difference). 485's generator is given 473's area as its flash at power-on (--from).
  1. 473 writes two STROKES blocks into an empty area (the area page: build 473).
  2. 485 boots on it (the boot walk finds the append point) and writes two more.
  3. tqrec_decode.py --verify: OK, 4 blocks, one epoch. Every byte of the area page and of 473's two blocks unchanged.
     The blocks numbered 1 ... 4 in order, 485's two from the page after 473's last. The decoder's text: the area made
     by build 473, and the sentence that a block does not record its build. --reply reads every push of all four.
  4. 485 into an empty area: the area page says 485.
  5. The control (the check can fail): 485 NOT given 473's area (an erased flash at power-on): 473's blocks are gone.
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


def main(argv):
    g473, g485 = os.path.abspath(argv[1]), os.path.abspath(argv[2])
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="tqreccont-%s-" % time.strftime("%Y%m%d-%H%M%S"), dir=base)
    rc = 1
    try:
        a, b, c, d = (os.path.join(root, n) for n in ("a.img", "b.img", "c.img", "d.img"))
        r1, o1 = sh([g473, a, "start:120:400:0", "repush:60:300:1500:80:250:0"])
        r2, o2 = sh([g485, "--from", a, b, "start:100:350:0", "repush:40:200:1200:90:300:0"])
        check(r1 == 0 and "(build 473): 2 blocks" in o1, "473 writes 2 blocks into an empty area: " + o1.strip().split("\n")[-1][:60])
        check(r2 == 0 and "(build 485): 2 blocks" in o2, "485 boots on 473's area and writes 2 more: " + o2.strip().split("\n")[-1][:60])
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
              "the area page and 473's blocks (pages 0 ... %d) byte-identical after 485's Saves" % (end_a - 1))
        blk = re.findall(r"^block (\d+) page (\d+) (\w+) epoch (\d+)", ob, re.M)
        check([x[0] for x in blk] == ["1", "2", "3", "4"] and len(blk) == 4 and int(blk[2][1]) == end_a,
              "blocks 1 ... 4 in order, 485's first at page %d (the page after 473's last): %s" % (end_a, blk))
        rr, orr = dec(b, "--reply")
        ev = re.findall(r"CATCH reads", orr)
        check(rr == 0 and len(ev) >= 6, "--reply reads every push of the four blocks (%d CATCH lines; 6 pushes)" % len(ev))
        r3, _ = sh([g485, c, "start:100:350:0"])
        _, oc = dec(c)
        check(r3 == 0 and re.search(r"^area: epoch \d+, build 485,", oc, re.M) is not None
              and "the area was made by build 485" in oc, "485 into an empty area: the area page says 485")
        r4, _ = sh([g485, d, "start:100:350:0", "repush:40:200:1200:90:300:0"])
        idd = open(d, "rb").read()
        check(r4 == 0 and idd[AREA_OFF:AREA_OFF + end_a * PAGE] != ia[AREA_OFF:AREA_OFF + end_a * PAGE],
              "the control: 485 not given 473's area keeps none of it (the byte check can fail)")
        print("tqrec_continue_test: %s" % ("ALL OK" if not fails else "%d FAILED" % len(fails)))
        rc = 1 if fails else 0
    finally:
        if not safe_rm.remove_tree(root, base):
            print("tqrec_continue_test: the removal of %s was REFUSED or failed (above)" % root)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
