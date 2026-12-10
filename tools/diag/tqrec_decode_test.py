#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_decode_test.py - M48: tqrec_decode.py's cases.

    python3 -I tqrec_decode_test.py [IMAGE[:N]]       N: the blocks IMAGE holds (default 3)

(1) The scaling: the 9-point map at its points and between them (map_ui16's rounding), the cap, kg and Nm.
(2) An area built HERE, by hand from the formats (tq_rec.h), independent of tq_rec.c: a block of each kind, an older
    epoch's block after them; every CSV value checked, the summaries, --verify OK.
(3) --verify refuses: an erased area page, a broken area crc, a wrong magic, one byte of a block's data changed, a
    sequence gap, a block leaving the area, a dump too short.
(4) IMAGE (a region written by a real recorder: tqrec_test's, G1-0's STROKES-only tq_rec.c; or tqrec_reply_gen473's
    three kinds, the bike's 473): --verify OK, its epoch and N blocks, and every block decoded without a warning.
(5) 473 (the review of 465, F3 / F5): period 0 of a wrapped STROKES block, the stop flag, EDGES' dt 254, every page
    accounted for by --verify, and the single-bit sweep (one flip per byte of every page the verify vouches for:
    0 missed) over (2)'s area and over IMAGE.
Prints ALL OK, exit 0.
    python3 -I tqrec_decode_test.py IMAGE --mutants     the decoder's 473 mutants, each run through this whole test
                                                        (in memory: the mutated text is never written); all must fail it
"""
import io, os, struct, sys, tempfile, contextlib, csv, types, runpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
MUTANTS = [
    ("f3-period0-kept", 'if h["kind"] == 1 and ((h["flags"] & 3) == 1 or', 'if 0 and ((h["flags"] & 3) == 1 or'),
    ("f3-dropped-when-cut", '((h["flags"] & 3) == 1 or ((h["flags"] & 2)', '((h["flags"] & 1) or ((h["flags"] & 2)'),
    ("d3-full-unflagged-kept", '((h["flags"] & 3) == 1 or ((h["flags"] & 2) == 0 and len(data) == STROKES_CAP))', '((h["flags"] & 3) == 1)'),
    ("d3-full-cut-dropped", '((h["flags"] & 2) == 0 and len(data) == STROKES_CAP)', '(len(data) == STROKES_CAP)'),
    ("d3-ring-one-period-short", "STROKES_CAP = 291 * PERIOD", "STROKES_CAP = 290 * PERIOD"),
    ("f3-times-shift", 'row = [(pi + p0) * 100 + w * 10,', 'row = [pi * 100 + w * 10,'),
    ("gap-run-31", "GAP_RUN = 30 ", "GAP_RUN = 31 "),
    ("gap-end-not-29", "(at_end and len(run) >= GAP_RUN - 1)", "(at_end and len(run) >= GAP_RUN)"),
    ("dt254-rpm", '"%.1f" % (60000.0 / (20 * c)) if c < 254 else ""', '"%.1f" % (60000.0 / (20 * c))'),
    ("dt254-plain", 'c if c < 254 else ">=254"', 'c'),
    ("f5-padding-unchecked", 'if pad != b"\\xff" * len(pad):\n            fails.append("block', 'if 0:\n            fails.append("block'),
    ("f5-this-epoch-ok", 'if h["epoch"] == epoch:\n                fails.append(', 'if 0:\n                fails.append('),
    ("f5-above-ok", 'elif h["epoch"] > epoch:', 'elif 0:'),
    ("f5-bad-header-ok", 'fails.append("page %d: a header behind the walk', 'notes.append("page %d: a header behind the walk'),
    ("f5-near-magic-ok", 'return w != magic and bin(w ^ magic).count("1") <= 2', 'return False'),
    ("f5-old-padding-ok", 'fails.append("page %d: the older block', 'notes.append("page %d: the older block'),
    ("nohdr-not-printed", "        for n in nowh:\n            print(n)\n", ""),
    ("nohdr-as-note", "            if n not in nowh:\n", "            if 1:\n"),
    ("f5-verify-ignores", "        if fails:\n            for f in fails:\n                print(f)", "        if 0:\n            for f in fails:\n                print(f)"),
]
if "--mutants" in sys.argv:
    src = open(os.path.join(HERE, "tqrec_decode.py")).read()
    alive = []
    args = [a for a in sys.argv if a != "--mutants"]
    for name, old, new in MUTANTS:
        if src.count(old) != 1:
            print("tqrec_decode_test: mutant %s: its text is found %d times - the list is stale" % (name, src.count(old)))
            sys.exit(2)
        m = types.ModuleType("tqrec_decode")
        exec(compile(src.replace(old, new), "tqrec_decode.py(%s)" % name, "exec"), m.__dict__)
        sys.modules["tqrec_decode"] = m
        sys.argv = list(args)
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                runpy.run_path(os.path.abspath(__file__), run_name="__main__")
            rc = 0
        except SystemExit as e:
            rc = e.code
        first = next((l for l in buf.getvalue().splitlines() if l.startswith("FAIL")), "")
        print("tqrec_decode_test: mutant %-22s %s %s" % (name, "killed" if rc else "ALIVE ", first[:110]))
        if not rc:
            alive.append(name)
    print("tqrec_decode_test: %d decoder mutants, %d killed%s" % (len(MUTANTS), len(MUTANTS) - len(alive),
          (", ALIVE: " + " ".join(alive)) if alive else ""))
    sys.exit(1 if alive else 0)
import tqrec_decode as T
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)

# the scratch rule: the test's folders under ~/.cache/osf-mutate (not /tmp), one per run(), removed through safe_rm
SCRATCH = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
fails = 0


def check(c, msg):
    global fails
    if not c:
        fails += 1
        print("FAIL: " + msg)


def run(img, *args):
    os.makedirs(SCRATCH, exist_ok=True)
    d = tempfile.mkdtemp(prefix="tqrec_decode_test_", dir=SCRATCH)
    try:
        fn = os.path.join(d, "dump.bin")
        open(fn, "wb").write(img)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = T.main([fn] + list(args) + (["--out", os.path.join(d, "csv")] if "--verify" not in args else []))
        files = {}
        if os.path.isdir(os.path.join(d, "csv")):
            for f in os.listdir(os.path.join(d, "csv")):
                files[f] = list(csv.reader(open(os.path.join(d, "csv", f))))
        return rc, out.getvalue(), files
    finally:
        if not safe_rm.remove_tree(d, SCRATCH):
            print("tqrec_decode_test: %s NOT removed (safe_rm refused; above): report it" % d)
            sys.exit(2)


def crc(b, c=0xFFFF):
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def area_page(epoch):
    p = bytearray(b"\xff" * 256)
    struct.pack_into("<IHHB", p, 0, 0x41525154, epoch, 465, 1)
    struct.pack_into("<H", p, 254, crc(p[:254]))
    return bytes(p)


def block(kind, seq, epoch, data, flags=0x10, dur=0, end=123456, off_clamp=241):
    h = bytearray(32)
    struct.pack_into("<IBBHHHHHHHHHHHBB", h, 0, 0x42525154, kind, flags, seq, epoch, len(data), 77, end & 0xFFFF, end >> 16,
                     dur, 239, off_clamp, 230, 160, 9, 2)
    struct.pack_into("<H", h, 30, crc(bytes(data), crc(bytes(h[:30]))))
    b = bytes(h) + bytes(data)
    return b + b"\xff" * ((-len(b)) % 256)


def image(blocks, epoch=3, tail=b""):
    img = area_page(epoch) + b"".join(blocks) + tail
    return img + b"\xff" * (T.AREA_PAGES * 256 - len(img))


# ---- (1) the scaling
for d, n in ((-5, 0), (0, 0), (9, 5), (25, 12), (45, 20), (69, 27), (137, 45), (213, 80), (224, 132), (225, 160), (300, 160),
             (100, 35), (1, 1), (17, 9), (218, 104)):
    check(T.norm_of(d) == n, "norm_of(%d) = %d, not %d" % (d, T.norm_of(d), n))
check(abs(T.kg_of(225) - 64.1916) < 1e-3 and abs(T.kg_of(213) - 32.0958) < 1e-3, "kg at the cap / the knee")
check(abs(T.nm_of(10.0) - 16.677) < 1e-3, "Nm at 170 mm")

# ---- (2) a hand-built area
OC, BASE = 241, 225
st = bytearray()
for pi in range(3):
    for w in range(10):
        st += bytes([16 + pi * 10 + w, (15 if w != 3 else 3) | ((pi & 3) << 4) | ((w == 5) << 6) | ((w == 7) << 7)])
    st += bytes([pi | (2 << 5), 50, 60, 70, 11, 22, 0xEE, 0xEE, 0, 0, 0, 0][:8])
ed = bytearray()
ed += bytes([40, 0xFF, 16, 10])         # edge 1: dt 40, no sample, mean t8 16 (delta 0), min 10
ed += bytes([50, 33, 116, 20])          # edge 2
ed += bytes([0xFF, 3, 30, 5])           # brake on, 20 ms after the edge
ed += bytes([0, 1 | (1 << 5), 4, 5, 6]) # status: turn 1, brake
ed += bytes([0xFF, 1, 0, 2])            # a back-pedal reset
rw = bytearray()
for i, (r12, flags) in enumerate(((964, 0), (968, 1), (1600, 8 | 4), (2000, 8 | 2))):
    w = r12 | ((flags & 7) << 12) | ((flags >> 3) << 15)
    rw += struct.pack("<H", w)
b1 = block(1, 1, 3, st, dur=3)
b2 = block(3, 2, 3, ed, flags=0x13, dur=1)
b3 = block(2, 3, 3, rw, flags=0x12, dur=0)
old = block(1, 4, 2, st)                # an older epoch's block behind them: not walked
img = image([b1, b2, b3], tail=old)
rc, out, files = run(img)
check(rc == 0, "decode exit %d:\n%s" % (rc, out))
check("area: epoch 3, build 465, form 1; 3 blocks, pages 1 ... 3 used, %d free" % (T.AREA_PAGES - 4) in out, "area line: " + out.splitlines()[0])
check("block 1 page 1 STROKES epoch 3 session 77: 0.3 s, end 123456 ms, start 123156 ms, 84 B, from its start, 3 edges" in out,
      "STROKES summary: " + out)
check("block 2 page 2 EDGES epoch 3 session 77: 0.1 s" in out and "wrapped, CUT, 2 edges, 1 turns, cadence 60-75 rpm" in out,
      "EDGES summary: " + out)
check("block 3 page 3 RAW" in out and "half A 0.002 s, half B 0.002 s" in out and "offset_init 239 (clamped 241)" in out,
      "RAW summary: " + out)
s = files.get("block1_strokes.csv")
check(s is not None and len(s) == 31, "STROKES rows")
if s:
    check(s[1][:11] == ["0", "16", "241", "0", "0.00", "0.00", "0", "", "0", "0", "0"], "STROKES row 0: %s" % s[1])
    check(s[4][7] == "3" and s[6][9] == "1" and s[8][10] == "1", "STROKES edge ms / reset / brake")
    check(s[10][11:] == ["0", "50", "60", "70", "11", "22", "", ""], "STROKES status: %s" % s[10][11:])
    check(s[30][11] == "2" and s[11][8] == "1", "STROKES index")
    r = s[21]       # period 2, word 0: t8 36 -> raw 261, delta 20 (map 9 ... 25 -> 5 ... 12: norm 10)
    check(r[2] == "261" and r[3] == "20" and r[4] == "%.2f" % (T.norm_of(20) * 67 / 167), "STROKES kg: %s" % r)
e = files.get("block2_edges.csv")
check(e is not None and [x[3] for x in e[1:]] == ["edge", "edge", "brake", "status", "reset"], "EDGES records")
if e:
    check(e[1][:8] == ["0", "1", "40", "edge", "40", "", "16", "10"] and e[1][10] == "75.0", "EDGES edge 1: %s" % e[1])
    check(e[2][5] == "33" and e[2][6] == "116" and e[2][8] == "%.2f" % T.kg_of(100), "EDGES edge 2: %s" % e[2])
    check(e[3][2] == "110" and e[3][11] == "brake on", "EDGES brake: %s" % e[3])
    check(e[4][0] == "1" and e[4][12:] == ["4", "5", "6"], "EDGES status: %s" % e[4])
    check(e[5][11] == "back-pedal", "EDGES reset: %s" % e[5])
r = files.get("block3_raw.csv")
check(r is not None and [x[:3] for x in r[1:]] == [["0", "A", "964"], ["1", "A", "968"], ["0", "B", "1600"], ["1", "B", "2000"]],
      "RAW rows: %s" % (r[1:] if r else None))
if r:
    check(r[2][6:] == ["1", "0", "0"] and r[3][6:] == ["0", "0", "1"] and r[4][6:] == ["0", "1", "0"], "RAW flags")
    check(r[3][4] == str(400 - OC) and r[3][5] == "%.2f" % T.kg_of(400 - OC), "RAW scaling: %s" % r[3])
rc, out, _ = run(img, "--verify")
check(rc == 0 and out.strip().splitlines()[-1] == "verify: OK epoch 3 blocks 3 pages 3", "verify OK: %r" % out)

# ---- (3) --verify refuses
def refused(im, why):
    rc, out, _ = run(im, "--verify")
    check(rc == 1 and "verify: FAILED" in out, "%s: exit %d %r" % (why, rc, out))

refused(b"\xff" * 256 + img[256:], "an erased area page")
bad = bytearray(img); bad[254] ^= 1; refused(bytes(bad), "the area crc")
bad = bytearray(img); bad[0] ^= 1; struct.pack_into("<H", bad, 254, crc(bad[:254])); refused(bytes(bad), "the area magic")
bad = bytearray(img); bad[512 + 40] ^= 0x10; refused(bytes(bad), "a data byte of block 2")
refused(image([b1, block(3, 3, 3, ed), b3]), "a sequence gap")
big = bytearray(block(1, 1, 3, st)); struct.pack_into("<H", big, 10, 65 * 256); refused(image([bytes(big)]), "a block leaving the area")
rc, out, _ = run(img[:-256], "--verify")
check(rc == 2, "a short dump: exit %d" % rc)
code = bytes((0x4B + 7 * i) & 0xFF for i in range(T.AREA_BASE - T.REGION_BASE))      # 465's code pages (not 0xFF)
region = code + img
rc, out, _ = run(region + b"\xff" * (T.REGION_LEN - len(region)), "--verify")
check(T.AREA_BASE == 0x1000C400 and T.AREA_PAGES == 62 and rc == 0,
      "the whole region (0x5000 from 0x1000C000) is accepted, its code pages skipped, the area at 0x1000C400")
lost = image([block(2, 1, 3, rw, flags=0x14)])
rc, out, _ = run(lost)
check(rc == 0 and "LOST MS" in out, "the lost flag named: %r" % out)
rc, out, _ = run(lost, "--verify")
ls = out.strip().splitlines()
check(rc == 0 and ls[-1].startswith("verify: OK ") and ls[0] == "WARNING: block 1 RAW: LOST MS (the queue was full at least once: its data has a gap)",
      "--verify warns of the lost flag per block: %r" % out)
lost2 = image([block(1, 1, 3, st, flags=0x14), block(3, 2, 3, ed), block(2, 3, 3, rw, flags=0x14)])
rc, out, _ = run(lost2, "--verify")
w = [l for l in out.splitlines() if l.startswith("WARNING")]
check(rc == 0 and len(w) == 2 and "block 1 STROKES" in w[0] and "block 3 RAW" in w[1], "two lost blocks, two warnings: %r" % out)
rc, out, _ = run(img, "--verify")
check("WARNING" not in out, "no lost flag, no warning")

# ---- (5) 473 (the review of 465, F3 / F5): period 0 of a wrapped STROKES block, the stops, dt 254, every page
def strokes(n, edges):
    """n periods; a PAS edge in word 3 of each period in `edges`; t8 = the period number"""
    d = bytearray()
    for pi in range(n):
        for w in range(10):
            d += bytes([pi & 0xFF, 3 if (w == 3 and pi in edges) else 15])
        d += bytes([0, 50, 60, 70, 0xEE, 0xEE, 0xEE, 0xEE])
    return d

w40 = strokes(40, set(range(40)))
for flags, dropped in ((0x11, True), (0x13, False), (0x10, False)):
    rc, out, files = run(image([block(1, 1, 3, w40, flags=flags, dur=40)]))
    s1 = files.get("block1_strokes.csv")
    if dropped:
        check(rc == 0 and "period 0 dropped (wrapped: half new, half old)" in out and len(s1) == 1 + 390
              and s1[1][0] == "100" and s1[1][1] == "1", "F3: wrapped, not cut: period 0 dropped, t from 100: %r %s" % (out, s1[1] if s1 else None))
    else:
        check(rc == 0 and "dropped" not in out and len(s1) == 1 + 400 and s1[1][0] == "0", "F3: flags %02x: period 0 kept" % flags)

# the delta review's D3: a STROKES block of exactly the whole ring (291 periods, 8,148 B) that is not cut drops period 0
# even without the wrapped flag (the ring's first fill); cut, or one period short: kept
w291, w290 = strokes(291, set(range(291))), strokes(290, set(range(290)))
check(len(w291) == T.STROKES_CAP == 8148, "D3: the ring is 8,148 B")
for d_, flags, dropped, what in ((w291, 0x10, True, "full, not flagged, not cut"), (w291, 0x11, True, "full, wrapped"),
                                 (w291, 0x12, False, "full, cut"), (w290, 0x10, False, "one period short, not flagged")):
    rc, out, files = run(image([block(1, 1, 3, d_, flags=flags, dur=len(d_) // 28)]))
    s1 = files.get("block1_strokes.csv")
    n_ = len(d_) // 28
    if dropped:
        check(rc == 0 and ("period 0 dropped (%s: half new, half old)" % ("wrapped" if flags & 1 else "the whole ring, not flagged (D3)")) in out
              and s1 and len(s1) == 1 + (n_ - 1) * 10 and s1[1][0] == "100" and s1[1][1] == "1",
              "D3: %s: period 0 dropped, t from 100: %s" % (what, s1[1] if s1 else None))
    else:
        check(rc == 0 and "dropped" not in out and s1 and len(s1) == 1 + n_ * 10 and s1[1][0] == "0", "D3: %s: period 0 kept" % what)

# the stops: 30 periods without an edge inside (flagged), 29 inside (not), 29 at the block's end (flagged)
for n, edges, want in ((70, set(range(20)) | set(range(50, 70)), ["t 2000 ... 5000 ms (30 periods without an edge:"]),
                       (69, set(range(20)) | set(range(49, 69)), []),
                       (49, set(range(20)), ["t 2000 ... 4900 ms (29 periods without an edge, at the block's end:"])):
    rc, out, _ = run(image([block(1, 1, 3, strokes(n, edges), dur=n)]))
    got = [l for l in want if l in out]
    check(rc == 0 and len(got) == len(want) and (want or "NOT CONTINUOUS" not in out), "the stop flag, %d periods: %r" % (n, out))

# EDGES: dt 254 = 254 ms or more
e254 = bytearray([40, 0xFF, 16, 10, 254, 20, 16, 10, 50, 21, 16, 10])
rc, out, files = run(image([block(3, 1, 3, e254, dur=3)]))
e = files.get("block1_edges.csv")
check(rc == 0 and e and e[2][4] == ">=254" and e[2][10] == "" and e[3][10] == "60.0" and "1 intervals >= 254 ms" in out
      and "cadence 60-75 rpm" in out, "dt 254: %r %s" % (out, e))

# every page accounted for (--verify)
def verify(im):
    rc, out, _ = run(im, "--verify")
    return rc, out
rc, out = verify(img)          # (2)'s area: an older epoch's block behind the three (it checks): listed, OK
check(rc == 0 and "note: pages 4 ... 4: an older epoch's block (epoch 2, sequence 4, STROKES): checks" in out, "an older block: %r" % out)
T.STRICT = True                # the strict reading: the same area fails (the older block is outside a verified one)
rc, out = verify(img)
check(rc == 1 and "pages 4 ... 4: an older epoch's block" in out, "STRICT: an older block fails: %r" % out)
T.STRICT = False
junk = bytes((7 * i) & 0xFF for i in range(256))
rc, out = verify(image([b1, b2, b3], tail=junk + junk))
L_ = out.splitlines()
check(rc == 0 and len(L_) >= 2 and L_[-2].startswith("written, no header: pages 4 ... 5 ") and L_[-1].startswith("verify: OK epoch 3 blocks 3 "),
      "written pages without a header: listed on their own line, right above the block count, OK: %r" % out)
rc, out = verify(image([b1, b2, b3], tail=junk + b"\xff" * 256 + junk))
L_ = out.splitlines()
check(rc == 0 and len(L_) >= 3 and L_[-3:-1] == [x for x in L_ if x.startswith("written, no header: ")] and L_[-3].startswith("written, no header: pages 4 ... 4 ")
      and L_[-2].startswith("written, no header: pages 6 ... 6 ") and "note: written" not in out, "two ranges: two lines above the block count: %r" % out)
bad = bytearray(image([b1, b2, b3])); bad[256 + 32 + len(st) + 3] = 0x7F
rc, out = verify(bytes(bad))
check(rc == 1 and "block 1 (page 1): its padding is not erased" in out, "padding: %r" % out)
rc, out = verify(image([b1, b2], tail=b"\xff" * 256 + b3.replace(b"\x03\x00\x03\x00", b"\x03\x00\x03\x00")))
check(rc == 1 and "page 4: a block of THIS epoch" in out, "a block of this epoch behind a free page: %r" % out)
hi = bytearray(block(1, 9, 5, st)); rc, out = verify(image([b1, b2, b3], tail=bytes(hi)))
check(rc == 1 and "epoch 5, above the area's 3" in out, "an epoch above: %r" % out)
ob = bytearray(old); ob[40] ^= 1; rc, out = verify(image([b1, b2, b3], tail=bytes(ob)))
check(rc == 1 and "page 4: a header behind the walk's end that does not check" in out, "an older header that does not check: %r" % out)

# the single-bit sweep (the review's, made a test): one flip per byte of every page the verify vouches for - the area
# page, every walked block's pages (header, data, padding), every older block behind (header, data, padding) - must
# fail it; flips in free pages and in written pages without a header are listed, not failed (no crc covers them)
def sweep(im, what):
    rc, out = verify(im)
    check(rc == 0, "%s: verifies before the sweep: %r" % (what, out))
    ar, _ = T.area(im[:T.AREA_PAGES * 256])
    bl, _, end = T.walk(im, ar["epoch"])
    cover = list(range(256))
    for h in bl:
        cover += range(h["page"] * 256, (h["page"] + h["pages"]) * 256)
    q = end
    while q < T.AREA_PAGES:
        h = T.header(im, q)
        if h["magic"] == T.BLOCK_MAGIC:
            cover += range(q * 256, (q + h["pages"]) * 256)
            q += h["pages"]
        else:
            q += 1
    missed = []
    for i in cover:
        b = bytearray(im); b[i] ^= 1 << (i % 8)
        if verify(bytes(b))[0] != 1:
            missed.append(i)
    rest = [i for i in range(0, T.AREA_PAGES * 256, 61) if i not in set(cover)]
    listed = 0
    for i in rest:
        b = bytearray(im); b[i] ^= 1 << (i % 8)
        listed += verify(bytes(b))[0] == 0
    print("tqrec_decode_test: the bit-flip sweep, %s: %d flips over the pages the verify vouches for, %d missed;"
          " %d flips in free / no-header pages listed, not failed (no crc covers them)" % (what, len(cover), len(missed), listed))
    check(not missed, "%s: %d flips missed, first at byte %s" % (what, len(missed), missed[:5]))
sweep(img, "the hand-built area (3 blocks, an older one behind)")

# ---- (4) the real code's image
if len(sys.argv) > 1:
    path, _, nb = sys.argv[1].partition(":")
    nb = int(nb or 3)
    im = open(path, "rb").read()               # a real recorder's image: the region (0x5000 B from 0x1000C000)
    rc, out, _ = run(im, "--verify")
    check(rc == 0 and out.startswith("verify: OK epoch 1 blocks %d " % nb), "the real recorder's image: %r" % out)
    rc, out, files = run(im)
    check(rc == 0 and "WARNING" not in out and len(files) == nb, "the real recorder's image decoded: %r" % out)
    sweep(im[T.AREA_BASE - T.REGION_BASE:], "tqrec_test's image (the real tq_rec.c)")

if fails:
    print("tqrec_decode_test: %d FAILED" % fails)
    sys.exit(1)
print("tqrec_decode_test: ALL OK")
