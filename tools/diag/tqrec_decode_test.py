#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_decode_test.py - M48: tqrec_decode.py's cases.

    python3 -I tqrec_decode_test.py [IMAGE]

(1) The scaling: the 9-point map at its points and between them (map_ui16's rounding), the cap, kg and Nm.
(2) An area built HERE, by hand from the formats (tq_rec.h), independent of tq_rec.c: a block of each kind, an older
    epoch's block after them; every CSV value checked, the summaries, --verify OK.
(3) --verify refuses: an erased area page, a broken area crc, a wrong magic, one byte of a block's data changed, a
    sequence gap, a block leaving the area, a dump too short.
(4) IMAGE (tqrec_test's region, written by the real tq_rec.c): --verify OK, its epoch and blocks, and every block
    decoded without a warning.
Prints ALL OK, exit 0.
"""
import io, os, struct, sys, tempfile, contextlib, csv

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tqrec_decode as T

fails = 0


def check(c, msg):
    global fails
    if not c:
        fails += 1
        print("FAIL: " + msg)


def run(img, *args):
    with tempfile.TemporaryDirectory() as d:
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

# ---- (4) the real code's image
if len(sys.argv) > 1:
    im = open(sys.argv[1], "rb").read()        # tqrec_test's image: the region (0x5000 B from 0x1000C000)
    rc, out, _ = run(im, "--verify")
    check(rc == 0 and out.startswith("verify: OK epoch 1 blocks 3 "), "tqrec_test's image: %r" % out)
    rc, out, files = run(im)
    check(rc == 0 and "WARNING" not in out and len(files) == 3, "tqrec_test's image decoded: %r" % out)

if fails:
    print("tqrec_decode_test: %d FAILED" % fails)
    sys.exit(1)
print("tqrec_decode_test: ALL OK")
