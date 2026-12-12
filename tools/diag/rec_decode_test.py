#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rec_decode_test.py - rec_decode.py (the form-3 area) tested.

    python3 -I rec_decode_test.py IMAGE GEN DRIVE START [--mutants]
        IMAGE: a region written by the real recorder (tqrec_test); GEN: tqrec_reply_gen, rides through the real recorder;
        DRIVE, START: regions with one sampled block each (rec_card_test)

(1) An area built HERE by hand from the contract's section 7 (not from rec_store.c): a STROKES block, a DRIVE block
    with a trigger, an older epoch's; every value of the header's line and of the tables.
(2) --verify refuses what is wrong, and the single-bit sweep: one flip per byte of every page it vouches for.
(3) The real recorder's image: verified, decoded, swept; GEN's rides: the reply analysis reads each push.
(4) The real engine's sampled blocks: every value of every row, against what the test's world gave each ms.
--mutants: the decoder's mutants, in memory; each must fail (1) to (4).
"""
import contextlib, csv, fractions, io, os, struct, subprocess, sys, tempfile, types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402
import tqrec_decode as T    # noqa: E402

BASE = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
MUTANTS = [
    ("the crc not checked", 'if T.crc16(h["data"], T.crc16(', 'if 0 and T.crc16(h["data"], T.crc16('),
    ("any epoch counts", 'if h["epoch"] != epoch:', 'if 0:'),
    ("form not checked", 'if h["form"] != FORM or h["hdr_len"] != HDR:', 'if 0:'),
    ("the area page's form not checked", 'if form != FORM:', 'if 0:'),
    ("the area page's crc not checked", 'if T.crc16(ap[:AREA_CRC]) !=', 'if 0 and T.crc16(ap[:AREA_CRC]) !='),
    ("the padding not checked", 'if pad.strip(b"\\xff"):', 'if 0:'),
    ("a damaged header passes", 'elif h["magic"] != BLOCK_MAGIC and T.near_magic(', 'elif 0 and T.near_magic('),
    ("a header that does not count passes", 'if h["magic"] == BLOCK_MAGIC and h["epoch"] >= epoch:', 'if 0:'),
    ("written pages not listed", 'elif pg != ERASED:', 'elif 0:'),
    ("a signed signal read unsigned", 'signed=s["signed"])', 'signed=False)'),
    ("the scale left out", ' * fractions.Fraction(s["scale"])', ' * fractions.Fraction(1)'),
    ("the time from the block's start", 'row = i * h["frame"], [(i - h["pre_n"]) * dt]', 'row = i * h["frame"], [i * dt]'),
    ("the period left out", 'dt = FRAME_MS[h["source"]] * h["period"]', 'dt = FRAME_MS[h["source"]]'),
    ("the 1 ms source as 5 ms", '{0: 5, 1: 1}', '{0: 5, 1: 5}'),
    ("the width left out", 'o += s["width"]', 'o += 1'),
    ("the signal order not compared", 'elif r["signals"] != h["sig"]:', 'elif 0:'),
    ("the frame not compared", 'elif h["nsig"] and h["frame"] !=', 'elif 0 and h["frame"] !='),
    ("a broken record passes", 'if unit and h["data_len"] % unit:', 'if 0:'),
    ("lost not said", 'if h["flags"] & F_LOST:', 'if 0:'),
    ("cut and lost swapped", 'F_CUT, F_LOST, F_RETRIED = 1, 2, 4', 'F_CUT, F_LOST, F_RETRIED = 2, 1, 4'),
    # (549: "a v1 base", the default base changed, is gone: the base is the area page's or the length's, the two below)
    ("545's area at another base", '{0x1000C900: 57,', '{0x1000C400: 57,'),
    ("549's area a page short", '0x1000CE00: 52}', '0x1000CE00: 51}'),
    ("the first area page that counts read, not refused", 'if len(ok) > 1:', 'if 0:'),
    ("the bus in steps only", 'x * D.V_PER_STEP', 'x'),
    ("the zero not subtracted", '(x - z) * D.BATT_A_PER_STEP', 'x * D.BATT_A_PER_STEP'),
    ("PWM: I1 and I2 swapped", '"i1": w0 & 0xFFF, "hall": (w0 >> 12) & 7, "i2": (w0 >> 16) & 0xFFF',
     '"i2": w0 & 0xFFF, "hall": (w0 >> 12) & 7, "i1": (w0 >> 16) & 0xFFF'),
    ("PWM: the duty's top bit lost", '(((w0 >> 15) & 1) << 7) | ', ''),
    ("PWM: the time from the window's start", '"%.1f" % ((i - h["pre_n"]) * PW_US)', '"%.1f" % (i * PW_US)'),
    ("PWM: the zero of u for all three", 'r["i2"] - st["bias_v"], r["i3"] - st["bias_w"]', 'r["i2"] - st["bias_u"], r["i3"] - st["bias_u"]'),
    ("PWM: the zero levels of v and w swapped", 'level oldest bias_v duty target cordic window bias_w "\n                "vbus"',
     'level oldest bias_w duty target cordic window bias_v "\n                "vbus"'),
    ("PWM: dur read as seconds", 'if name(h) == "PWM-RAW" else "%.1f s"', 'if 0 else "%.1f s"'),
    ("PWM: the two leads swapped", '        return st["lead"]\n', '        return st["lead_next"]\n'),
    ("PWM: a lead's span from its pass's fire, not its write", "PW_LEAD_START = 20", "PW_LEAD_START = 3"),
    ("PWM: the lead before past the fire's own record", "PW_LEAD_END = 0", "PW_LEAD_END = 2"),
    ("PWM: the fire's ms as its 16 bits", 'h["trig_ms"] + ((st["ms"] - h["trig_ms"]) & 0xFFFF)', 'st["ms"]'),
    ("PWM: the bus unscaled", 'st["vbus"] * D.V_PER_STEP)', 'st["vbus"] * 0.087)'),
    ("PWM: 549's blocks read as 553's", 'if h["build"] == 549:', 'if 0:'),
    ("PWM: a part window passes", 'else PW_WIN if r and r["name"] == "PWM-RAW" else 0', 'else 0'),
]
fails = []
# this tree's area (the host's images are made with it): 52 pages from 0x1000CE00, OFF into the region
PAGES, OFF = 52, 0x1000CE00 - 0x1000C000


def check(c, msg):
    if not c:
        fails.append(msg)
        print("FAIL " + msg[:400])


def run(D, d, img, *args):
    p = os.path.join(d, "img.bin")
    with open(p, "wb") as f:
        f.write(img)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rc = D.main([p] + list(args))
    return rc, out.getvalue()


def area_page(epoch, form=3, magic=0x41525154):
    b = struct.pack("<IHHB", magic, epoch, 509, form) + b"\xff" * 245
    return b + struct.pack("<H", T.crc16(b))


def block(data, epoch=8, recipe=1, flags=0, index=1, card=0, frame=0, source=2, period=0, sig=(), pre_n=0, trig=(0, 0, 0, 0, 0),
          trig_ms=123456, dur=0, form=3, hdr_len=64, magic=0x33525154):
    """the contract's table, byte offset by byte offset"""
    h = bytearray(64)
    for fmt, o, v in (("I", 0, magic), ("B", 4, form), ("B", 5, hdr_len), ("B", 6, recipe), ("B", 7, flags), ("H", 8, 77), ("B", 10, index),
                      ("B", 11, card), ("H", 12, epoch), ("H", 14, len(data)), ("B", 16, frame), ("B", 17, source), ("B", 18, period),
                      ("B", 19, len(sig)), ("H", 36, pre_n), ("B", 38, trig[0]), ("B", 39, trig[1]), ("H", 40, trig[2]), ("B", 42, trig[3]),
                      ("B", 43, trig[4]), ("I", 44, trig_ms), ("H", 48, dur), ("H", 50, 3), ("H", 52, 3652), ("B", 54, 9), ("B", 55, 2),
                      ("H", 56, 239), ("H", 58, 241), ("H", 60, 509)):
        struct.pack_into("<" + fmt, h, o, v)
    h[20:20 + len(sig)] = bytes(sig)
    struct.pack_into("<H", h, 62, T.crc16(bytes(data), T.crc16(bytes(h[:62]))))
    b = bytes(h) + bytes(data)
    return b + b"\xff" * (-len(b) % 256)


def area(*blocks):
    b = area_page(8) + b"".join(blocks)
    return b + b"\xff" * (PAGES * 256 - len(b))


def strokes(n):
    return b"".join(bytes([16 + p, 15] * 9 + [16 + p, 3]) + bytes([p | 2 << 5, 50, 60, 70, 11, 22, 255, 255]) for p in range(n))


DRIVE = (1, 2, 3, 4, 5, 14, 8, 11, 12)


def drive(n):
    """n frames of DRIVE-START: erps 1000 + i, duty 2000 + i, battery i, target 10 + i, torque 300 + i, Iq -5 - i, cadence 60, 1, 0"""
    return b"".join(struct.pack("<HHBBHhBBB", 1000 + i, 2000 + i, i, 10 + i, 300 + i, -5 - i, 60, 1, 0) for i in range(n))


def world(i, t, wide):
    """rec_card_test.c's sig_val: the raw value of the signal i in the ms t"""
    x = ((t * 2654435761) ^ (i * 40503)) & 0xFFFFFFFF
    x = ((x ^ (x >> 13)) * 1274126177) & 0xFFFFFFFF
    x = (x >> 11) & 0xFFFF
    return x if wide else x & 0xFF


def engine(D, d, img, recipe, ids):
    """a block of the real engine: the trigger's pass in a ms that 5 divides, a frame in the ms after it"""
    what = "the engine's recipe %d" % recipe
    rc, out = run(D, d, img, "--verify")
    check(rc == 0 and "blocks 1 pages" in out, "%s: %s" % (what, out))
    h = D.walk(img, D.area(img)[0]["epoch"])[0][0]
    fb = sum(D.SIGNALS[i]["width"] for i in ids)
    check((h["recipe"], h["pre_n"], len(h["data"]) // fb, len(h["data"]) % fb) == (recipe, 100, 300, 0), "%s: its header" % what)
    rows = D.sampled(h)[1]
    check(len(rows) == 300, "%s: %d rows" % (what, len(rows)))
    bad = 0
    for n, row in enumerate(rows):
        t = (n - 100) * 5
        for i, got in zip(ids, row[1:]):
            s = D.SIGNALS[i]
            x = world(i, h["trig_ms"] + 1 + t, s["width"] == 2)
            if s["signed"] and x & 0x8000: x -= 65536
            x *= fractions.Fraction(s["scale"])
            bad += str(got) != ("%d" % x if x.denominator == 1 else "%.6g" % float(x))
        bad += row[0] != t or len(row) != 1 + len(ids) + (20 in ids)
        if 20 in ids:                                   # the bus also in volts (F1)
            bad += row[-1] != "%.2f" % (int(row[1 + ids.index(20)]) * 0.0852)
    check(not bad, "%s: %d values wrong" % (what, bad))
    if 21 in ids:                                       # the battery current with the zero of the same power-on (F1)
        c, rows = D.sampled(h, 3)
        k = ids.index(21)
        check(c[-1] == "battery current, zero subtracted [A]" and all(r[-1] == "%.2f" % ((int(r[1 + k]) - 3) * 0.16) for r in rows),
              "%s: signal 21 in amperes: %s %s" % (what, c[-2:], rows[0][-2:]))
        rc, out = run(D, d, img, "--batt-zero", "3")
        check(rc == 0 and "signal 21: the zero 3.00 steps: lowest -0.48 A; it reads no current below -zero x 0.16 A" in out, "%s: the zero's line: %s" % (what, out))
        rc, out = run(D, d, img)
        check(rc == 0 and "signal 21: no --batt-zero" in out, "%s: no zero: %s" % (what, out))


def pwm(D, d, img, cyc):
    """the engine's PWM-RAW block (rec_card_test's dump_pwm): every record of both windows, decoded, is its cycle's
    (rec_card_test pw_rec_of: the readings pw_i, the angle, the duty, the hall c % 6 + 1, the enable c & 1); the states.
    THE LEADS: rec_card_test's pass makes a lead of its own every 5 ms (pw_lead); the window's lead is the pass before the
    fire's, its lead_next the fire's own pass's. With 129 records before the fire and 95.2 a pass, a span from 20
    records after its pass (the write's time on the bike, lead_at.py) to the next pass: the lead stands at records
    54 ... 128, lead_next at 149 ... 223 (the numbers written here, not the decoder's)"""
    what = "the engine's PWM-RAW block"
    if len(cyc) != 8:
        check(False, "%s: rec_pwm.cyc holds %d numbers, not 8 (an old file?)" % (what, len(cyc)))
        return
    c0, fire_ms, leads = cyc[:2], cyc[2:4], (cyc[4:6], cyc[6:8])
    rc, out = run(D, d, img, "--verify")
    check(rc == 0 and "blocks 1 pages 17" in out, "%s: %s" % (what, out))
    h = D.walk(img, D.area(img)[0]["epoch"])[0][0]
    check((h["recipe"], h["pre_n"], h["nsig"], len(h["data"])) == (6, 129, 0, 4160) and not D.form_problems(h), "%s: its header %s" % (what, D.form_problems(h)))
    i = lambda c, k: ((c * (7 * k if k else 1)) + k * 1000) & 0xFFF
    cols, rows = D.table(h)
    check(len(rows) == 512 and cols[:3] == ["window", "record", "t_us"], "%s: %d rows, columns %s" % (what, len(rows), cols[:3]))
    bad = 0
    for row in rows:
        k, n = row[0], row[1]
        c = c0[k] + n
        dt = c * 3 & 0xFF
        want = [k, n, "%.1f" % ((n - 129) * 52.5), i(c, 0), i(c, 1), i(c, 2), i(c, 0) - 2041, i(c, 1) - 2042, i(c, 2) - 2043,
                (c * 37 + 5) & 0xFFFF, "%.2f" % (((c * 37 + 5) & 0xFFFF) * 360.0 / 65536), dt, c % 6 + 1, c & 1,
                leads[k][0] if 54 <= n <= 128 else leads[k][1] if 149 <= n <= 223 else ""]
        bad += row != want
    check(not bad, "%s: %d of 512 rows wrong (the first: %s)" % (what, bad, next((r for r in rows if r[0] == 0), None)))
    rc, out = run(D, d, img)
    check(rc == 0 and out.count("  window ") == 2 and "window 1: the fire at" in out and "erps 300" in out and "4160 B, 2 windows" in out
          and "the zero levels u / v / w 2041 2042 2043, CORDIC offset 128" in out and "ITS OWN NUMBER" not in out
          and all("window %d: the fire at %d ms," % (k, fire_ms[k]) in out and "the lead %d then %d (%.2f then %.2f deg), the bus 577 "
                  "(49.16 V)" % (leads[k][0], leads[k][1], leads[k][0] * 360.0 / 65536, leads[k][1] * 360.0 / 65536) in out for k in (0, 1)),
          "%s: the windows' states: %s" % (what, out[-600:]))
    # the same bytes as a block of 549 (its window state: seq and ms whole at 4 and 8, no lead, no bus): no lead column,
    # the fire's ms the u32 at 8
    h549 = dict(h, build=549)
    ms549 = [struct.unpack("<I", h["data"][k * 2080 + 8:k * 2080 + 12])[0] for k in (0, 1)]
    st549 = D.pwm_states(h549)
    check(len(st549) == 2 and all("no lead and no bus (build 549)" in st549[k] and "the fire at %d ms," % ms549[k] in st549[k] for k in (0, 1))
          and all(r[-1] == "" for r in D.table(h549)[1]), "%s: read as 549's: %s" % (what, st549))
    part = D.form_problems(dict(h, data_len=2088))
    check("2088 B of data are not whole records of 2080 B" in part, "%s: a window and 8 B more: %s" % (what, part))


def sweep(D, d, img, what):
    """one flip per byte of the pages vouched for: each must fail --verify"""
    ar, _ = D.area(img)
    bl = D.walk(img, ar["epoch"])[0]
    cover = list(range(256)) + [i for h in bl for i in range(h["page"] * 256, (h["page"] + h["pages"]) * 256)]
    missed = []
    for i in cover:
        b = bytearray(img)
        b[i] ^= 1 << (i % 8)
        if run(D, d, bytes(b), "--verify")[0] != 1:
            missed.append(i)
    check(not missed, "%s: %d of %d flips missed, first %s" % (what, len(missed), len(cover), missed[:5]))
    return len(cover)


def tests(D, d, image, rides, sampled, pw):
    b1, b2 = block(strokes(3), dur=3), block(drive(25), index=2, recipe=4, card=7, frame=13, source=0, period=2, sig=DRIVE, pre_n=5,
                                             trig=(11, 1, 1, 2, 1), flags=1, dur=2)
    old = block(strokes(2), epoch=7)
    img = area(b1, b2, old)
    rc, out = run(D, d, img, "--out", os.path.join(d, "csv"))
    check(rc == 0 and "area: 0x1000CE00, 52 pages; epoch 8, made by build 509; 2 blocks" in out, "the area line: " + out)
    check("block session 77 index 1: card 0, STROKES, page 1, 84 B, 0.3 s, started at 123456 ms, 36.52 V, level 9, mode 2, offset_init 239"
          " (clamped 241), build 509\n" in out, "the STROKES line: " + out)
    check("block session 77 index 2: card 7, DRIVE-START, page 2, 325 B, 0.2 s, trigger: drive enabled mode 1 level 1 at 123456 ms, 5 records"
          " before it, 36.52 V" in out and "build 509, CUT\n" in out, "the DRIVE line: " + out)
    check("note: pages 4 ... 4: an older epoch's block (epoch 7): checks" in out, "the older block listed: " + out)
    rows = {}
    for n in ("s77_i1_strokes.csv", "s77_i2_drive-start.csv"):
        p = os.path.join(d, "csv", n)
        rows[n] = list(csv.reader(open(p))) if os.path.exists(p) else []
    s = rows["s77_i1_strokes.csv"]
    check(len(s) == 31 and s[1][:4] == ["0", "16", "241", "0"] and s[10][7] == "3" and s[20][11:17] == ["1", "50", "60", "70", "11", "22"]
          and s[21][0] == "200", "the STROKES table: %s" % s[:2])
    s = rows["s77_i2_drive-start.csv"]
    check(len(s) == 26 and s[0] == "t_ms|erps|duty|battery current, filtered|current target (controller)|torque ADC, filtered|Iq, corrected frame|cadence [rpm]|drive enabled|brake".split("|") and s[1] == ["-50", "1000", "2000", "0", "10", "300", "-0.625", "60", "1", "0"]
          and s[6] == ["0", "1005", "2005", "5", "15", "305", "-1.25", "60", "1", "0"] and s[25][0] == "190", "the DRIVE table: %s" % s[:2])
    # a scale and a unit (none in the catalogue yet), the 1 ms source, the lost flag
    keep = dict(D.SIGNALS[1])
    D.SIGNALS[1].update(scale="1/4", unit="Hz")
    c, r = D.sampled(dict(h := D.walk(img, 8)[0][1], source=1))
    check(c[1] == "erps [Hz]" and r[1][1] == "250.25" and r[4][1] == 251 and r[0][0] == -10, "a scale, a unit, the 1 ms source: %s %s" % (c[:2], r[:2]))
    D.SIGNALS[1].clear()
    D.SIGNALS[1].update(keep)
    rc, out = run(D, d, area(block(strokes(1), flags=2)), "--verify")
    check(rc == 0 and out.startswith("WARNING: block session 77 index 1: LOST"), "the lost flag: " + out)
    # --verify
    rc, out = run(D, d, img, "--verify")
    check(rc == 0 and out.endswith("verify: OK epoch 8 blocks 2 pages 3\n"), "verify OK: " + out)
    rc, out = run(D, d, b"\xaa" * OFF + img + b"\xff" * (0x5000 - OFF - len(img)), "--verify")
    check(rc == 0 and out.endswith("verify: OK epoch 8 blocks 2 pages 3\n"), "the region file: " + out)
    # THE AREA BY BUILD: 545's (57 pages from 0x1000C900) in a region dump, its last page used; 549's over it
    last = block(strokes(1), index=3)
    a545 = area_page(8) + b1 + b"\xff" * (54 * 256) + last
    r545 = b"\xaa" * 0x900 + a545 + b"\xff" * (0x5000 - 0x900 - len(a545))
    rc, out = run(D, d, r545)
    check(rc == 0 and "area: 0x1000C900, 57 pages; epoch 8" in out and "index 3: card 0, STROKES, page 56" in out, "545's area: " + out)
    rc, out = run(D, d, a545, "--verify")
    check(rc == 0 and out.endswith("verify: OK epoch 8 blocks 2 pages 2\n"), "545's area alone, by its length: " + out)
    a549 = area_page(8) + b1 + b"\xff" * (49 * 256) + last
    rc, out = run(D, d, b"\xaa" * OFF + a549 + b"\xff" * (0x5000 - OFF - len(a549)))
    check(rc == 0 and "area: 0x1000CE00, 52 pages; epoch 8" in out and "index 3: card 0, STROKES, page 51" in out, "549's area: " + out)
    both = bytearray(r545)
    both[OFF:OFF + 256] = area_page(9)
    rc, out = run(D, d, bytes(both))
    check(rc == 2 and "--base names the one to read" in out, "two area pages that count: " + out)
    rc, out = run(D, d, bytes(both), "--base", "0x1000CE00")
    check(rc == 0 and "area: 0x1000CE00, 52 pages; epoch 9" in out and "pages 51 ... 51: an older epoch's block (epoch 8)" in out, "--base: " + out)
    rc, out = run(D, d, r545[:0x900] + b"\x00" * 0x500 + r545[0xE00:], "--verify")
    check(rc == 1 and "verify: FAILED" in out, "549's code over 545's area page: no area read: " + out)
    check(run(D, d, img[:-1], "--verify")[0] == 2, "a short dump")

    def refused(im, text):
        rc, out = run(D, d, im, "--verify")
        check(rc == 1 and text in out and "verify: FAILED" in out, "to be refused (%s): %d %s" % (text, rc, out))
    tail = b"\xff" * ((PAGES - 1) * 256)
    refused(b"\xff" * (PAGES * 256), "the area page is erased")
    refused(area_page(8, form=1) + tail, "form is 1")
    refused(area_page(8, magic=5) + tail, "magic is 00000005")
    refused(area_page(8)[:-1] + b"\x00" + tail, "area page's crc")
    refused(area(b1, block(strokes(1), form=2)), "page 2: a block header that does not count: form 2")
    refused(area(b1, block(strokes(1), hdr_len=32)), "a header of 32 B")
    refused(area(b1, block(strokes(1), epoch=9)), "page 2: a block header that does not count: epoch 9")
    refused(area(b1, block(strokes(1), magic=0x33525155)), "page 2: its first word")
    refused(area(*([b1] * (PAGES - 2) + [block(strokes(10))])), "2 pages from page %d leave the area" % (PAGES - 1))
    refused(area(b1[:-1] + b"\x00"), "padding is not erased")
    refused(area(block(strokes(2)[:-1])), "are not whole records of 28 B")
    refused(area(block(drive(3)[:-1], recipe=4, frame=13, source=0, period=1, sig=DRIVE)), "are not whole records of 13 B")
    refused(area(block(drive(3), recipe=4, frame=13, source=0, period=1, sig=DRIVE[::-1])), "are not recipe 4's")
    refused(area(block(drive(3), recipe=4, frame=39, source=0, period=1, sig=DRIVE)), "its signals take 13")
    refused(area(block(strokes(1), recipe=200)), "recipe 200 is not in the catalogue")
    # a recipe newer than the block's build's catalogue (509: catalogue 2; recipe 5 came with 3): refused, not decoded
    refused(area(block(bytes(15 * 3), recipe=5, frame=15, source=0, period=1, sig=(1, 2, 3, 4, 5, 14, 13, 8, 11, 12))),
            "recipe 5 came with catalogue 3, after the build's 2")
    rc, out = run(D, d, area(b1, b"\x12" * 256), "--verify")
    check(rc == 0 and "note: written, no block: pages 2 " in out, "a written page: listed, not failed: " + out)
    n = sweep(D, d, area(b1, b2), "the hand-built area")
    # the real recorder
    rc, out = run(D, d, image, "--verify")
    check(rc == 0 and out.endswith("verify: OK epoch 1 blocks 1 pages 5\n"), "the real recorder's image: " + out)
    n += sweep(D, d, image, "the real recorder's image")
    rc, out = run(D, d, rides, "--reply")
    check(rc == 0 and out.count("CATCH reads") == 3 and out.count("block 2 STROKES: 2 events") == 1, "the rides' replies: " + out)
    engine(D, d, sampled[0], 2, (1, 2, 3, 4, 5, 7, 8, 9, 11))
    engine(D, d, sampled[1], 4, DRIVE)
    engine(D, d, sampled[2], 5, [1, 2, 3, 4, 5, 14, 13, 8, 11, 12])
    engine(D, d, sampled[3], 7, [1, 2, 20, 14, 13, 21, 11, 12, 4])
    pwm(D, d, *pw)
    return n


def load(src):
    m = types.ModuleType("rec_decode")
    m.__file__ = os.path.join(HERE, "rec_decode.py")
    exec(compile(src, "rec_decode.py", "exec"), m.__dict__)
    return m


def main(argv):
    image, gen = open(argv[1], "rb").read()[OFF:][:PAGES * 256], os.path.abspath(argv[2])
    sampled = [open(f, "rb").read()[OFF:][:PAGES * 256] for f in argv[3:7]]
    pw = (open(argv[7], "rb").read()[OFF:][:PAGES * 256], [int(x) for x in open(argv[8]).read().split()])
    src = open(os.path.join(HERE, "rec_decode.py")).read()
    os.makedirs(BASE, exist_ok=True)
    root = tempfile.mkdtemp(prefix="recdecode-", dir=BASE)
    try:
        rc = runs(argv, image, gen, src, root, sampled, pw)
    finally:
        gone = safe_rm.remove_tree(root, BASE)
    if not gone:
        print("rec_decode_test: the removal of %s was REFUSED or failed (above)" % root)
    return rc if gone else 1


def runs(argv, image, gen, src, root, sampled, pw):
    """the tests, and with --mutants the decoder's mutants; the exit code"""
    r = subprocess.run([gen, os.path.join(root, "rides.img"), "start:100:350:0", "repush:40:200:1200:90:300:0"], capture_output=True, text=True)
    if r.returncode:
        print("rec_decode_test: the generator failed: " + r.stdout + r.stderr)
        return 1
    rides = open(os.path.join(root, "rides.img"), "rb").read()[OFF:][:PAGES * 256]
    n = tests(load(src), root, image, rides, sampled, pw)
    print("rec_decode_test: %s (%d bit flips, each refused)" % ("%d FAILED" % len(fails) if fails else "ALL OK", n))
    rc = 1 if fails else 0
    if rc or "--mutants" not in argv:
        return rc
    alive = []
    for what, a, b in MUTANTS:
        if src.count(a) != 1:
            print("rec_decode_test: '%s': its text is found %d times - the list is stale" % (what, src.count(a)))
            return 2
        del fails[:]
        md = tempfile.mkdtemp(dir=root)
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                tests(load(src.replace(a, b)), md, image, rides, sampled, pw)
        except (Exception, SystemExit) as e:
            fails.append("%s: %s" % (type(e).__name__, e))
        print("rec_decode_test: %-36s %s" % (what, "killed (%s)" % fails[0][:90].strip() if fails else "ALIVE"))
        if not fails:
            alive.append(what)
    print("rec_decode_test: %d mutants, %d killed%s" % (len(MUTANTS), len(MUTANTS) - len(alive), ", ALIVE: " + "; ".join(alive) if alive else ""))
    rc = 1 if alive else 0
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
