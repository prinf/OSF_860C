#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rec_decode.py - the guided recordings' area (form 3) read out of a flash dump: ebike-docs
specs/recording-cards-contract.md section 7, the motor's rec_store.h.

    python3 -I rec_decode.py DUMP [--out DIR]      a summary line a block; with --out one CSV a block
    python3 -I rec_decode.py --verify DUMP         the read-out's check: "verify: OK epoch E blocks N pages P", exit 0
    python3 -I rec_decode.py --reply DUMP          the motor's reply per start in each STROKES block (tqrec_decode.py's)
    --batt-zero STEPS                              the battery channel's zero of the SAME power-on (its ride record:
                                                   decode.py's batt_zero_15b / 32): signal 21 then also in amperes

THE TWO SIGNALS IN UNITS (catalogue 3; the review of 545, F1): signal 20 (the bus, raw steps) also in volts at
decode.py's V_PER_STEP; signal 21 (the battery current before the zero) also as (raw - zero) x BATT_A_PER_STEP, but only
with --batt-zero: the zero is in neither frame nor header. WHAT SIGNAL 21 CANNOT SHOW: the ADC reads nothing below 0, so
the lowest current it gives is -zero x 0.16 A (a zero of 3 steps: -0.48 A); any larger return current reads the same.

DUMP: the area alone or the whole region (0x5000 B from 0x1000C000). THE AREA BY BUILD (AREAS): 57 pages from 0x1000C900
(509, 525, 537, 545), 52 from 0x1000CE00 (549 on). A region dump is read at the base whose area page counts (magic, form,
crc); with none, at this tree's; with both, --base names it. An area alone is told by its length. An area of the form
before (465 / 473, base 0x1000C400) is tqrec_decode.py's.

THE BORDER. The signals, their widths and scales come from the catalogue (rec_catalogue.json) and nowhere else: a new
sampled recipe needs no line here. A FORMATTER recipe is the named exception: one function per formatter (FORMATTERS).
The STROKES formatter's rows and its reply analysis are tqrec_decode.py's: the 28 B record is the same.

The walk is the motor's: every page; a block counts with its magic, form, header length, the area's epoch, its length
inside the area and its crc. --verify accounts for every page besides: a block's padding is erased; a page outside every
block is erased (free), or written and listed; a header of this epoch (or above it) that does not count, or a first
word within 2 bits of the magic, FAILS: a damaged block.
"""
import argparse, csv, fractions, json, os, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tqrec_decode as T        # noqa: E402  (crc16, the STROKES record)
import decode as D              # noqa: E402  (V_PER_STEP, BATT_A_PER_STEP: the host's one place for them)

PAGE = 256
AREAS = {0x1000C900: 57, 0x1000CE00: 52}            # base -> pages: 509 ... 545; 549 on (rec_store.h of each)
AREA_BASE, AREA_END = 0x1000CE00, 0x10010200        # this tree's (rec_store.h); use_area() sets a dump's
AREA_PAGES = (AREA_END - AREA_BASE) // PAGE
REGION_BASE, REGION_LEN = 0x1000C000, 0x5000
AREA_MAGIC, BLOCK_MAGIC = 0x41525154, 0x33525154
FORM, HDR, AREA_CRC = 3, 64, 254
F_CUT, F_LOST, F_RETRIED = 1, 2, 4
ERASED = b"\xff" * PAGE
HDR_FMT = "<I4BHBBHH4B16sHBBHBBIHHHBBHHHH"
HDR_NAMES = ("magic form hdr_len recipe flags session index card epoch data_len frame source period nsig sig pre_n "
             "trig_sig trig_mode trig_level hold arm_t trig_ms dur minutes vbat level mode off_raw off_clamp build crc").split()
assert struct.calcsize(HDR_FMT) == HDR
BUILD_CATALOGUE = {509: 2, 525: 2, 537: 2, 545: 3, 549: 3}      # the catalogue's version each build's blocks are made with (the header names the build alone)
FRAME_MS = {0: 5, 1: 1}         # a sampled block's source -> the ms a unit of `period` is

CAT = json.load(open(os.path.join(HERE, "rec_catalogue.json")))
SIGNALS = {s["id"]: s for s in CAT["signals"]}
RECIPES = {r["id"]: r for r in CAT["recipes"]}


def header(img, p):
    h = dict(zip(HDR_NAMES, struct.unpack_from(HDR_FMT, img, p * PAGE)))
    h["sig"] = list(h["sig"][:min(h["nsig"], 16)])
    h["page"], h["pages"] = p, (h["data_len"] + HDR + PAGE - 1) // PAGE
    h["data"] = img[p * PAGE + HDR: p * PAGE + HDR + h["data_len"]]
    return h


def counts(img, h, epoch):
    """None, or why the block does not count"""
    if h["magic"] != BLOCK_MAGIC:
        return "no block header"
    if h["form"] != FORM or h["hdr_len"] != HDR:
        return "form %d, a header of %d B" % (h["form"], h["hdr_len"])
    if h["epoch"] != epoch:
        return "epoch %d, not %d" % (h["epoch"], epoch)
    if h["page"] + h["pages"] > AREA_PAGES:
        return "%d pages from page %d leave the area" % (h["pages"], h["page"])
    if T.crc16(h["data"], T.crc16(img[h["page"] * PAGE: h["page"] * PAGE + HDR - 2])) != h["crc"]:
        return "the crc does not check"
    return None


def area(img):
    """(the area page's values, None) or (None, why)"""
    ap = img[:PAGE]
    if ap == ERASED:
        return None, "the area page is erased: an empty area (nothing to read)"
    magic, epoch, build, form = struct.unpack_from("<IHHB", ap, 0)
    if magic != AREA_MAGIC:
        return None, "not ready: the area page's magic is %08x" % magic
    if form != FORM:
        return None, "not ready: the area page's form is %d, not %d" % (form, FORM)
    if T.crc16(ap[:AREA_CRC]) != struct.unpack_from("<H", ap, AREA_CRC)[0]:
        return None, "not ready: the area page's crc does not check"
    return {"epoch": epoch, "build": build}, None


def use_area(base):
    """the area read from here on: AREA_BASE / AREA_END / AREA_PAGES (counts() and walk() read them)"""
    global AREA_BASE, AREA_END, AREA_PAGES
    AREA_BASE, AREA_PAGES = base, AREAS[base]
    AREA_END = base + AREA_PAGES * PAGE


def locate(img, base=None):
    """(the area's bytes, None) or (None, why); sets the area (use_area)"""
    if len(img) == REGION_LEN:
        if base is None:
            ok = [b for b in sorted(AREAS) if area(img[b - REGION_BASE:][:PAGE])[0] is not None]
            if len(ok) > 1:
                return None, "an area page counts at %s: --base names the one to read" % " and ".join("0x%08X" % b for b in ok)
            base = ok[0] if ok else AREA_BASE
        use_area(base)
        return img[AREA_BASE - REGION_BASE:][:AREA_PAGES * PAGE], None
    if base is None:
        by_len = [b for b in AREAS if AREAS[b] * PAGE == len(img)]
        base = by_len[0] if by_len else AREA_BASE
    use_area(base)
    if len(img) < AREA_PAGES * PAGE:
        return None, "%d bytes, the area is %d (0x%08X ... 0x%08X)" % (len(img), AREA_PAGES * PAGE, AREA_BASE, AREA_END - 1)
    return img[:AREA_PAGES * PAGE], None


def walk(img, epoch):
    """(blocks, failures, notes): every page accounted for"""
    blocks, fails, notes, written, p = [], [], [], [], 1
    while p < AREA_PAGES:
        h = header(img, p)
        why = counts(img, h, epoch)
        older = h["epoch"] < epoch and counts(img, h, h["epoch"]) is None
        if why is None or older:
            end = (p + h["pages"]) * PAGE
            pad = img[p * PAGE + HDR + h["data_len"]: end]
            if pad.strip(b"\xff"):
                fails.append("page %d: the block's padding is not erased" % p)
            if older:
                notes.append("pages %d ... %d: an older epoch's block (epoch %d): checks, not this area's" % (p, p + h["pages"] - 1, h["epoch"]))
            else:
                blocks.append(h)
                fails += ["page %d: %s" % (p, m) for m in form_problems(h)]
            p += h["pages"]
            continue
        pg = img[p * PAGE: (p + 1) * PAGE]
        if h["magic"] == BLOCK_MAGIC and h["epoch"] >= epoch:
            fails.append("page %d: a block header that does not count: %s" % (p, why))
        elif h["magic"] != BLOCK_MAGIC and T.near_magic(h["magic"], BLOCK_MAGIC):
            fails.append("page %d: its first word %08x is within 2 bits of a block's magic: a damaged header" % (p, h["magic"]))
        elif pg != ERASED:
            written.append(p)
        p += 1
    if written:
        notes.append("written, no block: pages %s (a deleted block's, a failed or torn save's, an older block's)" % " ".join(map(str, written)))
    return blocks, fails, notes


def form_problems(h):
    """what does not fit the catalogue in a block that counts"""
    out, r = [], RECIPES.get(h["recipe"])
    unknown = [i for i in h["sig"] if i not in SIGNALS]
    made = BUILD_CATALOGUE.get(h["build"])
    # rows are immutable (the contract: "a recipe row is immutable" from version 2 on; 9.1): a newer catalogue reads an older build's blocks, never the other way;
    # a recipe the build's catalogue did not have yet ('since') cannot be in its block
    if made is None or made > CAT["version"]:
        out.append("build %d: %s, and this catalogue is version %d" % (
            h["build"], "no catalogue version is known for it" if made is None else "its catalogue is version %d" % made, CAT["version"]))
    elif r is not None and r.get("since", 1) > made:
        out.append("build %d: recipe %d came with catalogue %d, after the build's %d" % (h["build"], h["recipe"], r["since"], made))
    if r is None:
        out.append("recipe %d is not in the catalogue (version %d)" % (h["recipe"], CAT["version"]))
    elif r["signals"] != h["sig"]:
        out.append("the signals %s are not recipe %d's %s" % (h["sig"], h["recipe"], r["signals"]))
    if unknown:
        out.append("signals %s are not in the catalogue" % unknown)
    elif h["nsig"] and h["frame"] != sum(SIGNALS[i]["width"] for i in h["sig"]):
        out.append("a frame of %d B, its signals take %d" % (h["frame"], sum(SIGNALS[i]["width"] for i in h["sig"])))
    unit = h["frame"] if h["nsig"] else T.PERIOD if r and r["name"] == "STROKES" else 0
    if unit and h["data_len"] % unit:
        out.append("%d B of data are not whole records of %d B" % (h["data_len"], unit))
    return out


def strokes(h):
    """the STROKES formatter: (columns, rows); t_ms from the trigger"""
    v1 = {"data": h["data"], "off_clamp": h["off_clamp"], "p0": 0}
    return T.COLUMNS[1], [[r[0] - h["pre_n"] * 100] + r[1:] for r in T.strokes_rows(v1)]


FORMATTERS = {"STROKES": strokes}


# signals also given in units (the module's doc): id -> (column, f(raw, zero steps or None) -> value or None)
DERIVED = {20: ("bus voltage [V]", lambda x, z: "%.2f" % (x * D.V_PER_STEP)),
           21: ("battery current, zero subtracted [A]", lambda x, z: None if z is None else "%.2f" % ((x - z) * D.BATT_A_PER_STEP))}


def sampled(h, zero=None):
    """a sampled recipe: (columns, rows); t_ms from the trigger (from the start without one). zero: the battery
    channel's zero in steps (--batt-zero), or None"""
    sig = [SIGNALS[i] for i in h["sig"]]
    der = [i for i in h["sig"] if i in DERIVED and (i != 21 or zero is not None)]
    dt = FRAME_MS[h["source"]] * h["period"]
    cols, rows = ["t_ms"], []
    for s in sig:
        cols.append(s["name"] if s["unit"] in ("", "raw") else "%s [%s]" % (s["name"], s["unit"]))
    cols += [DERIVED[i][0] for i in der]
    for i in range(len(h["data"]) // h["frame"]):
        o, row = i * h["frame"], [(i - h["pre_n"]) * dt]
        for s in sig:
            x = int.from_bytes(h["data"][o: o + s["width"]], "little", signed=s["signed"]) * fractions.Fraction(s["scale"])
            row.append(int(x) if x.denominator == 1 else "%.6g" % float(x))
            o += s["width"]
        raw = dict(zip(h["sig"], row[1:]))
        row += [DERIVED[i][1](raw[i], zero) for i in der]
        rows.append(row)
    return cols, rows


def table(h, zero=None):
    """(columns, rows) of a block, or None: a formatter this decoder does not know"""
    if h["nsig"]:
        return sampled(h, zero)
    f = FORMATTERS.get(RECIPES.get(h["recipe"], {}).get("name"))
    return f(h) if f else None


def name(h):
    return RECIPES.get(h["recipe"], {}).get("name", "recipe %d" % h["recipe"])


def summary(h):
    s = "block session %d index %d: card %d, %s, page %d, %d B, %.1f s" % (
        h["session"], h["index"], h["card"], name(h), h["page"], h["data_len"], h["dur"] / 10.0)
    if h["trig_sig"]:
        s += ", trigger: %s mode %d level %d at %d ms, %d records before it" % (
            SIGNALS.get(h["trig_sig"], {}).get("name", "signal %d" % h["trig_sig"]), h["trig_mode"], h["trig_level"], h["trig_ms"], h["pre_n"])
    else:
        s += ", started at %d ms" % h["trig_ms"]
    s += ", %.2f V, level %d, mode %d, offset_init %d (clamped %d), build %d" % (
        h["vbat"] / 100.0, h["level"], h["mode"], h["off_raw"], h["off_clamp"], h["build"])
    return s + "".join(t for b, t in ((F_CUT, ", CUT"), (F_LOST, ", LOST samples: a gap"), (F_RETRIED, ", a retried save")) if h["flags"] & b)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dump")
    ap.add_argument("--verify", action="store_true")
    ap.add_argument("--reply", action="store_true")
    ap.add_argument("--out")
    ap.add_argument("--base", type=lambda x: int(x, 0), choices=sorted(AREAS), help="the area's base (AREAS)")
    ap.add_argument("--batt-zero", type=float, help="the battery channel's zero in steps, of the same power-on")
    a = ap.parse_args(argv)
    img, why = locate(open(a.dump, "rb").read(), a.base)
    if img is None:
        print("%s: %s" % (a.dump, why))
        return 2
    ar, why = area(img)
    if ar is None:
        print("verify: FAILED (%s)" % why if a.verify else why)
        return 1
    blocks, fails, notes = walk(img, ar["epoch"])
    if not a.verify:
        print("area: 0x%08X, %d pages; epoch %d, made by build %d; %d blocks" % (AREA_BASE, AREA_PAGES, ar["epoch"], ar["build"], len(blocks)))
    for m in fails:
        print("FAILED: " + m)
    for h in blocks:
        if h["flags"] & F_LOST:
            print("WARNING: block session %d index %d: LOST samples: its data has a gap" % (h["session"], h["index"]))
    for m in notes:
        print("note: " + m)
    if a.verify:
        if fails:
            print("verify: FAILED epoch %d (%d blocks, %d failures)" % (ar["epoch"], len(blocks), len(fails)))
            return 1
        print("verify: OK epoch %d blocks %d pages %d" % (ar["epoch"], len(blocks), sum(h["pages"] for h in blocks)))
        return 0
    for h in blocks:
        print(summary(h))
        if 21 in h["sig"]:
            print("  signal 21: %s; it reads no current below -zero x %.2f A (the ADC stops at 0)" % (
                "the zero %.2f steps: lowest %.2f A" % (a.batt_zero, -a.batt_zero * D.BATT_A_PER_STEP) if a.batt_zero is not None
                else "no --batt-zero (the same power-on's ride record, batt_zero_15b / 32): raw steps only", D.BATT_A_PER_STEP))
        t = table(h, a.batt_zero)
        if t is None:
            print("  its formatter is not known here: no table")
            continue
        if a.reply and name(h) == "STROKES":
            print("\n".join(T.reply_lines(dict(h, seq=h["index"]))))
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            fn = "s%d_i%d_%s.csv" % (h["session"], h["index"], name(h).lower().replace(" ", "_"))
            with open(os.path.join(a.out, fn), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(t[0])
                w.writerows(t[1])
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
