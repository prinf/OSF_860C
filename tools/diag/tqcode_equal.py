#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqcode_equal.py - the recorder's code pages (.tqrec_code, 0x1000C000 ... 0x1000C3FF) of the bike's 473 (archived, the
hub's research/m48-tqrec-2026-12-09/image-473/, its md5 checked: osftools) and of this tree's 509 (G1-0, guided-rec),
every address in them read as its symbol (485, the hub's ruling of 2026-12-10; re-based on G1-0 by the hub's ruling of
the same day: it proves G1-0 removed from these pages what it says, and nothing else).

  python3 -I tqcode_equal.py [A.elf B.elf]      (default: the archived 473 and the newest 509 in OSF_REL)

The section's instructions are listed per function (arm-none-eabi-objdump -d): a branch / call target as its symbol
name and offset; every 32-bit literal word that lies in a symbol (flash or RAM) as that symbol and offset.
  1. The functions: B's are A's without REMOVED (tqrec_arm: REC_KIND; tqrec_page5: page 5) - none added, none else gone.
  2. SAME_SHAPE (tqrec_save_step: its source unchanged by G1-0): as many rows in B as in A, and every row that differs
     differs in its immediates alone (the same mnemonic and registers) - tqrec_t / tqrec_area_t lost fields, so their
     offsets moved; the build id (DIAG_BUILD_ID 473 / 509, the area page's field) is one of these.
  3. CHANGED (their source changed in G1-0, each named with why): listed with A's and B's row counts, not compared.
  4. The selftest: one instruction changed in B's tqrec_save_step must fail 2.
Exit 0 and "AS G1-0 SAYS" when 1, 2 and 4 hold.
"""
import os, re, subprocess, sys

OBJDUMP = "/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/arm-none-eabi-objdump"
NM = "/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/arm-none-eabi-nm"


def syms(elf):
    out = subprocess.run([NM, "-S", "-n", elf], capture_output=True, text=True, check=True).stdout
    s = []
    for line in out.splitlines():
        p = line.split()
        if len(p) == 4:
            s.append((int(p[0], 16), int(p[1], 16), p[3]))
        elif len(p) == 3 and p[1] in "tTdDbB":
            s.append((int(p[0], 16), 0, p[2]))
    return s


def name_of(v, S):
    best = None
    for a, n, nm in S:
        if a <= v < a + max(n, 1) and (best is None or a >= best[0]):
            best = (a, nm)
    return "%s+%d" % (best[1], v - best[0]) if best else None


def listing(elf):
    S = syms(elf)
    out = subprocess.run([OBJDUMP, "-d", "-j", ".tqrec_code", elf], capture_output=True, text=True, check=True).stdout
    rows, moved = [], {}
    for line in out.splitlines():
        m = re.match(r"^\s*([0-9a-f]+):\s+((?:[0-9a-f]{4}\s?)+)\s+(.*)$", line)
        if not m:
            f = re.match(r"^([0-9a-f]+) <(.+)>:$", line)
            if f:
                rows.append(("FUNC", f.group(2)))
            continue
        ins = m.group(3).split(";")[0].strip()
        ins = re.sub(r"\s+", " ", ins)
        w = re.match(r"^\.word 0x([0-9a-f]+)$", ins)
        if w:
            v = int(w.group(1), 16)
            n = name_of(v, S)
            if n:
                moved.setdefault(n, v)
                ins = ".word <%s>" % n
        else:
            # a branch / call: "bl 1000a1b4 <diag_crc>" -> "bl <diag_crc>"; a pc-relative load keeps its form
            ins = re.sub(r"\b([0-9a-f]{6,8}) <([^>]+)>", lambda q: (moved.setdefault(q.group(2), int(q.group(1), 16)), "<%s>" % q.group(2))[1], ins)
            ins = re.sub(r"\[pc, #\d+\]\s*", "[pc, #L] ", ins)
        rows.append(("I", ins))
    size = int(re.search(r"\.tqrec_code\s+([0-9a-f]+)", subprocess.run([OBJDUMP, "-h", elf], capture_output=True, text=True, check=True).stdout).group(1), 16)
    return rows, moved, size


REMOVED = ("tqrec_arm", "tqrec_page5")
SAME_SHAPE = ("tqrec_save_step",)
CHANGED = {
    "tqrec_done": "the page-5 results (last_res, last_len) and n[0] -> n gone",
    "tqrec_unsaved": "n[0] | n[1] -> n",
    "tqrec_fits": "tqrec_cap() (a table by kind) -> the constant TQREC_STROKES_CAP",
    "tqrec_save_start": "the kind's branches gone (STROKES only), n / w scalars, sv_cut gone",
}


def funcs(rows):
    d, cur = {}, None
    for k, v in rows:
        if k == "FUNC":
            cur = v
            d[cur] = []
        else:
            d[cur].append(v)
    return d


def shape(x, y):
    """x and y the same instruction but for their immediates (#n)"""
    return re.sub(r"#-?\d+", "#", x) == re.sub(r"#-?\d+", "#", y)


def same_shape(fa, fb, f):
    if len(fa[f]) != len(fb[f]):
        return None
    return [(x, y) for x, y in zip(fa[f], fb[f]) if x != y]


def main(argv):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import osftools
    a = argv[1] if len(argv) > 2 else osftools.newest_elf("reg-rel-tqrec-m43")      # archived: checked or SystemExit
    b = argv[2] if len(argv) > 2 else osftools.newest_elf("reg-rel-tqrec-m44")
    if not b:
        print("tqcode_equal: no 509 elf in %s (build it first)" % osftools.rel_dir())
        return 1
    fa, fb = funcs(listing(a)[0]), funcs(listing(b)[0])
    print("tqcode_equal: .tqrec_code of %s (A) and %s (B)" % (os.path.basename(a), os.path.basename(b)))
    bad = []
    want = [f for f in fa if f not in REMOVED]
    if sorted(fb) != sorted(want):
        bad.append("the functions: B has %s, expected %s" % (sorted(fb), sorted(want)))
    print("  1. removed: %s; kept: %s" % (", ".join(f for f in REMOVED if f in fa and f not in fb), ", ".join(sorted(fb))))
    for f in SAME_SHAPE:
        d = same_shape(fa, fb, f) if f in fa and f in fb else None
        if d is None:
            bad.append("%s: not the same length (A %d rows, B %d)" % (f, len(fa.get(f, [])), len(fb.get(f, []))))
            continue
        odd = [(x, y) for x, y in d if not shape(x, y)]
        print("  2. %s: %d rows, %d differ in immediates alone (field offsets, the build id)%s"
              % (f, len(fa[f]), len(d) - len(odd), "" if not odd else "; %d DIFFER otherwise" % len(odd)))
        bad += ["%s: A %s | B %s" % (f, x, y) for x, y in odd[:8]]
    for f, why in CHANGED.items():
        print("  3. %-18s A %3d rows, B %3d (G1-0: %s)" % (f, len(fa.get(f, [])), len(fb.get(f, [])), why))
        if f not in fb:
            bad.append("%s: named as changed but not in B" % f)
    # the selftest: a changed instruction in a SAME_SHAPE function is found
    f = SAME_SHAPE[0]
    if f in fb and f in fa and len(fa[f]) == len(fb[f]):
        t = dict(fb)
        t[f] = list(fb[f])
        k = len(t[f]) // 2
        t[f][k] = "nop" if t[f][k] != "nop" else "bkpt"
        if all(shape(x, y) for x, y in same_shape(fa, t, f)):
            bad.append("the selftest: a changed instruction is not found")
        else:
            print("  4. the selftest: one instruction of B's %s changed is found" % f)
    for x in bad:
        print("  DIFFERS: " + x)
    print("tqcode_equal: %s" % ("AS G1-0 SAYS - two functions removed, the rest as named" if not bad else "NOT AS G1-0 SAYS"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
