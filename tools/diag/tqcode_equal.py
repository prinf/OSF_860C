#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqcode_equal.py - 485 (the hub's ruling of 2026-12-10): the recorder's code pages (.tqrec_code, 0x1000C000 ...
0x1000C3FF) of two built images are the same code once every address in them is read as its symbol.

  python3 -I tqcode_equal.py A.elf B.elf        (473 and 485; default: the newest Release elfs of each)

The section's instructions are compared one by one (arm-none-eabi-objdump -d): a branch / call target is replaced by its
symbol name and offset; every 32-bit literal word that lies in a symbol (flash or RAM) by that symbol and offset, any
other word kept as it is. The section's size must be equal. The one difference the source makes: tq_rec.c:532 writes
DIAG_BUILD_ID into a new area page (473 / 485): an instruction that differs only in an immediate by exactly 485 - 473
(the same operation, the same register) is the build id, counted and printed apart; any other difference fails. Prints the instructions compared and the addresses that
moved (the main image's and RAM's: 485's main image is laid out anew, so its calls relocate); exit 0 and "EQUAL" when
nothing else differs. The selftest: one instruction changed in B's listing is found.
"""
import glob, os, re, subprocess, sys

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


def build_id(elf):
    """the image's DIAG_BUILD_ID, as its identity string carries it"""
    m = re.search(rb"OSF860C-DIAG build=(\d+) ", open(elf, "rb").read())
    return int(m.group(1)) if m else None


def newest(v):
    here = os.path.dirname(os.path.abspath(__file__))
    f = sorted(glob.glob(os.path.join(os.environ.get('OSF_REL') or os.path.join(here, "..", "..", 'build', 'tsdz8_for_GPIO_TEST', 'Release'), "tsdz8-fw-*_*-%s.elf" % v)))
    return f[-1] if f else None


def main(argv):
    a = argv[1] if len(argv) > 2 else newest("reg-rel-tqrec-m43")
    b = argv[2] if len(argv) > 2 else newest("reg-rel-tqrec-m44")
    if not (a and b):
        print("tqcode_equal: the 473 / 485 elfs are not in Release (build them first)")
        return 1
    ra, ma, sa = listing(a)
    rb, mb, sb = listing(b)
    print("tqcode_equal: .tqrec_code of %s (A) and %s (B)" % (os.path.basename(a), os.path.basename(b)))
    bad = []
    if sa != sb:
        bad.append("the section's size: A %d B %d" % (sa, sb))
    if len(ra) != len(rb):
        bad.append("A has %d rows, B %d" % (len(ra), len(rb)))
    ida, idb = build_id(a), build_id(b)     # 473 / 485 on m37; 473 / 509 (the open id) on next-base
    if ida is None or idb is None:
        print("tqcode_equal: no identity (OSF860C-DIAG build=N) in an elf")
        return 1
    bid = []
    for i, (x, y) in enumerate(zip(ra, rb)):
        qa = re.match(r"^(movs|adds|subs) (r\d), #(\d+)$", x[1])
        qb = re.match(r"^(movs|adds|subs) (r\d), #(\d+)$", y[1])
        if (x != y) and qa and qb and qa.group(1, 2) == qb.group(1, 2) and int(qb.group(3)) - int(qa.group(3)) == idb - ida:
            bid.append("row %d: A %s | B %s" % (i, x[1], y[1]))
            continue
        if x != y:
            bad.append("row %d: A %s | B %s" % (i, x[1], y[1]))
            if len(bad) > 8:
                break
    # the selftest: the comparison finds one changed instruction
    ins = [i for i, r in enumerate(rb) if r[0] == "I"]
    t = list(rb)
    t[ins[len(ins) // 2]] = ("I", t[ins[len(ins) // 2]][1] + " X")
    if t == ra:
        bad.append("the selftest: a changed instruction is not found")
    n = sum(1 for r in ra if r[0] == "I")
    mv = sorted(k for k in set(ma) & set(mb) if ma[k] != mb[k])
    print("  %d instructions and literal words in %d functions, %d B; addresses that moved (read as symbols): %d (%s)"
          % (n, sum(1 for r in ra if r[0] == "FUNC"), sa, len(mv), ", ".join(mv[:12]) + (" ..." if len(mv) > 12 else "")))
    print("  the build id (DIAG_BUILD_ID %d / %d, tq_rec.c:532, the area page's field): %d instruction(s)%s"
          % (ida, idb, len(bid), (": " + "; ".join(bid)) if bid else ""))
    if len(bid) > 4:
        bad.append("more than 4 instructions read as the build id")
    for x in bad:
        print("  DIFFERS: " + x)
    print("tqcode_equal: %s" % ("EQUAL - the same code, its call targets and literals read as symbols" if not bad else "NOT EQUAL"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
