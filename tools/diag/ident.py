#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Print which diagnostic build a firmware image is, without hardware.

Reads a .hex (Intel HEX) or an .elf / .bin and looks for the identity string the
firmware carries from build 5 / 6 on (diag.c, diag_ident), e.g.
    OSF860C-DIAG build=10 variant=ride wheel_speed=sensor lead_trim=present(mode 0)
    OSF860C-DIAG build=9 variant=stand wheel_speed=derived-from-motor STAND-ONLY lead_trim=present(mode 0)
    OSF860C-DIAG build=12 variant=trim wheel_speed=sensor lead_trim=CORRECTED(mode 2)
Also checks that the variant in the file name agrees with it: the build's own name form
tsdz8-fw-YYYYMMDD_HHMM-<variant>.hex is compared whole (any variant, M37 review m3); other names by the
known variant names ("-ride." / "-reg-rel-limit-k." ...), the longest that matches.
The identity is read up to its end (the first byte that is not printable ASCII, normally its NUL), at any length:
build 385's and 397's are longer than the 300 characters read before M37 review m3.
Builds 1 to 4 and the daily firmware have no such string: that is reported and the
exit code is 1 (identify those by md5 or, after a flash, by the walk-ratio marker).

usage: ident.py IMAGE [IMAGE ...]      exit 0 = every image identified and consistent
Plain Python 3.
"""
import os
import re
import sys

MARK = b"OSF860C-DIAG "
# the variant names (the top Makefile's VARIANT values, and "reg" / "reg-rel" of older builds), for file names that are
# not in the build's own form
KNOWN = ("ride", "stand", "trim", "reg", "reg-hold", "reg-edge", "reg-rel", "reg-rel-limit-off", "reg-rel-limit-rec",
         "reg-rel-limit-on", "reg-rel-limit-650", "reg-rel-limit-ped", "reg-rel-limit-ped0", "reg-rel-limit-k", "reg-rel-math",
         "reg-rel-l2-409", "reg-rel-l2-373", "reg-rel-l2h-409", "reg-rel-l2h-373",     # M42: the base in the name
         "reg-rel-limit-ped-m43", "reg-rel-limit-on-m43",                                # M43: 433 / 437
         "reg-rel-l2-409-m43", "reg-rel-l2-373-m43", "reg-rel-l2h-409-m43", "reg-rel-l2h-373-m43",  # 441 ... 453
         "reg-rel-fv-m43", "reg-rel-limit-excess-m43",   # M46: 457 (missing since M46), M47: 461
         "reg-rel-limit-excess373-m43",                  # M47 F1: 469
         "reg-rel-tqrec-m43",                            # M48: 473
         "reg-rel-limit-excess373-m44", "reg-rel-limit-on-m44",   # M44 + M49: 477 / 481
         "reg-rel-tqrec-m44",                            # 485: 477 plus 473's recorder
         "reg-rel-fv-m44")                               # 497: 457 plus M44 + M49 + ISR0's hold count, never silent (489 / 493 archived)


def image_bytes(path):
    data = open(path, "rb").read()
    if not path.lower().endswith(".hex"):
        return data
    out = bytearray()
    for line in data.decode("ascii", "replace").splitlines():
        line = line.strip()
        if not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        if sum(raw) & 0xFF:
            raise ValueError("bad checksum in %s: %s" % (path, line))
        if raw[3] == 0:                     # data record; the string lies inside one run of them
            out += raw[4:4 + raw[0]]
    return bytes(out)


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    bad = 0
    for path in argv[1:]:
        data = image_bytes(path)
        found = sorted(set(m.group(0).decode("ascii", "replace")
                           for m in re.finditer(re.escape(MARK) + rb"[\x20-\x7e]*", data)))
        name = os.path.basename(path)
        if not found:
            print("%s: NO identity string - build 4 or older, or not a diagnostic build" % name)
            bad += 1
            continue
        if len(found) > 1:
            print("%s: MORE THAN ONE identity string: %s" % (name, found))
            bad += 1
            continue
        ident = found[0]
        note = ""
        m = re.search(r"variant=([\w-]+)", ident)
        variant = m.group(1) if m else "?"
        stamped = re.search(r"-\d{8}_\d{4}-([A-Za-z0-9-]+)\.[A-Za-z]+$", name)
        if stamped:
            in_name = [stamped.group(1)]
        else:
            in_name = sorted([v for v in KNOWN if ("-" + v + ".") in name], key=len, reverse=True)
        if in_name and in_name[0] != variant:
            note = "   *** FILE NAME SAYS %s ***" % in_name[0]
            bad += 1
        elif not in_name:
            note = "   (no variant in the file name)"
        print("%s: %s%s" % (name, ident, note))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
