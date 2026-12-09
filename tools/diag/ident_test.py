#!/usr/bin/env python3
"""M37 review m3: ident.py reads a long identity whole and checks the file name's variant for every variant.

Writes small Intel HEX images into a temporary folder (the identity split over several 16-byte records, NUL after it)
and runs ident.py on them. Prints "ident_test (M37 review m3): ALL OK" or exits 1.
"""
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))

# build 385's identity as diag.c writes it: 318 characters, "LEVEL 650" past the 300 read before; 397's is 366
ID385 = ("OSF860C-DIAG build=385 variant=reg-rel-limit-650 wheel_speed=sensor lead_trim=CORRECTED(mode 2) "
         "id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; HOLD above 200erps and SPEED-EDGE "
         "4.7erps/V; T1; latch->trim mode 1) release=R(above 250erps, -25deg) "
         "torque_law=MODE-2-AT-POWER-ON(path 2, LEVEL 650; latch)")
ID397 = ("OSF860C-DIAG build=397 variant=reg-rel-limit-k wheel_speed=sensor lead_trim=CORRECTED(mode 2) "
         "id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; HOLD above 200erps and SPEED-EDGE "
         "4.7erps/V; T1; latch->trim mode 1) release=R(above 250erps, -25deg) torque_law=mode-0-at-power-on "
         "k_sums=whole-power-on(trip page form 0x35; a display Save freezes the part)")
# M43: build 433's identity as the built image carries it (2026-12-09)
ID433 = ("OSF860C-DIAG build=433 variant=reg-rel-limit-ped-m43 wheel_speed=sensor lead_trim=CORRECTED(mode 2) "
         "id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; HOLD above 200erps and SPEED-EDGE "
         "4.7erps/V; T1; latch->trim mode 1) release=R(above 250erps, -25deg) torque_law=MODE-3-AT-POWER-ON(Power-mode "
         "pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form "
         "0x36) fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)")
ID409_HEAD = "OSF860C-DIAG build=409 variant=reg-rel-limit-ped wheel_speed=sensor lead_trim=CORRECTED(mode 2)"


def hex_image(path, ident):
    data = b"\x00\x11\x22\x33" * 8 + ident.encode("ascii") + b"\x00" + b"\xff" * 7
    lines = []
    for a in range(0, len(data), 16):
        chunk = data[a:a + 16]
        rec = bytes([len(chunk), (a >> 8) & 0xFF, a & 0xFF, 0]) + chunk
        lines.append(":" + (rec + bytes([(-sum(rec)) & 0xFF])).hex().upper())
    lines.append(":00000001FF")
    open(path, "w").write("\n".join(lines) + "\n")


def run(paths):
    r = subprocess.run([sys.executable, os.path.join(HERE, "ident.py")] + paths, capture_output=True, text=True)
    return r.returncode, r.stdout


def main():
    errors = []
    with tempfile.TemporaryDirectory(prefix="ident_test.") as d:
        cases = [
            # file name, identity, exit code, text the line must contain
            ("tsdz8-fw-20261208_1450-reg-rel-limit-650.hex", ID385, 0, ID385 + "\n"),
            ("tsdz8-fw-20261208_1528-reg-rel-limit-k.hex", ID397, 0, ID397 + "\n"),
            # a stamped name of another variant: refused, whatever the variant (none of these were known before m3)
            ("tsdz8-fw-20261208_1450-reg-rel-limit-on.hex", ID385, 1, "*** FILE NAME SAYS reg-rel-limit-on ***"),
            ("tsdz8-fw-20261208_1528-reg-rel-limit-off.hex", ID397, 1, "*** FILE NAME SAYS reg-rel-limit-off ***"),
            ("tsdz8-fw-20261208_1528-reg-rel-limit-rec.hex", ID397, 1, "*** FILE NAME SAYS reg-rel-limit-rec ***"),
            # names not in the build's form: the known names, the longest that matches
            ("397-reg-rel-limit-k.hex", ID397, 0, ID397 + "\n"),
            ("copy-reg-rel-limit-650.hex", ID397, 1, "*** FILE NAME SAYS reg-rel-limit-650 ***"),
            ("image.hex", ID397, 0, "(no variant in the file name)"),
            # M43: the -m43 name and its base's name told apart, both ways, stamped and not
            ("tsdz8-fw-20261209_0349-reg-rel-limit-ped-m43.hex", ID433, 0, ID433 + "\n"),
            ("tsdz8-fw-20261209_0349-reg-rel-limit-ped.hex", ID433, 1, "*** FILE NAME SAYS reg-rel-limit-ped ***"),
            ("tsdz8-fw-20261209_0305-reg-rel-limit-ped-m43.hex", ID409_HEAD, 1,
             "*** FILE NAME SAYS reg-rel-limit-ped-m43 ***"),
            ("433-reg-rel-limit-ped-m43.hex", ID433, 0, ID433 + "\n"),
            ("copy-reg-rel-limit-ped-m43.hex", ID409_HEAD, 1, "*** FILE NAME SAYS reg-rel-limit-ped-m43 ***"),
        ]
        for name, ident, rc_want, text in cases:
            p = os.path.join(d, name)
            hex_image(p, ident)
            rc, out = run([p])
            if rc != rc_want or text not in out:
                errors.append("%s: exit %d (want %d), output %r" % (name, rc, rc_want, out))
        rc, out = run([os.path.join(d, "image.hex")])
        if "LEVEL 650" in out or "freezes the part)" not in out:
            errors.append("the identity is not read to its end: %r" % out)
    if errors:
        for e in errors:
            print("  " + e)
        print("ident_test: FAIL")
        sys.exit(1)
    print("ident_test (M37 review m3): ALL OK")


if __name__ == "__main__":
    main()
