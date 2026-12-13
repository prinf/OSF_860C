#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fit_dump.py - a MADE-UP dump folder, as dump_ride.sh leaves one (flash.bin 64 kB from 0x10001000, ram.bin 16 kB from
0x20000000, md5.txt), for rehearsing "dump -> add_dump.py -> fit_stop.py" (the hub's request of 2026-12-13 01:01):

    fit_dump.py OUT_FOLDER IMAGE.hex IMAGE.elf AREA.img SPEC.json

flash.bin: the image's hex, every byte it does not program 0xFF, and the recorder's area (rec_decode.py's AREA_BASE ...
AREA_END) taken from AREA.img (rec_card_test --feed's region: Currents cards recorded by 553's own code from fit_gen.py's
motor). ram.bin: the elf's RAM after its start-up code's copy (.data) and clear (.bss), on m0emu.py: a RAM the image can
hold, not one from a ride. MADE_UP.txt says so, with the motor's true figures from SPEC.json. The cards' session number
is the one given to rec_card_test --feed (its default 4660 = 0x1234; give each made-up dump its own, as add_dump.py names
a recording by day, session and index)."""
import hashlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "diag"))
sys.dont_write_bytecode = True
import isr_cycles as ic     # noqa: E402
import rec_decode as D      # noqa: E402

FLASH0, FLASH_LEN, RAM0, RAM_LEN = 0x10001000, 0x10000, 0x20000000, 0x4000


def hex_image(path):
    flash, hi = bytearray(b"\xFF" * FLASH_LEN), 0
    for line in open(path).read().split():
        r = bytes.fromhex(line[1:])
        n, a, t = r[0], int.from_bytes(r[1:3], "big"), r[3]
        if t == 4:
            hi = int.from_bytes(r[4:6], "big") << 16
        elif t == 0:
            o = hi + a - FLASH0
            if not 0 <= o <= FLASH_LEN - n:
                raise SystemExit("fit_dump: %s: a record at 0x%08X outside the flash" % (path, hi + a))
            flash[o:o + n] = r[4:4 + n]
    return flash


def main(argv):
    if len(argv) != 6:
        print(__doc__)
        return 2
    out, hexp, elf, areap, specp = argv[1:]
    flash = hex_image(hexp)
    region = open(areap, "rb").read()
    if len(region) != D.REGION_LEN:
        raise SystemExit("fit_dump: %s: %d bytes, not a region (%d)" % (areap, len(region), D.REGION_LEN))
    a0, a1 = D.AREA_BASE - D.REGION_BASE, D.AREA_END - D.REGION_BASE
    if D.area(region[a0:a1])[0] is None:       # this tree's area place: a region of another build's layout is refused
        raise SystemExit("fit_dump: %s: no valid area at 0x%08X: %s" % (areap, D.AREA_BASE, D.area(region[a0:a1])[1]))
    if any(b != 0xFF for b in flash[D.AREA_BASE - FLASH0:D.AREA_END - FLASH0]):
        raise SystemExit("fit_dump: the image programs bytes inside the area: not an image of this area's form")
    flash[D.AREA_BASE - FLASH0:D.AREA_END - FLASH0] = region[a0:a1]
    img = ic.Img(elf)
    ram = bytes(img.emu.ram[:RAM_LEN])
    if len(ram) != RAM_LEN:
        raise SystemExit("fit_dump: the emulator's RAM is %d bytes" % len(ram))
    os.makedirs(out, exist_ok=False)
    open(os.path.join(out, "flash.bin"), "wb").write(flash)
    open(os.path.join(out, "ram.bin"), "wb").write(ram)
    with open(os.path.join(out, "md5.txt"), "w") as f:
        for n, b in (("flash.bin", bytes(flash)), ("ram.bin", ram)):
            f.write("%s  %s\n" % (hashlib.md5(b).hexdigest(), n))
    spec = json.load(open(specp))
    m = spec["motor"]
    with open(os.path.join(out, "MADE_UP.txt"), "w") as f:
        f.write("MADE UP - NOT A DUMP OF THE BIKE. For rehearsing dump -> add_dump.py -> fit_stop.py.\n"
                "Made by tools/foc_host/fit_dump.py (branch fit-stop) from %s, %s and %s.\n"
                "The cards were recorded by 553's own recipe-6 code on the host (rec_card_test --feed) from fit_gen.py's motor:\n"
                "  R %.1f mOhm, L %.0f uH, flux %.2f mWb, dead time %.2f V a phase, the frame %.1f deg (nominal 33),\n"
                "  the channels' gains %s, zeros %s, noise %.1f counts, bus %.1f V.\n"
                "The cards, oldest first: %s\n"
                "Their session number was set on the host. ram.bin is the image's RAM after its start-up, not a ride's.\n"
                % (os.path.basename(hexp), os.path.basename(elf), os.path.basename(areap), m["R"] * 1e3, m["L"] * 1e6, m["psi"] * 1e3,
                   m["vdt"], m["delta_deg"], m["gains"], m["zeros"], m["noise"], m["vbus"],
                   "; ".join("%g erps, Id %g A, Iq %g A%s" % (c["erps"], c["id"], c["iq"], ", accelerating %g erps/s" % c["erps_per_s"]
                                                              if c.get("erps_per_s") else "") for c in spec["cards"])))
    print("fit_dump: %s (flash.bin, ram.bin, md5.txt, MADE_UP.txt)" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
