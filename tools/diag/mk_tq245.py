# SPDX-License-Identifier: GPL-3.0-only
"""Test aid (M28 ... M31b): turns every trip page of a --low dump (M31b's form 0x32) into an earlier form - 245's (no form
byte, the checksum over 132 ... 189), with --257 M28's (form 0x28 at 190, the checksum over 132 ... 190), with --269
M29's (form 0x29, the checksum over 132 ... 199) or, with --281, M30's (form 0x30, the same bytes and checksum as 0x31:
the graded ramp-down recorded only), with --297 M31's (0x31, the checksum to 200: no ms_above) - so that decode.py's
reading of the earlier pages stays checked (Makefile)."""
import sys, struct
to257 = "--257" in sys.argv
to269 = "--269" in sys.argv
to281 = "--281" in sys.argv
to297 = "--297" in sys.argv
args = [a for a in sys.argv[1:] if a not in ("--257", "--269", "--281", "--297")]
sys.argv = sys.argv[:1]
src, dst = args
import decode
b = bytearray(open(src, "rb").read())
n = 0
for p in range(2):
    pg = b[256 * p:256 * p + 256]
    if struct.unpack_from("<I", pg, 0)[0] == decode.TRIP_MAGIC and pg[190] == 0x32:
        pg[201:203] = b"\xff\xff"
        if to297:
            pg[190] = 0x31
            end = 201
        elif to281:
            pg[190] = 0x30
            end = 201
        elif to269:
            pg[200] = 0xFF
            pg[190] = 0x29
            end = 200
        elif to257:
            pg[200] = 0xFF
            pg[191:200] = b"\xff" * 9
            pg[190] = 0x28
            end = 191
        else:
            pg[200] = 0xFF
            pg[191:200] = b"\xff" * 9
            pg[190] = 0xFF
            end = 190
        crc = decode.crc16(bytes(pg[:14]) + bytes(pg[16:128]) + bytes(pg[132:end]))
        struct.pack_into("<H", pg, 14, crc)
        b[256 * p:256 * p + 256] = pg
        n += 1
if not n:
    sys.exit("no M31b trip page in " + src)
open(dst, "wb").write(b)
