"""Test aid (M28, M29): turns every trip page of a --low dump (M29's form 0x29) into an earlier form - 245's (no form
byte, the checksum over 132 ... 189) or, with --257, M28's (form 0x28 at 190, the checksum over 132 ... 190) - so that
decode.py's reading of the earlier pages stays checked (Makefile)."""
import sys, struct
to257 = "--257" in sys.argv
args = [a for a in sys.argv[1:] if a != "--257"]
sys.argv = sys.argv[:1]
src, dst = args
import decode
b = bytearray(open(src, "rb").read())
n = 0
for p in range(2):
    pg = b[256 * p:256 * p + 256]
    if struct.unpack_from("<I", pg, 0)[0] == decode.TRIP_MAGIC and pg[190] == 0x29:
        pg[191:200] = b"\xff" * 9
        if to257:
            pg[190] = 0x28
            end = 191
        else:
            pg[190] = 0xFF
            end = 190
        crc = decode.crc16(bytes(pg[:14]) + bytes(pg[16:128]) + bytes(pg[132:end]))
        struct.pack_into("<H", pg, 14, crc)
        b[256 * p:256 * p + 256] = pg
        n += 1
if not n:
    sys.exit("no M29 trip page in " + src)
open(dst, "wb").write(b)
