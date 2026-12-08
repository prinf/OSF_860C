#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""A region image as a stand image without the on-board analysis saves it (diag.h, DIAG_STAND_LEAN,
from build 119): every page value the analysis computes - all of P1 and P4, and P3.0 - P3.6 after a
REST - is -32768 in the header. Makes that from a normal image, for the decode.py check of `make test`.
usage: na_pages.py <region in> <region out>"""
import struct, sys
import decode as d

src, dst = sys.argv[1], sys.argv[2]
region = bytearray(open(src, "rb").read())
PAGES_AT = 60       # the five stored pages: 50 int16 at the end of the 160 bytes of HDR_FMT
for s in (0, 1):
    base = s * d.SLOT_PAGES * d.PAGE
    sb = region[base:base + d.SLOT_PAGES * d.PAGE]
    h, _ = d.parse_header(bytes(sb))
    if h["magic"] != d.MAGIC:
        continue
    na = [(1, v) for v in range(10)] + [(4, v) for v in range(10)]
    if h["trigger"] == 3:
        na += [(3, v) for v in range(7)]
    for p, v in na:
        struct.pack_into("<h", sb, PAGES_AT + 2 * (10 * p + v), d.PAGE_NA)
    crc = d.crc16(bytes(sb[d.PAGE:]), d.crc16(bytes(sb[:d.CRC_OFFSET])))
    sb[d.CRC_OFFSET] = crc & 0xFF
    sb[d.CRC_OFFSET + 1] = crc >> 8
    region[base:base + len(sb)] = sb
open(dst, "wb").write(region)
