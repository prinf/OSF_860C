#!/usr/bin/env python3
"""cordic_st_gen.py - the CORDIC boot self-test's vectors and their exact expected results (569; cordic_st.c).

Circular vectoring, CON 0x62 (X_USIGN, MPS 2), Z in 0: X' = (K / 2) sqrt(x^2 + y^2), Z' = atan2(y, x), in the data
bits [31:8] (rm.txt 7.3.2, Table 7-4; K = 1.646760258). The length in input counts, the angle with pi = 2^23 (S23).
Each expected value is the exact one rounded to the nearest count; the chip's is within ND 3 of it where
(K / 2) |v| >= 600 (Table 7-6). Below that bound, and for the zero vector, a result is recorded, not judged.

usage: python3 -I cordic_st_gen.py           prints the C table cordic_st.c holds (cordic_st_test.py compares)
"""
import math

K = 1.6467602581
JUDGED = 600            # (K / 2) |v| at least this: judged (rm.txt Table 7-6's input condition)
ND = 3

# (x, y, why). The pass writes X = vd, Y = vq in mV (the acting pass; 565 writes |vd|): +-32767 covers what it meets
VECTORS = [
    (20000, 0, 'Y = 0, angle 0'),
    (0, 20000, 'X = 0 (the manual: atan(Y / X) not meaningful in the plain mode; the circular pre-processing takes it)'),
    (-20000, 0, 'angle pi: the result may read -pi (the same angle in S23)'),
    (0, -20000, 'X = 0, Y < 0'),
    (14142, 14142, 'quadrant 1'),
    (-14142, 14142, 'quadrant 2'),
    (-14142, -14142, 'quadrant 3'),
    (14142, -14142, 'quadrant 4'),
    (32767, 32767, 'the largest both'),
    (-32768, 1, 'just under pi'),
    (-32768, -1, 'just over -pi'),
    (2000, -30000, 'steep, quadrant 4'),
    (700, 300, 'near the bound: (K / 2) |v| = 627'),
    (500, 200, 'under the bound: 443, recorded (a current near zero)'),
    (40, -25, 'far under: 39, recorded'),
    (0, 0, 'the zero vector: no angle, recorded (the lost-angle class)'),
]


def expected(x, y):
    length = round(K / 2 * math.hypot(x, y))
    z = round(math.atan2(y, x) / math.pi * 2 ** 23)
    if z >= 2 ** 23:
        z -= 2 ** 24                    # S23: +pi reads -pi
    return length, z


def table():
    out = []
    for x, y, why in VECTORS:
        n, z = expected(x, y)
        out.append('    { %6d, %6d, %5d, %9d },     // %s%s' % (x, y, n, z, why, '' if n >= JUDGED else ' [not judged]'))
    return '\n'.join(out)


if __name__ == '__main__':
    print(table())
