// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host check for hub task M6 item 1 (2026-12-04): the cruise PID's integral term written
 * as (3 * integral) / 5 instead of 0.6 * integral (ebike_app.c, apply_cruise) gives the
 * same control output after the two clamps of apply_cruise.
 *   old: int16 = (4 * error) + (0.6 * integral) + (6 * derivative)     in double, truncated
 *   new: int16 = (4 * error) + ((3 * integral) / 5) + (6 * derivative) in int
 * then both: below 0 -> 0, above 1000 -> 1000.
 * The new line's text is checked against ebike_app.c by the Makefile.
 * integral is 0..1000 in the firmware (clamped before use). error = target - speed and
 * derivative = error - last error, wheel speeds in 0.1 km/h.
 * usage: cruise_ki_check      exit 0 = identical over the whole sweep
 */
#include <stdio.h>
#include <stdint.h>

static int16_t clamps(int16_t out) { if (out < 0) out = 0; if (out > 1000) out = 1000; return out; }

int main(void)
{
    long n = 0, differ = 0, differ_raw = 0, differ_raw_nonneg = 0;
    // error -2000..2000 (+-200 km/h), derivative -4000..4000, integral 0..1000
    for (int e = -2000; e <= 2000; e++) {
        for (int d = -4000; d <= 4000; d += (e % 50 == 0) ? 1 : 97) {
            int16_t i16_error = (int16_t) e, i16_derivative = (int16_t) d;
            for (int i = 0; i <= 1000; i++, n++) {
                volatile int16_t i16_integral = (int16_t) i;
                int16_t out_old = (4 * i16_error) + (0.6 * i16_integral) + (6 * i16_derivative);
                int16_t out_new = (4 * i16_error) + ((3 * i16_integral) / 5) + (6 * i16_derivative);
                if (out_old != out_new) {
                    differ_raw++;
                    if (out_old > 0 || out_new > 0) differ_raw_nonneg++;
                }
                if (clamps(out_old) != clamps(out_new)) {
                    if (differ++ < 10) printf("  DIFFER: error %d derivative %d integral %d: %d / %d\n", e, d, i, clamps(out_old), clamps(out_new));
                }
            }
        }
    }
    printf("cruise KI as 3/5: %ld combinations (error -2000..2000, derivative -4000..4000, integral 0..1000):\n"
           "  clamped output differs in %ld. Before the clamps it differs in %ld, of which %ld with a positive value\n"
           "  (the others are sums below zero, which the clamp sets to 0 in both forms)\n",
           n, differ, differ_raw, differ_raw_nonneg);
    return (differ || differ_raw_nonneg) ? 1 : 0;
}
