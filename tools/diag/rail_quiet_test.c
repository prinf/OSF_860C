// SPDX-License-Identifier: GPL-3.0-only
/*
 * The rail latch (diag.h DIAG_RAIL_LATCH) counts behind the peak-hold's "quiet" test, so the drive depends on the
 * peak-hold's windows: no reading at a rail may be quiet, for any zero level and any peak so far. diag_peak.c as it is;
 * the other two channels as quiet as they can be. The Makefile's controls: the same without each of the window's clips.
 */
#include <stdio.h>
#include <string.h>
#include "diag_peak.h"

static int quiet_at(const diag_peak_t *p, int c, uint16_t raw, uint16_t other)
{
    uint16_t v[3] = { other, other, other };
    v[c] = raw;
    return DIAG_PEAK_QUIET(p, v[0], v[1], v[2]);
}

int main(void)
{
    static const uint16_t peaks[] = { 0, 1, 8, 9, 649, 650, 651, 1400, 4095, 65535 };
    unsigned long cases = 0, bad = 0, quiet = 0;
    for (uint32_t zero = 0; zero < 4096u; zero++)
        for (unsigned k = 0; k < sizeof peaks / sizeof peaks[0]; k++) {
            diag_peak_t p;
            memset(&p, 0, sizeof p);
            for (int c = 0; c < 3; c++) p.peak[c] = peaks[k];
            diag_peak_set_zero(&p, (uint16_t) zero, (uint16_t) zero, (uint16_t) zero);
            uint16_t in = p.win_lo[0];                          // (inside the window, if it has an inside)
            quiet += quiet_at(&p, 0, in, in) ? 1u : 0u;
            for (uint32_t raw = 0; raw < 4096u; raw++) {
                if (raw > DIAG_PEAK_RAIL_LOW && raw < DIAG_PEAK_RAIL_HIGH) continue;
                for (int c = 0; c < 3; c++, cases++)
                    if (quiet_at(&p, c, (uint16_t) raw, in) && !bad++)
                        printf("FAIL: the reading %u on channel %d is quiet (zero level %u, peak %u)\n", (unsigned) raw, c, (unsigned) zero, peaks[k]);
            }
        }
    if (quiet < 40000u) { printf("FAIL: only %lu windows with a quiet sample: the sweep proves nothing\n", quiet); bad++; }
    printf("rail_quiet_test: %s (%lu rail readings, %lu quiet)\n", bad ? "FAIL" : "ALL OK", cases, bad);
    return bad ? 1 : 0;
}
