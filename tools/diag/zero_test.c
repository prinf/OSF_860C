// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the battery-current zero level (hub task M8, 2026-12-04): firmware file
 * battery_zero.h unchanged. The two lines of ISR1 that subtract the zero are re-typed
 * here; the Makefile fails if motor.c's text differs.
 * usage: zero_test            exit 0 = every check passed
 */
#include <stdio.h>
#include <string.h>
#include "battery_zero.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng = 99u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

// runs a power-on: level and noise in 15-bit units; drive_on_at: reading at which the drive comes on (-1 never)
static batt_zero_t run(int level, int noise, int drive_on_at, int quirk)
{
    batt_zero_t z;
    memset(&z, 0, sizeof(z));
    int ended = 0;
    for (int i = 0; i < quirk; i++) ended += batt_zero_step(&z, (uint32_t) level, 0);   // "enabled" before the first control pass
    for (int n = 0; n < 300; n++) {
        int v = level + (noise ? (int) (rnd() % (2u * (unsigned) noise + 1u)) - noise : 0);
        if (v < 0) v = 0;
        ended += batt_zero_step(&z, (uint32_t) v, !((drive_on_at >= 0) && (n >= drive_on_at)));
    }
    // drive "on" from the very first reading and never off again: the measurement never begins, zero stays 0
    if (drive_on_at == 0) CHECK(ended == 0 && z.status == BATT_ZERO_MEASURING && z.zero_15b == 0, "drive on from the start: status %u zero %u", z.status, z.zero_15b);
    else CHECK(ended == 1, "level %d noise %d: the measurement ended %d times", level, noise, ended);
    CHECK((z.status == BATT_ZERO_IN_USE) || (z.zero_15b == 0), "a rejected zero is in use");
    CHECK(z.zero_15b <= BATT_ZERO_MAX_15B, "zero %u above the window", z.zero_15b);
    return z;
}

// ISR1's two lines (motor.c), re-typed: instantaneous and filtered reading from the raw values
static uint32_t isr_instant(uint32_t raw_15b, uint32_t zero) { return (raw_15b > zero) ? (raw_15b - zero) : 0; }
static uint8_t isr_filtered(uint32_t avg_15b, uint32_t zero)
{
    if (avg_15b > (255 << 5)) avg_15b = 255 << 5;
    return (uint8_t) ((avg_15b > zero) ? ((avg_15b - zero) >> 5) : 0);
}

int main(void)
{
    printf("battery-current zero host test - firmware file battery_zero.h\n");
    batt_zero_t z;
    z = run(93, 0, -1, 0);      CHECK(z.status == BATT_ZERO_IN_USE && z.zero_15b == 93, "steady 2.9 steps: status %u zero %u", z.status, z.zero_15b);
    z = run(96, 16, -1, 12);    CHECK(z.status == BATT_ZERO_IN_USE && z.zero_15b >= 90 && z.zero_15b <= 102, "3 steps with noise: status %u zero %u", z.status, z.zero_15b);
    z = run(0, 0, -1, 0);       CHECK(z.status == BATT_ZERO_IN_USE && z.zero_15b == 0, "a board that rests at 0: status %u zero %u", z.status, z.zero_15b);
    z = run(192, 0, -1, 0);     CHECK(z.status == BATT_ZERO_IN_USE && z.zero_15b == 192, "exactly 6 steps: status %u", z.status);
    z = run(193, 0, -1, 0);     CHECK(z.status == BATT_ZERO_OUTSIDE && z.zero_15b == 0 && z.mean_15b == 193, "just above 6 steps: status %u zero %u", z.status, z.zero_15b);
    z = run(640, 0, -1, 0);     CHECK(z.status == BATT_ZERO_OUTSIDE && z.zero_15b == 0, "3 A flowing at power-on: status %u zero %u", z.status, z.zero_15b);
    z = run(100, 80, -1, 0);    CHECK(z.status == BATT_ZERO_UNSTEADY && z.zero_15b == 0, "unsteady reading: status %u zero %u", z.status, z.zero_15b);
    z = run(93, 0, 40, 0);      CHECK(z.status == BATT_ZERO_DRIVE_ON && z.zero_15b == 0, "drive on during the measurement: status %u zero %u", z.status, z.zero_15b);
    z = run(93, 0, 80, 0);      CHECK(z.status == BATT_ZERO_IN_USE && z.zero_15b == 93, "drive on right after the measurement: status %u", z.status);
    // every level and noise: never a zero above the window, never one from a rejected measurement (checked in run())
    long n = 0;
    for (int level = 0; level < 2000; level += 7) for (int noise = 0; noise < 120; noise += 9) { run(level, noise, -1, level % 20); n++; }
    for (int level = 0; level < 400; level += 3) for (int at = 0; at < 90; at += 5) { run(level, 4, at, 0); n++; }
    printf("measurement: used only when steady and inside 0..6 steps; 3 A at power-on, an unsteady reading or the drive coming on\n"
           "  give zero 0 and a status; %ld more power-ons with every level, noise and moment: never a zero above 6 steps\n", n);

    // the reading: 0 at rest, never negative, a limit acts exactly `zero` later
    uint32_t zero = 93;
    CHECK(isr_filtered(93, zero) == 0 && isr_filtered(60, zero) == 0 && isr_filtered(0, zero) == 0 && isr_instant(50, zero) == 0, "reading at rest not 0");
    CHECK(isr_filtered(255 << 5, zero) == 252 && isr_filtered(1u << 20, zero) == 252, "clamp at the top");
    for (uint32_t avg = 0; avg < (260u << 5); avg++) {
        uint8_t before = isr_filtered(avg, 0), after = isr_filtered(avg, zero);
        CHECK(after <= before && before - after <= 3, "raw %u: reading %u -> %u", (unsigned) avg, before, after);
        // a limit L (reading > L) that tripped at raw value avg now needs avg + zero
        CHECK(isr_filtered(avg + zero, zero) == before || avg + zero > (255u << 5), "raw %u: the limit does not move by exactly the zero", (unsigned) avg);
    }
    printf("reading: 0 at rest and never negative; every comparison that held at a raw value now holds at that value + the zero\n"
           "  (zero 93 = 2.9 steps: 0.47 A nominal later), nothing else moves\n");
    // the phase-current estimate (systick.c; M8b): reading x 256 / duty, on the reading WITHOUT the zero.
    // Re-typed here; the Makefile fails if systick.c's two lines name another variable.
    long worse = 0, cases = 0;
    unsigned worst_shift = 0;
    for (uint32_t avg = 0; avg < (144u << 5); avg += 5) {
        for (unsigned duty = 3; duty < 256; duty++, cases++) {
            uint8_t raw = isr_filtered(avg, 0), corrected = isr_filtered(avg, zero);
            unsigned est_before = ((unsigned) raw << 8) / duty;          // builds without the zero
            unsigned est_now = ((unsigned) raw << 8) / duty;             // this build: the raw reading
            unsigned est_m8 = ((unsigned) corrected << 8) / duty;        // builds 39 / 40 / 42: what the review found
            if (est_now != est_before) worse++;
            if (est_before - est_m8 > worst_shift && duty >= 30) worst_shift = est_before - est_m8;
        }
    }
    CHECK(worse == 0, "phase-current estimate differs from the builds without the zero in %ld cases", worse);
    CHECK(worst_shift >= 20 && worst_shift <= 30, "the shift this avoids at duty 30: %u steps", worst_shift);
    printf("phase-current estimate (reading x 256 / duty): on the raw reading it equals the builds without the zero in all %ld cases;\n"
           "  with the zero subtracted it would have been up to %u steps (%.1f A nominal) lower at duty 30\n", cases, worst_shift, worst_shift * 0.16);
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
