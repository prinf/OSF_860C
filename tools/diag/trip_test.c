// SPDX-License-Identifier: GPL-3.0-only
// Host test of the phase-current trip (M14 item 1): the firmware files phase_trip.h /
// phase_trip.c as they are; ISR1's lines (motor.c: the compare, phase_trip_above(),
// phase_trip_cut()) and the service's glue are re-typed here - the Makefile checks that
// motor.c still has them in this form.
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "phase_trip.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// ---- the controller's state, as far as the trip touches it
static phase_trip_t trip;
static volatile int16_t phase_trip_sample[2][3];
static uint32_t ui32_pwm_ticks, m_trip_tick, m_trip_level2;
static uint8_t ui8_motor_enabled, phase_trip_hold, fault_phase_current_peak, cuts;
static uint32_t ui32_ms_counter;
static uint16_t bias[3] = { 2040, 2050, 2060 };
static uint16_t erps; static uint8_t duty, battery; static int32_t pll_vel;

static void motor_disable_pwm(void) { cuts++; }

// motor.c, re-typed
static void phase_trip_cut(int32_t du, int32_t dv, int32_t dw)
{
    motor_disable_pwm();
    ui8_motor_enabled = 0;
    phase_trip_hold = 1;
    phase_trip_sample[1][0] = (int16_t) du;
    phase_trip_sample[1][1] = (int16_t) dv;
    phase_trip_sample[1][2] = (int16_t) dw;
}
static void phase_trip_above(int32_t iu, int32_t iv, int32_t iw, int32_t avg)
{
    uint32_t tick = ui32_pwm_ticks;
    uint32_t gap = tick - m_trip_tick;
    m_trip_tick = tick;
    iu += avg;
    iv += avg;
    iw += avg;
    if ((gap == 1u) && ui8_motor_enabled) {
        phase_trip_cut(iu, iv, iw);
        return;
    }
    if (phase_trip_hold) return;
    phase_trip_sample[0][0] = (int16_t) iu;
    phase_trip_sample[0][1] = (int16_t) iv;
    phase_trip_sample[0][2] = (int16_t) iw;
}
#define DIV_3 5461
#define SCALE_DIV_3 14
// one PWM cycle of ISR1 with the three raw readings
static void isr1(int r0, int r1, int r2)
{
    ui32_pwm_ticks++;
    int32_t i32_Iu = (r0 - (int32_t) bias[0]) << 3, i32_Iv = (r1 - (int32_t) bias[1]) << 3, i32_Iw = (r2 - (int32_t) bias[2]) << 3;
    int32_t i_avg = (((i32_Iu + i32_Iv + i32_Iw) * (int32_t) DIV_3)) >> SCALE_DIV_3;
    i32_Iu -= i_avg; i32_Iv -= i_avg; i32_Iw -= i_avg;
    uint32_t i32_Iu2 = (i32_Iu >> 3) * (i32_Iu >> 3), i32_Iv2 = (i32_Iv >> 3) * (i32_Iv >> 3), i32_Iw2 = (i32_Iw >> 3) * (i32_Iw >> 3);
    uint32_t ui32_trip_level2 = m_trip_level2;
    if (i32_Iu2 > ui32_trip_level2 || i32_Iv2 > ui32_trip_level2 || i32_Iw2 > ui32_trip_level2) {
        phase_trip_above(i32_Iu, i32_Iv, i32_Iw, i_avg);
    }
}
// the 1 kHz service, re-typed
static uint8_t service(void)
{
    phase_trip_t *t = &trip;
    ui32_ms_counter++;
    uint8_t out = phase_trip_step(t, ui32_ms_counter, phase_trip_hold);
    m_trip_level2 = (uint32_t) t->level * t->level;
    if (out & PHASE_TRIP_OUT_NEW) {
        uint32_t e = erps, d = duty;
        uint32_t where = (e > 1023u) ? 1023u : e;
        where |= (d << 10) | ((uint32_t) battery << 18);
        where |= phase_trip_release(e, (pll_vel > 0) ? ((uint32_t) pll_vel / PHASE_TRIP_VEL_PER_ERPS) : 0u, d);
        out = phase_trip_event(t, where, &phase_trip_sample[0][0], bias);
    }
    if (out & PHASE_TRIP_OUT_LATCH) fault_phase_current_peak = 1;
    if (out & PHASE_TRIP_OUT_RELEASE) phase_trip_hold = 0;
    return out;
}
static void reset(void)
{
    memset(&trip, 0, sizeof(trip));
    memset((void *) phase_trip_sample, 0, sizeof(phase_trip_sample));
    ui32_pwm_ticks = 0; m_trip_tick = 0x80000000u;    // as after a reset (motor.c: the start value of motor_isr.m_trip_tick)
    m_trip_level2 = PHASE_TRIP_LEVEL_MAX * PHASE_TRIP_LEVEL_MAX;
    ui8_motor_enabled = 1; phase_trip_hold = 0; fault_phase_current_peak = 0; cuts = 0;
    ui32_ms_counter = 0xFFFFFF00u;      // the millisecond counter wraps in the middle of the tests
    erps = 123; duty = 200; battery = 90; pll_vel = 123 * 67;
    service();
}
// a balanced three-phase sample with channel 0 at +a counts (the two others share -a)
static void cyc(int a) { isr1(bias[0] + a, bias[1] - a / 2, bias[2] - (a - a / 2)); }
static void ms(int n) { while (n--) service(); }

typedef struct { int erps, duty, batt, dev[3], rail, latch; } ev_t;
static ev_t unpack(const uint32_t w[2])
{
    ev_t e;
    e.erps = (int) (w[0] & 0x3FF); e.duty = (int) ((w[0] >> 10) & 0xFF); e.batt = (int) ((w[0] >> 18) & 0xFF);
    for (int c = 0; c < 3; c++) { int d = (int) ((w[1] >> (10 * c)) & 0x3FF); e.dev[c] = 4 * ((d & 0x200) ? d - 1024 : d); }
    e.rail = (int) ((w[1] >> 30) & 1); e.latch = (int) ((w[1] >> 31) & 1);
    return e;
}
// one trip from a running drive: two cycles at +a; returns after the service has seen it
static void one_trip(int a)
{
    ui8_motor_enabled = 1;
    cyc(0); cyc(a); cyc(a);     // (a quiet cycle first: on the controller the cycles never stop)
    service();
}

int main(void)
{
    // ---- the level: start 1400, only downward
    reset();
    CHECK(trip.level == 1400 && m_trip_level2 == 1400u * 1400u, "start level 1400");
    int worst = 0;
    for (uint32_t v = 0; v < 65536u; v++) {
        trip.lower_by = (uint16_t) v; service();
        if (trip.level > PHASE_TRIP_LEVEL_MAX) worst = 1;
        if (trip.level != ((v > 1400u) ? 0u : 1400u - v)) worst = 1;
        if (m_trip_level2 != (uint32_t) trip.level * trip.level) worst = 1;
    }
    CHECK(!worst, "no setting gives a level above 1400; level = 1400 - lower_by, not below 0");

    // ---- the first cycle after a reset is not "the second in a row"
    reset();
    cyc(1500);
    CHECK(cuts == 0 && ui8_motor_enabled && !phase_trip_hold, "first cycle after a reset above the level: no cut");
    cyc(1500);
    CHECK(cuts == 1, "the second one cuts");
    // ---- the compare and "two consecutive cycles"
    reset();
    cyc(1400); cyc(1400); cyc(1400);
    CHECK(cuts == 0 && !phase_trip_hold && ui8_motor_enabled, "1400 is not above 1400");
    cyc(1401);
    CHECK(cuts == 0 && ui8_motor_enabled, "one cycle above: no cut");
    cyc(1300); cyc(1401); cyc(1300); cyc(-1401); cyc(0); cyc(1500);
    CHECK(cuts == 0 && ui8_motor_enabled, "above, below, above ...: no cut");
    cyc(0); cyc(1401); cyc(-1401);
    CHECK(cuts == 1 && !ui8_motor_enabled && phase_trip_hold, "two consecutive cycles above (either sign): PWM off, hold set");
    CHECK(phase_trip_sample[0][0] == 1401 * 8 && phase_trip_sample[1][0] == -1401 * 8, "the two cycles are kept as raw - zero x 8");
    cyc(1800); cyc(1900); cyc(2000); cyc(0); cyc(1700); cyc(1700);
    CHECK(cuts == 1 && phase_trip_sample[0][0] == 1401 * 8 && phase_trip_sample[1][0] == -1401 * 8, "drive off: no second cut, the kept cycles stay");
    // other channels
    reset();
    isr1(bias[0] - 705, bias[1] + 1410, bias[2] - 705); isr1(bias[0] - 705, bias[1] - 705, bias[2] + 1410);
    CHECK(cuts == 1, "consecutive cycles on different channels count (any channel above)");
    // drive off: nothing
    reset();
    ui8_motor_enabled = 0;
    cyc(1600); cyc(1600); cyc(1600);
    CHECK(cuts == 0 && !phase_trip_hold, "drive off: no trip");
    service();
    CHECK(trip.count == 0 && trip.state == PHASE_TRIP_READY, "drive off: nothing counted");
    ui8_motor_enabled = 1;      // enabled in the middle of a run above the level: the next cycle cuts
    cyc(1600);
    CHECK(cuts == 1 && phase_trip_sample[0][0] == 1600 * 8, "enabled into a run above the level: cut at the next cycle, the cycle before it kept");

    // ---- count, block, release, the event
    reset();
    erps = 77; duty = 143; battery = 61;
    cyc(1450); isr1(bias[0] + 1503, bias[1] - 1001, bias[2] - 502);     // kept in steps of 4, rounded toward minus infinity
    CHECK(cuts == 1, "trip");
    uint8_t out = service();
    CHECK(out == 0 && trip.count == 1 && trip.state == PHASE_TRIP_BLOCKED && !fault_phase_current_peak && phase_trip_hold, "counted, blocked, not latched");
    ev_t e = unpack(trip.last);
    CHECK(e.erps == 77 && e.duty == 143 && e.batt == 61 && e.dev[0] == 1500 && e.dev[1] == -1004 && e.dev[2] == -504 && !e.rail && !e.latch && (trip.last[0] >> 26) == 0, "event: where and the three raw - zero of the cut");
    CHECK(!memcmp(trip.first, trip.last, 8), "first = last after one trip");
    int n = 1;
    while (phase_trip_hold && n < 2000) { service(); n++; }
    CHECK(n == (int) PHASE_TRIP_BLOCK_MS + 1 && trip.state == PHASE_TRIP_READY, "hold released 500 ms after the trip was seen");
    // second trip: first stays, last moves
    ms(1000);
    erps = 1500; duty = 255; battery = 255;
    ui8_motor_enabled = 1; cyc(0); cyc(-1450); isr1(bias[0] - 1600, bias[1] + 700, bias[2] + 900); service();
    e = unpack(trip.last);
    ev_t f = unpack(trip.first);
    CHECK(trip.count == 2 && !fault_phase_current_peak, "second trip within 60 s: not latched");
    CHECK(e.erps == 1023 && e.duty == 255 && e.batt == 255 && e.dev[0] == -1600 && e.dev[1] == 700 && e.dev[2] == 900, "second event (erps stops at 1023)");
    CHECK(f.erps == 77 && f.dev[0] == 1500, "first event unchanged");
    // third within 60 s: latched
    ms(700);
    one_trip(1500);
    e = unpack(trip.last);
    CHECK(trip.count == 3 && fault_phase_current_peak && trip.state == PHASE_TRIP_LATCHED && e.latch && !e.rail, "third trip within 60 s: latched fault");
    ms(600);
    CHECK(!phase_trip_hold && trip.state == PHASE_TRIP_LATCHED && fault_phase_current_peak, "latched stays; the hold flag is released (the fault keeps the drive off)");

    // ---- the 60 s window
    reset();
    one_trip(1500); ms(29999); one_trip(1500); ms(29999);      // trips at 0, 30.000, 60.000 s
    one_trip(1500);
    CHECK(trip.count == 3 && fault_phase_current_peak, "third trip exactly 60 000 ms after the first: latched");
    reset();
    one_trip(1500); ms(29999); one_trip(1500); ms(30000);      // trips at 0, 30.000, 60.001 s
    one_trip(1500);
    CHECK(trip.count == 3 && !fault_phase_current_peak, "third trip 60 001 ms after the first: not latched");
    ms(29998); one_trip(1500);                                  // fourth at 90.000: 60 s after the second
    CHECK(trip.count == 4 && fault_phase_current_peak, "the window moves: fourth 60 000 ms after the second latches");
    reset();
    for (int i = 0; i < 300; i++) { one_trip(1500 + 4 * (i & 1)); ms(31000); }
    CHECK(trip.count == 255 && !fault_phase_current_peak, "trips 31 s apart never latch; the count stops at 255");
    CHECK(unpack(trip.first).dev[0] == 1500 && unpack(trip.last).dev[0] == 1504, "first kept, last follows");

    // ---- a channel at a rail in both cycles: latched at once
    reset();
    isr1(4087, bias[1] - 1000, bias[2] - 1000); isr1(4090, bias[1] - 1000, bias[2] - 1000); service();
    e = unpack(trip.last);
    CHECK(trip.count == 1 && fault_phase_current_peak && e.rail && e.latch && e.dev[0] == 2044, "rail high twice: latched at the first trip; raw - zero stops at 2044");
    reset();
    isr1(bias[0] + 1000, 8, bias[2] + 1000); isr1(bias[0] + 1000, 0, bias[2] + 1000); service();
    e = unpack(trip.last);
    CHECK(fault_phase_current_peak && e.rail && e.dev[1] == -2048, "rail low twice: latched; raw - zero stops at -2048");
    reset();
    isr1(4086, bias[1] - 1000, bias[2] - 1000); isr1(4095, bias[1] - 1000, bias[2] - 1000); service();
    CHECK(trip.count == 1 && !fault_phase_current_peak && !unpack(trip.last).rail, "rail in the cut cycle only: not latched");
    reset();
    isr1(4095, bias[1] - 1000, bias[2] - 1000); isr1(4086, bias[1] - 1000, bias[2] - 1000); service();
    CHECK(trip.count == 1 && !fault_phase_current_peak, "rail in the cycle before only: not latched");
    reset();
    isr1(4095, bias[1] - 1000, bias[2] - 1000); isr1(bias[0] - 1000, 4095, bias[2] - 1000); service();
    CHECK(trip.count == 1 && !fault_phase_current_peak, "rail on different channels in the two cycles: not latched");

    // ---- lowered level (the stand test): 300 counts
    reset();
    trip.lower_by = 1100; service();
    cyc(300); cyc(300);
    CHECK(cuts == 0, "level 300: 300 is not above");
    cyc(301); cyc(301); service();
    CHECK(cuts == 1 && trip.count == 1 && unpack(trip.last).dev[0] == 300, "level 300: trip at 301 twice");
    trip.lower_by = 0; ms(600);
    ui8_motor_enabled = 1; cyc(0); cyc(1400); cyc(1400);
    CHECK(cuts == 1 && trip.level == 1400, "level back at 1400");

    // ---- a single channel stuck at a rail, the others at zero (named in phase_trip.h)
    reset();
    isr1(4095, bias[1], bias[2]); isr1(4095, bias[1], bias[2]);
    CHECK(cuts == 0, "one channel at the upper rail alone reads 2/3 after the common-mode step: 1370, no trip at 1400");

    // ---- random: the cut happens exactly at the second consecutive cycle above, never otherwise
    srand(5);
    reset();
    long trips = 0, wrong = 0;
    int prev_above = 0;
    for (long i = 0; i < 2000000; i++) {
        int a = (rand() % 3000) - 1500;
        int b = (rand() % 200) - 100;
        int r0 = bias[0] + a, r1 = bias[1] - a / 2 + b, r2 = bias[2] - (a - a / 2);
        // reference: after the common-mode step, in counts
        int32_t u = (r0 - bias[0]) << 3, v = (r1 - bias[1]) << 3, w = (r2 - bias[2]) << 3;
        int32_t av = ((u + v + w) * 5461) >> 14;
        int32_t lu = (u - av) >> 3, lv = (v - av) >> 3, lw = (w - av) >> 3;
        int above = (abs(lu) > 1400) || (abs(lv) > 1400) || (abs(lw) > 1400);
        ui8_motor_enabled = 1; phase_trip_hold = 0;
        uint8_t before = cuts;
        isr1(r0, r1, r2);
        int cut = (uint8_t) (cuts - before);
        if (cut != (above && prev_above)) wrong++;
        if (cut) trips++;
        prev_above = above;
    }
    CHECK(wrong == 0 && trips > 100, "2 million random cycles: cut exactly when this cycle and the one before are above");
    printf("  random: %ld cuts in 2 000 000 cycles, %ld wrong\n", trips, wrong);

    // ---- M19b: the release class (phase_trip.h). Reference in doubles: needed = erps * 254 / (5.26 * 54.6)
    {
        // the six trips on record (ride 169, stand 107, stand 131): erps / duty
        static const int rec[6][2] = { { 350, 129 }, { 385, 110 }, { 404, 129 }, { 409, 131 }, { 399, 135 }, { 405, 124 } };
        int all = 1;
        for (int k = 0; k < 6; k++) {
            if (phase_trip_release((uint32_t) rec[k][0], (uint32_t) rec[k][0], (uint32_t) rec[k][1]) != PHASE_TRIP_EV_RELEASE_BIT) all = 0;
            printf("  recorded trip %d erps, duty %d: duty / needed at 54.6 V = %.2f -> %s\n", rec[k][0], rec[k][1],
                   rec[k][1] / (rec[k][0] * 254.0 / (5.26 * 54.6)), phase_trip_release((uint32_t) rec[k][0], (uint32_t) rec[k][0], (uint32_t) rec[k][1]) ? "release" : "NOT release");
        }
        CHECK(all, "the six recorded trips are of the release class");
        int bad = 0;
        for (uint32_t d = 0; d <= 255u; d++) if (phase_trip_release(200, 200, d) || phase_trip_release(249, 249, d)) bad++;
        CHECK(!bad, "below 250 erps no duty is of the release class (200, 249 erps)");
        // the boundary: every speed 250 ... 1023, the duty one under, at and one over the limit against the reference
        long wrong = 0, n = 0;
        for (uint32_t e = 250; e <= 1023u; e++) {
            double half = e * 254.0 / (5.26 * 54.6) / 2.0;          // half the needed duty
            for (int dd = -1; dd <= 1; dd++) {
                int d = (int) half + dd;
                if ((d < 0) || (d > 255)) continue;
                int want = (574392.0 * d) < (254000.0 * e);          // the integer form's own reference, exact in doubles
                int ref = (d < half - 1e-9);                         // and against the real-valued limit
                uint32_t got = phase_trip_release(e, e, (uint32_t) d) ? 1u : 0u;
                if ((int) got != want) wrong++;
                if ((int) got != ref) wrong++;
                n++;
            }
        }
        CHECK(wrong == 0, "boundary: %ld cases of duty = half the needed duty -1 / 0 / +1 at 250 ... 1023 erps, %ld wrong", n, wrong);
        printf("  boundary: %ld cases (duty one under / at / one over half the needed duty, 250 ... 1023 erps), %ld differ from the reference\n", n, wrong);
        // whole input space: no overflow (against 64-bit arithmetic), the class never depends on anything but min(hall, pll) and duty
        long over = 0;
        for (uint32_t e = 0; e <= 2000u; e += 7) for (uint32_t p = 0; p <= 2000u; p += 13) for (uint32_t d = 0; d <= 300u; d += 3) {
            uint64_t m = (p < e) ? p : e; if (m > 1023u) m = 1023u;
            uint64_t dd = (d > 255u) ? 255u : d;
            uint32_t ref = ((m >= 250u) && ((574392ull * dd) < (254000ull * m))) ? PHASE_TRIP_EV_RELEASE_BIT : 0u;
            if (phase_trip_release(e, p, d) != ref) over++;
        }
        CHECK(over == 0, "every input (hall and PLL speed 0 ... 2000, duty 0 ... 300) as the 64-bit reference: %ld differ", over);
        // F8: a hall glitch (the hall speed doubled) does not class a motoring trip as release - the PLL speed is lower
        CHECK(!phase_trip_release(400, 200, 120), "hall reads 400, PLL 200: not release (the smaller speed is taken)");
        CHECK(!phase_trip_release(200, 400, 120), "hall reads 200, PLL 400: not release");
        CHECK(phase_trip_release(400, 400, 120), "both 400, duty 120: release");
        // start-up: the PLL's filtered speed 0 (or negative), and no pack voltage in the class at all
        CHECK(!phase_trip_release(400, 0, 0), "PLL speed 0 (start-up): not release");

        // the service with the class: the bit lands in w[0] bit 26 of first / last, nothing else of the trip changes
        reset();
        erps = 385; duty = 110; battery = 54; pll_vel = 385 * 67;
        one_trip(1500);
        ev_t e = unpack(trip.last);
        CHECK((trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) && (trip.first[0] == trip.last[0]) && e.erps == 385 && e.duty == 110 && e.batt == 54
              && trip.count == 1 && trip.state == PHASE_TRIP_BLOCKED && !fault_phase_current_peak,
              "a trip at 385 erps, duty 110 (the ride's latch page): release bit set, counted and blocked as any trip");
        ms(PHASE_TRIP_BLOCK_MS + 2);
        erps = 385; pll_vel = 190 * 67;           // a hall glitch: the PLL says 190
        one_trip(1500);
        CHECK(!(trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) && (trip.first[0] & PHASE_TRIP_EV_RELEASE_BIT) && trip.count == 2,
              "second trip with the PLL at 190 erps: not release; the first keeps its bit");
        ms(PHASE_TRIP_BLOCK_MS + 2);
        erps = 405; duty = 124; pll_vel = 405 * 67;
        one_trip(1500);
        CHECK((trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) && trip.count == 3 && trip.state == PHASE_TRIP_LATCHED && fault_phase_current_peak,
              "the third trip within 60 s latches E07 whatever its class (E07 unchanged)");
        reset();
        erps = 405; duty = 124; pll_vel = -5000;  // the PLL's filtered velocity below 0 (a start backwards, a filter swing)
        one_trip(1500);
        CHECK(!(trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) && trip.count == 1, "PLL velocity -5000 through the service: not release");
    }

    if (fails) { printf("trip_test: %d FAILED\n", fails); return 1; }
    printf("trip_test: ALL OK\n");
    return 0;
}
