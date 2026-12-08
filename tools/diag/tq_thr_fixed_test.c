// M41 (reg-rel-limit-ped, the hub's ruling of 2026-12-08): with TQ_LIM_THR_FIXED 1 the lever in mode 3 behaves as
// 373's law (mode 2, the plain ceiling at the set level): the same inputs - the lever commanding in every pass, any
// pedal demand, any speed, gate, fresh / stale, trips, settings - give mode 3 and mode 2 the same step (the ramp), the
// same flags (in force, ACT, BIND, DOWN, ...), the same level in force, the same record (bind, down, in_force, the
// feed-forward, q_max, trips) and the same start value; only mode 3's lever counters (thr_on, thr_dem) differ. Then the
// pedals alone in mode 3 stay mode 3's: min(demand, level, 500 + 7 x erps), out of force at demand 0.
// Built twice (Makefile tq_thr_fixed_test): with TQ_LIM_THR_FIXED 1 it must pass; with 0 (M28's torque throttle) it
// must FAIL the equivalence - the test can tell the two apart.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
static uint32_t host_isqrt(uint32_t v) { uint32_t r = 0; while ((uint64_t) (r + 1u) * (r + 1u) <= v) r++; return r; }
#define TQ_LIM_ISQRT(v) host_isqrt(v)   // (the amplitude below 50 erps; as tq_test)
#include "tq_lim.h"

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { if (failures++ < 20) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static uint32_t rs = 4109u;
static uint32_t rnd(void) { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

static void law(tq_lim_t *s, uint8_t mode, uint16_t level, uint8_t gain, uint8_t path, uint8_t start2)
{
    memset(s, 0, sizeof(*s));
    s->mode = mode; s->level = level; s->gain = gain; s->path = path; s->ff_k = 220; s->ff_max = 16;
    s->step = TQ_LIM_NO_LIMIT; s->since_bind = 255; s->thr_half = 128; s->thr_rise = 4; s->start2 = start2;
}

int main(void)
{
    long passes = 0, bound = 0, down = 0, ff = 0, cut = 0;
    for (int run = 0; run < 400; run++) {
        static const uint16_t levels[] = { 300, 500, 650, 900, 900, 900 };
        uint16_t level = levels[rnd() % 6];
        uint8_t gain = (uint8_t) (5 + rnd() % 17), path = (uint8_t) (1 + rnd() % 2), start2 = (uint8_t) (rnd() % 31);
        tq_lim_t s2, s3;
        law(&s2, TQ_LIM_MODE_ACT, level, gain, path, start2);
        law(&s3, TQ_LIM_MODE_ACT_SCALED, level, gain, path, start2);
        int32_t iq = (int32_t) (rnd() % 8000);
        uint32_t ef = rnd() % 260, prev = ef;
        uint8_t trips = 0;
        for (int k = 0; k < 2000; k++) {
            tq_lim_in_t in;
            memset(&in, 0, sizeof(in));
            iq += (int32_t) (rnd() % 801) - 400; if (iq < -2000) iq = -2000; if (iq > 9600) iq = 9600;
            int32_t ed = (int32_t) (rnd() % 7) - 3; ef = ((int32_t) ef + ed < 0) ? 0u : ef + ed; if (ef > 300) ef = 300;
            in.id = (int16_t) ((int32_t) (rnd() % 1601) - 800); in.iq = (int16_t) iq;
            in.erps_f = (uint16_t) ef; in.erps = (uint16_t) ((rnd() % 8) ? ef : rnd() % 300);
            static const uint16_t ups[] = { 25, 40, 100, 202, 202 };
            in.up_step = ups[rnd() % 5];
            in.fresh = (rnd() % 10) != 0; in.enabled = (rnd() % 50) != 0; in.brake = (rnd() % 60) == 0;
            in.duty_top = (rnd() % 30) != 0; in.mode_ok = (rnd() % 80) != 0;
            in.rel_flags = (rnd() % 40) ? 0 : (uint8_t) (1 + rnd() % 2);
            if ((rnd() % 300) == 0) trips++;
            in.trips = trips; in.spd_prev = (uint8_t) (prev > 255 ? 255 : prev); prev = ef;
            in.thr_cmd = 1; in.thr_raw = (uint16_t) (rnd() % 1024); in.thr_lo = 46; in.thr_hi = 184;
            in.ped_dem = (uint16_t) ((rnd() % 3) ? rnd() % 901 : 0);
            tq_lim_in_t in2 = in;
            int32_t a = tq_lim_step(&s2, &in2), b = tq_lim_step(&s3, &in);
            passes++;
            CHECK(a == b, "run %d pass %d: step mode 2 %d, mode 3 %d (level %u, ped %u, erps %u)", run, k, a, b, level, in.ped_dem, ef);
            CHECK(s2.flags == s3.flags, "run %d pass %d: flags %02x / %02x", run, k, s2.flags, s3.flags);
            CHECK(tq_lim_act_step(&s2) == tq_lim_act_step(&s3) && tq_lim_holding(&s2) == tq_lim_holding(&s3)
                  && s2.ff_due == s3.ff_due, "run %d pass %d: the duty's inputs differ (act step, holding, feed-forward)", run, k);
            CHECK(tq_lim_start(&s2, 1u, 18u, in.mode_ok, in.ped_dem != 0u) == tq_lim_start(&s3, 1u, 18u, in.mode_ok, in.ped_dem != 0u),
                  "run %d pass %d: start value %u / %u", run, k, tq_lim_start(&s2, 1u, 18u, in.mode_ok, 1u), tq_lim_start(&s3, 1u, 18u, in.mode_ok, 1u));
            // the record, all but mode 3's lever counters (bytes 28 ... 31: thr_on, thr_dem)
            CHECK(memcmp((const uint8_t *) &s2 + 4, (const uint8_t *) &s3 + 4, 24) == 0
                  && memcmp((const uint8_t *) &s2 + 32, (const uint8_t *) &s3 + 32, sizeof(tq_lim_t) - 32) == 0,
                  "run %d pass %d: the record differs (level_used %u / %u, bind %u / %u, down %u / %u)", run, k,
                  s2.level_used, s3.level_used, s2.bind, s3.bind, s2.down, s3.down);
            if (s3.flags & TQ_LIM_F_BIND) bound++;
            if (s3.flags & TQ_LIM_F_DOWN) down++;
            if (s3.ff_due) ff++;
            if ((s3.flags & TQ_LIM_F_IN_FORCE) && (in.erps_f < in.erps ? in.erps_f : in.erps) < 58u && level == 900u) cut++;
            if (failures > 20) break;
        }
    }
    // the pedals alone in mode 3: mode 3's leg, unchanged by the switch
    {
        tq_lim_t s; tq_lim_in_t in;
        static const struct { uint16_t ped, erps, level; uint16_t want; } c[] = {
            { 400, 10, 900, 400 }, { 800, 10, 900, 570 }, { 900, 57, 900, 899 }, { 900, 100, 900, 900 },
            { 900, 100, 650, 650 }, { 200, 100, 650, 200 }, { 1, 0, 300, 1 },
        };
        for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
            law(&s, TQ_LIM_MODE_ACT_SCALED, c[i].level, 21, 2, 30);
            memset(&in, 0, sizeof(in));
            in.iq = 800; in.erps = in.erps_f = c[i].erps; in.up_step = 25; in.fresh = 1; in.enabled = 1; in.duty_top = 1;
            in.mode_ok = 1; in.thr_lo = 46; in.thr_hi = 184; in.ped_dem = c[i].ped;
            tq_lim_step(&s, &in);
            CHECK((s.flags & TQ_LIM_F_ACT) && s.level_used == c[i].want && s.thr_on == 0u,
                  "pedals %u at %u erps, level %u: level in force %u (want %u)", c[i].ped, c[i].erps, c[i].level, s.level_used, c[i].want);
            CHECK(tq_lim_start(&s, 0u, 18u, 1u, 1u) == 18u, "pedals alone: start %u (want start3 18)", tq_lim_start(&s, 0u, 18u, 1u, 1u));
        }
        law(&s, TQ_LIM_MODE_ACT_SCALED, 900, 21, 2, 30);
        memset(&in, 0, sizeof(in));
        in.iq = 800; in.erps = in.erps_f = 100; in.up_step = 25; in.fresh = 1; in.enabled = 1; in.duty_top = 1; in.mode_ok = 1;
        tq_lim_step(&s, &in);
        CHECK(!(s.flags & TQ_LIM_F_IN_FORCE) && s.step == TQ_LIM_NO_LIMIT, "no lever, no pedal demand: in force");
        CHECK(tq_lim_start(&s, 0u, 18u, 1u, 0u) == TQ_LIM_START_TODAY, "no command: start %u (want 30)", tq_lim_start(&s, 0u, 18u, 1u, 0u));
    }
    printf("tq_thr_fixed_test (TQ_LIM_THR_FIXED %d): %ld passes mode 3 + lever vs mode 2: %ld binding, %ld ramping down, "
           "%ld with feed-forward, %ld in force under 58 erps at 900; %d failures\n", TQ_LIM_THR_FIXED, passes, bound, down, ff, cut, failures);
    return failures ? 1 : 0;
}
