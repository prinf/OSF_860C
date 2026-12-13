// SPDX-License-Identifier: GPL-3.0-only
// loop_stand_test - Stand A's run engine (loop_stand.c, the firmware's file) on the host, BOTH tables (5 levels, the main;
// 3 levels, the fallback 1 / 2 / 4). Pass lines (written before the first run):
//   1. the tables pass stand_table_check; each sequence ends by itself (DONE) at exactly its stated total_ms, every one
//      under 20 s; the planted sequences are the last; the 3-level table's levels are the 5-level's 1, 2, 4
//   2. a clean level-1 run: Id 0 for 2 s; then 0 until 60 ms into step 1, 1 A at 310 ms, 2 A from 560 ms; the trigger
//      once, at the L step's first ms; at_rest_step all through; Iq 0 all through
//   3. a clean level-2 run: Iq rises 100 mA a ms (5 A at 50 ms), the cap 60 then 120, demand 0 in the last step
//   4. EACH end cause planted mid-run (link, level 0 by bit 2 and by byte 4, bit 5, walk, startup, level change, release,
//      lever, guard, drive lost, the 4th edge, the speed stop, the backstop): the run ends IN THAT MS with that cause,
//      drive 0, Id and Iq 0; a CONTROL beside each (the same run without the plant ends DONE)
//   5. EACH refusal (no link, level 0, level over the table, byte 4 held under 1 s, bit 5, walk, startup, lever, guard,
//      not at rest): no drive, the refusal's cause; a held throttle from power-on starts nothing; after an end a run needs
//      a release and a new press
//   6. pedalling: the engine has no torque or cadence input (by its type); a ride with the throttle never pressed drives
//      nothing for 60 s whatever the speed
//   7. the speed stop: 19 ms over the cap + 20 erps: no stop; 20 ms: the stop; at exactly cap + 20: no stop
//   8. the at-rest edges: 3 edges go on, the 4th stops; in a spinning step 100 edges go on
//   CONTROLS (must FAIL): a table with a 10.1 A step, a table with a planted sequence before a clean one, a table whose
//   total_ms is off by 1 ms.
#include <stdio.h>
#include <string.h>
#include "loop_stand.h"

static int bad;
#define CHECK(c, ...) do { if (!(c)) { if (bad < 30) { printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } bad++; } } while (0)

static stand_in_t good(uint8_t level)
{
    stand_in_t in;
    memset(&in, 0, sizeof in);
    in.level = level; in.assist_on = 1; in.throttle_on = 1; in.frame_new = 1; in.at_rest = 1; in.motor_on = 1;
    return in;
}

// power-on, 1.1 s of frames at the level with the throttle released, then the press: returns after the start's ms
static void arm(stand_t *s, const stand_table_t *t, uint8_t level)
{
    stand_init(s, t);
    stand_in_t in = good(level);
    for (int i = 0; i < 1100; i++) stand_ms(s, &in);
    in.throttle = 1;
    stand_ms(s, &in);
}

// run a level with good inputs; plant(ms, &in) may change the inputs each ms; returns the ms of the end (run_ms)
typedef void (*plant_t)(uint32_t ms, stand_in_t *in);
static uint32_t run(stand_t *s, const stand_table_t *t, uint8_t level, plant_t plant, uint32_t *end_wall)
{
    arm(s, t, level);
    if (!s->running) return 0xFFFFFFFFu;
    for (uint32_t ms = 1; ms < 30000; ms++) {
        stand_in_t in = good(level); in.throttle = 1;
        if (plant) plant(ms, &in);
        stand_ms(s, &in);
        if (!s->running) { if (end_wall) *end_wall = ms; return s->end_ms; }
    }
    return 0xFFFFFFFFu;
}

static uint32_t P_AT = 5000;    // the plants act from this ms of the run
// the last frame at P_AT - 300: the 300th ms without one is P_AT
static void p_link(uint32_t ms, stand_in_t *in) { if (ms >= P_AT - 299) in->frame_new = 0; }
static void p_bit2(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->assist_on = 0; }
static void p_byte4_0(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->level = 0; }
static void p_bit5(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->throttle_on = 0; }
static void p_walk(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->walk = 1; }
static void p_startup(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->startup = 1; }
static void p_change(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->level = 2; }
static void p_release(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->throttle = 0; }
static void p_lever(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->lever = 1; }
static void p_guard(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->guard = 1; }
static void p_drive(uint32_t ms, stand_in_t *in) { if (ms >= P_AT) in->motor_on = 0; }
static void p_edge4(uint32_t ms, stand_in_t *in) { in->edges = (uint16_t) (ms >= P_AT ? 4 : (ms >= P_AT - 100 ? 3 : 0)); }
static void p_speed(uint32_t ms, stand_in_t *in) { if (ms >= P_AT - 19) in->e_q8 = 21 * 256; }   // level 1: cap 0

static stand_step_t long_step[] = { { 0, 0, 25000, 0, 0, 0, 0, S_AT_REST } };
static const stand_seq_t long_seq[] = { { long_step, 1, 0, 25000 } };
static const stand_table_t long_tab = { long_seq, 1 };

static void t_tables(void)
{
    CHECK(stand_table_check(&stand_table5) == 0, "table5 check %d", stand_table_check(&stand_table5));
    CHECK(stand_table_check(&stand_table3) == 0, "table3 check %d", stand_table_check(&stand_table3));
    CHECK(stand_table3.seq[0].step == stand_table5.seq[0].step && stand_table3.seq[1].step == stand_table5.seq[1].step
          && stand_table3.seq[2].step == stand_table5.seq[3].step, "the 3-level table is not 1 / 2 / 4");
    const stand_table_t *tabs[2] = { &stand_table5, &stand_table3 };
    for (int k = 0; k < 2; k++)
        for (uint8_t l = 1; l <= tabs[k]->levels; l++) {
            stand_t s; uint32_t wall = 0;
            uint32_t e = run(&s, tabs[k], l, 0, &wall);
            CHECK(e == tabs[k]->seq[l - 1].total_ms && s.end_cause == STAND_END_DONE && e < 20000,
                  "table%d level %u: ended at %u ms cause %u, stated %u", k ? 3 : 5, l, e, s.end_cause, tabs[k]->seq[l - 1].total_ms);
        }
    printf("  1 the tables: checked; every sequence ends DONE at its stated time (5: 13.76 / 8 / 8 / 3 / 3 s; 3: 13.76 / 8 / 3 s)\n");
}

static void t_rest(void)
{
    stand_t s; arm(&s, &stand_table5, 1);
    int trig = 0; uint32_t trig_ms = 0;
    for (uint32_t ms = 1; s.running && ms < 20000; ms++) {
        stand_in_t in = good(1); in.throttle = 1;
        stand_ms(&s, &in);
        if (!s.running) break;
        if (s.trig) { trig++; trig_ms = ms; }
        CHECK(s.iq_ma == 0 && s.at_rest_step, "ms %u: iq %d at_rest %u", ms, s.iq_ma, s.at_rest_step);
        if (ms < 2000) CHECK(s.id_ma == 0, "ms %u: id %d in run 0", ms, s.id_ma);
        if (ms == 2000 + 60) CHECK(s.id_ma == 0, "ms %u: id %d at the ramp's start", ms, s.id_ma);
        if (ms == 2000 + 310) CHECK(s.id_ma == 1000, "ms %u: id %d, want 1000", ms, s.id_ma);
        if (ms >= 2000 + 560 && ms < 4560) CHECK(s.id_ma == 2000, "ms %u: id %d, want 2000", ms, s.id_ma);
    }
    CHECK(trig == 1 && trig_ms == 13560, "the trigger %d times, at %u ms (want once at 13560)", trig, trig_ms);
    printf("  2 a clean level-1 run: the ramp, the holds, the trigger once at the L step\n");
}

static void t_spin(void)
{
    stand_t s; arm(&s, &stand_table5, 2);
    for (uint32_t ms = 1; ms < 9000; ms++) {
        stand_in_t in = good(2); in.throttle = 1; in.at_rest = 0;
        stand_ms(&s, &in);
        if (!s.running) break;
        if (ms <= 50) CHECK(s.iq_ma == ((ms + 1) * 100 < 5000 ? (int32_t) (ms + 1) * 100 : 5000), "ms %u: iq %d", ms, s.iq_ma);
        if (ms > 50 && ms < 6000) CHECK(s.iq_ma == 5000, "ms %u: iq %d", ms, s.iq_ma);
        if (ms < 3000) CHECK(s.cap_erps == 60, "ms %u cap %u", ms, s.cap_erps);
        if (ms >= 3000 && ms < 6000) CHECK(s.cap_erps == 120, "ms %u cap %u", ms, s.cap_erps);
        if (ms >= 6000) CHECK(s.iq_ma == 0, "ms %u: iq %d in the last step", ms, s.iq_ma);
    }
    CHECK(s.end_cause == STAND_END_DONE, "level 2 ended %u", s.end_cause);
    printf("  3 a clean level-2 run: the rise, the caps, demand 0 at the end\n");
}

static void t_ends(void)
{
    struct { plant_t p; uint8_t cause; const char *name; const stand_table_t *tab; uint32_t at; } c[] = {
        { p_link, STAND_END_LINK, "link", &stand_table5, P_AT },
        { p_bit2, STAND_END_LEVEL0, "bit 2", &stand_table5, P_AT },
        { p_byte4_0, STAND_END_LEVEL0, "byte 4 = 0", &stand_table5, P_AT },
        { p_bit5, STAND_END_BIT5, "bit 5", &stand_table5, P_AT },
        { p_walk, STAND_END_WALK, "walk", &stand_table5, P_AT },
        { p_startup, STAND_END_STARTUP, "startup", &stand_table5, P_AT },
        { p_change, STAND_END_LEVEL_CHANGE, "level change", &stand_table5, P_AT },
        { p_release, STAND_END_RELEASED, "release", &stand_table5, P_AT },
        { p_lever, STAND_END_LEVER, "lever", &stand_table5, P_AT },
        { p_guard, STAND_END_GUARD, "guard", &stand_table5, P_AT },
        { p_drive, STAND_END_DRIVE_LOST, "drive lost", &stand_table5, P_AT },
        { p_edge4, STAND_END_EDGE4, "the 4th edge", &stand_table5, P_AT },
        { p_speed, STAND_END_SPEED, "the speed stop", &stand_table5, P_AT },
        { 0, STAND_END_BACKSTOP, "the backstop", &long_tab, STAND_RUN_MAX_MS },
    };
    int n = 0;
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        stand_t s; uint32_t wall = 0;
        uint32_t e = run(&s, c[i].tab, 1, c[i].p, &wall);
        CHECK(s.end_cause == c[i].cause && e == c[i].at && !s.drive && s.id_ma == 0 && s.iq_ma == 0,
              "%s: cause %u at %u ms (want %u at %u), drive %u", c[i].name, s.end_cause, e, c[i].cause, c[i].at, s.drive);
        n++;
    }
    stand_t s; uint32_t e = run(&s, &stand_table5, 1, 0, 0);
    CHECK(s.end_cause == STAND_END_DONE && e == 13760, "CONTROL: the clean run ended %u at %u", s.end_cause, e);
    printf("  4 every end cause in its own ms (%d causes), the clean control DONE\n", n);
}

static void t_refusals(void)
{
    struct { int what; uint8_t cause; } c[] = {
        { 0, STAND_NO_LINK }, { 1, STAND_NO_LEVEL0 }, { 2, STAND_NO_LEVEL_RANGE }, { 3, STAND_NO_LEVEL_UNSTABLE },
        { 4, STAND_NO_BIT5 }, { 5, STAND_NO_WALK }, { 6, STAND_NO_STARTUP }, { 7, STAND_NO_LEVER }, { 8, STAND_NO_GUARD },
        { 9, STAND_NO_NOT_AT_REST }, { 10, STAND_NONE },
    };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        stand_t s; stand_init(&s, &stand_table5);
        uint8_t lvl = c[i].what == 2 ? 6 : 2;
        for (int ms = 0; ms < 1100; ms++) {
            stand_in_t in = good(lvl);
            if (c[i].what == 0 && ms > 700) in.frame_new = 0;
            if (c[i].what == 3 && ms == 600) in.level = 3;
            stand_ms(&s, &in);
        }
        stand_in_t in = good(lvl); in.throttle = 1;
        if (c[i].what == 0) in.frame_new = 0;
        if (c[i].what == 1) in.assist_on = 0;
        if (c[i].what == 3) in.level = 2;
        if (c[i].what == 4) in.throttle_on = 0;
        if (c[i].what == 5) in.walk = 1;
        if (c[i].what == 6) in.startup = 1;
        if (c[i].what == 7) in.lever = 1;
        if (c[i].what == 8) in.guard = 1;
        if (c[i].what == 9) in.at_rest = 0;
        stand_ms(&s, &in);
        if (c[i].cause) CHECK(!s.running && !s.drive && s.refusal == c[i].cause, "refusal %d: running %u cause %u (want %u)", c[i].what, s.running, s.refusal, c[i].cause);
        else CHECK(s.running && s.drive, "CONTROL: the clean press did not start");
        // held on: nothing more (the press is used)
        for (int ms = 0; ms < 500; ms++) { stand_in_t h = good(lvl); h.throttle = 1; stand_ms(&s, &h); }
        if (c[i].cause) CHECK(!s.running && s.refusals == 1, "refusal %d: a held throttle started or counted again (%u)", c[i].what, s.refusals);
    }
    // the throttle held from power-on: nothing
    stand_t s; stand_init(&s, &stand_table5);
    for (int ms = 0; ms < 3000; ms++) { stand_in_t in = good(1); in.throttle = 1; stand_ms(&s, &in); }
    CHECK(!s.running && s.runs == 0 && s.refusals == 0, "held from power-on: running %u runs %u", s.running, s.runs);
    // after an end: a release and a new press
    run(&s, &stand_table5, 4, 0, 0);
    stand_in_t in = good(4); in.throttle = 1;
    for (int ms = 0; ms < 100; ms++) stand_ms(&s, &in);
    CHECK(!s.running && s.runs == 1, "after DONE, held: running %u runs %u", s.running, s.runs);
    in.throttle = 0; stand_ms(&s, &in); in.throttle = 1; stand_ms(&s, &in);
    CHECK(s.running && s.runs == 2, "after DONE, release and press: running %u runs %u", s.running, s.runs);
    printf("  5 every refusal by its cause; a held throttle starts nothing; a new run needs a release and a press\n");
}

static void t_pedalling(void)
{
    stand_t s; stand_init(&s, &stand_table5);
    for (uint32_t ms = 0; ms < 60000; ms++) {
        stand_in_t in = good(2); in.at_rest = (uint8_t) (ms < 1000); in.e_q8 = (int32_t) (ms % 400) * 256; in.edges = (uint16_t) ms;
        stand_ms(&s, &in);
        CHECK(!s.drive && !s.running, "ms %u: the engine drives without the throttle", ms);
    }
    printf("  6 pedalling (no throttle, any speed, 60 s): nothing drives\n");
}

static uint32_t g_over;
static void p_over(uint32_t ms, stand_in_t *in) { in->at_rest = 0; if (ms >= 1000 && ms < 1000 + g_over) in->e_q8 = 80 * 256 + 1; }
static void p_at(uint32_t ms, stand_in_t *in) { in->at_rest = 0; if (ms >= 1000) in->e_q8 = 80 * 256; }
static uint16_t g_edges;
static void p_edges(uint32_t ms, stand_in_t *in) { in->at_rest = 0; if (ms >= 1000) in->edges = g_edges; }

static void t_speed_edges(void)
{
    stand_t s;
    g_over = 19; run(&s, &stand_table5, 2, p_over, 0);
    CHECK(s.end_cause == STAND_END_DONE, "19 ms over: ended %u", s.end_cause);
    g_over = 20; uint32_t e = run(&s, &stand_table5, 2, p_over, 0);
    CHECK(s.end_cause == STAND_END_SPEED && e == 1019, "20 ms over: ended %u at %u", s.end_cause, e);
    run(&s, &stand_table5, 2, p_at, 0);
    CHECK(s.end_cause == STAND_END_DONE, "at cap + 20 exactly: ended %u", s.end_cause);
    g_edges = 100; run(&s, &stand_table5, 2, p_edges, 0);
    CHECK(s.end_cause == STAND_END_DONE, "100 edges spinning: ended %u", s.end_cause);
    g_edges = 3; run(&s, &stand_table5, 1, p_edges, 0);
    CHECK(s.end_cause == STAND_END_DONE, "3 edges at rest: ended %u", s.end_cause);
    printf("  7 / 8 the speed stop at 20 ms over (not 19, not at the line); the 4th edge at rest only\n");
}

static void t_controls(void)
{
    static stand_step_t a[] = { { 0, 10100, 1000, 0, 0, 0, 60, 0 } };
    static stand_seq_t qa[] = { { a, 1, 1, 1000 } };
    static stand_table_t ta = { qa, 1 };
    static stand_step_t pl[] = { { 0, 5000, 1000, 0, 100, 0, 60, 0 } };
    static stand_step_t cl[] = { { 0, 5000, 1000, 0, 0, 0, 60, 0 } };
    static stand_seq_t qb[] = { { pl, 1, 1, 1000 }, { cl, 1, 1, 1000 } };
    static stand_table_t tb = { qb, 2 };
    static stand_seq_t qc[] = { { cl, 1, 1, 1001 } };
    static stand_table_t tc = { qc, 1 };
    int c1 = stand_table_check(&ta), c2 = stand_table_check(&tb), c3 = stand_table_check(&tc);
    printf("  CONTROLS: a 10.1 A step: check %d; a planted sequence first: %d; total off by 1 ms: %d (each must be non-zero)\n", c1, c2, c3);
    CHECK(c1 && c2 && c3, "A CONTROL PASSED");
}

int main(void)
{
    printf("loop_stand_test: Stand A's run engine (loop_stand.c), tables 5 and 3\n");
    t_tables(); t_rest(); t_spin(); t_ends(); t_refusals(); t_pedalling(); t_speed_edges(); t_controls();
    printf("loop_stand_test: %s (%d failures)\n", bad ? "FAIL" : "ALL OK", bad);
    return bad != 0;
}
