// SPDX-License-Identifier: GPL-3.0-only
/*
 * 473 (the review of 465, F4): outing 1's script (ebike-docs research/m48-tqrec-2026-12-09/bike-session-465.md,
 * section 7) run through the REAL tq_rec.c (compiled with -DDIAG_HOST, as tqrec_test), so that every "Record should
 * read" figure is DERIVED: the pre-roll (the window before the first edge), the pause after 2 s at a standstill and the
 * window taken in at the Save, RAW's last second of each half, EDGES' records, the cut to the room. cmd 6 is diag.c's
 * rule as 473 has it (review F1), the Saves run as the main loop runs them.
 *
 *   ./tqrec_outing [L_ms] [M_ms] [LEVEL_s] [APPROACH_s] [CLIMB_s] [ROLL_ms]
 *
 * L_ms: the time from the wheel stopping to diag_standstill (the wheel speed reads 0 after its timeout, main.h:
 * WHEEL_SPEED_TIMEOUT_MIN_MS 500 ... MAX 3000; the drive is off with the brake held) - the run's main unknown.
 * M_ms: standing from the standstill to the click of M ("when quiet, open Record": two Power presses and M).
 * LEVEL_s: step 15's level stretch; APPROACH_s: step 17's ride to the foot of the climb (75 rpm); CLIMB_s: the climb
 * (35 rpm); ROLL_ms: step 8's roll with the cranks still before the brake (2000). The model of the legs (MODEL, NOT HIS LEGS): 20 reference edges a crank turn (the recorder's turn), the
 * cadence ramps 0 -> the step's rpm over 1.5 s from rest, the cadence reading ("CAD") is above 0 until 1 s after the
 * last edge, the PAS stop timeout (EV_RESET) 1 s after the last edge [est both: they move EDGES by one 4 B mark and
 * RAW's half A by its start, never a page here]. The torque wave does not change any size (STROKES: 28 B a 100 ms
 * period; EDGES: 4 B an edge, 5 B every 20th; RAW: 2 B a ms per half).
 * Prints one row per M: what Record shows before M (P5.1 kind, P5.5 the segment in 0.1 s, P5.3 the pages free) and
 * after the Save (P5.2 blocks, P5.4 % full, P5.3 pages free), the block's length, pages, cut, and what it holds.
 */
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "diag_store.h"
#include "tq_rec.h"

#include "crc16_extract.inc"
#include "diag_crc_extract.inc"

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START] __attribute__((aligned(256)));
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE] __attribute__((aligned(256)));
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) { printf("OUTSIDE %08x\n", addr); exit(2); }
    uint8_t *p = &diag_host_flash[addr - DIAG_FLASH_START];
    if (src) memcpy(p, src, 256); else memset(p, 0xFF, 256);
    return true;
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }
uint32_t tqrec_status_vals(void) { return 0x0A0B0Cu; }
uint32_t tqrec_app_values(tqrec_hdr_t *h)
{
    h->off_raw = 241; h->off_clamp = 241; h->off_set = 230; h->range = 160; h->assist = 7; h->mode = 1;
    return 1;
}

// ---- the world
static uint32_t now, L = 1500u, last_edge = 0, wheel_stop = 0, moving = 0, ever_edge = 0;
static double acc, rpm_now;
static uint32_t edges_total;

static void ms_(double rpm, uint32_t wheel, uint32_t brake)
{
    uint32_t ev = 0;
    if (wheel) { moving = 1; } else if (moving) { moving = 0; wheel_stop = now; }
    acc += rpm * 20.0 / 60000.0;
    if (acc >= 1.0) { acc -= 1.0; ev |= TQREC_EV_EDGE; last_edge = now; ever_edge = 1; edges_total++; }
    if (ever_edge && (now - last_edge < 1000u)) ev |= TQREC_EV_CAD;
    if (ever_edge && (now - last_edge == 1000u)) ev |= TQREC_EV_RESET;
    if (brake) ev |= TQREC_EV_BRAKE;
    uint32_t still = !moving && (now - wheel_stop >= L) && !(ev & TQREC_EV_CAD);
    tqrec_tick((uint16_t) ((241u + (rpm > 0 ? 40u : 0u)) << 2), (uint8_t) ev);
    tqrec_main((uint8_t) still);
    now++;
}
// a stretch: from r0 to r1 rpm (linearly over ramp ms, then r1), the wheel turning or not, the brake
static void stretch(uint32_t dur, double r0, double r1, uint32_t ramp, uint32_t wheel, uint32_t brake)
{
    for (uint32_t i = 0; i < dur; i++) {
        rpm_now = (i < ramp) ? r0 + (r1 - r0) * i / (double) ramp : r1;
        ms_(rpm_now, wheel, brake);
    }
}
static void stand(uint32_t dur) { stretch(dur, 0, 0, 0, 0, 0); }
// a stop from riding: the cranks still, the brake held while the wheel slows (b ms), then standing
static void stop_(uint32_t roll, uint32_t b) { stretch(roll, 0, 0, 0, 1, 0); stretch(b, 0, 0, 0, 1, 1); }
// until the standstill (diag_standstill), then m ms more
static void until_still(uint32_t m)
{
    while (!tqrec.still) ms_(0, 0, 0);
    stand(m);
}

static int16_t v[10];
static void p5(void) { tqrec_page5(v); }
static const char *kname(uint32_t k) { return k == 1 ? "STROKES" : (k == 2 ? "RAW" : "EDGES"); }

// diag.c's cmd 6 (473): refused 6 / accepted 0
static uint32_t cmd6(uint8_t arg)
{
    if ((arg != tqrec.kind) && tqrec_unsaved() && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return 6;
    if (!tqrec.still) return 1;
    tqrec_arm(arg);
    return 0;
}

static uint32_t blocks_turns(const tqrec_hdr_t *h, uint32_t *edges)
{
    const uint8_t *d = (const uint8_t *) h + TQREC_HDR;
    uint32_t o = 0, e = 0;
    while (o < h->len) { uint8_t c = d[o]; if (c == 0) { o += 5; } else { if (c != 0xFF) e++; o += 4; } }
    *edges = e;
    return e;
}

static void M(const char *step, const char *what)
{
    p5();
    int seg = v[5], kind = v[1], free0 = v[3];
    uint32_t pg = tqrec_a.next;
    if (!tqrec_fits()) {                         // diag.c's diag_rec_save: the answer FULL, nothing is started
        printf("  %-4s %-8s before M: segment %5.1f s, %2d pages free | the area is FULL: Record answers \"full\", no "
               "block (%s)\n", step, kname((uint32_t) kind), seg / 10.0, free0, what);
        return;
    }
    tqrec_save_start(now, 0x1234u);
    uint8_t r;
    do { now++; r = tqrec_save_step(now, 1u); } while (r == TQREC_RUNNING);
    if (r != TQREC_DONE_OK) { printf("Save failed\n"); exit(2); }
    const tqrec_hdr_t *h = (const tqrec_hdr_t *) (const void *) DIAG_FLASH_PTR(TQREC_AREA_BASE + pg * 256u);
    p5();
    char held[96] = "";
    if (h->kind == TQREC_STROKES) snprintf(held, sizeof held, "%u periods = %.1f s", h->len / 28u, h->len / 280.0);
    else if (h->kind == TQREC_RAW) {
        uint32_t nb = 0; const uint8_t *d = (const uint8_t *) h + TQREC_HDR;
        for (uint32_t i = 1; i < h->len; i += 2) nb += d[i] >> 7;
        snprintf(held, sizeof held, "half A %.2f s, half B %.2f s", (h->len / 2u - nb) / 1000.0, nb / 1000.0);
    } else { uint32_t e; blocks_turns(h, &e); snprintf(held, sizeof held, "%u edges = %.1f turns, held %.1f s", e, e / 20.0, h->dur / 10.0); }
    printf("  %-4s %-8s before M: segment %5.1f s, %2d pages free | block %u: %5u B, %2u pages%s | after: %d blocks, %3d %% full, %2d free | %s (%s)\n",
           step, kname((uint32_t) kind), seg / 10.0, free0, h->seq, h->len, (h->len + 32u + 255u) / 256u,
           (h->flags & 2u) ? " CUT" : "", v[2], v[4], v[3], held, what);
}

/*
 * ./tqrec_outing smoke L_ms M_ms FROM: the session page's step 6 (the recorder's smoke at the stand). Block 1: step 5's
 * pedalling with the wheel reading 25 km/h throughout (sim 25: no standstill, 90 s here, the cadence 60 rpm with a
 * 4 s coast every 15 s), sim 0 (the wheel reads 0 at once: L counts from there), M 4 s after the standstill. Then
 * standing 10 s (6.3's set-up), the pedalled start from rest against the rear brake: the cadence 0 -> 40 rpm over
 * 1.5 s, 3 s in all, the wheel turning; foot off: the cranks still, the wheel braked to a stop in 0.5 s [est]; then
 * M_ms after the standstill (FROM 0) or after the foot-off (FROM 1: if the standstill has not come by then, the Save
 * would answer "Save failed", Ivan presses again: modelled as M at the standstill).
 */
static int smoke(int argc, char **argv)
{
    uint32_t mwait = 4000u, from = 0u;
    if (argc > 2) L = (uint32_t) atoi(argv[2]);
    if (argc > 3) mwait = (uint32_t) atoi(argv[3]);
    if (argc > 4) from = (uint32_t) atoi(argv[4]);
    printf("tqrec_outing smoke: L %u ms (wheel stop -> standstill), M %u ms after the %s\n", L, mwait,
           from ? "foot-off" : "standstill");
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    memset(&tqrec, 0, sizeof tqrec); memset(&tqrec_a, 0, sizeof tqrec_a);
    tqrec_boot();
    now = 100000; wheel_stop = 0;
    stand(15000);
    for (int i = 0; i < 6; i++) {                // step 5 under sim 25: pedalling, coasts, the wheel never stops
        stretch(11000, 0, 60, 1500, 1, 0);
        stretch(4000, 0, 0, 0, 1, 0);
    }
    stop_(0, 0);                                  // sim 0: the wheel reads 0 from here
    until_still(4000);
    M("6.2", "block 1: step 5's end");
    stand(10000);                                 // 6.3's set-up
    stretch(3000, 0, 40, 1500, 1, 0);             // the pedalled start, 3 s
    stretch(500, 0, 0, 0, 1, 1);                  // foot off, the wheel braked to a stop
    uint32_t off = now;
    if (from) {
        while (now - off < mwait) ms_(0, 0, 0);
        uint32_t extra = 0;
        while (!tqrec.still) { ms_(0, 0, 0); extra++; }
        if (extra) printf("       at M (%u ms after the foot-off) no standstill yet: \"Save failed\", pressed again %u ms later\n", mwait, extra);
    } else {
        until_still(mwait);
    }
    printf("       M at %.2f s after the foot-off\n", (now - off) / 1000.0);
    M("6.3", "block 2: the start from rest");
    return 0;
}

/*
 * ./tqrec_outing outing2 L_ms M_ms CLIMB_s REPLY RAMP_s CLIMB2_s TRANSIT (the hub, 2026-12-10: outing 2's page,
 * research/m48-tqrec-2026-12-09/outing-2.md). The area empty (erased after outing 1's read-out). Block 1: a power-on at
 * the foot of the climb, standing 15 s; the climb from rest, 35 rpm, CLIMB_s ridden (the cranks standing and restarting
 * do not change a STROKES block's size: 28 B a period); stop at the top. TRANSIT 1: the ride to the reply road is
 * modelled as a power-off / power-on at its start (the segment then starts empty); TRANSIT 0: ridden, 120 s at 75 rpm,
 * in the reply block's ring. Block 2, the reply (a-g), REPLY = A:D:COAST (s; default 4:4:3, 22 s ridden): a. from rest
 * to 60 rpm, A; b. coast COAST; c. re-push 3 s; d. on, D; e. coast COAST; f. re-push 3 s; g. brake to a stop (2 s). The kind change
 * STROKES -> RAW -> EDGES (two holds of UP, diag.c's rule as 473 / 485). Block 3, the ramp: from rest to 30 rpm over
 * 3 s, then 30 -> 70 rpm over RAMP_s, stop pedalling, roll 1 s, brake 2 s. CLIMB2_s > 0: a second climb block (STROKES)
 * after block 2 INSTEAD of the kind change, then the ramp after it.
 */
static void reboot_(void)
{
    memset(&tqrec, 0, sizeof tqrec); memset(&tqrec_a, 0, sizeof tqrec_a);
    tqrec_boot();
}
static int outing2(int argc, char **argv)
{
    uint32_t mwait = 4000u, climb = 20000u, ramp = 15000u, climb2 = 0u, transit = 1u;
    double ra = 4.0, rd = 4.0, rc = 3.0;        // the reply: a, d, the coasts b / e (the re-pushes c / f stay 3 s)
    if (argc > 2) L = (uint32_t) atoi(argv[2]);
    if (argc > 3) mwait = (uint32_t) atoi(argv[3]);
    if (argc > 4) climb = (uint32_t) (atof(argv[4]) * 1000.0);
    if (argc > 5) sscanf(argv[5], "%lf:%lf:%lf", &ra, &rd, &rc);
    if (argc > 6) ramp = (uint32_t) (atof(argv[6]) * 1000.0);
    if (argc > 7) climb2 = (uint32_t) (atof(argv[7]) * 1000.0);
    if (argc > 8) transit = (uint32_t) atoi(argv[8]);
    printf("tqrec_outing outing2: L %u ms, M %u ms after it, climb %.0f s, reply a %.0f d %.0f coasts %.0f s (%.0f s ridden), ramp %.0f s, climb 2 %.0f s, "
           "transit %s\n", L, mwait, climb / 1000.0, ra, rd, rc, ra + rd + 2 * rc + 6 + 2, ramp / 1000.0, climb2 / 1000.0,
           transit ? "a power-on at the reply road" : "ridden 120 s");
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    reboot_();
    now = 100000; wheel_stop = 0;
    stand(15000);                                // 20: the power-on at the foot, feet off, the boot zero
    stretch(climb, 0, 35, 1500, 1, 0);           // 21: the climb
    stop_(0, 1500);
    until_still(mwait);
    M("21", "the climb");
    stand(3000);
    if (transit) { stand(60000); reboot_(); stand(15000); }
    else { stretch(120000, 0, 75, 1500, 1, 0); stop_(0, 2000); stand(5000); }
    stretch((uint32_t) (ra * 1000), 0, 60, 1500, 1, 0);  // a
    stretch((uint32_t) (rc * 1000), 0, 0, 0, 1, 0);      // b
    stretch(3000, 0, 60, 1000, 1, 0);                    // c
    stretch((uint32_t) (rd * 1000), 60, 75, 2000, 1, 0); // d
    stretch((uint32_t) (rc * 1000), 0, 0, 0, 1, 0);      // e
    stretch(3000, 0, 75, 1000, 1, 0);                    // f
    stop_(0, 2000);                                      // g
    until_still(mwait);
    M("22", "the reply a-g");
    stand(1500);
    if (climb2) {
        stand(60000);                            // to the foot again (a power-on there, as block 1)
        reboot_(); stand(15000);
        stretch(climb2, 0, 35, 1500, 1, 0);
        stop_(0, 1500);
        until_still(mwait);
        M("24", "a second climb");
        stand(1500);
    }
    uint32_t a1 = cmd6(TQREC_RAW);
    stand(1000);
    uint32_t a2 = cmd6(TQREC_EDGES);
    printf("       hold UP: RAW answer %u, EDGES answer %u (0 = accepted)\n", a1, a2);
    p5();
    printf("       before the ramp: kind %s, %d pages free (EDGES room %.1f turns [calc: (free x 256 - 32) / 85])\n",
           kname((uint32_t) v[1]), v[3], (v[3] * 256 - 32) / 85.0);
    stand(3000);
    stretch(3000, 0, 30, 3000, 1, 0);            // 22R.5: from rest to 30 rpm
    stretch(ramp, 30, 70, ramp, 1, 0);           //        30 -> 70
    stop_(1000, 2000);                           // 22R.6
    until_still(mwait);
    M("22R", "the ramp");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "smoke")) return smoke(argc, argv);
    if (argc > 1 && !strcmp(argv[1], "outing2")) return outing2(argc, argv);
    uint32_t mwait = 4000u, level = 23000u, approach = 120000u, climb = 55000u, roll = 2000u;
    if (argc > 1) L = (uint32_t) atoi(argv[1]);
    if (argc > 2) mwait = (uint32_t) atoi(argv[2]);
    if (argc > 3) level = (uint32_t) (atof(argv[3]) * 1000.0);
    if (argc > 4) approach = (uint32_t) (atof(argv[4]) * 1000.0);
    if (argc > 5) climb = (uint32_t) (atof(argv[5]) * 1000.0);
    if (argc > 6) roll = (uint32_t) atoi(argv[6]);
    printf("tqrec_outing: L %u ms (wheel stop -> standstill), M %u ms after it, level %.0f s, approach %.0f s, climb %.0f s,"
           " roll %u ms\n", L, mwait, level / 1000.0, approach / 1000.0, climb / 1000.0, roll);
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    // step 3: the power-on at the spot (the area page erased at 6.5: an empty area), standing ~15 s
    memset(&tqrec, 0, sizeof tqrec); memset(&tqrec_a, 0, sizeof tqrec_a);
    tqrec_boot();
    now = 100000; wheel_stop = 0;               // standing since long before: diag_standstill from the boot on
    stand(15000);
    // steps 4 - 8: the events (Power level 1)
    stretch(3000, 0, 40, 1500, 1, 0);            // 4: from rest, 3 s push
    stretch(5250, 40, 40, 0, 1, 0);              // 5: 7 strokes at 40 rpm (3.5 turns)
    stretch(3000, 40, 40, 0, 1, 0);              // 6: spinning, no push
    stretch(3000, 40, 40, 0, 1, 0);              // 7: push 3 s
    stop_(roll, 2000);                           // 8: cranks still, roll 2 s, brake 2 s to a stop
    until_still(mwait);
    M("9", "the events");
    // 10: RAW (standing, on Record), back to Ride, the level set: ~5 s
    stand(500);
    printf("       cmd 6 RAW: answer %u\n", cmd6(TQREC_RAW));
    stand(5000);
    stretch(10000, 0, 85, 2000, 1, 0);           // 11: level road 85 rpm, 10 s
    stop_(0, 2000);                              // 12: stop
    stand(5000);                                 //     stand 5 s, foot on the pedal
    M("13", "RAW");
    stand(1500);
    printf("       cmd 6 EDGES (14, standing after the RAW Save): answer %u\n", cmd6(TQREC_EDGES));
    stand(2000);
    stretch(level, 0, 85, 1500, 1, 0);           // 15: level road 85 rpm
    stop_(0, 2000);                              // 16: stop
    until_still(mwait);
    M("16", "EDGES level");
    stand(3000);
    stretch(approach, 0, 75, 1500, 1, 0);        // 17: to the foot of the climb
    stretch(climb, 75, 35, 3000, 1, 0);          //     the climb, 35 rpm
    stop_(0, 1500);                              // 18: stop at the top
    until_still(mwait);
    M("18", "EDGES climb");
    return 0;
}
