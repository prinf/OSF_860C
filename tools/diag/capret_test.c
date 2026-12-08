// SPDX-License-Identifier: GPL-3.0-only
/*
 * M33 (stage 1 of the capture retirement, reg-rel from build 321): what is left of the captures, on the host.
 *
 * (1) THE TYPE-5 FRAME, 313 AGAINST 321. diag.c's own frame code (diag_busy, diag_execute, diag_page_p2, diag_page,
 *     diag_frame; extracted verbatim by the Makefile) compiled twice: with DIAG_CAPTURE_RETIRED 0 - the text that built
 *     313 / 317 - and 1 (capret_frame_tu.c). Random sequences of frames over random states (the Save's states 0 / 5 / 6
 *     / 7, a save running or not, the record's drive-on time either side of the Save's 400 passes, standstill, the
 *     firmware ready or not, the sequence numbers new / repeated / left over, every page, short requests): QUERY, SAVE
 *     and every unknown command give the same 24 reply bytes, the same state and answer and the same calls (the seal,
 *     the save's start with the same arguments) in both, frame by frame. The capture commands (REST, CAPTURE_NOW,
 *     ARM_START, CANCEL): in 321 the answer 4 and nothing else - no state change, no call, the page bytes as a QUERY's.
 *     In 321 the Save never asks for the capture (do_capture 0); pages 1, 3, 4 are 0. Byte 3 (gen commit): the latest
 *     record's save number n as ((n - 1) mod 255) + 1, 0 with none in this power-on - compared against that rule,
 *     not against 313 (whose byte 3 is its result generation); every other byte against 313's.
 * (2) THE HOOK IN ISR1 WITH ITS COUNT OF 1. diag_isr_store (diag_isr.h), the retired diag_isr_transient and
 *     diag_isr_rearm (diag.c), verbatim, against a one-record buffer with guard records after it: a stray write of
 *     every mode value 0 ... 255, with the drive on / starting / off, twice in a row with the main loop's re-arm
 *     between: never a record outside the buffer, at most one record per stray write, and with the drive running the
 *     hook is off within 3 cycles. A transient mode is switched off in the same call, nothing else touched.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "diag_store.h"
#include "capret_world.h"
const int16_t sin_table[256];       // diag_analysis.c links against it; not used here

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 25) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)
static uint32_t rng = 3321u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

#include "capret_seq.inc"           // diag_seq_check, diag_store.c's own text

// ---- (1) the frame ----
static void random_world(capret_world_t *w)
{
    static const uint8_t states[4] = { 0u, 5u, 6u, 7u };
    memset(w, 0, sizeof(*w));
    w->state = states[rnd() & 3u];
    w->answer = (uint8_t) (rnd() % 5u);
    w->phase = (rnd() % 3u == 0u) ? (uint8_t) (1u + rnd() % 4u) : 0u;
    w->slot_valid[0] = rnd() & 1u; w->slot_valid[1] = rnd() & 1u;
    w->stored_seq = (uint8_t) rnd(); w->base_taken = rnd() & 1u;
    w->passes_on = 395u + rnd() % 10u;                  // either side of DIAG_SUM_MIN_ON_PASSES (400)
    if (rnd() % 4u == 0u) w->passes_on = rnd();
    w->still = rnd() & 1u;
    w->calib = (uint8_t) ((rnd() & 1u) ? 5u : rnd() % 8u);
    w->sys = (rnd() % 5u == 0u) ? 1u : (uint8_t) ((rnd() % 3u == 0u) ? rnd() : 0u);
    for (int i = 0; i < 6; i++) w->sectors[i] = (uint16_t) rnd();
    w->hall_err = (uint16_t) rnd(); w->irq0 = (uint16_t) rnd(); w->irq1 = (uint16_t) rnd(); w->stack = (uint16_t) rnd();
    w->ms = rnd();
    // gen commit: no record yet, or one of the four places with a save number near the wraps or anywhere
    w->cur_place = (int8_t) ((int) (rnd() % 5u) - 1);
    uint32_t k = rnd() % 4u;
    w->cur_gen = (k == 0u) ? 1u + rnd() % 600u : (k == 1u) ? 255u * (1u + rnd() % 40u) + (rnd() % 3u) - 1u
               : (k == 2u) ? 0xFFFFFFFFu - rnd() % 600u : 1u + rnd() % 0xFFFFFFFEu;
}
// gen commit: the byte the reply must carry - written as the specification says it, with a division
static uint8_t gen_byte_spec(const capret_world_t *w)
{
    return (w->cur_place < 0) ? 0u : (uint8_t) ((w->cur_gen - 1u) % 255u + 1u);
}

static int same_world(const capret_world_t *a, const capret_world_t *b)
{
    return a->state == b->state && a->answer == b->answer && a->phase == b->phase       // (gen: its own check)
        && a->stored_seq == b->stored_seq && a->base_taken == b->base_taken && a->seal_calls == b->seal_calls
        && a->save_calls == b->save_calls && !memcmp(a->save_args, b->save_args, sizeof(a->save_args));
}

static long frames = 0, saves_started = 0, saves_refused = 0, capture_cmds = 0, capture_unknown = 0, p0_replies = 0, gen_nonzero = 0;

static void frame_runs(void)
{
    for (int run = 0; run < 20000; run++) {
        capret_world_t w, r, n;
        random_world(&w);
        ref_put(&w); new_put(&w);
        uint8_t seq = (uint8_t) rnd();
        for (int k = 0; k < 40; k++) {
            uint8_t rx[4], tx_r[24], tx_n[24];
            uint8_t c = (uint8_t) (rnd() % 8u);
            uint8_t cmd = (c < 3u) ? 0u : (c < 6u) ? 4u : (c == 6u) ? (uint8_t) (6u + rnd() % 250u) : (uint8_t) (1u + rnd() % 5u);
            uint8_t len = (rnd() % 10u == 0u) ? (uint8_t) (rnd() % 7u) : 7u;      // under 7: read as a QUERY of page 0
            int capture = (len >= 7u) && ((cmd == 1u) || (cmd == 2u) || (cmd == 3u) || (cmd == 5u));
            if (rnd() % 3u) seq++;                  // else the same number again (a repeat)
            rx[0] = cmd; rx[1] = (uint8_t) (rnd() % 3u); rx[2] = seq; rx[3] = (uint8_t) (rnd() % 7u);
            capret_world_t before;
            new_take(&before);
            uint8_t lr = ref_frame(rx, len, tx_r), ln = new_frame(rx, len, tx_n);
            ref_take(&r); new_take(&n);
            frames++;
            CHECK(ln == 24u, "the reply has %u payload bytes", ln);
            uint8_t gb = gen_byte_spec(&before);
            CHECK(n.gen == gb && tx_n[3] == gb, "321's byte 3 %u, the latest save number's byte %u (place %d, n %u)",
                  tx_n[3], gb, before.cur_place, (unsigned) before.cur_gen);
            gen_nonzero += (gb != 0u);
            if (n.save_calls != before.save_calls) {
                saves_started++;
                CHECK(n.save_args[1] == 0u, "321 started a save WITH the capture (do_capture %u)", n.save_args[1]);
            }
            if (!capture) {
                CHECK(lr == ln && !memcmp(tx_r, tx_n, 3u) && !memcmp(tx_r + 4, tx_n + 4, 20u) && same_world(&r, &n),
                      "run %d frame %d: cmd %u seq %u len %u page %u: 313 and 321 differ (tx[1] %02x / %02x, state %u / %u, saves %d / %d)",
                      run, k, cmd, seq, len, rx[3], tx_r[1], tx_n[1], r.state, n.state, r.save_calls, n.save_calls);
                if ((cmd == 4u) && ((tx_n[1] >> 4) != 0u) && (n.answer == tx_n[1] >> 4)) saves_refused++;
                // P0 as the display decodes it (value i = tx[4 + 2i] | tx[5 + 2i] << 8): values 0 ... 8 are 0 in every
                // reply of 321 - value[0] != 0 would show b2135f12's "capture in RAM" Slot row (mainscreen-850.c:2003),
                // value[1] 1 or 2 a capture-log row (its diag.c:198-202) - and value[9] holds only the live bits 3-5
                if (((len >= 7u) ? rx[3] : 0u) == 0u) {
                    int zero = 1;
                    for (int i = 4; i < 22; i++) zero &= (tx_n[i] == 0u);
                    uint16_t v9 = (uint16_t) (tx_n[22] | (tx_n[23] << 8));
                    CHECK(zero && (v9 & ~0x38u) == 0u, "321's P0: a value other than the live bits (v9 %04x)", v9);
                    p0_replies++;
                }
                if ((rx[3] == 1u || rx[3] == 3u || rx[3] == 4u) && len >= 7u) {
                    int zero = 1;
                    for (int i = 4; i < 24; i++) zero &= (tx_n[i] == 0u);
                    CHECK(zero, "321's page %u is not 0", rx[3]);
                }
            } else {
                capture_cmds++;
                // 321: answer 4 when the number is new and the firmware ready, else what the sequence rule says;
                // no state change, no call; the page bytes as 313's (313 itself runs the command: not compared)
                capret_world_t q = before;
                CHECK(n.state == before.state && n.seal_calls == before.seal_calls && n.save_calls == before.save_calls
                      && n.phase == before.phase, "321 changed its state or called something for capture command %u", cmd);
                // the sequence rule decides first (diag_store.c's own): executed -> 4; refused (not ready, left over) -> 2;
                // a repeat -> the answer as it was
                diag_seq_t sq = { before.stored_seq, before.base_taken };
                uint8_t how = diag_seq_check(&sq, 1u, seq, !(before.sys & 1u));
                uint8_t want = (how == DIAG_SEQ_EXECUTE) ? 4u : (how == DIAG_SEQ_REFUSE) ? 2u : before.answer;
                CHECK(n.answer == want && (tx_n[1] >> 4) == want, "321 answered %u to capture command %u (want %u)", n.answer, cmd, want);
                if (how == DIAG_SEQ_EXECUTE) capture_unknown++;
                // the page bytes: 313's QUERY in 321's world
                uint8_t qrx[4] = { 0u, 0u, rx[2], rx[3] }, qtx[24];
                q.stored_seq = n.stored_seq; q.base_taken = n.base_taken; q.answer = n.answer;
                ref_put(&q);
                ref_frame(qrx, len, qtx);
                CHECK(!memcmp(qtx + 4, tx_n + 4, 20u) && qtx[2] == tx_n[2] && qtx[0] == tx_n[0], "321's reply to capture command %u: pages differ from a QUERY", cmd);
                ref_put(&n);            // 313 goes on from 321's world
            }
            // the world moves between frames, the same for both: a save ends, the bike moves or stops, time
            new_take(&w);
            if (w.phase && (rnd() % 4u == 0u)) { w.phase = 0u; if (w.state == 5u) w.state = (rnd() & 1u) ? 6u : 7u; }
            if (rnd() % 5u == 0u) w.still ^= 1u;
            if (rnd() % 7u == 0u) w.passes_on += rnd() % 8u;
            if (rnd() % 9u == 0u) w.sys = (rnd() & 1u) ? 0u : 1u;
            if (rnd() % 11u == 0u) w.calib = (rnd() & 1u) ? 5u : 3u;
            w.ms += 100u;
            ref_put(&w); new_put(&w);
        }
    }
    // gen commit: the byte for every save number 1 ... 2^21 and both ends of the 32-bit range, against the
    // specification's ((n - 1) mod 255) + 1, and 0 with no record in this power-on
    {
        capret_world_t w, n;
        random_world(&w);
        long bad = 0;
        for (uint32_t i = 0; i < (1u << 21) + 2000u; i++) {
            w.cur_place = (int8_t) (i & 3u);
            w.cur_gen = (i < (1u << 21)) ? i + 1u : 0xFFFFFFFFu - (i - (1u << 21));
            new_put(&w); new_take(&n);
            bad += (n.gen != gen_byte_spec(&w)) || (n.gen == 0u);
        }
        w.cur_place = -1; new_put(&w); new_take(&n);
        CHECK(bad == 0 && n.gen == 0u, "the save number's byte: %ld wrong, %u with no record", bad, n.gen);
        w.cur_place = 0;
        w.cur_gen = 255u; new_put(&w); new_take(&n); uint8_t g255 = n.gen;
        w.cur_gen = 256u; new_put(&w); new_take(&n); uint8_t g256 = n.gen;
        w.cur_gen = 292u; new_put(&w); new_take(&n);
        CHECK(g255 == 255u && g256 == 1u && n.gen == 37u, "255 / 256 / 292 -> %u / %u / %u", g255, g256, n.gen);
    }
    // the Save as the display presses it: still, a record worth writing, nothing running, a new number
    {
        capret_world_t w;
        random_world(&w);
        w.state = 0u; w.phase = 0u; w.still = 1u; w.passes_on = 4000u; w.sys = 0u; w.base_taken = 1u; w.stored_seq = 10u;
        ref_put(&w); new_put(&w);
        uint8_t rx[4] = { 4u, 0u, 11u, 2u }, tr[24], tn[24];
        ref_frame(rx, 7u, tr); new_frame(rx, 7u, tn);
        capret_world_t r, n; ref_take(&r); new_take(&n);
        CHECK(!memcmp(tr, tn, 3u) && !memcmp(tr + 4, tn + 4, 20u) && tn[3] == gen_byte_spec(&w) && tn[1] == 0x05u && n.state == 5u && n.save_calls == 1 && n.save_args[0] == 1u
              && n.save_args[1] == 0u && n.save_args[3] == 1u && n.seal_calls == 1,
              "a pressed Save: tx[1] %02x, state %u, saves %d (%u %u %u %u)", tn[1], n.state, n.save_calls,
              n.save_args[0], n.save_args[1], n.save_args[2], n.save_args[3]);
    }
    printf("capret_test: the type-5 frame of 313 (DIAG_CAPTURE_RETIRED 0) and 321 (1), %ld frames: QUERY, SAVE and unknown"
           " commands byte for byte the same with the same state and calls (%ld saves started, every one without the capture;"
           " %ld SAVE replies with a refusal); %ld capture commands to 321 changed nothing (%ld of them newly answered 4); pages 1, 3, 4 at 0,"
           " byte 3 the latest save number's byte (%ld replies with a record); P0 in %ld replies: values 0 ... 8 at 0, value 9 only the live bits 3-5\n",
           frames, saves_started, saves_refused, capture_cmds, capture_unknown, gen_nonzero, p0_replies);
    CHECK(saves_started > 1000 && saves_refused > 1000 && capture_unknown > 1000, "the runs did not reach every path");
}

// ---- (2) the hook with its count of 1 ----
static volatile uint8_t  diag_isr_mode, diag_isr_decimation = 1, diag_isr_dec_cnt, diag_isr0_duty;
static volatile uint16_t diag_isr_idx, diag_isr_duty_start, diag_isr_duty_end;
static uint32_t diag_isr_delay_cycles, diag_isr_delay_cnt;
static uint8_t ui8_motor_enabled, ui8_curr_hall_pattern;
static bool motor_just_starting;
static uint16_t ui16_angle_for_id_prev_q8_8, ui16_g_duty_cycle, ui16_lead_total_q8_8;
#include "capret_hook_defs.inc"     // the mode numbers (diag.h) and reg-rel's DIAG_ISR_SAMPLES / _LEAD_SAMPLES (diag.h)
static struct {
    diag_rec_t buf[DIAG_ISR_SAMPLES];
    diag_rec_t after[64];           // guard: a record here is a record past the buffer
    uint16_t lead[DIAG_ISR_LEAD_SAMPLES];
    uint16_t lead_after[64];
} g;
#define diag_buf g.buf
#define diag_isr_lead g.lead
#include "capret_hook.inc"          // diag_isr_store (diag_isr.h); diag_isr_transient, diag_isr_rearm of reg-rel (diag.c)

static int guard_clean(void)
{
    static const uint8_t z[sizeof(g.after)] = { 0 };
    static const uint8_t zl[sizeof(g.lead_after)] = { 0 };
    return !memcmp(g.after, z, sizeof(z)) && !memcmp(g.lead_after, zl, sizeof(zl));
}
static int records(void)
{
    int n = 0;
    for (unsigned i = 0; i < DIAG_ISR_SAMPLES; i++) n += (g.buf[i].angle == 0xBEEFu);
    return n;
}

static void hook_runs(void)
{
    long cases = 0;
    for (unsigned mode = 0; mode < 256u; mode++) {
        for (unsigned drive = 0; drive < 3u; drive++) {        // 0 off, 1 running, 2 starting
            memset(&g, 0, sizeof(g));
            diag_isr_mode = 0; diag_isr_idx = 0; diag_isr_dec_cnt = 0; diag_isr_decimation = 1; diag_isr_delay_cycles = 0;
            ui8_motor_enabled = drive != 0u; motor_just_starting = drive == 2u;
            ui16_angle_for_id_prev_q8_8 = 0xBEEFu;
            for (int stray = 0; stray < 2; stray++) {
                memset(g.buf, 0, sizeof(g.buf));
                diag_isr_mode = (uint8_t) mode;                 // the stray write
                int off_at = -1;
                for (int cyc = 0; cyc < 20; cyc++) {
                    diag_isr_store(1, 2, 3);
                    if ((off_at < 0) && (diag_isr_mode == DIAG_ISR_OFF)) off_at = cyc;
                    if (cyc == 10) motor_just_starting = 0;     // a start ends
                }
                cases++;
                CHECK(guard_clean(), "mode %u drive %u stray %d: a record past the one-record buffer", mode, drive, stray);
                CHECK(records() <= 1, "mode %u drive %u stray %d: %d records", mode, drive, stray, records());
                if ((drive == 1u) || (mode == DIAG_ISR_RECORDING) || (mode >= DIAG_ISR_START_DELAY))
                    CHECK(off_at >= 0 && off_at <= 2, "mode %u drive %u stray %d: the hook still on (off at cycle %d)", mode, drive, stray, off_at);
                // the main loop's pass: off -> the index back to 0; on (waiting for a start) -> left alone
                diag_isr_rearm();
                if (diag_isr_mode == DIAG_ISR_OFF) CHECK(diag_isr_idx == 0u, "the re-arm left the index at %u", diag_isr_idx);
                diag_isr_mode = 0;
                diag_isr_rearm();
            }
        }
    }
    // the transient modes: one store, nothing else
    for (unsigned mode = DIAG_ISR_START_DELAY; mode < 256u; mode++) {
        diag_isr_mode = (uint8_t) mode; diag_isr_idx = 7; diag_isr_dec_cnt = 3; diag_isr_delay_cnt = 9;
        diag_isr_transient((uint8_t) mode, 1, 2, 3);
        CHECK(diag_isr_mode == DIAG_ISR_OFF && diag_isr_idx == 7u && diag_isr_dec_cnt == 3u && diag_isr_delay_cnt == 9u,
              "diag_isr_transient(%u) did more or less than switch the hook off", mode);
    }
    printf("capret_test: ISR1's hook with its count of %u (reg-rel) and the main loop's re-arm: %ld stray writes of the mode"
           " byte (every value, drive off / running / starting, two in a row): never a record past the buffer, at most one"
           " each, off within 3 cycles with the drive running; a transient mode is switched off in the same call\n",
           (unsigned) DIAG_ISR_SAMPLES, cases);
}

int main(void)
{
    frame_runs();
    hook_runs();
    printf("capret_test: %s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
