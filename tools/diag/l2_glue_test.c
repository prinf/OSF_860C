// SPDX-License-Identifier: GPL-3.0-only
// l2_glue_test (the image review of M42, m2 / K06, and the hub's order of 2026-12-09): the L2 record's GLUE, EXECUTED.
// Before this test the glue lines of diag.c / motor.c / systick.c stood on reading and on l2_wiring's text pins: the
// reviewer's ten mutations of them all survived the suite. Here nothing of the glue is re-typed:
//   - diag.c is compiled WHOLE, as the image has it (its variant header written by l2_glue.py from the Makefile's table
//     for the build id; -D__arm__ so that motor.h / diag.h take the image's branch), with diag_store.c, diag_ride.c,
//     diag_peak.c, diag_analysis.c, foc_page.c and foc_shadow.c linked as they are; included, not linked, so that its
//     statics (diag_sv, diag_state, diag_auto) can be read;
//   - the record's lines of motor.c (ISR0's l2_isr0_record call, ISR1's l2_isr1_latch call), of systick.c (tq_lim_pass's
//     inputs and its L2 / L2H block) and diag_standstill (ebike_app.c) are EXTRACTED verbatim by l2_glue.py
//     (glue_isr0.inc, glue_isr1.inc, glue_pass_in.inc, glue_pass_l2.inc, glue_still.inc);
//   - the flash is mapped at its real addresses (0x1000B000 ... 0x10011000), so the raw pointers diag.c reads (slot 1's
//     form and score in diag_boot) read what the ROM page routine's stub wrote; erased = 0xFF as in store_test;
//   - a reset is a new process forked from the untouched parent (every static as after the start-up code) that is handed
//     the L2 section's RAM of the run before (a watchdog / lockup reset: NOLOAD keeps it) or random bytes (a power-on).
// The cycle source is l2_test's: every ISR value carries the cycle number, so every frozen record traces to its cycle.
// The test writes the flash dumps and what each slot must hold (glue_expect.txt); l2_glue.py reads each dump back with
// decode.py and compares. Scenarios: see main().
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include "diag.c"
#include "tq_lim.h"
#include "foc_rel.h"
#include "foc_act.h"

#ifndef GLUE_ID
#error "GLUE_ID: the build id this run is compiled as (l2_glue.py)"
#endif
typedef char glue_id_check[(DIAG_BUILD_ID == GLUE_ID) ? 1 : -1];   // the variant header gives the image's id

// ---- what other files own in the image
host_scu_reset_t host_scu_reset;
motor_isr_t motor_isr;
batt_zero_t batt_zero;
static const int16_t glue_svm[256];
const int16_t * const diag_svm_table = glue_svm;
foc_act_t foc_act;
foc_rel_t foc_rel;
int32_t fw_lead_offset_q8_8;
uint8_t hall_calib_state;
uint16_t hall_pattern_error_counter;
uint8_t hall_reference_angle;
uint16_t irq0_max;
lead_trim_obs_t lead_trim_obs;
phase_trip_t phase_trip;
uint32_t pll_get_velocity(void) { return 0; }
tq_lim_t tq_lim;
void tq_lim_boot(void) {}
trip_page_t trip_page_ram;
volatile uint16_t ui16_adc_voltage;
uint16_t ui16_battery_voltage_filtered_x1000;
volatile uint16_t ui16_g_duty_cycle;
uint16_t ui16_motor_speed_erps;
uint16_t ui16_sector_angle_q8_8[6];
volatile uint32_t ui32_ms_counter;
volatile uint32_t ui32_pwm_ticks;
uint8_t ui8_adc_battery_current_max;
volatile uint8_t ui8_controller_adc_battery_current_target;
uint8_t ui8_m_system_state;
volatile uint8_t ui8_motor_enabled;
volatile uint8_t ui8_brake_state;
tq_grade_t z_tq_grade;
tq_ped_t z_zz_ped;
static uint16_t ui16_wheel_speed_x10;   // ebike_app.c (static there)
#include "glue_still.inc"               // diag_standstill (ebike_app.c)
#include "crc16_extract.inc"            // crc16 (common.c)
#include "sin_table_extract.inc"        // sin_table (motor.c)

// ---- the device: SRAM for the stack watermark, NVIC, watchdog
void NVIC_SetPriority(int irq, uint32_t prio) { (void) irq; (void) prio; }
uint32_t __get_MSP(void) { return 0x20003F00u; }
uint32_t XMC_WDT_GetCounter(void) { return 0; }
void XMC_WDT_Service(void) {}

// ---- checks
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; if (fails <= 20) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

// ---- the flash: the ROM page routine's stub (a page takes 10 ms with the interrupts masked, store_test's model)
static long ops, fail_at = -1;
void XMC_FLASH_ClearStatus(void) {}
uint32_t XMC_FLASH_GetStatus(void) { return 0; }
static int32_t page_op(uint32_t addr, const uint32_t *src)
{
    CHECK((addr >= DIAG_LOW_BASE) && (addr <= DIAG_FLASH_END - DIAG_PAGE_BYTES) && !(addr & (DIAG_PAGE_BYTES - 1u)),
          "a page operation outside the region: %08X", (unsigned) addr);
    long n = ops++;
    ui32_ms_counter += 10u;
    if (n == fail_at) return 1;
    uint8_t *p = (uint8_t *) (uintptr_t) addr;
    if (src) memcpy(p, src, DIAG_PAGE_BYTES);
    else memset(p, 0xFF, DIAG_PAGE_BYTES);
    return NVM_PASS;
}
int32_t XMC_FLASH_ErasePage(uint32_t *addr) { return page_op((uint32_t) (uintptr_t) addr, 0); }
int32_t XMC_FLASH_ProgramVerifyPage(uint32_t *addr, const uint32_t *src) { return page_op((uint32_t) (uintptr_t) addr, src); }

// ---- the cycle source (l2_test.c's): the values of cycle c
static uint16_t cur1(uint32_t c) { return (uint16_t) (c & 0x0FFFu); }
static uint16_t cur2(uint32_t c) { return (uint16_t) ((c >> 12) & 0x0FFFu); }
static uint16_t cur3(uint32_t c) { return (uint16_t) ((c * 7u + 3u) & 0x0FFFu); }
static uint16_t ang(uint32_t c)  { return (uint16_t) (c * 2654435761u >> 16); }
static uint8_t hall_of(uint32_t c) { return (uint8_t) (1u + (c * 5u) % 7u); }
static uint8_t en_of(uint32_t c)   { return (uint8_t) ((c >> 1) & 1u); }
static uint8_t duty_of(uint32_t c) { return (uint8_t) (c * 157u + 11u); }

// ISR0 of cycle c: the record line of motor.c, with every argument's source a local of the name motor.c uses (the
// angle is motor_isr's member, as in the image)
static void isr0(uint32_t c)
{
    motor_isr.m_angle_for_id = ang(c);
    uint16_t temp_duty_cycle = duty_of(c);
    uint8_t ui8_curr_hall_pattern = hall_of(c);
    uint8_t ui8_motor_enabled = en_of(c);
    (void) temp_duty_cycle; (void) ui8_curr_hall_pattern; (void) ui8_motor_enabled;
#include "glue_isr0.inc"
}
static void isr1(uint32_t c)
{
    uint16_t I1 = cur1(c), I2 = cur2(c), I3 = cur3(c);
    (void) I1; (void) I2; (void) I3;
#include "glue_isr1.inc"
}
// the 5 ms pass: tq_lim_pass's inputs and its L2 / L2H block (systick.c)
static void tq_pass(void)
{
    uint32_t tq_lim_fresh = 1u;
    tq_lim_in_t in;
    memset(&in, 0, sizeof in);
#include "glue_pass_in.inc"
    (void) in;
#include "glue_pass_l2.inc"
}

// ---- time: 19,048 cycles a second; the pass every 5 ms; one main-loop pass a millisecond
static uint32_t g_c = 1000u;
static uint32_t g_cyc_frac;
static uint32_t g_trig = 0;             // the cycle of record -1 of the last freeze set
static unsigned g_triggers;
static uint32_t g_next_pass;
static int g_locked_seen, g_unlocked_in_save;
static void tick(void)
{
    g_cyc_frac += 19048u;
    while (g_cyc_frac >= 1000u) { isr0(g_c); isr1(g_c); g_c++; g_cyc_frac -= 1000u; }
    ui32_ms_counter++;
    if ((int32_t) (ui32_ms_counter - g_next_pass) >= 0) {
        g_next_pass = ui32_ms_counter + 5u;
#if DIAG_L2_REC
        uint8_t was = l2_ram.pending;
        uint16_t post = l2_ram.r_post;
#endif
        tq_pass();
#if DIAG_L2_REC
        if (!was && l2_ram.pending && !post) { g_trig = g_c - 2u; g_triggers++; }
#endif
    }
    diag_task();
    if (diag_state == ST_SAVING) {
        if (diag_drive_locked()) g_locked_seen = 1; else g_unlocked_in_save = 1;
    }
}
static void run_ms(unsigned n) { while (n--) tick(); }

// ---- the bike
static void ride_set(int16_t iq)
{
    ui8_motor_enabled = 1;
    ui16_motor_speed_erps = 120;
    ui16_wheel_speed_x10 = 150;
    ui8_controller_adc_battery_current_target = 20;
    ui16_g_duty_cycle = (uint16_t) (100u << 8);
    lead_trim_obs.iq_corr = iq;
    lead_trim_obs.id_corr = -40;
}
static void stop_set(void)
{
    ui8_motor_enabled = 0;
    ui16_motor_speed_erps = 0;
    ui16_wheel_speed_x10 = 0;
    ui8_controller_adc_battery_current_target = 0;
    ui16_g_duty_cycle = 0;
    lead_trim_obs.iq_corr = 0;
    lead_trim_obs.id_corr = 0;
}
// a ride of `passes` with an event of `score` at its end (a pass mean jump of score x 8); returns the trigger's cycle
// (0 without one). The ride goes on 60 ms after it (the freeze done), then the bike stops; `settle` ms of standstill
static uint32_t ride_event(unsigned passes, int score, unsigned settle)
{
    ride_set(800);
    run_ms(5u * passes);
    unsigned t0 = g_triggers;
    if (score) {
        ride_set((int16_t) (800 + 8 * score));
        run_ms(60);
    }
    stop_set();
    run_ms(settle);
    return (g_triggers != t0) ? g_trig : 0u;
}

// ---- the display's frame
static uint8_t g_seq = 0x20;
static uint8_t frame(uint8_t cmd, uint8_t arg)
{
    uint8_t rx[8] = { cmd, arg, g_seq, 0, 0, 0, 0, 0 };
    volatile uint8_t tx[32];
    diag_frame(rx, 7u, tx);
    return tx[1];
}
// a display Save: a query, then SAVE with the display's slot argument; returns the answer; runs it to its end
static uint8_t display_save(uint8_t arg, uint8_t *end_state)
{
    g_seq++; frame(CMD_QUERY, 0);
    g_seq++;
    uint8_t r = frame(CMD_SAVE, arg);
    uint8_t ans = (uint8_t) (r >> 4);
    if ((ans == ANS_ACCEPTED) && (diag_ride.passes_on < DIAG_SUM_MIN_ON_PASSES))
        CHECK(diag_sv.phase == 2u, "a display Save without drive time: it starts in phase %u (want 2, the capture)", diag_sv.phase);
    g_locked_seen = g_unlocked_in_save = 0;
    for (int i = 0; (i < 5000) && (diag_state == ST_SAVING); i++) tick();
    *end_state = diag_state;
    if (ans == ANS_ACCEPTED) {
        CHECK(g_locked_seen && !g_unlocked_in_save, "a display Save: the drive lock not held throughout (seen %d, gaps %d)",
              g_locked_seen, g_unlocked_in_save);
        CHECK(!diag_drive_locked(), "the drive lock still held after the Save");
    }
    return ans;
}

// ---- dumps and expectations for l2_glue.py
static FILE *g_exp;
static void dump(const char *name)
{
    char fn[96];
    snprintf(fn, sizeof fn, "%s_region.bin", name);
    FILE *f = fopen(fn, "wb");
    if (f) { fwrite((const void *) (uintptr_t) DIAG_FLASH_START, 1, DIAG_FLASH_END - DIAG_FLASH_START, f); fclose(f); }
    snprintf(fn, sizeof fn, "%s_low.bin", name);
    f = fopen(fn, "wb");
    if (f) { fwrite((const void *) (uintptr_t) DIAG_LOW_BASE, 1, DIAG_FLASH_START - DIAG_LOW_BASE, f); fclose(f); }
    fprintf(g_exp, "dump %s\n", name);
}
// slot s must hold the event of `score` frozen around cycle `trig` (record -1)
static void expect_slot(int s, int score, uint32_t trig)
{
    fprintf(g_exp, "slot %d score %d erps 120 duty 100 target 20 trig %u build %d\n", s, score, (unsigned) trig, GLUE_ID);
}
static void expect_noslot(int s) { fprintf(g_exp, "noslot %d\n", s); }

// ---- resets: each start is a child of the untouched parent
static uint8_t *g_keep;                 // shared: the L2 section's RAM across a reset
static uint32_t *g_share;               // shared: [0] cycle counter, [1] ms counter, [2] fails, [3] the run's own values
static void start(int kept)
{
#if DIAG_L2_REC
    if (kept) memcpy(&l2_ram, g_keep, sizeof l2_ram);
    else for (size_t i = 0; i < sizeof l2_ram; i++) ((uint8_t *) &l2_ram)[i] = (uint8_t) rand();
#endif
#if DIAG_L2H
    if (kept) memcpy(&l2h_ram, g_keep, sizeof l2h_ram);
    else for (size_t i = 0; i < sizeof l2h_ram; i++) ((uint8_t *) &l2h_ram)[i] = (uint8_t) rand();
#endif
    g_c = g_share[0] ? g_share[0] : 1000u;
    ui32_ms_counter = 0;
    g_next_pass = 5;
    host_scu_reset.RSTSTAT = kept ? 0x0420u : 0x0001u;
    motor_isr.m_bias_u = 2048; motor_isr.m_bias_v = 2050; motor_isr.m_bias_w = 2046;
    motor_isr.m_cordic_offset = 128;
    ui16_battery_voltage_filtered_x1000 = 50120;
    tq_lim.level_used = 900;
    diag_boot();
    ui8_m_system_state = 0;             // initialised
    stop_set();
}
static void finish(void)
{
#if DIAG_L2_REC
    memcpy(g_keep, &l2_ram, sizeof l2_ram);
#endif
#if DIAG_L2H
    memcpy(g_keep, &l2h_ram, sizeof l2h_ram);
#endif
    g_share[0] = g_c + 100000u;         // the next start's cycles never repeat this one's
    fflush(g_exp);
    exit(fails ? 1 : 0);
}
static int child(int kept, void (*body)(void))
{
    fflush(stdout);
    pid_t p = fork();
    if (p == 0) { start(kept); body(); finish(); }
    int st = 0;
    waitpid(p, &st, 0);
    return (WIFEXITED(st) && WEXITSTATUS(st) == 0) ? 0 : 1;
}

#if DIAG_L2_REC
// ---- scenario 1: an event, a display Save (the display asks slot 1: the record's slot is used), slot 0; a second Save
// writes the same event to slot 1 (slot 1 holds none); a third has nothing to write (refused); then a better event to
// slot 0 and, by the next Save, to slot 1; a smaller event freezes nothing (not better than the best)
static uint32_t s1_trig_a;
static void s1_a(void)
{
    uint8_t st;
    uint32_t ta = ride_event(150, 200, 200);
    CHECK(ta != 0u, "scenario 1: the event of score 200 did not freeze");
    CHECK(l2_ram.best <= 1u && l2_ram.best_score == 200, "scenario 1: best %u score %d", l2_ram.best, l2_ram.best_score);
    uint8_t a = display_save(1u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 1, Save 1: answer %u state %u", a, st);
    CHECK(diag_sv.slot_valid[0] && !diag_sv.slot_valid[1], "scenario 1, Save 1: slots valid %u %u", diag_sv.slot_valid[0], diag_sv.slot_valid[1]);
    CHECK(l2_ram.best_saved == 1u && !l2_ram.save_busy && !l2_ram.cap_prep, "scenario 1, Save 1: saved %u busy %u prep %u",
          l2_ram.best_saved, l2_ram.save_busy, l2_ram.cap_prep);
    expect_slot(0, 200, ta); expect_noslot(1); dump("s1_save1");
    a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 1, Save 2: answer %u state %u", a, st);
    CHECK(l2_ram.slot1_ok == 1u && l2_ram.slot1_score == 200, "scenario 1, Save 2: slot 1 ok %u score %d", l2_ram.slot1_ok, l2_ram.slot1_score);
    expect_slot(0, 200, ta); expect_slot(1, 200, ta); dump("s1_save2");
    a = display_save(1u, &st);
    CHECK(a == ANS_NO_CAPTURE, "scenario 1, Save 3 (nothing new, no drive time for a summary): answer %u, want 'no capture'", a);
    // a better event: slot 0, then slot 1
    uint32_t tb = ride_event(150, 300, 200);
    CHECK(tb != 0u, "scenario 1: the event of score 300 after the Saves did not freeze (save_busy left set?)");
    a = display_save(1u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 1, Save 4: answer %u state %u", a, st);
    expect_slot(0, 300, tb); expect_slot(1, 200, ta); dump("s1_save4");
    a = display_save(1u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 1, Save 5: answer %u state %u", a, st);
    expect_slot(0, 300, tb); expect_slot(1, 300, tb); dump("s1_save5");
    // a smaller event: not a new best, nothing frozen, nothing to save
    uint32_t tc = ride_event(150, 250, 200);
    CHECK(tc == 0u && l2_ram.best_score == 300, "scenario 1: a smaller event froze (best score %d)", l2_ram.best_score);
    g_share[3] = tb;
}
// ---- scenario 2 (the kept record): an event frozen, not saved; a watchdog reset; the record kept: the Save writes it
static void s2_a(void)
{
    uint32_t ta = ride_event(150, 220, 100);
    CHECK(ta != 0u, "scenario 2: no freeze");
    g_share[3] = ta;
    g_share[4] = l2_ram.poweron;
}
static void s2_b(void)
{
    uint8_t st;
    CHECK(l2_ram.marker == L2_MARKER && l2_ram.best <= 1u && l2_ram.best_score == 220 && l2_ram.poweron == g_share[4] + 1u,
          "scenario 2: the record not kept across the watchdog reset (best %u score %d poweron %u)", l2_ram.best,
          l2_ram.best_score, (unsigned) l2_ram.poweron);
    uint8_t a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 2: the Save after the reset: answer %u state %u", a, st);
    expect_slot(0, 220, g_share[3]); expect_noslot(1); dump("s2_kept");
}
// a power-on after it: the record cleared (random RAM), slot 1's score read from flash
static void s2_c(void)
{
    uint8_t st;
    CHECK(l2_ram.best == 0xFFu && l2_ram.kept_rej == 0u, "scenario 2: a power-on did not clear the record (best %u)", l2_ram.best);
    CHECK(l2_ram.slot1_ok == 0u, "scenario 2: slot 1 is empty, but slot1_ok %u", l2_ram.slot1_ok);
    uint8_t a = display_save(0u, &st);      // writes the same event to slot 1? no: the record is cleared - nothing
    CHECK(a == ANS_NO_CAPTURE, "scenario 2: a Save after the power-on with nothing recorded: answer %u", a);
}
// ---- scenario 3 (slot 1's score at a start): slot 1 valid with 300; after a power-on, an event of 250 goes to slot 0
// and never to slot 1; an event of 350 goes to both. Then slot 1 damaged in flash: invalid, its form and score bytes
// still there - a start must not take its score: an event of 250 reaches slot 1
static void s3_a(void)
{
    uint8_t st;
    uint32_t t = ride_event(150, 300, 200);
    display_save(0u, &st);
    display_save(0u, &st);
    CHECK(diag_sv.slot_valid[1] && l2_ram.slot1_score == 300, "scenario 3: slot 1 not written with 300");
    g_share[5] = t;
}
static void s3_b(void)
{
    uint8_t st;
    CHECK(l2_ram.slot1_ok == 1u && l2_ram.slot1_score == 300, "scenario 3: a start did not read slot 1's score (ok %u score %d)",
          l2_ram.slot1_ok, l2_ram.slot1_score);
    uint32_t t = ride_event(150, 250, 200);
    CHECK(t != 0u, "scenario 3: no freeze of 250");
    uint8_t a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED, "scenario 3: Save of 250: %u", a);
    a = display_save(0u, &st);
    CHECK(a == ANS_NO_CAPTURE, "scenario 3: a second Save of 250 (not better than slot 1's 300): answer %u", a);
    expect_slot(0, 250, t); expect_slot(1, 300, g_share[5]); dump("s3_keep1");
    uint32_t t2 = ride_event(150, 350, 200);
    display_save(0u, &st);
    display_save(0u, &st);
    expect_slot(0, 350, t2); expect_slot(1, 350, t2); dump("s3_both");
    // damage one data page of slot 1 (its header page with form and score stays)
    uint8_t *p = (uint8_t *) (uintptr_t) (DIAG_SLOT_BASE(1) + 5u * DIAG_PAGE_BYTES);
    p[17] ^= 0x5Au;
}
static void s3_c(void)
{
    uint8_t st;
    CHECK(!diag_sv.slot_valid[1], "scenario 3: the damaged slot 1 reads valid");
    CHECK(l2_ram.slot1_ok == 0u, "scenario 3: a start took the score of an INVALID slot 1 (ok %u score %d)", l2_ram.slot1_ok,
          l2_ram.slot1_score);
    uint32_t t = ride_event(150, 250, 200);
    display_save(0u, &st);
    uint8_t a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED, "scenario 3: slot 1 invalid: the second Save of 250 must write slot 1 (answer %u)", a);
    expect_slot(0, 250, t); expect_slot(1, 250, t); dump("s3_invalid1");
}
// ---- scenario 4 (the automatic save): drive time worth a summary, an event, 5 s at standstill: the automatic save
// writes the summary, then the record's slot 0 (phases 1, 2). The next one (10 s more drive time) writes slot 1. A third,
// with a new event to write, is cut short by the rider (the bike moves after its first page): it gives up, the record
// is not marked saved and is free again (a later event freezes)
static void s4_auto(const char *what)
{
    long o0 = ops;
    unsigned seq = 0, last = diag_sv.phase;
    for (int i = 0; (i < 20000) && !(seq && !diag_sv.phase); i++) {
        tick();
        if (diag_sv.phase != last) { last = diag_sv.phase; seq = seq * 10u + last; }
    }
    CHECK(seq == 120u, "scenario 4, %s: the phases ran %u (want 1, 2, then done: 120)", what, seq);
    CHECK(ops - o0 > 16, "scenario 4, %s: the automatic save wrote %ld pages", what, ops - o0);
}
static void s4_a(void)
{
    diag_ride.passes_on = 5000u;
    uint32_t t = ride_event(150, 210, 100);
    CHECK(t != 0u, "scenario 4: no freeze");
    s4_auto("the first");
    CHECK(diag_sv.slot_valid[0] && l2_ram.best_saved == 1u && !l2_ram.save_busy, "scenario 4: the automatic save did not write the "
          "record's slot (slot 0 valid %u, saved %u, busy %u)", diag_sv.slot_valid[0], l2_ram.best_saved, l2_ram.save_busy);
    expect_slot(0, 210, t); expect_noslot(1); dump("s4_auto1");
    diag_ride.passes_on += 3000u;
    s4_auto("the second");
    CHECK(l2_ram.slot1_ok == 1u && l2_ram.slot1_score == 210, "scenario 4: the second automatic save: slot 1 ok %u score %d",
          l2_ram.slot1_ok, l2_ram.slot1_score);
    expect_slot(0, 210, t); expect_slot(1, 210, t); dump("s4_auto2");
    // the third, cut short
    uint32_t t3 = ride_event(150, 400, 100);
    CHECK(t3 != 0u, "scenario 4: no freeze of 400");
    diag_ride.passes_on += 3000u;
    for (int i = 0; (i < 6000) && !diag_sv.phase; i++) tick();
    CHECK(diag_sv.phase != 0u && l2_ram.save_busy, "scenario 4: the third automatic save did not start with the record's slot "
          "(phase %u busy %u)", diag_sv.phase, l2_ram.save_busy);
    long o1 = ops;
    while (diag_sv.phase && ops == o1) tick();
    ride_set(800);                      // the rider starts: the save gives up before its next page
    for (int i = 0; (i < 3000) && diag_sv.phase; i++) tick();
    CHECK(diag_sv.phase == 0u && !l2_ram.save_busy && !l2_ram.cap_prep && l2_ram.best_saved == 0u,
          "scenario 4: the cut save left phase %u busy %u prep %u saved %u", diag_sv.phase, l2_ram.save_busy, l2_ram.cap_prep,
          l2_ram.best_saved);
    stop_set();
    run_ms(100);
    uint32_t t4 = ride_event(150, 500, 100);
    CHECK(t4 != 0u, "scenario 4: no freeze after the cut automatic save (save_busy left set?)");
}
// ---- scenario 5 (the wait for a freeze): an event saved nowhere yet; a better one triggers and the bike stands at
// once: a Save started while ISR0 still completes the freeze must write the NEW event (it waits for the freeze)
static void s5_a(void)
{
    uint8_t st;
    uint32_t ta = ride_event(150, 200, 100);
    CHECK(ta != 0u, "scenario 5: no first freeze");
    ride_set(800);
    run_ms(5u * 150u);
    unsigned t0 = g_triggers;
    ride_set((int16_t) (800 + 8 * 320));
    while (g_triggers == t0 && ui32_ms_counter < 4000000u) tick();
    uint32_t tb = g_trig;
    stop_set();                         // the bike stands in the next millisecond (the host's freedom)
    CHECK(l2_ram.pending && l2_ram.r_post > 100u, "scenario 5: the Save does not start inside the freeze (post %u)", l2_ram.r_post);
    uint8_t a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 5: answer %u state %u", a, st);
    expect_slot(0, 320, tb); expect_noslot(1); dump("s5_wait");
}
// ---- scenario 6 (a page fails in the slot write): Save failed, the record not marked saved; the next Save writes it
static void s6_a(void)
{
    uint8_t st;
    uint32_t t = ride_event(150, 230, 100);
    fail_at = ops + 7;
    uint8_t a = display_save(0u, &st);
    fail_at = -1;
    CHECK(a == ANS_ACCEPTED && st == ST_SAVE_FAILED, "scenario 6: a failed page: answer %u state %u", a, st);
    CHECK(l2_ram.best_saved == 0u && !l2_ram.save_busy, "scenario 6: after a failed slot write: saved %u busy %u",
          l2_ram.best_saved, l2_ram.save_busy);
    a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "scenario 6: the Save again: answer %u state %u", a, st);
    expect_slot(0, 230, t); expect_noslot(1); dump("s6_retry");
}
#endif

#if DIAG_L2H
// ---- the H image: the counters into the trip page of a display Save (forms 0x37 / 0x38); the pass's line sets
// "assist asked" from the battery target
static void h_a(void)
{
    uint8_t st;
    diag_ride.passes_on = 5000u;
    ride_set(800);
    run_ms(50);
    CHECK(l2h_ram.sh.assist == 1u, "H: the pass did not mark assist asked (target 20)");
    stop_set();
    run_ms(50);
    CHECK(l2h_ram.sh.assist == 0u, "H: the pass did not clear assist asked (target 0)");
    static const uint16_t v[3][2] = { { 100, 101 }, { 110, 111 }, { 120, 65535 } };
    for (int r = 0; r < 3; r++) for (int a = 0; a < 2; a++) l2h_ram.sh.cnt[r][a] = v[r][a];
    l2h_ram.sh.resync_diff = 5;
    uint8_t a = display_save(0u, &st);
    CHECK(a == ANS_ACCEPTED && st == ST_SAVED, "H: the Save: answer %u state %u", a, st);
    fprintf(g_exp, "trip form 0x%02X counts 100 101 110 111 120 65535 5\n", DIAG_TRIP_TQ_FORM);
    dump("h_trip");
}
#endif

int main(void)
{
    // the flash (the region and the four pages below it) and the SRAM at their addresses
    void *f = mmap((void *) 0x1000B000u, DIAG_FLASH_END - 0x1000B000u, PROT_READ | PROT_WRITE,
                   MAP_SHARED | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    void *r = mmap((void *) 0x20000000u, 0x4000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    if (f != (void *) 0x1000B000u || r != (void *) 0x20000000u) { printf("l2_glue_test: cannot map the flash / SRAM\n"); return 2; }
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    g_keep = mmap(0, 16384, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    g_share = mmap(0, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    g_exp = fopen("glue_expect.txt", "w");
    srand(4242);
    int bad = 0;
    printf("l2_glue_test: build %d (diag.c whole; the record lines of motor.c / systick.c extracted)\n", GLUE_ID);
#if DIAG_L2_REC
    bad += child(0, s1_a);
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    bad += child(0, s2_a); bad += child(1, s2_b); bad += child(0, s2_c);
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    bad += child(0, s3_a); bad += child(0, s3_b); bad += child(0, s3_c);
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    bad += child(0, s4_a);
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    bad += child(0, s5_a);
    memset(f, 0xFF, DIAG_FLASH_END - 0x1000B000u);
    bad += child(0, s6_a);
#endif
#if DIAG_L2H
    bad += child(0, h_a);
#endif
    fclose(g_exp);
    printf(bad ? "l2_glue_test: %d start(s) FAILED\n" : "l2_glue_test: the starts ALL OK%.0d\n", bad);
    return bad ? 1 : 0;
}
