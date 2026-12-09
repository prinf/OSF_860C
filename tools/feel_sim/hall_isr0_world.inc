// SPDX-License-Identifier: GPL-3.0-only
// hall_isr0_world.inc - ISR0's hall side for host worlds: the REAL extracts (the PLL, ISR0's start and hall blocks,
// the hall tables; generated from motor.c by this directory's Makefile), ISR0's local copies and the POSIF capture
// RE-TYPED, and the hall timestamp cure's gate (rules 1, 2, 4; rule 3 with -DWITH_RULE3) in front of the real block.
// Shared by hall_cure_harness.c (A1) and tools/foc_host/l1w.c (L1's world), so both run the same gate.
// The includer defines now_us() (the capture timer, us) and drives g_sector / posif_irq() / isr0_hall().

#define __RAM_FUNC
typedef struct { uint32_t DIVCON, DVD, DVS; } math_stub_t;
static math_stub_t math_stub;
#define MATH (&math_stub)
#define QUOT DVD / (MATH->DVS)

#include "motor.h"

uint16_t ui16_curr_base_angle_q8_8 = 0;

void pll_init(void);
static void pll_on_pwm_tick(void);
static void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8, bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

#include "pll_defines_extract.inc"
#include "pll_extract.inc"
#include "hall_tables_extract.inc"
static const uint8_t sector_to_pattern[6] = { 1, 3, 2, 6, 4, 5 };
volatile hall_sample_t hall_irq_sample;
volatile bool hall_event_pending = false;
uint8_t ui8_curr_hall_pattern = 0;
uint16_t ui16_prev_base_angle_q8_8 = 0;
uint8_t ui8_curr_sector = 0, ui8_prev_sector = 0;
uint16_t hall_pattern_error_counter = 0;
bool valid_prev_hall_ticks = false;
uint8_t hall_calib_state = HALL_TO_CALIBRATE;
uint32_t hall_cal_sum[6];
uint16_t hall_cal_count[6];
uint16_t hall_cal_total_count;
volatile uint32_t debug_us_2_fronts = 0, debug_angle_2_fronts = 0;
static uint16_t ui16_prev_hall_ticks = 0;
static uint8_t ui8_prev_hall_pattern = 0;
bool motor_just_starting = false;
#ifdef HALL_WORLD_SYSTICK_LINKED            // l1w: systick.c is linked whole and owns the duty (systick.c:84)
extern volatile uint16_t ui16_g_duty_cycle;
#else
uint16_t ui16_g_duty_cycle = 0;
#endif
#ifdef HALL_WORLD_SYSTICK_LINKED             // (systick.c:88 defines it)
extern volatile uint8_t ui8_fw_hall_counter_offset;
#else
uint8_t ui8_fw_hall_counter_offset = 0;
#endif
static int g_sector;
static uint8_t read_hall_pattern(void) { return sector_to_pattern[g_sector]; }

// ---------------------------------------------------------------------------------------------------------------
// the cure (re-typed: the proposal's rules), in front of the real block
// ---------------------------------------------------------------------------------------------------------------
#ifndef CURE_K
#define CURE_K 2791667u            // dt_us x velocity (67 per erps) under this = a front within a quarter sector
#endif
#if defined(MUT_K_HALF)
#define K_USED (CURE_K / 2u)
#elif defined(MUT_K_DOUBLE)
#define K_USED (CURE_K * 2u)
#else
#define K_USED CURE_K
#endif

static int g_cure;                 // 0 = today, 1 = the cure with fix (b), 2 = the cure with fix (a)
static bool oos_pending;
static uint8_t oos_pattern;
static bool fix_a_next;            // fix (a): the next good front only re-anchors the timestamp
static hall_sample_t oos_sample;   // the withheld event (rule 4 replays it)
static unsigned cnt_r1, cnt_r2, cnt_r3, cnt_r4;
// M42 part H: the image's shadow (hall_shadow.h, the one source), run beside the gate. With the cure acting (and the
// gate unmutated) its state and counters must equal the gate's and the block's in every cycle
#include "hall_shadow.h"
#if defined(MUT_NO_RULE1) || defined(MUT_NO_RULE2) || defined(MUT_NO_RULE4) || defined(MUT_NO_TRACK) || \
    defined(MUT_K_HALF) || defined(MUT_K_DOUBLE) || defined(MUT_NO_CLEAR) || defined(MUT_NO_VALID_CLEAR) || defined(WITH_RULE3)
#define SH_COMPARE 0                // a mutated gate is no longer the shadow's reference
#else
#define SH_COMPARE 1
#endif
static hall_shadow_t g_sh;
static unsigned long g_sh_cycles, g_sh_mismatch, g_sh_valid_seen, g_sh_invalid_tracking, g_sh_vel_checked, g_sh_vel_differs;
static char g_sh_first[200];
static double g_min_ratio = 1e9;   // shortest valid front / the stored speed's sector time (case 7)
static uint16_t now_us(void);

static bool tracking(void)
{
#ifdef MUT_NO_TRACK
    return true;
#else
    return HALL_SHADOW_TRACKING(pll);
#endif
}

// returns false when the event is withheld from today's block
static bool cure_gate(hall_sample_t *s)
{
    if (!tracking()) {
        oos_pending = false;
        fix_a_next = false;
        return true;
    }
    uint8_t pat = s->pattern;
    if (pat == ui8_prev_hall_pattern) {             // a repeat: today's block drops it (:825); it clears the glitch
#ifndef MUT_NO_CLEAR
        oos_pending = false;
#endif
        return true;
    }
    bool seq_ok = (pat == expected_pattern_table[ui8_prev_hall_pattern]);
    if (!seq_ok) {
#ifdef WITH_RULE3                                   // (dropped: rule 4 subsumes it; the baseline is without it)
        if (oos_pending && (pat != oos_pattern)) {  // rule 3: a second, different out-of-sequence event re-anchors
            cnt_r3++;
            oos_pending = false;
            if (g_cure == 2) fix_a_next = true;
            return true;                             // today's block: seq_ok false, phase and speed kept, base moves
        }
#endif
#ifdef MUT_NO_RULE1
        return true;
#endif
        cnt_r1++;                                    // rule 1: moves nothing
        oos_pending = true;
        oos_pattern = pat;
        oos_sample = *s;
        return false;
    }
    uint16_t dt = (uint16_t) (s->ticks - ui16_prev_hall_ticks);
    if (valid_prev_hall_ticks) {                     // the margin: this front's time over the stored speed's sector time
        double r = (double) dt * pll_get_velocity() / (4.0 * CURE_K);
        if (r < g_min_ratio) g_min_ratio = r;
    }
#ifndef MUT_NO_RULE2
    // rule 2, on the STORED speed; 32-bit as the firmware must (dt < 2^16, v <= ~26,844 at 400 erps: < 1.76e9)
    if (valid_prev_hall_ticks && ((uint32_t) dt * (uint32_t) pll_get_velocity() < K_USED)) {
        cnt_r2++;
        oos_pending = true;
        oos_pattern = pat;
        oos_sample = *s;
        return false;
    }
#endif
#ifndef MUT_NO_VALID_CLEAR
    oos_pending = false;                             // a valid front accepted: whatever was held was a glitch
#endif
    if (fix_a_next) {                                // fix (a): timestamp, pattern and base only; the PLL keeps
        fix_a_next = false;                          // phase and speed (no pll_on_hall_event)
        ui8_curr_sector = hall_to_sector[pat];
        ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_curr_sector];
        ui8_prev_sector = (ui8_curr_sector > 0) ? ui8_curr_sector - 1 : 5;
        ui16_prev_hall_ticks = s->ticks;
        ui8_prev_hall_pattern = pat;
        ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
        ui8_curr_hall_pattern = pat;
        return false;
    }
    return true;
}

// rule 4 (the rollback window's cure and the lost edge's): a hold that outlives a quarter sector at the stored speed,
// or outlives tracking (a timeout, the low-speed branch), was not a glitch. The withheld event is replayed into
// today's block as it came (its own timestamp): out of sequence -> a rule-3 re-anchor; an early valid front -> a
// real front, a quarter sector late.
static bool rule4_due(void)
{
#ifdef MUT_NO_RULE4
    return false;
#endif
    if (!oos_pending) return false;
    if (!tracking()) return true;
    return (uint32_t) (uint16_t) (now_us() - oos_sample.ticks) * (uint32_t) pll_get_velocity() >= K_USED;
}

// rule 4's replay is a RE-ANCHOR for every held event (critique round 5: a rule-2 hold replayed into today's block
// would enter as a valid front with its short dt): what today's block does for an out-of-sequence event, with the real
// pll_on_hall_event(..., seq_ok = false) - phase and speed kept, the last hall phase and the timeout's count moved -
// and the timestamp, pattern and base moved; the error counter and the calibration reset as the block's
static void reanchor(hall_sample_t smp)
{
    ui8_curr_sector = hall_to_sector[smp.pattern];
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_curr_sector];
    ui8_prev_sector = (ui8_curr_sector > 0) ? ui8_curr_sector - 1 : 5;
    if (valid_prev_hall_ticks && (hall_pattern_error_counter < 0xFFFF)) hall_pattern_error_counter++;
    pll_on_hall_event(0, ui16_curr_base_angle_q8_8, 0, false);
    ui16_prev_hall_ticks = smp.ticks;
    ui8_prev_hall_pattern = smp.pattern;
    ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
    valid_prev_hall_ticks = true;
    if (hall_calib_state == HALL_CALIBRATING) hall_calib_state = HALL_TO_CALIBRATE;
}

static void posif_irq(uint16_t ticks_us, uint8_t pattern)
{
    hall_sample_t s; s.ticks = ticks_us; s.pattern = pattern; s.flags = 0;
    hall_irq_sample.raw = s.raw;
    hall_event_pending = true;
}

// CCU80_0_IRQHandler(), hall part: local copies RE-TYPED, the blocks REAL, the cure's gate in between
static void isr0_hall(void)
{
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    hall_sample_t hall_isr_sample_local;
    bool hall_event_pending_local = hall_event_pending;
    if (hall_event_pending_local) hall_event_pending = false;
    hall_isr_sample_local.raw = hall_irq_sample.raw;
    bool starting = motor_just_starting;
#include "start_extract.inc"
    if (starting) { oos_pending = false; fix_a_next = false; hall_shadow_resync(&g_sh, ui8_prev_hall_pattern, ui16_prev_hall_ticks); }
    {   // the shadow, on the state as it stands before the gate and the block (as ISR0 in the image)
        bool tr = HALL_SHADOW_TRACKING(pll);
        if (tr) { g_sh_valid_seen++; if (!valid_prev_hall_ticks) g_sh_invalid_tracking++; }
        uint32_t v = HALL_SHADOW_VELOCITY(pll.ui32_hall_step_q8_24);     // as the image computes it
        g_sh_vel_checked++; if (v != pll_get_velocity()) g_sh_vel_differs++;
        if (hall_event_pending_local)
            hall_shadow_event(&g_sh, hall_isr_sample_local.pattern, hall_isr_sample_local.ticks, tr, ui8_prev_hall_pattern,
                              ui16_prev_hall_ticks, valid_prev_hall_ticks, v, expected_pattern_table);
        else
            hall_shadow_tick(&g_sh, tr, now_us(), v);
    }
    if (getenv("EV_TRACE") && g_cure == 1 && (hall_event_pending_local || oos_pending))
        printf("      t %8u us: event %d pattern %u (prev %u), oos %d held %u at %u, tracking %d, vel %lu\n", (unsigned) now_us(),
               hall_event_pending_local, hall_isr_sample_local.pattern, ui8_prev_hall_pattern, oos_pending,
               oos_sample.pattern, oos_sample.ticks, tracking(), (unsigned long) pll_get_velocity());
    if (g_cure && !hall_event_pending_local && rule4_due()) {
        cnt_r4++;
        oos_pending = false;
        reanchor(oos_sample);
        ui8_curr_hall_pattern_local = oos_sample.pattern;
        if (g_cure == 2) fix_a_next = true;
    } else if (g_cure && hall_event_pending_local && !cure_gate(&hall_isr_sample_local)) {
        hall_event_pending_local = false;
        ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    }
#include "hall_isr_extract.inc"
    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    pll_on_pwm_tick();
    if (SH_COMPARE && (g_cure == 1)) {
        g_sh_cycles++;
        unsigned s1 = g_sh.cnt[HS_RULE1][0] + g_sh.cnt[HS_RULE1][1], s2 = g_sh.cnt[HS_RULE2][0] + g_sh.cnt[HS_RULE2][1];
        unsigned s4 = g_sh.cnt[HS_RULE4][0] + g_sh.cnt[HS_RULE4][1];
        if ((g_sh.prev_pattern != ui8_prev_hall_pattern) || (g_sh.prev_ticks != ui16_prev_hall_ticks)
            || ((bool) g_sh.hold != oos_pending) || (s1 != cnt_r1) || (s2 != cnt_r2) || (s4 != cnt_r4)) {
            if (!g_sh_mismatch)
                snprintf(g_sh_first, sizeof g_sh_first, "t %u us: shadow prev %u/%u hold %u r %u/%u/%u; gate prev %u/%u hold %d r %u/%u/%u",
                         (unsigned) now_us(), g_sh.prev_pattern, g_sh.prev_ticks, g_sh.hold, s1, s2, s4, ui8_prev_hall_pattern,
                         ui16_prev_hall_ticks, oos_pending, cnt_r1, cnt_r2, cnt_r4);
            g_sh_mismatch++;
        }
    }
}

// the shadow's start, with the world's (the includer calls it after setting the block's state)
static void shadow_start(void)
{
    memset(&g_sh, 0, sizeof g_sh);
    hall_shadow_resync(&g_sh, ui8_prev_hall_pattern, ui16_prev_hall_ticks);
}

