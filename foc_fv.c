// SPDX-License-Identifier: GPL-3.0-only
/*
 * foc_fv.c - M46, the fixed-vector step's sequencer (build 457, VARIANT=reg-rel-fv, STAND ONLY). Specification: ebike-
 * docs research/foc/fixed-vector-step-design-2026-12-09.md as closed (X1-X8, N1-N4, R1-R3, G, A1-A3). Types: foc_fv.h.
 *
 * ONE source for the image and for the race harness: tools/diag/fvrace/fv_fw.c defines FV_RACE_HOST and the host
 * adapter (the harness's names for the inputs) and includes this file; `fv_race.py run --seq fvrace/fv_fw.c` builds it
 * with ebike_app.c's real clauses and motor.c's real motor_enable_pwm / motor_disable_pwm. In the image the adapter is
 * the block below (FIRMWARE ADAPTER). Everything between the two adapter blocks is the same text in both.
 *
 * The logic follows the race-tested stand-in (fvrace/fv_standin.c, m37 0c952757) step for step, plus what the stand-in
 * left out: refusal 15 (G), the axes (A, D, the pulses' +-60 deg, Q's A - 90 deg), the hall transitions and their
 * direction from the ring, abort 5's 1.5 x prediction, arm D's 80 ms on to db + 4 and arm Q's two alignments, the
 * freezes, the copies and the results table.
 */
#include "foc_fv.h"

#ifndef FV_RACE_HOST
// ============================== FIRMWARE ADAPTER ==============================
#include <stdbool.h>
#include "main.h"
#include "diag.h"
#if DIAG_BUILD && DIAG_FV
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "foc_l2.h"
#define FV_HOLD DIAG_FV_HOLD                          // 493: ISR0's hold count (foc_fv.h); 0 in 457

extern l2_t l2_ram;                                   // diag.c (NOLOAD .l2_ram): the ring the test reads and freezes
extern uint8_t ui8_throttle_adc_in;                   // ebike_app.c (not static in 457: DIAG_FV)
extern uint8_t ui8_pedal_cadence_RPM;                 // ebike_app.c (not static in 457: DIAG_FV)
extern uint8_t ui8_adc_battery_current_target;        // ebike_app.c
extern uint16_t ui16_motor_speed_erps;                // ebike_app.c
extern uint16_t ui16_battery_voltage_filtered_x1000;  // ebike_app.c
extern uint8_t ui8_curr_hall_pattern;                 // motor.c: the pattern ISR0 last published
extern const uint8_t expected_pattern_table[8];       // motor.c: the forward sequence the firmware expects
extern const int8_t hall_to_sector[8];                // motor.c
extern uint16_t ui16_base_sector_q8_8[6];             // motor.c
extern uint8_t hall_reference_angle;                  // motor.c (main.c: 60 steps)
uint32_t diag_save_running(void);                     // diag.c: any save phase (compiled for 457 too)

// the pass's means (systick.c update_lead_angle writes them just before fv_pass, raw: before the corrected trim's frame)
volatile int32_t fv_in_iq, fv_in_id;                  // 15-bit (12-bit counts << 3)

#define FV_HALL_OFFSET_Q8_8  5461u                    // motor.c HALL_OFFSET_Q8_8: DEG_TO_Q8_8(30)

static inline int32_t fva_iq(void) { return fv_in_iq; }
static inline int32_t fva_id(void) { return fv_in_id; }

// the hall transitions, from the ring: every record carries the pattern ISR0 published that cycle (foc_l2.h)
static struct { uint16_t idx; uint8_t run, ok; } fva_scan;
static uint16_t fva_bad;                              // ring records with the hall pattern 0 or 7 (safety review C3)
static inline uint16_t fva_hall_bad(void) { return fva_bad; }
static void fv_on_hall(int8_t dir);
static void fva_hall_poll(void)
{
    uint32_t cur = l2_ram.r_idx, run = l2_ram.r_run & 1u;
    if (cur >= L2_RING_N) return;
    if (!fva_scan.ok) {                               // the first pass: start here, from the pattern now
        fva_scan.idx = (uint16_t) cur; fva_scan.run = (uint8_t) run; fva_scan.ok = 1u;
        fv.hall_pat = (uint8_t) (ui8_curr_hall_pattern & 7u);
        return;
    }
    uint32_t i = fva_scan.idx, r = fva_scan.run, frz = l2_ram.frz_idx, n = 0u;
    while (((i != cur) || (r != run)) && (n++ < L2_RING_N)) {
        if ((r != run) && (i == frz)) { r = run; continue; }      // a freeze flipped the rings here: go on in the new one
        uint32_t p = ((uint32_t) l2_ram.ring[r][i].i1_hall >> 12) & 7u;
        uint32_t o = fv.hall_pat;
        if ((p == 0u) || (p == 7u)) fva_bad++;     // never a transition: abort 14 (the sensors say they are wrong)
        if ((p != o) && (p != 0u) && (p != 7u)) {
            int8_t dir = (p == expected_pattern_table[o & 7u]) ? 1 : ((o == expected_pattern_table[p]) ? -1 : 0);
            fv.hall_pat = (uint8_t) p;
            if (o != 0u) fv_on_hall(dir);             // (o 0: no pattern yet)
        }
        if (++i >= L2_RING_N) i = 0u;
    }
    fva_scan.idx = (uint16_t) cur; fva_scan.run = (uint8_t) run;
}

// ruling (i) (hub, 2026-12-09): the scan runs only in ARMING and while an arm runs; at the token it starts here, from the
// pattern now (between arms the pass compares the pattern itself: fv_hall_idle)
static void fva_scan_start(void)
{
    uint32_t cur = l2_ram.r_idx;
    fva_scan.ok = 0u;
    if (cur >= L2_RING_N) return;                     // (the next poll starts it)
    fva_scan.idx = (uint16_t) cur; fva_scan.run = (uint8_t) (l2_ram.r_run & 1u); fva_scan.ok = 1u;
    fv.hall_pat = (uint8_t) (ui8_curr_hall_pattern & 7u);
}
static inline uint8_t fva_hall_now(void) { return (uint8_t) (ui8_curr_hall_pattern & 7u); }
static inline uint8_t fva_sector(void) { return (uint8_t) hall_to_sector[ui8_curr_hall_pattern & 7u]; }
static inline uint8_t fva_hall_valid(void) { uint32_t p = ui8_curr_hall_pattern & 7u; return (uint8_t) ((p != 0u) && (p != 7u)); }

// the A axis for a sector (page "How the vector is fixed"): the phase axis nearest the firmware's d at this standstill,
// d = the sector's base + 30 deg + the reference angle - 90 deg; phase axes 0, 43, 85, 128, 171, 213
static const uint8_t fv_phase_axes[6] = { 0u, 43u, 85u, 128u, 171u, 213u };
static uint8_t fva_axis_for(uint8_t sector)
{
    uint32_t q = (uint32_t) ui16_base_sector_q8_8[sector % 6u] + FV_HALL_OFFSET_Q8_8 + ((uint32_t) hall_reference_angle << 8);
    uint32_t d = (q - (64u << 8)) & 0xFFFFu;
    uint32_t k = ((d * 6u) + 32768u) >> 16;           // the nearest of six (65536 / 6 apart)
    return fv_phase_axes[k % 6u];
}

// the ring: a freeze of the test's own (r_post written LAST, one 16-bit store, only while 0), its end, and the copies
static uint8_t fva_freeze(uint16_t post)
{
    if (l2_ram.r_post != 0u || l2_ram.frz_done) return 0u;
    l2_ram.r_post = post;
    return 1u;
}
static uint8_t fva_frozen(uint16_t *idx, uint8_t *ring)
{
    if (!l2_ram.frz_done) return 0u;
    *idx = l2_ram.frz_idx;
    *ring = (uint8_t) ((l2_ram.r_run ^ 1u) & 1u);
    l2_ram.frz_done = 0u;                             // taken here: l2_pass never makes it its best (no L2 slot)
    return 1u;
}
static inline uint16_t fva_ring_now(uint8_t *run) { *run = (uint8_t) (l2_ram.r_run & 1u); return l2_ram.r_idx; }
static uint32_t fva_rec_duty(const l2_rec_t *r)       // the duty step packed in a record (foc_l2.h l2_isr0_record)
{
    return (((uint32_t) r->i1_hall >> 8) & 0x80u) | (((uint32_t) r->i2_en >> 9) & 0x70u) | (((uint32_t) r->i3 >> 12) & 0x0Fu);
}
// copy FV_COPY_N records from the first one at `from` (ring `run`) on that carries `duty`; 0xFFFF: not found / flipped
static uint16_t fva_copy(fv_rec_t *dst, uint16_t from, uint8_t run, uint8_t duty)
{
    if ((l2_ram.r_run & 1u) != run || from >= L2_RING_N) return 0xFFFFu;
    const l2_rec_t *ring = (const l2_rec_t *) (const void *) l2_ram.ring[run & 1u];
    uint32_t i = from, n;
    for (n = 0u; n < 40u; n++) {
        if (fva_rec_duty(&ring[i]) == duty) break;
        if (++i >= L2_RING_N) i = 0u;
    }
    if (n >= 40u) return 0xFFFFu;
    uint16_t first = (uint16_t) i;
    for (n = 0u; n < FV_COPY_N; n++) {
        dst[n].w[0] = ring[i].i1_hall; dst[n].w[1] = ring[i].i2_en; dst[n].w[2] = ring[i].i3; dst[n].w[3] = ring[i].angle;
        if (++i >= L2_RING_N) i = 0u;
    }
    return first;
}
#endif /* DIAG_BUILD && DIAG_FV */
// ============================ END FIRMWARE ADAPTER ============================
#endif /* !FV_RACE_HOST */

#if defined(FV_RACE_HOST) || (DIAG_BUILD && DIAG_FV)

#ifndef FV_K_HOLD_MS
#define FV_K_HOLD_MS      2000u               // arms K: one level held 2 s (the race harness builds one copy with 5000)
#endif
#define FV_ARM_MAX_MS     5000u               // abort 6: the run-time belt
#ifndef FV_PLAN_MAX_MS
#define FV_PLAN_MAX_MS    4500u               // refusal 12 (X7) (the race harness builds one copy with it off)
#endif
#define FV_ENABLE_MAX_MS  200u                // R3: the app enables at its next 25 ms pass; 200 ms is eight of them
#define FV_REST_MS        30000u
#define FV_PULSE_CYCLES   23u                 // 1.2 ms
#define FV_STEP_CYCLES    57u                 // 3 ms (arm Q)
#define FV_RAMP_START     8u
#define FV_KNEE_COUNTS    20u
#define FV_SKIP_COUNTS    270u
#define FV_X8_STEPS       4u                  // abort 13: the battery reading, 0.16 A a step
#define FV_X8_PHASE       50u                 // ... while the phase mean is under 50 counts
#define FV_CAP_K          1728000u            // the cap: 3.75 V of fundamental in steps = K / mV: 36 at 48.0 V, 31 at 54.6 V
#define FV_FRZ_POST       320u                // a freeze: 64 records before the step, 320 after
#define FV_D_OFFSET       21u                 // the D axis: the line-to-line axis 30 deg ahead of A (21.33 steps)
#define FV_P_OFFSET       43u                 // the pulses: +-60 deg

volatile uint8_t fv_drive;
fv_t fv;
#if FV_HOLD
volatile uint8_t fv_hold_exp;
#endif

static struct {
    uint32_t arm_ms, step_ms, target_quiet_ms;
    uint16_t duty, mean_db, mean_align, d_axis;
    uint16_t hall0, hall_end;                 // the hall count at the alignment's start / end; at the last arm's end
    uint8_t  seen_on, phase, sub, first_align_done, in_first_align, level_k, top_k, kept_ok, last_axis, last_sector;
    uint8_t  row_halls;                       // the hall count's low byte at this row's start
    uint8_t  copy_k, copy_pending, copy_run, copy_duty;
    uint16_t copy_from;
    uint16_t bad0;                            // the adapter's count of hall patterns 0 / 7 at this arm's start
} s;

// ---- the cap, the plan, the session ----
static uint16_t cap_for(uint32_t mv)          // 3.75 V of fundamental in steps: 31 at 54.6 V, 36 at 48.0 V; never above 37
{
    uint32_t c = (mv >= 46000u) ? (FV_CAP_K / mv) : FV_CAP_COMPILED;
    return (uint16_t) ((c > FV_CAP_COMPILED) ? FV_CAP_COMPILED : c);
}
static uint16_t cap_steps(void) { return cap_for(ui16_battery_voltage_filtered_x1000); }

static uint32_t planned_ms(uint8_t run)       // X7: the ramp at its maximum, from 8 to the cap
{
    uint32_t ramp = (uint32_t) (cap_steps() - FV_RAMP_START) * 20u;
    switch (run) {
    case FV_RUN_A: return ramp + 500u + 800u + 400u;
    case FV_RUN_D: return ramp + 100u + 500u + 400u;     // the 80 ms on to db_D + 4 and its own 20 ms dwell (hub, 2026-12-09)
    case FV_RUN_Q: return ramp + 1000u + 120u;
    default:       return ramp + 500u + FV_K_HOLD_MS;
    }
}

static uint8_t ends_session(uint8_t code)
{
#if FV_HOLD
    if (code == FV_ABORT_HOLE) return 1u;     // 493: the tick stalled for 10 ms in an arm: nothing understood, no arm again
#endif
    return code == 3u || code == 5u || code == 8u || code == 9u || code == 10u || code == 12u || code == 13u || code == 14u;
}

static inline uint8_t applied(uint16_t d)     // what ISR0 applies for a duty asked: min(d, the ceiling, 37)
{
    uint16_t c = fv.ceiling;
    if (d > c) d = c;
    if (d > FV_CAP_COMPILED) d = FV_CAP_COMPILED;
    return (uint8_t) d;
}

static void fv_exit(uint8_t code)
{
    fv_drive = 0u;                            // 1. the switch first
    fv.pulse_n = 0u;                          // 2.
#if FV_HOLD
    if (fv_hold_exp) code = FV_ABORT_HOLE;    // 497 (D1): read after the switch (ISR0 counts no more): an expiry at any
                                              // moment of the arm makes its end abort 15, whatever the arm's own result
    if (code == FV_ABORT_HOLE)                // 493: the arm's record is not a measurement: every row says so
        for (uint8_t i = 0u; i < fv.rows && i < FV_ROWS; i++) fv.res[i].flags |= FV_ROW_HOLE;
#endif
    motor_disable_pwm();                      // 3.
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;
    fv.hold_duty = 0u;
    fv.abort = code;                          // 4.
    if (ends_session(code)) fv.ended = 1u;
    fv.state = code ? FV_ABORTED : FV_DONE;   // 5. the rest (30 s): 7 done / 8 aborted while it runs, then idle
    fv.rest_ms = FV_REST_MS;
    s.hall_end = fv.hall_count;
    s.kept_ok = (code == 0u);                 // the axis is kept only from a completed arm
    s.last_axis = fv.axis;
    s.last_sector = fv.axis_sector;
}

static void set_hold(uint16_t d)
{
    fv.hold_duty = d;
}

static void pulse(uint16_t d, uint8_t cycles) // X6: the duty first, the count last (one store); ISR0 ends it
{
    fv.pulse_duty = d;
    fv.pulse_n = cycles;
}

static void set_angle(uint8_t idx)            // the hold duty is 0 whenever this changes (between pulses and steps)
{
    fv.angle = (uint16_t) ((uint16_t) idx << 8);
}

static void row(uint8_t kind, uint8_t k, uint16_t asked)
{
    if (fv.rows >= FV_ROWS) return;
    fv_row_t *r = &fv.res[fv.rows++];
    r->kind = kind; r->k = k; r->asked = (uint8_t) asked; r->applied = applied(asked);
    r->flags = (uint8_t) (((r->applied < asked) ? FV_ROW_CAPPED : 0u)
                          | (((uint8_t) fv.hall_count != s.row_halls) ? FV_ROW_HALL : 0u));
    r->angle = (uint8_t) (fv.angle >> 8);
    r->iq = (int16_t) fva_iq(); r->id = (int16_t) fva_id();
    r->t_ms = fv.arm_ms;
    s.row_halls = (uint8_t) fv.hall_count;
}

static uint8_t fv_idle_pat, fv_idle_bad;      // ruling (i): the last pattern seen between arms; a 0 / 7 seen since (fv_hall_idle)

static uint8_t refuse(uint8_t code)
{
    fv.refused = code;
    return 0u;
}

static uint8_t gate(uint16_t t)
{
    uint8_t run = (uint8_t) (t & 0xFFu);
    if ((t >> 8) != FV_KEY || run < FV_RUN_A || run > FV_RUN_KC) return refuse(8u);
    if (fv.ended) return refuse(13u);
#if FV_HOLD
    if (fv_hold_exp) return refuse(17u);      // 497 (D1): a hold ran out in this power-on; only a power-off clears the flag
#endif
    if ((diag_reset_reason & 0x3FFu) != 0x001u) return refuse(14u);
    if (ui16_adc_battery_current_zero_15b == 0u) return refuse(15u);
    if (!fva_hall_valid() || fv_idle_bad) { fv_idle_bad = 0u; return refuse(16u); }   // the pattern 0 / 7 now or since the last arm (hub)
    if (fv.state == FV_REST) return refuse(7u);
    if (fv.state != FV_IDLE) return refuse(7u);
    if (ui16_motor_speed_erps != 0u) return refuse(1u);
    if (ui8_motor_enabled || fv_drive) return refuse(2u);
    if (ui8_brake_state) return refuse(3u);
    if (ui8_throttle_adc_in != 0u) return refuse(4u);
    if (ui8_pedal_cadence_RPM != 0u) return refuse(5u);
    if (s.target_quiet_ms < 1000u) return refuse(6u);
    if (diag_save_running()) return refuse(9u);
    if (ui16_battery_voltage_filtered_x1000 < 48000u || ui16_battery_voltage_filtered_x1000 > 54800u) return refuse(11u);
    if (planned_ms(run) > FV_PLAN_MAX_MS) return refuse(12u);
    fv.refused = 0u;
    return run;
}

uint8_t fv_app_duty_held(void)
{
    return 1u;                                // 457: the app's duty is 0 always, at every instant
}

void fv_tick(void)
{
    ui16_g_duty_cycle = 0u;                   // X1: the app's duty never grows in 457
}

uint8_t fv_trip_low(void)
{
    return fv.trip_low;
}

// a hall transition (the adapter calls it for each one, in time order)
static void fv_on_hall(int8_t dir)
{
    fv.hall_count++;
    if (fv_drive && fv.state == FV_ALIGN && s.in_first_align && (uint16_t) (fv.hall_count - s.hall0) == 1u)
        fv.first_dir = dir ? dir : 2;         // 2: not a neighbour (no direction): treated as forward (abort 3)
}

// ruling (i) (hub, 2026-12-09): between arms no ring scan - each pass compares the pattern now with the last one it saw
// and counts a change as one transition (the page's "at most one transition since the arm ended" reads this count).
// It misses transitions only when the rotor passes more than one sector inside one 5 ms pass: at least about 33 erps,
// where the gate refuses anyway (erps not 0). A pattern 0 / 7 is never a transition; once a valid pattern has been
// seen it makes the next token that reaches the hall check a refusal 16, as at the gate
static void fv_hall_idle(void)
{
    uint8_t p = fva_hall_now();
    if ((p == 0u) || (p == 7u)) { if (fv_idle_pat != 0u) fv_idle_bad = 1u; return; }
    if ((fv_idle_pat != 0u) && (p != fv_idle_pat)) fv_on_hall(0);
    fv_idle_pat = p;
}

// the axis for this arm (page: kept from the last completed arm if at most 1 transition since and the rotor's sector is
// that axis's or the one before it; else from the sector)
static void choose_axis(void)
{
    uint8_t sec = fva_sector();
    uint16_t since = (uint16_t) (fv.hall_count - s.hall_end);
    if (s.kept_ok && since <= 1u && (sec == s.last_sector || sec == (uint8_t) ((s.last_sector + 5u) % 6u))) {
        fv.axis = s.last_axis; fv.axis_sector = s.last_sector; fv.axis_kept = 1u;
    } else {
        fv.axis = fva_axis_for(sec); fv.axis_sector = sec; fv.axis_kept = 0u;
    }
    s.d_axis = (uint8_t) (fv.axis + FV_D_OFFSET);
}

static void start_align(uint16_t d)
{
    set_hold(d);
    fv.state = FV_ALIGN; s.phase = 0u; s.step_ms = 0u;
    s.hall0 = fv.hall_count;
    s.in_first_align = (uint8_t) !s.first_align_done;
    if (s.in_first_align) fv.first_dir = 0;
    s.row_halls = (uint8_t) fv.hall_count;
}

static void start_pulses(void)                // P (A, D) or Q's steps: 0 first
{
    fv.state = FV_PULSES; set_hold(0u); s.phase = 0u; s.sub = 0u; s.step_ms = 0u;
}

static void copy_poll(void)                   // within 5 ms after each pulse / step: its 32 records from its start
{
    if (!s.copy_pending) return;
    s.copy_pending = 0u;
    uint8_t k = s.copy_k;
    if (k >= 3u) return;
    fv.copy_idx[k] = fva_copy(fv.pulse[k], s.copy_from, s.copy_run, s.copy_duty);
    if (fv.copies < k + 1u) fv.copies = (uint8_t) (k + 1u);
}

static void issue(uint8_t angle, uint8_t k, uint8_t cycles)   // a pulse or a step: its angle, its duty, its count
{
    set_angle(angle);
    uint16_t d = (uint16_t) (fv.db + 5u);
    if (k < 3u) {
        fv.copy_angle[k] = angle; fv.copy_applied[k] = applied(d);
        s.copy_from = fva_ring_now(&s.copy_run);
        s.copy_k = k; s.copy_duty = applied(d); s.copy_pending = 1u;
    }
    s.row_halls = (uint8_t) fv.hall_count;
    pulse(d, cycles);
}

static void arm_step(void)                    // the arm's steps, every pass while fv_drive and the drive seen on
{
    uint32_t along = (uint32_t) ((fva_iq() < 0) ? -fva_iq() : fva_iq()) >> 3;
    s.step_ms += 5u;
    copy_poll();
    switch (fv.state) {
    case FV_RAMP:
        if (s.phase == 0u) { s.duty = FV_RAMP_START; set_hold(s.duty); s.phase = 1u; s.step_ms = 0u; break; }
        if (s.step_ms < 20u) break;
        s.step_ms = 0u;
        if (s.duty < 40u) fv.ramp_iq[s.duty] = (int16_t) fva_iq();
        if (s.phase == 2u) {                  // arm D: on to db_D + 4, one step a 20 ms (80 ms)
            if (s.duty >= (uint16_t) (fv.db + 4u)) { start_align((uint16_t) (fv.db + 2u)); break; }
            s.duty++; set_hold(s.duty);
            if (s.duty == (uint16_t) (fv.db + 1u) && fva_freeze(FV_FRZ_POST)) {     // D: the ring around the knee
                fv.frz_set = 1u; fv.frz_asked = (uint8_t) s.duty; fv.frz_ms = fv.arm_ms;
            }
            break;
        }
        if (along > FV_KNEE_COUNTS) {
            fv.db = (uint8_t) s.duty; s.mean_db = (uint16_t) along;
            row(FV_ROW_DB, 0u, s.duty);
            if (fv.run == FV_RUN_D) { s.phase = 2u; break; }
            if (fv.run == FV_RUN_Q) { start_align((uint16_t) (fv.db + 1u)); break; }
            start_align((uint16_t) (fv.db + 2u));
            break;
        }
        if (s.duty >= fv.ceiling) { fv_exit(8u); return; }
        s.duty++; set_hold(s.duty);
        break;
    case FV_ALIGN:
        if (fv.run == FV_RUN_Q && s.phase == 1u) {          // Q: 0 for 20 ms after an alignment, then the step
            if (s.step_ms < 20u) break;
            s.step_ms = 0u; s.phase = 2u;
            issue((s.sub == 0u) ? (uint8_t) s.d_axis : (uint8_t) (fv.axis - 64u), s.sub, FV_STEP_CYCLES);
            break;
        }
        if (fv.run == FV_RUN_Q && s.phase == 2u) {          // Q: after the step, 0 for 50 ms (d) / 20 ms (q)
            if (s.step_ms < ((s.sub == 0u) ? 50u : 20u)) break;
            row(FV_ROW_STEP, s.sub, (uint16_t) (fv.db + 5u));
            if (s.sub == 0u) {                // the second alignment: on the A axis (30 deg behind D), db_D + 1
                s.sub = 1u; s.phase = 0u; s.step_ms = 0u;
                set_angle(fv.axis); set_hold((uint16_t) (fv.db + 1u));
                break;
            }
            fv_exit(0u); return;
        }
        if (s.step_ms < 500u) break;
        s.mean_align = (uint16_t) along;
        fv.halls_align = (uint8_t) (fv.hall_count - s.hall0);
        row(FV_ROW_ALIGN, s.sub, fv.hold_duty);
        s.first_align_done = 1u; s.in_first_align = 0u;
        s.hall0 = fv.hall_count;
        s.step_ms = 0u;
        if (fv.run == FV_RUN_A) {
            uint32_t slope = (s.mean_align > s.mean_db) ? (uint32_t) (s.mean_align - s.mean_db) / 2u : 0u;
            s.top_k = 0u;
            for (uint8_t k = 1u; k <= 4u; k++) if ((uint32_t) s.mean_db + slope * k <= FV_SKIP_COUNTS) s.top_k = k;
            fv.state = FV_LEVELS; s.sub = 0u; s.level_k = 0u;
            if (s.top_k == 0u) { start_pulses(); break; }
            s.level_k = 1u; set_hold((uint16_t) (fv.db + 1u));
            if (s.top_k == 1u && fva_freeze(FV_FRZ_POST)) { fv.frz_set = 1u; fv.frz_asked = (uint8_t) (fv.db + 1u); fv.frz_ms = fv.arm_ms; }
        } else if (fv.run == FV_RUN_D) {
            start_pulses();
        } else if (fv.run == FV_RUN_Q) {
            set_hold(0u); s.phase = 1u;       // 0 for 20 ms, then the step
        } else {                              // K: one level held (+2, +3, +4)
            fv.state = FV_LEVELS; s.level_k = (uint8_t) (fv.run - FV_RUN_KA + 2u);
            set_hold((uint16_t) (fv.db + s.level_k));
        }
        break;
    case FV_LEVELS:
        if (fv.run >= FV_RUN_KA) {            // K: one level held
            if (s.step_ms >= FV_K_HOLD_MS) { row(FV_ROW_LEVEL, s.level_k, fv.hold_duty); fv_exit(0u); return; }
            break;
        }
        if (s.step_ms < 100u) break;
        s.step_ms = 0u;
        if (s.sub == 0u) {                    // a level's end: its row, then db for 100 ms
            row(FV_ROW_LEVEL, s.level_k, fv.hold_duty);
            set_hold(fv.db); s.sub = 1u;
            if (s.level_k >= s.top_k) { s.sub = 2u; }
            break;
        }
        if (s.sub == 2u) { start_pulses(); break; }
        s.sub = 0u; s.level_k++;
        set_hold((uint16_t) (fv.db + s.level_k));
        if (s.level_k == s.top_k && fva_freeze(FV_FRZ_POST)) {     // the ring around the step to the top level
            fv.frz_set = 1u; fv.frz_asked = (uint8_t) (fv.db + s.level_k); fv.frz_ms = fv.arm_ms;
        }
        break;
    case FV_PULSES: {                         // P: 0 for 100 ms, then three pulses with 100 ms of 0 after each
        if (s.step_ms < 100u) break;
        s.step_ms = 0u;
        if (s.phase > 0u) row(FV_ROW_PULSE, (uint8_t) (s.phase - 1u), (uint16_t) (fv.db + 5u));
        if (s.phase >= 3u) { fv_exit(0u); return; }
        uint8_t base = (fv.run == FV_RUN_D) ? (uint8_t) s.d_axis : fv.axis;
        uint8_t a = (s.phase == 0u) ? base : ((s.phase == 1u) ? (uint8_t) (base + FV_P_OFFSET) : (uint8_t) (base - FV_P_OFFSET));
        issue(a, s.phase, FV_PULSE_CYCLES);   // the backward pulse last (the reviewer)
        s.phase++;
        break;
    }
    default:
        break;
    }
}

#if FV_HOLD
static void fv_pass_run(void)                 // 493: the pass; fv_pass (below) reloads ISR0's hold count after it
#else
void fv_pass(void)
#endif
{
    if (fv_drive || fv.state == FV_ARMING) {  // ruling (i): the ring's scan only in ARMING and while an arm runs
        fva_hall_poll();
        uint8_t p = fva_hall_now();
        if ((p != 0u) && (p != 7u)) fv_idle_pat = p;
    } else {
        fv_hall_idle();
    }
    {   // the test's own freeze ended: its place for the read-out (and taken from the L2 pass)
        uint16_t idx; uint8_t ring;
        if (fv.frz_set && fva_frozen(&idx, &ring)) { fv.frz_idx = idx; fv.frz_ring = ring; fv.frz_set = 0u; }
    }
    s.target_quiet_ms = (ui8_adc_battery_current_target != 0u) ? 0u
                        : ((s.target_quiet_ms < 60000u) ? s.target_quiet_ms + 5u : s.target_quiet_ms);

    if (fv.state == FV_DONE || fv.state == FV_ABORTED) {
        fv.rest_ms = (uint16_t) ((fv.rest_ms > 5u) ? fv.rest_ms - 5u : 0u);
        if (fv.rest_ms == 0u) { fv.state = FV_IDLE; fv.trip_low = 0u; }
    }

    // the token first: the gate reads the drive as the pass found it (refusal 2, R2), before X2 forces it off
    uint16_t t = fv.token;
    uint8_t armed = 0u;
    if (t != 0u) {
        fv.token = 0u;
        uint8_t run = gate(t);
        if (run) {
            fv.run = run; fv.abort = 0u; fv.stop = 0u;
            uint32_t mv = ui16_battery_voltage_filtered_x1000;     // one reading: the cap and the arm's voltage (hub, 2026-12-09)
            fv.ceiling = cap_for(mv);
            fv.vbat_40 = (uint8_t) ((mv <= 46000u) ? 0u : (((mv - 46000u) / 40u > 255u) ? 255u : (mv - 46000u) / 40u));
            for (uint8_t i = 0u; i < sizeof fv.ramp_iq / sizeof fv.ramp_iq[0]; i++) fv.ramp_iq[i] = 0;   // no earlier arm's entries (hub)
            fva_scan_start();                 // ruling (i): the ring scan from here, the pattern now
            fv.hold_duty = 0u; fv.pulse_n = 0u;
            choose_axis();
            set_angle((run == FV_RUN_D || run == FV_RUN_Q) ? (uint8_t) s.d_axis : fv.axis);
            fv.db = 0u; fv.rows = 0u; fv.copies = 0u; fv.frz_ring = 0xFFu; fv.frz_set = 0u;
            fv.halls_align = 0u; fv.halls_after = 0u; fv.arm_ms = 0u;
            for (uint8_t i = 0u; i < 3u; i++) fv.copy_idx[i] = 0xFFFFu;
            fv.trip_low = 1u;                 // X4: lowered before the drive is asked for
            fv.state = FV_ARMING;
            armed = 1u;
        }
    }

    if (!fv_drive) {                          // X2: every pass that does not ask for the drive forces it off
        motor_disable_pwm();
        ui8_motor_enabled = 0u;
        ui16_g_duty_cycle = 0u;
    }
    if (armed) return;

    if (fv.state == FV_ARMING) {
        if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) {     // X4: read back, or refused
            fv.trip_low = 0u; fv.state = FV_IDLE;
            fv.refused = 10u;
            return;
        }
        s.arm_ms = 0u; s.step_ms = 0u; s.phase = 0u; s.seen_on = 0u; s.sub = 0u; s.copy_pending = 0u;
        s.bad0 = fva_hall_bad();
        set_hold(0u);
        if (fv.arms < 0xFFu) fv.arms++;
        fv.state = FV_RAMP;
#if FV_HOLD
        fv.hold_n = FV_HOLD_N;                // 493: the count before the switch (ISR0 reads it under it); 497: the flag
                                              // is never cleared here (refusal 17 above) - only a power-off clears it
#endif
        fv_drive = 1u;
        return;
    }

    if (!fv_drive) {
        if (fv.stop) fv.stop = 0u;
        return;
    }

    // an arm runs
#if FV_HOLD
    if (fv_hold_exp) { fv_exit(FV_ABORT_HOLE); return; }   // 493: a hold ran out before this pass: no reload, no measuring on
#endif
    s.arm_ms += 5u;
    fv.arm_ms = (uint16_t) s.arm_ms;
    if (ui8_motor_enabled) s.seen_on = 1u;
    int32_t iq = fva_iq(), id = fva_id();
    uint32_t along = (uint32_t) ((iq < 0) ? -iq : iq) >> 3, across = (uint32_t) ((id < 0) ? -id : id) >> 3;
    uint32_t m = along + across;              // abort 5: the larger reading (|q| + |d| >= the magnitude)
    uint32_t m13 = (along > across) ? along : across;   // abort 13: the smaller (max <= the magnitude)
    if (fv.stop) { fv.stop = 0u; fv_exit(7u); return; }
    if (ui8_brake_state) { fv_exit(1u); return; }
    if (ui8_throttle_adc_in != 0u || ui8_pedal_cadence_RPM != 0u || ui8_adc_battery_current_target != 0u) { fv_exit(2u); return; }
    if (phase_trip_hold || fault_phase_current_peak) { fv_exit(9u); return; }
    if (ui8_m_system_state != 0u || (s.seen_on && !ui8_motor_enabled)) { fv_exit(10u); return; }
    if (diag_save_running()) { fv_exit(11u); return; }
    if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) { fv_exit(12u); return; }
    if (m > 300u) { fv_exit(5u); return; }
    if (fv.state == FV_LEVELS && fv.run == FV_RUN_A && s.sub == 0u && s.level_k > 0u) {     // above 1.5 x its prediction
        uint32_t slope = (s.mean_align > s.mean_db) ? (uint32_t) (s.mean_align - s.mean_db) / 2u : 0u;
        uint32_t pred = (uint32_t) s.mean_db + slope * s.level_k;
        if (2u * m > 3u * pred) { fv_exit(5u); return; }
    }
    if (s.seen_on && ui8_adc_battery_current_filtered >= FV_X8_STEPS && m13 < FV_X8_PHASE) { fv_exit(13u); return; }
    if (fva_hall_bad() != s.bad0) { fv_exit(14u); return; }     // abort 14: a hall pattern 0 / 7 in an arm (C3)
    uint16_t halls = (uint16_t) (fv.hall_count - s.hall0);
    if (fv.state == FV_ALIGN) fv.halls_align = (uint8_t) halls; else if (fv.state > FV_ALIGN) fv.halls_after = (uint8_t) halls;
    if (fv.state == FV_ALIGN && s.in_first_align && halls >= 1u && (fv.first_dir != -1 || halls > 2u)) { fv_exit(3u); return; }
    if (fv.state > FV_ALIGN && halls > 2u) { fv_exit(4u); return; }
    if (s.arm_ms > FV_ARM_MAX_MS) { fv_exit(6u); return; }
    if (!s.seen_on && s.arm_ms > FV_ENABLE_MAX_MS) { fv_exit(6u); return; }
    if (s.seen_on) arm_step();
}

#if FV_HOLD
void fv_pass(void)
{
    fv_pass_run();
    if (fv_drive) {                           // 493: every pass that leaves the drive on gives ISR0's hold 10 ms more;
        if (!fv_hold_exp) fv.hold_n = FV_HOLD_N;   // 497 (D1): not once the flag is set,
        if (fv_hold_exp) fv_exit(FV_ABORT_HOLE);   // and a flag set at any moment of this pass ends the arm in it
    }
}
#endif

#endif /* FV_RACE_HOST || (DIAG_BUILD && DIAG_FV) */
