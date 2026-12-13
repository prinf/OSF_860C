// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop.h - the current loop's rules (L1): ONE C for the firmware and the desk model (tools/foc_host/drive.c compiles
 * loop_rules.c as it is). Design: ebike-docs active/best-assist/3-real-foc.md sections 2-3 (row 6's outcome),
 * research/foc/l1-loop-image-decisions-2026-12-12.md and its read (fable-read-l1-decisions-2026-12-12.md).
 *
 * BORDERS. This unit owns: the governor, the speed cap, the fall rate of Iq, the bounded bus term, the stop's hold, the
 * weakening's Id integrator. It calls nothing (no peripheral, no other unit, no division but in loop_par_init and two a
 * ms). It is called by: the 1 kHz pass (loop_ms), the hall edge's context (loop_turn_push), the fast pass
 * (loop_iq_step, loop_id_step). It acts on nothing itself: its outputs are numbers the caller applies (acting) or records (shadow).
 *
 * UNITS: speed erps x 256 ("q8"), current mA, voltage mV, factor x 4096 ("q12"), time ms.
 */
#ifndef LOOP_H_
#define LOOP_H_

#include <stdint.h>

typedef struct {                // fixed for a power-on; loop_par_init fills the derived fields
    int32_t r_mohm, l_uh, psi_uwb, vdt_mv, budget_ma, vpd_q24;
    int32_t gov_over_q8;        // the governor's factor is 0 this far over its reference (20 erps)
    int32_t gov_width_q8;       // ... and 1 this much under that (10 erps): the fade is ref + 10 .. ref + 20
    int32_t up_q8;              // the follower's and the cranks' rise a ms (200 erps/s)
    int32_t crank_up_q8;        // the cranks' rise a ms (as up_q8; the desk's control crankfast sets it high)
    int32_t back_q12;           // the factor's return a ms (1 / 50 ms)
    int32_t stop_q8;            // under this speed: the bus term is 0, the hold counts (30 erps)
    int32_t hold_ms;            // the hold under stop_q8 before the timers stop (50 ms)
    int32_t line_mv;            // the bus term's line over the pack's reading at the first enable (1.5 V)
    int32_t floor_max_ma;       // the bus term's reach (2 A)
    int32_t fall_x10;           // the fall rate's share of speed x flux / L, x 10 (8)
    int32_t bus_line_mv;        // the open bridge's bus limit for the cap (57 V)
    int32_t fast_q16;           // the fast pass's share of a ms, x 65536 (9.52 kHz: 6881)
    // derived (loop_par_init)
    int32_t k_fstep;            // the fall a fast cycle, mA = (erps_q8 >> 2) x k_fstep >> 14
    int32_t k_vm;               // the reach at duty 255 x 0.97, mV = (vbus_mv / 2) x k_vm >> 15
    int32_t cap_den_uwb;        // flux - L x budget
    int32_t cap_bus_q8;         // the cap the bus line allows
    // the fast part's (loop_fast.c)
    int32_t frame_q16;          // the loop's frame against ISR0's angle, turns x 65536
    int32_t k_ts, k_lag;        // the angle the speed adds by the sample (26.25 us) and by the voltage's lag (1.5 T): q16 = e_q8 x k >> 16
    int32_t k_wl;               // speed x L, mV a mA x 65536 = (e_q8 >> 1) x k_wl >> 15
    int32_t k_wpsi;             // speed x flux, mV = (e_q8 >> 2) x k_wpsi >> 14
    int32_t vdt1_mv;            // the dead time's fundamental, 4 / pi x vdt
    int32_t k_r;                // R, mV a mA x 65536
    uint8_t clarke2_duty;       // over this duty: the two-phase Clarke
} loop_par_t;

typedef struct {                // the 1 kHz pass's inputs
    int32_t demand_ma;          // the push asked (>= 0); 0 = a stop (brake, feet, level 0, S)
    int32_t e_q8;               // the fast speed (the PLL's), >= 0
    int32_t crank_q8;           // the cranks' last reading as erps (x 2.52 a rpm)
    int32_t vbus_mv, vbus0_mv;  // the bus now; the pack's reading before the first enable
    int32_t iq_now_ma;          // the fast part's Iq command now (loop_iq_step's)
    uint8_t crank_new;          // 1: crank_q8 is a new reading (each 25 ms)
} loop_in_t;

typedef struct {                // the last six hall readings (one electrical turn)
    int32_t rd[6], sum;
    uint8_t i, n;
} loop_turn_t;

enum { LOOP_RUN, LOOP_FALL, LOOP_HOLD, LOOP_SHORT };

typedef struct {
    int32_t ref_q8, crank_q8, k_q12, cap_q8;
    int32_t iq_set_ma, fall_step_ma, floor_ma, id_ref_ma;
    int32_t id_gain_q16, v95_mv;  // the weakening's gain a fast cycle (mA a mV, x 65536) and its line (0.95 of the reach), set each ms
    int32_t vbf_mv8;            // the bus through 5 ms, mV x 8
    int32_t id_q8;              // the weakening's integrator, mA x 256 (id_ref_ma is its whole mA)
    int32_t under_ms;
    uint8_t state, crank_on;
} loop_t;

void loop_par_init(loop_par_t *p);                       // the derived fields; the rest set by the caller
void loop_par_nominal(loop_par_t *p);                    // loop_motor.h's motor and the rules' numbers, derived fields too
extern const loop_par_t loop_par_nominal_k;              // (what loop_par_nominal copies; loop_rules_test: = loop_par_init's)
void loop_start(loop_t *s, const loop_par_t *p, int32_t e_q8, int32_t vbus_mv);   // at each enable
void loop_turn_push(loop_turn_t *t, int32_t erps_q8);    // a hall reading
int32_t loop_turn_mean(const loop_turn_t *t, int32_t fallback_q8);
void loop_ms(loop_t *s, const loop_par_t *p, const loop_in_t *in, int32_t turn_q8);
// the fast part's Iq command: up at once to iq_set, down no faster than fall_step a fast cycle, never under 0; the bus
// term's floor under it
int32_t loop_iq_step(const loop_t *s, int32_t *iq_now_ma);
// the fast part's weakening (acting): Id down while the voltage asked is over 0.95 of the reach, back toward 0 under it
void loop_id_step(loop_t *s, const loop_par_t *p, int32_t v_ask_mv);

// ---- the fast part (loop_fast.c) ----
typedef struct {                // one cycle's readings, as ISR1 has them
    int32_t iu, iv, iw;         // the three currents, 15-bit counts (x 8 of 12-bit), offsets off, the mean NOT taken off
    uint16_t ang_q16;           // ISR0's angle of this cycle (ui16_angle_for_id_prev_q8_8)
    uint16_t lead_q16;          // ISR0's lead in force (ui16_lead_total_q8_8)
    uint8_t duty;               // ISR0's duty step this cycle
    int32_t e_q8;               // the PLL's speed, erps x 256, signed
    int32_t vbus_mv;
} loop_fast_in_t;

typedef struct {
    int32_t id_ma, iq_ma;       // the currents in the loop's frame
    int32_t vd_mv, vq_mv;       // the voltage applied, in that frame
    int32_t rd_mv, rq_mv;       // the residual: applied - (R + j w L) i - j w psi - the dead time
    uint8_t clarke;             // 0: three phases; 1, 2, 3: motor.c's cases (U V, U W, V W)
} loop_fast_out_t;

// the shadow's pass (every 16th cycle): no state, no integrator, acts on nothing
void loop_fast_shadow(const loop_par_t *p, const loop_fast_in_t *in, loop_fast_out_t *out);
// the table the Park reads: motor.c's sin_table (256 entries; entry i is sin(i / 256 turn))
extern const int16_t sin_table[256];

#endif
