#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""M22 mutation run: every mutation of the release regime (foc_rel.h) and its hooks (systick.c) must be KILLED by
rel_test, glue_rel_test or the store suites. Each mutation is applied to a copy of the sources (the repo is never touched); the two tests
are built from that copy and run. A mutation that does not compile is an error of this script, not a kill.
RELEASE.md section 5 item 5 (the 12 + "R on in a brake-held start"), the hub's additions of M22 ("the floor raises the
duty", "the brake zeroes r with the PWM on", "the timer counts progress passes"), and four of our own (marked +).
Usage: python3 mutate_rel.py [--jobs N]   (from tools/diag; exit 0 only when every mutation is killed)
       python3 mutate_rel.py --touched REF [--first-kill] [--list]   (tier 1, the hub 2026-12-10: select_touched)
M33 (commit 0): parallel. N workers (default: half the cores), each with its own clean copy of the sources under
~/.cache/osf-mutate/<run-id>/ (on disk: /tmp is a RAM tmpfs shared by every session; never inside the repo, so nothing
can be swept into a commit or a build). The copies are removed after a run in which every mutation is killed; otherwise
they are kept and their path is printed. The verdicts are printed in the table's order, by the same rule as before.
Every program a run starts has a time limit (TEST_LIMIT_S for a test, BUILD_LIMIT_S for a build): a mutant that loops
forever counts as caught by that test ("timed out"). Each program runs in its own process group, which is killed at
its limit and, for every program still running, when this script ends or is interrupted: nothing is left behind."""
import argparse, collections, concurrent.futures, os, queue, shutil, signal, subprocess, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import mut_all   # which tool mutates which file
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)

# the slowest test of the set took 0.41 s (tq_test) and a rebuild of all of them 5.3 s on 2026-12-07, alone on the
# machine; with every worker busy they take a few times that. The limits are wide on purpose: a limit hit means a loop
TEST_LIMIT_S = 60
BUILD_LIMIT_S = 300
BASELINE_LIMIT_S = 900

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))

# (name, file, [(old, new), ...]) - each old must occur exactly once
M = [
    ('floor applied in the brake branch', 'systick.c',
     [('!(cut_why & (FOC_REC_CUT_OTHER | FOC_REC_CUT_BRAKE))', '!(cut_why & (FOC_REC_CUT_OTHER))')]),
    ('floor applied in a fast-cut ms', 'systick.c',
     [('            if (!rel_cut\n#if TQ_LIM_ON', '            if (1\n#if TQ_LIM_ON')]),
    ('floor applied in the phase-estimate / low-voltage branch', 'systick.c',
     [('!(cut_why & (FOC_REC_CUT_OTHER | FOC_REC_CUT_BRAKE))', '!(cut_why & (FOC_REC_CUT_BRAKE))')]),
    ('zone test on the larger speed', 'foc_rel.h',
     [('uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;', 'uint32_t erps = (in->erps_f > in->erps) ? in->erps_f : in->erps;')]),
    ('Iq without the frame turn', 'foc_rel.h',
     [('iq -= ((int32_t) in->id * eps) >> 15;', '(void) eps;')]),
    ('Iq test dropped', 'foc_rel.h',
     [('(in->reading > in->target) && (iq > 0)) {', '(in->reading > in->target)) {')]),
    ("the step's cap dropped", 'foc_rel.h',
     [('if (st > FOC_REL_STEP) st = FOC_REL_STEP;\n        r -= (int32_t) st;', 'r -= (int32_t) st;')]),
    ('r allowed above 0', 'foc_rel.h',
     [('r += (int32_t) st;\n        if (r > 0) r = 0;', 'r += (int32_t) st;')]),
    ('back-rule sign', 'foc_rel.h',
     [('r += (int32_t) st;\n        if (r > 0) r = 0;', 'r -= (int32_t) st;\n        if (r > 0) r = 0;')]),
    ('the "no growth" gate dropped', 'systick.c',
     [('&& (foc_rel.r_q8_8 >= 0)            // reg-rel (M22): no growth', '&& 1            // reg-rel (M22): no growth')]),
    ('the ramp-up block dropped', 'systick.c',
     [('&& !(foc_rel.flags & FOC_REL_F_ACTIVE)      // reg-rel', '&& 1      // reg-rel')]),
    ('give-up at -25 deg dropped', 'foc_rel.h',
     [('{ r = FOC_REL_MIN; gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_min < 255u) s->gave_up_min++; }', '{ r = FOC_REL_MIN; }')]),
    ('the 1 s limit dropped', 'foc_rel.h',
     [('        if (hold >= FOC_REL_HOLD_PASSES) { gave', '        if (0 && (hold >= FOC_REL_HOLD_PASSES)) { gave')]),
    ('M30: R on for the power-on after a restart start', 'foc_rel.h',
     [('if (start == FOC_REL_START_RESTART) s->flags', 'if (0) s->flags')]),
    ('the floor raises the duty (hub)', 'foc_rel.h',
     [('if (duty <= fl) { *at_floor = 1u; return 0u; }', 'if (duty <= fl) { *at_floor = 1u; return (uint32_t) (duty - fl); }')]),
    ('the brake zeroes r with the PWM on (hub)', 'foc_rel.h',
     [('if (brake) return FOC_REL_FREEZE;', 'if (brake) return FOC_REL_ZERO;')]),
    ('the timer counts progress passes (hub)', 'foc_rel.h',
     [('if (zone && floored && !gave && !stepped && (', 'if (zone && floored && !gave && (')]),
    ('+ fw_wants gate dropped (give-back while r != 0)', 'systick.c',
     [('&& (foc_rel.r_q8_8 == 0)            // reg-rel (M22): no give-back', '&& 1            // reg-rel (M22): no give-back')]),
    ('M30: the start rule arms after any reset', 'foc_act.c',
     [('    if ((reset_reason & FOC_ACT_START_RSTSTAT_MASK) != FOC_ACT_START_POR) return FOC_ACT_START_RESTART;', '')]),
    ('+ r left out of the lead sum', 'systick.c',
     [('i32_lead_total_q8_8 += foc_rel.r_q8_8;', ';')]),
    ('+ the floor on the hall speed alone (hub 2026-12-06)', 'foc_rel.h',
     [('if ((vf < v) || (2u * v < vf)) v = vf;', '(void) vf;')]),
    ('the half-speed guard removed (hub 2026-12-06)', 'foc_rel.h',
     [('if ((vf < v) || (2u * v < vf)) v = vf;', 'if (vf < v) v = vf;')]),
    ('+ drive off walks back instead of zeroing', 'foc_rel.h',
     [('if (!enabled) return FOC_REL_ZERO;', 'if (!enabled) return FOC_REL_BACK;')]),
    # ---- M25: the trip page written whole with the page routine (diag_store.c)
    ('M25: the tail not filled at the seal', 'diag_store.c',
     [('            memset(t + DIAG_TRIP_BLOCKS * 16u, 0xFF, DIAG_PAGE_BYTES - DIAG_TRIP_BLOCKS * 16u);\n', '')]),
    ('M25: the release record not copied at the seal', 'diag_store.c',
     [('            diag_copy_stable(t + DIAG_TRIP_REL_OFFSET, DIAG_REL_BYTES, sizeof(foc_rel_t));\n', '')]),
    ('M25: the trip page only erased', 'diag_store.c',
     [('diag_flash_page(DIAG_TRIP_ADDR(sv->trip_place), sv->trip)', 'diag_flash_page(DIAG_TRIP_ADDR(sv->trip_place), 0)')]),
    ('M25: no new seal after a late trip', 'diag_store.c',
     [('            if (((const uint8_t *) sv->trip)[DIAG_TRIP_COUNT_OFFSET] != sv->trip_sealed) {', '            if (0) {')]),
    ('M25: the written count not cleared before the page', 'diag_store.c',
     [('                sv->trip_done = 0;                  // from here', '                // from here')]),
    ('M25 review m1: a trip before the page counted as written', 'diag_store.c',
     [('                        && (((const uint8_t *) sv->trip)[DIAG_TRIP_COUNT_OFFSET] == sv->trip_sealed)) {', '                        ) {')]),
    # (M25 review m3, the read-back of the records' copy (diag_copy_stable): no mutation - the host has no interrupt to tear it)
    # ---- the critique's must-fix list (hub rulings 2026-12-06)
    ('M1: the floor for a duty-target reason', 'systick.c',
     [('&& (!(cut_why & FOC_REC_CUT_DUTY_TARGET)', '&& (1')]),
    ('M1: the both-targets-0 case dropped', 'systick.c',
     [('|| ((ui8_controller_duty_cycle_target == 0) && (ui8_controller_adc_battery_current_target == 0)))) {', '|| 0)) {')]),
    ('M3: the target 0 not counted', 'foc_rel.h',
     [('((in->reading > in->target) || (in->target == 0u))) {', '(in->reading > in->target)) {')]),
    ('M3: a pass without the note resets the counter', 'foc_rel.h',
     [('} else if (!floored && (hold > 0u)) hold--;', '} else if (!floored) hold = 0;')]),
    ('M3: a pass without the note does not count down', 'foc_rel.h',
     [('} else if (!floored && (hold > 0u)) hold--;', '}')]),
    ('M3: a down step resets the counter', 'foc_rel.h',
     [('        stepped = 1;\n', '        stepped = 1; hold = 0;\n')]),
    ('M3/M4: not cleared at the time give-up', 'foc_rel.h',
     [('{ gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_time', '{ gave = FOC_REL_F_GAVE_UP; if (s->gave_up_time')]),
    ('M3: not cleared at the end of the event', 'foc_rel.h',
     [('{ gave = 0; hold = 0; }', '{ gave = 0; }')]),
    ('M4: the counter not closed at entry', 'foc_rel.h',
     [('if (hold >= FOC_REL_HOLD_PASSES) hold = FOC_REL_HOLD_PASSES - 1u;', ';')]),
    ('M5: the event under way does not keep the zone', 'foc_rel.h',
     [('|| ((s->r_q8_8 < 0) && (in->target == 0u) && (erps >= FOC_REL_ERPS_HOLD))', '|| 0')]),
    ('M5: kept in the zone whatever the target', 'foc_rel.h',
     [('(in->target == 0u) && (erps >= FOC_REL_ERPS_HOLD)', '(erps >= FOC_REL_ERPS_HOLD)')]),
    ('M5: kept in the zone without an event under way', 'foc_rel.h',
     [('((s->r_q8_8 < 0) && (in->target == 0u) && (erps', '((in->target == 0u) && (erps')]),
    ('M6: the target 0 walks back', 'foc_rel.h',
     [('return (target == 0u) ? FOC_REL_FREEZE : FOC_REL_BACK;', 'return FOC_REL_BACK;')]),
    ('M6: a target above 0 frozen too', 'foc_rel.h',
     [('return (target == 0u) ? FOC_REL_FREEZE : FOC_REL_BACK;', 'return FOC_REL_FREEZE;')]),
    ('M30: the start rule decides at the first pass', 'foc_act.c',
     [('        if (*passes < FOC_ACT_START_PASSES) return FOC_ACT_START_NONE;', '')]),
    ('start code: foc_act.start written every pass (not latched)', 'foc_act.c',
     [('    if (start == FOC_ACT_START_NONE) {\n        mode_raw = FOC_ACT_MODE_OFF;', '    if (in->start != FOC_ACT_START_NONE || start == FOC_ACT_START_NONE) {\n        mode_raw = FOC_ACT_MODE_OFF;')]),
    # ---- M26: the torque law, dry (tq_lim.h, its glue in systick.c, its record in diag_store.c)
    ('M26-M28: mode 4 accepted (above the image\'s top)', 'tq_lim.h',
     [('return (s->mode <= TQ_LIM_MODE_TOP) ? s->mode : TQ_LIM_MODE_OFF;', 'return (s->mode <= 4u) ? s->mode : TQ_LIM_MODE_OFF;')]),
    ('M26: a level above the compiled one accepted', 'tq_lim.h',
     [('((l > TQ_LIM_LEVEL_MAX) ? TQ_LIM_LEVEL_MAX : l)', 'l')]),
    ('M26: a gain under the minimum accepted', 'tq_lim.h',
     [('return (g < TQ_LIM_GAIN_MIN) ? TQ_LIM_GAIN_MIN :', 'return (0) ? TQ_LIM_GAIN_MIN :')]),
    ('M26: the edge on the larger speed', 'tq_lim.h',
     [('    uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;\n    if (erps < TQ_LIM_ERPS_IN)',
       '    uint32_t erps = (in->erps_f > in->erps) ? in->erps_f : in->erps;\n    if (erps < TQ_LIM_ERPS_IN)')]),
    ('M37m6: the pedal record\'s band edge', 'tq_lim.h',
     [('int16_t *m = (erps < TQ_LIM_AMP_ERPS)', 'int16_t *m = (erps <= TQ_LIM_AMP_ERPS)')]),
    ('M37M2: free_still never counted', 'tq_lim.h',
     [('        if ((since > TQ_PED_STILL_MS) && (r->free_still < 65535u)) r->free_still++;', '        (void) since;')]),
    ('M37M2: free_still at 250 ms', 'tq_lim.h',
     [('        if ((since > TQ_PED_STILL_MS) && (r->free_still < 65535u))', '        if ((since >= TQ_PED_STILL_MS) && (r->free_still < 65535u))')]),
    ('M37M2: free_still not saved', 'tq_lim.h',
     [('#define TQ_PED_RECORD_BYTES     32u', '#define TQ_PED_RECORD_BYTES     30u')]),
    ('M37M2: form 0x33 kept', 'diag_store.h',
     [('#define DIAG_TRIP_TQ_FORM    0x36u', '#define DIAG_TRIP_TQ_FORM    0x33u')]),
    ('M37M2: the decoder calls nothing measured a pass', 'tools/diag/decode.py',
     [('after = "yes" if chances and free_still else ("NOT MEASURED" if chances', 'after = "yes" if chances else ("NOT MEASURED" if chances')]),
    ('M37m6: the decoder\'s 3 % edge', 'tools/diag/decode.py',
     [('ped_down * 100 < 3 * ped_in', 'ped_down * 100 <= 3 * ped_in')]),
    ('M37m6: the decoder\'s 250 ms edge', 'tools/diag/decode.py',
     [('after the last crank edge", hold <= 250, after)', 'after the last crank edge", hold < 250, after)')]),
    ('M26: the edge without its band (out at 220)', 'tq_lim.h',
     [('else if (erps >= TQ_LIM_ERPS_OUT) f &= ~TQ_LIM_F_BELOW_EDGE;', 'else f &= ~TQ_LIM_F_BELOW_EDGE;')]),
    ("M26: in force in R's zone / while R is active", 'tq_lim.h',
     [('\n        && !(in->rel_flags & TQ_LIM_REL_OUT);', ';')]),
    ('M26: in force with the brake', 'tq_lim.h',
     [('in->enabled && !in->brake && in->duty_top', 'in->enabled && in->duty_top')]),
    ('M26: no amplitude below 50 erps', 'tq_lim.h',
     [('if (erps < TQ_LIM_AMP_ERPS) {', 'if (0) {')]),
    ('M26: not fresh gives no limit instead of the kept step', 'tq_lim.h',
     [('step = s->step;                         // the last step kept', 'step = TQ_LIM_NO_LIMIT;                 // the last step kept')]),
    ('M26: the trip window one pass short', 'tq_lim.h',
     [('if (trip && (since <= TQ_LIM_TRIP_PASSES)', 'if (trip && (since < TQ_LIM_TRIP_PASSES)')]),
    ('M26: mode 0 computes and counts', 'tq_lim.h',
     [('if (mode == TQ_LIM_MODE_OFF) {              // nothing computed', 'if (0) {              // nothing computed')]),
    ('M26 glue: riding modes 6 ... 9 accepted', 'systick.c',
     [('(rm <= HYBRID_ASSIST_MODE)', '(rm <= CHAIN_LUBE_MODE)')]),
    ('M26 glue: the testing mode not excluded', 'systick.c',
     [('    in.mode_ok = (uint8_t) tq_lim_mode_ok();', '    in.mode_ok = 1u;')]),     # (M29: the gate shared, tq_lim_mode_ok)
    ('M26 glue: the duty target not tested', 'systick.c',
     [('in.duty_top = (ui8_controller_duty_cycle_target == ui8_pwm_duty_cycle_max);', 'in.duty_top = 1;')]),
    ("M26 glue: R's flags not passed", 'systick.c',
     [('in.rel_flags = foc_rel.flags;', 'in.rel_flags = 0;')]),
    ('M26 glue: always fresh (the note)', 'systick.c',
     [('tq_lim_fresh = lead_trim_fresh;', 'tq_lim_fresh = 1;')]),
    ('M26 glue: always fresh (the pass)', 'systick.c',
     [('uint32_t fresh = tq_lim_fresh;', 'uint32_t fresh = 1;')]),
    ('M26 glue: the hall speed as the filtered speed', 'systick.c',
     [('uint32_t erps_f = (uint32_t) clamp32(i32_pll_velocity_filt_q8_8X1024 / LEAD_TRIM_VEL_PER_ERPS, 0, 65535);', 'uint32_t erps_f = ui16_motor_speed_erps;')]),
    ('M26 glue: the pass not called', 'systick.c',
     [('        tq_lim_pass();                  // M26', '        // M26')]),
    ('M26 store: the page not saved for the law alone', 'diag_store.c',
     [('            rel_passes |= tq_lim.in_force;\n', '')]),
    ('M26 store: the record not copied at the seal', 'diag_store.c',
     [('            diag_copy_stable(t + DIAG_TRIP_TQ_OFFSET, DIAG_TQ_BYTES, TQ_LIM_RECORD_BYTES);', '')]),
    ('M26 store: the checksum not continued over the record', 'diag_store.c',
     [('rec, DIAG_TRIP_REC_BYTES);', 'rec, FOC_REL_RECORD_BYTES);')]),
    # ---- M27: the law acting (tq_lim.h: ACT, the agreed hook's down-step, the feed-forward; systick.c: the hooks, the gates)
    ('M27: ACT in dry mode too', 'tq_lim.h',
     [('if (in_force && (mode >= TQ_LIM_MODE_ACT)) f |= TQ_LIM_F_ACT;', 'if (in_force) f |= TQ_LIM_F_ACT;')]),
    ('M27: the law alone ramps down faster than today (uncapped)', 'tq_lim.h',
     [('return (other || (want > today)) ? today : want;', 'return other ? today : want;')]),
    ('M27: the law beside another reason sets the step', 'tq_lim.h',
     [('return (other || (want > today)) ? today : want;', 'return (want > today) ? today : want;')]),
    # M32: holding = acting AND step <= 0 (M27 had acting AND binding)
    ('M32: M27\'s rule back (held while binding under the level)', 'tq_lim.h',
     [('return (s->flags & TQ_LIM_F_ACT) && (s->step <= 0);', 'return (s->flags & (TQ_LIM_F_ACT | TQ_LIM_F_BIND)) == (TQ_LIM_F_ACT | TQ_LIM_F_BIND);')]),
    ('M32: held at step <= 0 in dry mode too', 'tq_lim.h',
     [('return (s->flags & TQ_LIM_F_ACT) && (s->step <= 0);', 'return (s->flags & TQ_LIM_F_IN_FORCE) && (s->step <= 0);')]),
    ('M32: held only over the level (step < 0)', 'tq_lim.h',
     [('return (s->flags & TQ_LIM_F_ACT) && (s->step <= 0);', 'return (s->flags & TQ_LIM_F_ACT) && (s->step < 0);')]),
    ('M32: held up to step 1', 'tq_lim.h',
     [('return (s->flags & TQ_LIM_F_ACT) && (s->step <= 0);', 'return (s->flags & TQ_LIM_F_ACT) && (s->step <= 1);')]),
    ('M27: the duty controller takes the dry step', 'tq_lim.h',
     [('return (s->flags & TQ_LIM_F_ACT) ? (int32_t) s->step : TQ_LIM_NO_LIMIT;', 'return (s->flags & TQ_LIM_F_IN_FORCE) ? (int32_t) s->step : TQ_LIM_NO_LIMIT;')]),
    ('M27 FF: any path byte above 1 is path 2', 'tq_lim.h',
     [('return (s->path == TQ_LIM_PATH_FF) ? TQ_LIM_PATH_FF : TQ_LIM_PATH_RAMP;', 'return (s->path >= TQ_LIM_PATH_FF) ? TQ_LIM_PATH_FF : TQ_LIM_PATH_RAMP;')]),
    ('M27 FF: k not bounded at the read', 'tq_lim.h',
     [('return (s->ff_k > TQ_LIM_FF_K_MAX) ? TQ_LIM_FF_K_MAX : s->ff_k;', 'return s->ff_k;')]),
    ('M27 FF: the per-pass bound not bounded at the read', 'tq_lim.h',
     [('return ((s->ff_max > TQ_LIM_FF_MAX_MAX) ? TQ_LIM_FF_MAX_MAX : s->ff_max) * 32u;', 'return s->ff_max * 32u;')]),
    ('M27 FF: a rise counts as a fall', 'tq_lim.h',
     [('uint32_t fall = (in->spd_prev > spd) ? in->spd_prev - spd : 0u;', 'uint32_t fall = (in->spd_prev > spd) ? in->spd_prev - spd : spd - in->spd_prev;')]),
    ('M27 FF: no band (at any q)', 'tq_lim.h',
     [('\n                && ((int32_t) s->q >= ((int32_t) level - (int32_t) (((level >> 1) < TQ_LIM_FF_BAND) ? (level >> 1) : TQ_LIM_FF_BAND)) * 8)) {', ') {')]),
    ('M27 FF: the band dropped (only at q >= level)', 'tq_lim.h',
     [('((int32_t) level - (int32_t) (((level >> 1) < TQ_LIM_FF_BAND) ? (level >> 1) : TQ_LIM_FF_BAND)) * 8)', '((int32_t) level) * 8)')]),
    ('M27 FF: not bounded per pass', 'tq_lim.h',
     [('            if (ff > lim) ff = lim;\n', '')]),
    ('M27 FF: in dry mode too', 'tq_lim.h',
     [('if ((f & TQ_LIM_F_ACT) && (tq_lim_path(s) == TQ_LIM_PATH_FF) && fall', 'if ((f & TQ_LIM_F_IN_FORCE) && (tq_lim_path(s) == TQ_LIM_PATH_FF) && fall')]),
    ('M27 FF: on path 1 too', 'tq_lim.h',
     [('if ((f & TQ_LIM_F_ACT) && (tq_lim_path(s) == TQ_LIM_PATH_FF) && fall', 'if ((f & TQ_LIM_F_ACT) && fall')]),
    ('M27 FF: passes not counted', 'tq_lim.h',
     [('                if (s->ff_passes < 65535u) s->ff_passes++;\n', '')]),
    ('M27 FF: duty taken not counted', 'tq_lim.h',
     [('                s->ff_taken += ff;\n', '')]),
    ('M27 FF: kept from the last pass in mode 0', 'tq_lim.h',
     [('        s->since_bind = 255u;\n        s->ff_due = 0;', '        s->since_bind = 255u;')]),
    ('M27: fall_max counted without binding', 'tq_lim.h',
     [('            if (fall > s->fall_max) s->fall_max = (uint8_t) fall;\n        }', '        }\n        if (fall > s->fall_max) s->fall_max = (uint8_t) fall;')]),
    ('M27 hook: the law not a ramp-down reason', 'systick.c',
     [('            || (tq_step < 0)                // M27', '            // M27')]),
    ("M27 hook: R's floor entered for the law alone", 'systick.c',
     [('                    && !((tq_step < 0) && (cut_why == 0u))  // M27', '                    // M27')]),
    ('M27 hook: the law\'s ramp-down not taken', 'systick.c',
     [('ui16_ramp_down_step = (uint16_t) tq_lim_down(ui16_ramp_down_step, tq_step, cut_why != 0u);', '(void) 0;')]),
    ('M27 hook: acted not counted on a ramp-down', 'systick.c',
     [('                if (cut_why == 0u) tq_lim.acted++;\n', '')]),
    ('M27 hook: the up-step not limited', 'systick.c',
     [('if (tq_step < (int32_t) up) {   // M27', 'if (0) {   // M27')]),
    ('M27 hook: step 0 ramps up anyway', 'systick.c',
     [('if (up) {                       // step 0', 'if (1) {                       // step 0')]),
    ('M27 gate: field weakening grows while the law holds', 'systick.c',
     [('                && !tq_lim_holding(&tq_lim)         // M27 / M32: no growth', '                // M27 / M32: no growth')]),
    ('M27 gate: the regulator gives back while the law holds', 'systick.c',
     [('            && !tq_lim_holding(&tq_lim)         // M27 / M32: no give-back', '            // M27 / M32: no give-back')]),
    ('M27 FF hook: not applied', 'systick.c',
     [('        if (ff) {\n            tq_lim.ff_due = 0;', '        if (0) {\n            tq_lim.ff_due = 0;')]),
    ('M27 FF hook: not taken once (applied every ms)', 'systick.c',
     [('            tq_lim.ff_due = 0;\n            ui16_g_duty_cycle', '            ui16_g_duty_cycle')]),
    ('M27 glue: the previous speed not kept', 'systick.c',
     [('    tq_lim_spd_prev = (uint8_t) ((erps_f > 255u) ? 255u : erps_f);\n', '')]),
    ('M27 boot: level 700 at power-on', 'systick.c',
     [('tq_lim.level = TQ_LIM_LEVEL_MAX;        // 900 counts', 'tq_lim.level = 700u;        // 900 counts')]),
    ('M27 boot: path 2 at power-on', 'systick.c',
     [('tq_lim.path = TQ_LIM_PATH_RAMP;         // M27', 'tq_lim.path = TQ_LIM_PATH_FF;         // M27')]),
    # ---- M28: mode 3, the torque throttle (tq_lim.h: the lever's position, the curve, the demand, the start value;
    # systick.c: the inputs, the start value in the duty controller). No mutation for: the lever's bottom as raw < lo (equal
    # at raw == lo: both 0); a poked demand above 256 (it always falls to the curve's value). (Review m1's floor test: no mutation - "cut_why != 0"
    # and the new form differ only when the battery reason vanishes between two reads, an interrupt the host has not.)
    ('M28: mode 3 read as off', 'tq_lim.h',
     [('#define TQ_LIM_MODE_TOP         3u', '#define TQ_LIM_MODE_TOP         2u')]),
    ('M28: mode 3 in force without the lever in command', 'tq_lim.h',
     [('            if (!ped) in_force = 0;                     // the virtual throttle', '            (void) 0;                     // the virtual throttle')]),
    ('M28: mode 3 does not act (dry)', 'tq_lim.h',
     [('if (in_force && (mode >= TQ_LIM_MODE_ACT)) f |= TQ_LIM_F_ACT;', 'if (in_force && (mode == TQ_LIM_MODE_ACT)) f |= TQ_LIM_F_ACT;')]),
    ('M28: the level not scaled', 'tq_lim.h',
     [('        uint32_t lev = in->thr_cmd ? ((level * dem) >> 8) : 0u;', '        uint32_t lev = in->thr_cmd ? level : 0u;')]),
    ('M28: the rise not limited', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;', '            else if (in_force) dem = y;')]),
    ('M28: the fall limited too', 'tq_lim.h',
     [('            if (y <= dem) dem = y;\n', '            if (y <= dem) dem = ((dem - y) > r) ? dem - r : y;\n')]),
    ('M28: the demand kept out of command', 'tq_lim.h',
     [('            dem = (q > 0) ? (((uint32_t) q << 5) / level) : 0u;      // (q <= 32767: no overflow)',
       '            dem = s->thr_dem; (void) q;')]),     # (M31b: retargeted - since M4 the '= 0' initialiser is dead, the mutant equivalent)
    ('M28: thr_on not counted', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (in_force && (s->thr_on < 65535u)) s->thr_on++;\n', '            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n')]),   # (M41: anchored on M28's line)
    ('M28: thr_on wraps', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (in_force && (s->thr_on < 65535u)) s->thr_on++;', '            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (in_force) s->thr_on++;')]),
    ('M28 lever: no top dead zone', 'tq_lim.h',
     [('uint32_t top = (hi - lo) - ((hi - lo) >> 6);', 'uint32_t top = (hi - lo);')]),
    ('M28 lever: no span guard', 'tq_lim.h',
     [('    if (hi < lo + 64u) return 0u;\n', '    if (hi <= lo) return 0u;\n')]),
    ('M28 lever: min and max swapped', 'tq_lim.h',
     [('tq_lim_thr_pos(in->thr_raw, in->thr_lo, in->thr_hi)', 'tq_lim_thr_pos(in->thr_raw, in->thr_hi, in->thr_lo)')]),
    ('M28 lever: the 8-bit reading', 'tq_lim.h',
     [('tq_lim_thr_pos(in->thr_raw, in->thr_lo, in->thr_hi)', 'tq_lim_thr_pos((in->thr_raw >> 2) << 2, in->thr_lo, in->thr_hi)')]),
    ('M28 curve: linear', 'tq_lim.h',
     [('tq_lim_thr_curve(tq_lim_thr_pos(in->thr_raw, in->thr_lo, in->thr_hi), tq_lim_thr_half(s))', 'tq_lim_thr_pos(in->thr_raw, in->thr_lo, in->thr_hi)')]),
    ('M28 curve: the control point at 2h (a wrong coefficient)', 'tq_lim.h',
     [('uint32_t a = half * 4u - 256u;', 'uint32_t a = half * 2u;')]),
    ('M28 curve: half not bounded above (regressive accepted)', 'tq_lim.h',
     [('((v > TQ_LIM_THR_HALF_MAX) ? TQ_LIM_THR_HALF_MAX : v)', 'v')]),
    ('M28 curve: half not bounded below', 'tq_lim.h',
     [('return (v < TQ_LIM_THR_HALF_MIN) ? TQ_LIM_THR_HALF_MIN :', 'return (0) ? TQ_LIM_THR_HALF_MIN :')]),
    ('M28: rise 0 accepted (the demand stuck)', 'tq_lim.h',
     [('return (v < TQ_LIM_THR_RISE_MIN) ? TQ_LIM_THR_RISE_MIN :', 'return (0) ? TQ_LIM_THR_RISE_MIN :')]),
    ('M28: rise not bounded above', 'tq_lim.h',
     [('((v > TQ_LIM_THR_RISE_MAX) ? TQ_LIM_THR_RISE_MAX : v)', 'v')]),
    # ---- M29 item 2 (review M1 / M2 of M28): the start value from the mode byte, the lever's bit and mode 2's setting
    ('M29 start: mode 3 jumps to 30 again', 'tq_lim.h',
     [('return ((thr_cmd & 1u) || ped) ? ((start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX) : TQ_LIM_START_TODAY;', 'return TQ_LIM_START_TODAY;')]),
    ('M29 start: mode 3 without the lever also none', 'tq_lim.h',
     [('return ((thr_cmd & 1u) || ped) ? ((start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX) : TQ_LIM_START_TODAY;', 'return (start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX;')]),
    ('M29 start: bit 1 (the working copy) read as the command', 'tq_lim.h',
     [('return ((thr_cmd & 1u) || ped) ? ((start3', 'return ((thr_cmd & 3u) || ped) ? ((start3')]),
    ('M29 start: the raw mode byte (5 = 3 + 2 ... read as mode 3 via & 3)', 'tq_lim.h',
     [('    uint32_t m = tq_lim_mode(s);\n    if (!mode_ok)', '    uint32_t m = s->mode & 3u;\n    if (!mode_ok)')]),
    ('M29 start: the lowered value from the last pass\'s ACT (257\'s form)', 'tq_lim.h',
     [('return ((thr_cmd & 1u) || ped) ? ((start3', 'return (((thr_cmd & 1u) || ped) && (s->flags & TQ_LIM_F_ACT)) ? ((start3')]),
    ('M29 start: mode 2\'s setting not bounded', 'tq_lim.h',
     [('    if (m == TQ_LIM_MODE_ACT) return (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;', '    if (m == TQ_LIM_MODE_ACT) return s->start2;')]),
    ('M29 start: mode 2\'s setting ignored', 'tq_lim.h',
     [('    if (m == TQ_LIM_MODE_ACT) return (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;', '    if (m == TQ_LIM_MODE_ACT) return TQ_LIM_START_TODAY;')]),
    ('M29 start: mode 2\'s setting in mode 1 too', 'tq_lim.h',
     [('    if (m == TQ_LIM_MODE_ACT) return (s->start2', '    if ((m == TQ_LIM_MODE_ACT) || (m == TQ_LIM_MODE_DRY)) return (s->start2')]),
    ('M28 glue: the working bit read as the command', 'systick.c',
     [('in.thr_cmd = tq_lim_thr_cmd & 1u;', 'in.thr_cmd = tq_lim_thr_cmd;')]),
    ('M28 glue: the lever min not wired', 'systick.c',
     [('    in.thr_lo = ui8_throttle_min;\n', '    in.thr_lo = 46;\n')]),
    ('M28 glue: the lever max not wired', 'systick.c',
     [('    in.thr_hi = ui8_throttle_max;\n', '    in.thr_hi = 184;\n')]),
    ('M28 glue: the reading not wired', 'systick.c',
     [('    in.thr_raw = ui16_adc_throttle;\n', '    in.thr_raw = 736;\n')]),
    ('M29 hook: the start value ignored (30 always)', 'systick.c',
     [('            if (temp_duty < start) {\n                temp_duty = start;', '            if (temp_duty < (PWM_DUTY_CYCLE_STARTUP << 8)) {\n                temp_duty = PWM_DUTY_CYCLE_STARTUP << 8;')]),
    ('M29 hook: the lever\'s working copy handed to the start rule', 'systick.c',
     [('tq_lim_start(&tq_lim, tq_lim_thr_cmd, z_tq_start3', 'tq_lim_start(&tq_lim, tq_lim_thr_cmd >> 1, z_tq_start3')]),
    ('M29 boot: curve 96 at power-on (M28\'s, not linear)', 'systick.c',
     [('tq_lim.thr_half = TQ_LIM_THR_HALF_DEFAULT;', 'tq_lim.thr_half = 96u;')]),
    ('M29 boot: mode 2\'s start value 0 at power-on (not today\'s)', 'systick.c',
     [('    tq_lim.start2 = TQ_LIM_START_TODAY;', '    tq_lim.start2 = 0u;')]),
    ('M28 boot: rise 64 at power-on', 'systick.c',
     [('tq_lim.thr_rise = TQ_LIM_THR_RISE_DEFAULT;', 'tq_lim.thr_rise = 64u;')]),
    # ---- M29 item 4 (the M28 review's minors)
    ('M29 m1: the feed-forward band 100 at every level again', 'tq_lim.h',
     [('(int32_t) (((level >> 1) < TQ_LIM_FF_BAND) ? (level >> 1) : TQ_LIM_FF_BAND)', '(int32_t) TQ_LIM_FF_BAND')]),
    ('M29 m1: the band level / 2 at every level', 'tq_lim.h',
     [('(int32_t) (((level >> 1) < TQ_LIM_FF_BAND) ? (level >> 1) : TQ_LIM_FF_BAND)', '(int32_t) (level >> 1)')]),
    ('M29 m3: the demand rises out of force', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;', '            else dem = ((y - dem) > r) ? dem + r : y;')]),
    ('M29 m3: the demand reset out of force (not held)', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;', '            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (!in_force) dem = 0;')]),
    ('M29 m3: thr_on counts out of force', 'tq_lim.h',
     [('            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (in_force && (s->thr_on < 65535u)) s->thr_on++;', '            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;\n            if (s->thr_on < 65535u) s->thr_on++;')]),
    # ---- M29 (S1): the stall rule as I^2 x t (tq_lim.h; ebike_app.c's wiring is checked by its text in make test)
    ('M29 S1: the floor counts (>=)', 'tq_lim.h',
     [('    uint32_t grow = slow && (a2 > TQ_STALL_FLOOR2);', '    uint32_t grow = slow && (a2 >= TQ_STALL_FLOOR2);')]),
    ('M29 S1: the floor 200', 'tq_lim.h',
     [('#define TQ_STALL_FLOOR          250u', '#define TQ_STALL_FLOOR          200u')]),
    ('M29 S1: no speed gate', 'tq_lim.h',
     [('    uint32_t grow = slow && (a2 > TQ_STALL_FLOOR2);', '    uint32_t grow = (a2 > TQ_STALL_FLOOR2);')]),
    ('M29 S1: Iq only', 'tq_lim.h',
     [('    uint32_t a2 = ((uint32_t) (id * id) + (uint32_t) (iq * iq)) >> 6;', '    uint32_t a2 = ((uint32_t) (iq * iq)) >> 6;')]),
    ('M29 S1: the raw scale (x 8) dropped', 'tq_lim.h',
     [('(uint32_t) (iq * iq)) >> 6;    // counts^2', '(uint32_t) (iq * iq)) >> 3;    // counts^2')]),
    ('M29 S1: no decay', 'tq_lim.h',
     [('        sum = (sum > TQ_STALL_RATE) ? sum - TQ_STALL_RATE : 0u;', '        ;')]),
    ('M29 S1: reset at rest (not decay)', 'tq_lim.h',
     [('        sum = (sum > TQ_STALL_RATE) ? sum - TQ_STALL_RATE : 0u;', '        sum = 0u;')]),
    ('M29 S1: decay at half the rate', 'tq_lim.h',
     [('        sum = (sum > TQ_STALL_RATE) ? sum - TQ_STALL_RATE : 0u;', '        sum = (sum > TQ_STALL_RATE / 2u) ? sum - TQ_STALL_RATE / 2u : 0u;')]),
    ('M29 S1: no top', 'tq_lim.h',
     [('        if (sum > TQ_STALL_SUM_MAX) sum = TQ_STALL_SUM_MAX;\n', '')]),
    ('M29 S1: fires one tick late', 'tq_lim.h',
     [('    if (grow && (sum >= tq_stall_secs(set)', '    if (grow && (sum > tq_stall_secs(set)')]),
    ('M29 S1: fires in a falling tick too', 'tq_lim.h',
     [('    if (grow && (sum >= tq_stall_secs(set)', '    if ((sum >= tq_stall_secs(set)')]),
    ('M29 S1: ticks a second 8', 'tq_lim.h',
     [('#define TQ_STALL_TICKS_S        10u', '#define TQ_STALL_TICKS_S        8u')]),
    ('M29 S1: setting 0 = off', 'tq_lim.h',
     [('    return (set < TQ_LIM_STALL_MIN) ? TQ_LIM_STALL_MIN :', '    return (set < TQ_LIM_STALL_MIN) ? 1000u :')]),
    ('M29 S1: no lower bound', 'tq_lim.h',
     [('    return (set < TQ_LIM_STALL_MIN) ? TQ_LIM_STALL_MIN :', '    return (set < TQ_LIM_STALL_MIN) ? set :')]),
    ('M29 S1: no upper bound', 'tq_lim.h',
     [(': ((set > TQ_LIM_STALL_MAX) ? TQ_LIM_STALL_MAX : set);', ': set;')]),
    ('M29 S1: clears the battery rule\'s E04 too', 'tq_lim.h',
     [('        if ((st->why == 1u) && released && motor_off) {', '        if (released && motor_off) {')]),
    ('M29 S1: clears with the command held', 'tq_lim.h',
     [('        if ((st->why == 1u) && released && motor_off) {', '        if ((st->why == 1u) && motor_off) {')]),
    ('M29 S1: clears with the motor on', 'tq_lim.h',
     [('        if ((st->why == 1u) && released && motor_off) {', '        if ((st->why == 1u) && released) {')]),
    ('M29 S1: a held tick does not restart the 3 s', 'tq_lim.h',
     [('        } else {\n            st->off = 0u;\n        }\n        return 0u;', '        }\n        return 0u;')]),
    ('M29 S1: clears after 2.9 s', 'tq_lim.h',
     [('#define TQ_STALL_CLEAR_TICKS    30u', '#define TQ_STALL_CLEAR_TICKS    29u')]),
    ('M29 S1: why not set', 'tq_lim.h',
     [('        st->why = 1u;\n        if (st->fired', '        if (st->fired')]),
    ('M29 S1: fired not counted', 'tq_lim.h',
     [('        if (st->fired < 255u) st->fired++;\n', '')]),
    ('M29 boot: the stall rule at 20 s', 'tq_lim.h',
     [('#define TQ_LIM_STALL_DEFAULT    8u', '#define TQ_LIM_STALL_DEFAULT    20u')]),
    # ---- M29 (S2, m6): mode 3's start value, and the riding modes
    ('M29 S2: start3 unbounded', 'tq_lim.h',
     [('((thr_cmd & 1u) || ped) ? ((start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX)', '((thr_cmd & 1u) || ped) ? start3')]),   # (M47: anchored on the images' branch, not TQ_LIM_EXCESS's)
    ('M29 S2: start3 bound 19', 'tq_lim.h',
     [('#define TQ_LIM_START3_MAX       18u', '#define TQ_LIM_START3_MAX       19u')]),
    ('M29 S2: start3 ignored (none)', 'tq_lim.h',
     [('((thr_cmd & 1u) || ped) ? ((start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX)', '((thr_cmd & 1u) || ped) ? 0u')]),   # (M47: anchored on the images' branch, not TQ_LIM_EXCESS's)
    ('M29 S2: start3 not wired', 'systick.c',
     [('tq_lim_start(&tq_lim, tq_lim_thr_cmd, z_tq_start3, tq_lim_mode_ok()', 'tq_lim_start(&tq_lim, tq_lim_thr_cmd, 0u, tq_lim_mode_ok()')]),
    ('M29 m6: no riding-mode gate on the start', 'tq_lim.h',
     [('    if (!mode_ok) return TQ_LIM_START_TODAY;\n', '')]),
    ('M29 m6: the gate not wired', 'systick.c',
     [('tq_lim_start(&tq_lim, tq_lim_thr_cmd, z_tq_start3, tq_lim_mode_ok() &&', 'tq_lim_start(&tq_lim, tq_lim_thr_cmd, z_tq_start3, 1u &&')]),
    ('M29 m6: the testing mode let through', 'systick.c',
     [('    return (ui8_test_mode_flag == NORMAL_RUNNING_MODE) && (rm >= POWER_ASSIST_MODE)', '    return (rm >= POWER_ASSIST_MODE)')]),
    ('M29 m6: walk (7) let through', 'systick.c',
     [('&& (rm <= HYBRID_ASSIST_MODE);\n}', '&& (rm <= WALK_ASSIST_MODE);\n}')]),
    # ---- M29 item 6: the graded phase-estimate ramp-down, DRY (tq_lim.h, systick.c, diag_store.c)
    ('M29 grade: at the limit counts', 'tq_lim.h',
     [('    if ((est <= lim) || (erps < TQ_GRADE_ERPS_MIN)) return today;', '    if ((est < lim) || (erps < TQ_GRADE_ERPS_MIN)) return today;')]),
    ('M29 grade: 50 erps excluded', 'tq_lim.h',
     [('    if ((est <= lim) || (erps < TQ_GRADE_ERPS_MIN)) return today;', '    if ((est <= lim) || (erps <= TQ_GRADE_ERPS_MIN)) return today;')]),
    ('M29 grade: no speed gate', 'tq_lim.h',
     [('    if ((est <= lim) || (erps < TQ_GRADE_ERPS_MIN)) return today;', '    if (est <= lim) return today;')]),
    ('M29 grade: gain unbounded', 'tq_lim.h',
     [('    return (g->gain > TQ_GRADE_GAIN_MAX) ? TQ_GRADE_GAIN_MAX : g->gain;', '    return g->gain;')]),
    ('M29 grade: no cap', 'tq_lim.h',
     [('    if (want > TQ_GRADE_STEP_MAX) want = (today > TQ_GRADE_STEP_MAX) ? today : TQ_GRADE_STEP_MAX;\n', '')]),
    ('M29 grade: the cap under today', 'tq_lim.h',
     [('want = (today > TQ_GRADE_STEP_MAX) ? today : TQ_GRADE_STEP_MAX;', 'want = TQ_GRADE_STEP_MAX;')]),
    ('M29 grade: the cap 541 (want over 540 kept)', 'tq_lim.h',
     [('    if (want > TQ_GRADE_STEP_MAX) want =', '    if (want > TQ_GRADE_STEP_MAX + 1u) want =')]),     # (the define itself is pinned at compile time)
    ('M29 grade: ms not counted', 'tq_lim.h',
     [('    if (g->ms_over != 0xFFFFFFFFu) g->ms_over++;', '')]),
    ('M29 grade: ms wraps', 'tq_lim.h',
     [('    if (g->ms_over != 0xFFFFFFFFu) g->ms_over++;', '    g->ms_over++;')]),
    ('M29 grade: largest over not kept', 'tq_lim.h',
     [('    if (over > g->over_max) g->over_max = (uint16_t) over;', '    g->over_max = (uint16_t) over;')]),
    ('M29 grade: largest step not kept', 'tq_lim.h',
     [('    if (want > g->step_max) g->step_max = (uint16_t) want;', '    g->step_max = (uint16_t) want;')]),
    ('M31 grade: dry again (the step not used)', 'systick.c',
     [('            ui16_ramp_down_step = (uint16_t) tq_grade_ms(&z_tq_grade,', '            (void) tq_grade_ms(&z_tq_grade,')]),
    ('M29 grade: the limit 187 fixed', 'systick.c',
     [('tq_grade_ms(&z_tq_grade, ui16_adc_motor_phase_current, ui16_adc_motor_phase_current_max,',
       'tq_grade_ms(&z_tq_grade, ui16_adc_motor_phase_current, 186u,')]),
    ('M31 grade: today = the configured step (the law and the probe ignored)', 'systick.c',
     [('ui16_motor_speed_erps, ui16_ramp_down_step,', 'ui16_motor_speed_erps, ui16_controller_duty_cycle_ramp_down_step,')]),
    # ---- M31b (review n1): the graded part gated out at and above the base speed
    ('M31b: no gate above the base speed', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if (0) {\n')]),
    ('M31b: the gate on the hall speed only', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if ((erps >= TQ_GRADE_BASE_ERPS) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n')]),
    ('M31b: the gate on the filtered speed only', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if ((vel_f >= TQ_GRADE_BASE_VEL) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n')]),
    ('M31b: the gate without R\'s flags (no hysteresis)', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if ((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) {\n')]),
    ('M31b: R\'s zone flag only (active ignored)', 'tq_lim.h',
     [('|| (rel_flags & TQ_GRADE_REL_FLAGS)) {', '|| (rel_flags & 0x01u)) {')]),    # (the constant is pinned at compile time: systick.c tq_grade_base_check)
    ('M31b: the edge one erps high', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if (((erps > TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n')]),
    ('M31b: the filtered edge one count high', 'tq_lim.h',
     [('    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n', '    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f > TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {\n')]),
    ('M31b: ms_above not counted', 'tq_lim.h',
     [('        if (g->ms_above != 0xFFFFu) g->ms_above++;\n', '')]),
    ('M31b: above the base speed not counted in ms_over', 'tq_lim.h',
     [('        if (g->ms_above != 0xFFFFu) g->ms_above++;\n', '        if (g->ms_above != 0xFFFFu) g->ms_above++;\n        return today;\n')]),
    ('M31b: the caller passes the hall speed as the filtered one', 'systick.c',
     [('                                                         i32_pll_velocity_filt_q8_8X1024, foc_rel.flags);',
       '                                                         (int32_t) ui16_motor_speed_erps * 67, foc_rel.flags);')]),
    # ---- M31 item 3 (M4): out of command the demand follows the present current
    ('M31 M4: the demand 0 out of command (the code until M30)', 'tq_lim.h',
     [('            dem = (q > 0) ? (((uint32_t) q << 5) / level) : 0u;', '            dem = 0u;')]),
    ('M31 M4: the share x 256 (q read as counts, not counts x 8)', 'tq_lim.h',
     [('            dem = (q > 0) ? (((uint32_t) q << 5) / level) : 0u;', '            dem = (q > 0) ? (((uint32_t) q << 8) / level) : 0u;')]),
    ('M31 M4: the share not capped at 256', 'tq_lim.h',
     [('            if (dem > 256u) dem = 256u;\n        }', '        }')]),
    ('M31 M4: a negative q not 0', 'tq_lim.h',
     [('            dem = (q > 0) ? (((uint32_t) q << 5) / level) : 0u;', '            dem = (((uint32_t) q << 5) / level) & 0x1FFu;')]),
    ('M31 grade: gain 0 acts (a step of 1 per overage)', 'tq_lim.h',
     [('    return (g->gain > TQ_GRADE_GAIN_MAX) ? TQ_GRADE_GAIN_MAX : g->gain;', '    return (g->gain > TQ_GRADE_GAIN_MAX) ? TQ_GRADE_GAIN_MAX : (g->gain | 1u);')]),
    ('M29 grade: the record not in the page', 'diag_store.c',
     [('            diag_copy_stable(t + DIAG_TRIP_GRADE_OFFSET, (const uint8_t *) &z_tq_grade, TQ_GRADE_RECORD_BYTES);    // M29 item 6\n', '')]),
    ('M29 grade: the page not written for it', 'diag_store.c',
     [('            rel_passes |= z_tq_grade.ms_over;', '')]),
    ('M29 grade: the form left 0x28', 'diag_store.h',
     [('#define DIAG_TRIP_TQ_FORM    0x32u', '#define DIAG_TRIP_TQ_FORM    0x31u')]),
    ('M30 latch: mode 1 latches too', 'tq_lim.h',
     [('    if (latch || (mode < TQ_LIM_MODE_ACT) || !bind_trip) return latch;', '    if (latch || (mode < TQ_LIM_MODE_DRY) || !bind_trip) return latch;')]),
    ('M30 latch (m30a): at the first trip after binding', 'tq_lim.h',
     [('#define TQ_LIM_LATCH_TRIPS      2u', '#define TQ_LIM_LATCH_TRIPS      1u')]),
    ('M30 latch (m30a): at a second trip that did not follow a binding pass', 'tq_lim.h',
     [('    if (latch || (mode < TQ_LIM_MODE_ACT) || !bind_trip) return latch;', '    if (latch || (mode < TQ_LIM_MODE_ACT)) return latch;')]),
    ('M30 latch (m30a): never', 'tq_lim.h',
     [('    return (trips_bind >= TQ_LIM_LATCH_TRIPS) ? TQ_LIM_LATCH_TRIP : 0u;', '    return 0u;')]),
    ('M30 latch (m30a M1): the stall E04 a trigger again', 'systick.c',
     [('tq_lim.trips_bind != bind_trips, tq_lim.trips_bind);', 'tq_lim.trips_bind != bind_trips || z_tq_stall.why, tq_lim.trips_bind | (z_tq_stall.why << 1));')]),
    ('M30 latch (m30a m9): the start-value rule sees a refused mode write', 'systick.c',
     [('tq_lim_mode_ok() && !z_tq_grade.tq_latch, tq_ped_dem != 0u) << 8;', 'tq_lim_mode_ok(), tq_ped_dem != 0u) << 8;')]),
    ('M30 latch (m30a m10): no page for the latch alone', 'diag_store.c',
     [('            rel_passes |= z_tq_grade.tq_latch;', '')]),
    ('M30 boot (m30a m8): limit-on acts after any reset', 'systick.c',
     [('    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT;', '    tq_lim.mode = TQ_LIM_MODE_ACT;')]),
    ('M30 latch: a link write used after it', 'systick.c',
     [('    if (z_tq_grade.tq_latch) tq_lim.mode = TQ_LIM_MODE_LATCHED;', '')]),     # (M49: the mode the latch writes, 0 without LATCH373)
    ('M30 latch: not kept for the power-on', 'systick.c',
     [('        z_tq_grade.tq_latch = (uint8_t) latch;', '        (void) 0;')]),
    ('M30 latch: mode 0 only from the next pass', 'systick.c',
     [('        z_tq_grade.tq_latch = (uint8_t) latch;\n        tq_lim.mode = TQ_LIM_MODE_LATCHED;', '        z_tq_grade.tq_latch = (uint8_t) latch;')]),
    ('M30 boot: limit-on starts in mode 1', 'systick.c',
     [('== FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT;', '== FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;')]),
    ('M30 boot: limit-on on path 1', 'systick.c',
     [('    tq_lim.path = TQ_LIM_PATH_FF;           //   path 2 (placeholder', '    tq_lim.path = TQ_LIM_PATH_RAMP;         //   path 2 (placeholder')]),
    ('M30 boot: limit-off starts acting', 'systick.c',
     [('#elif DIAG_TQ_BOOT\n    // M30 (T3), reg-rel-limit-on', '#elif 1\n    // M30 (T3), reg-rel-limit-on')]),
    ('M28 (T8): the feed-forward kept when the pass leaves force', 'tq_lim.h',
     [('    s->ff_due = (uint16_t) ff;                      // (<= 32 x 32 = 1024)', '    if (ff) s->ff_due = (uint16_t) ff;')]),
    ('M28 store: the form byte not written', 'diag_store.c',
     [('            t[DIAG_TRIP_TQ_OFFSET + TQ_LIM_RECORD_BYTES] = DIAG_TRIP_TQ_FORM;', '            (void) 0;')]),
    ('M30 rx[8]: 6 (cruise) accepted', 'ebike_app.c',
     [('<= (HYBRID_ASSIST_MODE - POWER_ASSIST_MODE))', '<= (CRUISE_MODE - POWER_ASSIST_MODE))')]),
    ('M30 rx[8]: 0 kept as it is (no range check below 1)', 'ebike_app.c',
     [('ui8_riding_mode_normal = ((uint8_t) (ui8_rx_riding_mode - POWER_ASSIST_MODE) <=', 'ui8_riding_mode_normal = ((uint8_t) (ui8_rx_riding_mode) <=')]),
    ('M30 status: REG 2 for a latch', 'systick.c',
     [('if (foc_act.latch || (start == FOC_ACT_START_RESTART)) b = 3u;', 'if (foc_act.latch || (start == FOC_ACT_START_RESTART)) b = 2u;')]),
    ('M30 status: REG 1 in any mode', 'systick.c',
     [('    else b = (armed && (foc_act.mode == FOC_ACT_MODE_ACT)) ? 1u : 0u;', '    else b = armed ? 1u : 0u;')]),
    ('M30 status: R_ON with an error state', 'systick.c',
     [('&& (ui8_m_system_state == 0u)) b |= 4u;', ') b |= 4u;')]),
    ('M30 status: TRIPS not stopped at 7', 'systick.c',
     [('    return b | (((t < 7u) ? t : 7u) << 3);', '    return b | ((t & 7u) << 3);')]),
    ('M30 status: tx[7] gets the REG bits', 'ebike_app.c',
     [('			ui8_tx_buffer[7] |= ui8_st & 0x38;', '			ui8_tx_buffer[7] |= ui8_st & 0x3F;')]),
    # ---- M33 (stage 1 of the capture retirement): every new line of reg-rel's diag.c / diag.h
    ('M33: the hook count 2', 'diag.h',
     [('#define DIAG_ISR_SAMPLES        1u', '#define DIAG_ISR_SAMPLES        2u')]),
    ('M33: the transient leaves the hook on', 'diag.c',
     [('    (void) mode; (void) I1; (void) I2; (void) I3;\n    diag_isr_mode = DIAG_ISR_OFF;', '    (void) mode; (void) I1; (void) I2; (void) I3;')]),
    ('M33: no re-arm of the index', 'diag.c',
     [('    if (diag_isr_mode == DIAG_ISR_OFF) diag_isr_idx = 0;', '    (void) 0;')]),
    ('M33: the re-arm not called', 'diag.c',
     [('#if DIAG_CAPTURE_RETIRED\n    diag_isr_rearm();\n#else', '#if DIAG_CAPTURE_RETIRED\n#else')]),
    ('M33: the Save asks for the capture', 'diag.c',
     [('const uint8_t do_cap = 0u;', 'const uint8_t do_cap = 1u;')]),
    ('M33: the Save passes the header again', 'diag.c',
     [('&diag_ride, 0, 0);', '&diag_ride, (diag_header_t *) (void *) diag_buf, 0);')]),
    ('M33: REST accepted', 'diag.c',
     [('        return ANS_ACCEPTED;\n#endif\n\n    case CMD_SAVE: {', '        return ANS_ACCEPTED;\n#else\n    case CMD_REST: return ANS_ACCEPTED;\n#endif\n\n    case CMD_SAVE: {')]),
    ('M33: CANCEL accepted', 'diag.c',
     [('        return ANS_ACCEPTED;\n#endif\n\n    default:', '        return ANS_ACCEPTED;\n#else\n    case CMD_CANCEL: return ANS_ACCEPTED;\n#endif\n\n    default:')]),
    ('M33: unknown commands accepted', 'diag.c',
     [('    default:                // M33: in reg-rel also REST, CAPTURE_NOW, ARM_START and CANCEL\n        return ANS_UNKNOWN;',
       '    default:                // M33: in reg-rel also REST, CAPTURE_NOW, ARM_START and CANCEL\n        return ANS_ACCEPTED;')]),
    ('M33: busy forgets a running save', 'diag.c',
     [('    return (st == ST_SAVING) || (diag_sv.phase != 0u);     // M33', '    return (st == ST_SAVING);     // M33')]),
    ('M33: P0 without the calibrated bit', 'diag.c',
     [('        v[9] = (int16_t) ((diag_sv.slot_valid[0] ? 0x08 : 0)\n            | ((hall_calib_state == HALL_CALIBRATED) ? 0x10 : 0)',
       '        v[9] = (int16_t) ((diag_sv.slot_valid[0] ? 0x08 : 0)')]),
    ('M33: P0 not cleared', 'diag.c',
     [('        // M33: no result: P0 is 0 but for its live bits 3-5, as before after a power-on without a capture\n        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 0;',
       '        // M33: no result: P0 is 0 but for its live bits 3-5, as before after a power-on without a capture\n        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 1;')]),
    # ---- the gen commit: byte 3 = the latest save number, 1 ... 255 cycling, 0 = none yet
    ('gen: 1 with no record yet', 'diag.c',
     [('    if (diag_sv.cur_place < 0) return 0u;', '    if (diag_sv.cur_place < 0) return 1u;')]),
    ('gen: the byte mod 256', 'diag.c',
     [('    x = (x & 0xFFFFu) + (x >> 16);      // <= 0x1FFFE', '    x = (x & 0xFFu) + 255u * (x > 1000000u);')]),
    ('gen: the top half not folded', 'diag.c',
     [('    x = (x & 0xFFFFu) + (x >> 16);      // <= 0x1FFFE', '    x = (x & 0xFFFFu);')]),
    ('gen: one fold of the bytes', 'diag.c',
     [('    x = (x & 0xFFu) + (x >> 8);         // <= 257', '')]),
    ('gen: no subtraction (0 ... 2 at a wrap)', 'diag.c',
     [('    if (x >= 255u) x -= 255u;', '')]),
    ('gen: 0 on a wrap (no + 1)', 'diag.c',
     [('    uint32_t x = diag_sv.gen[(uint8_t) diag_sv.cur_place] - 1u;', '    uint32_t x = diag_sv.gen[(uint8_t) diag_sv.cur_place] - 0u;')]),
    # ---- M34 commit 1: the pedals' demand in the law's level (tq_lim.h, systick.c, ebike_app.c)
    ('M34: no cap', 'tq_lim.h',
     [('        if (level > cap) level = cap;\n    }', '        ;\n    }')]),     # (M41: an empty statement, the lever's #if stays valid)
    ('M34: the cap flat at 500', 'tq_lim.h',
     [('#define TQ_LIM_CAP_SLOPE        7u', '#define TQ_LIM_CAP_SLOPE        0u')]),
    ('M34: the cap from 900', 'tq_lim.h',
     [('#define TQ_LIM_CAP_BASE         500u', '#define TQ_LIM_CAP_BASE         900u')]),
    ('M34: the cap on the hall speed alone', 'tq_lim.h',
     [('uint32_t cap = TQ_LIM_CAP_BASE + TQ_LIM_CAP_SLOPE * erps;', 'uint32_t cap = TQ_LIM_CAP_BASE + TQ_LIM_CAP_SLOPE * in->erps;')]),
    ('M34: the pedals only (the lever ignored)', 'tq_lim.h',
     [('        level = (ped > lev) ? ped : lev;', '        level = ped;')]),
    ('M34: the lever only (the pedals ignored)', 'tq_lim.h',
     [('        level = (ped > lev) ? ped : lev;', '        level = lev;')]),
    ('M34: the smaller of the two', 'tq_lim.h',
     [('        level = (ped > lev) ? ped : lev;', '        level = (ped < lev) ? ped : lev;')]),
    ('M34: the pedals not bounded by the level setting', 'tq_lim.h',
     [('        if (ped > level) ped = level;', '')]),
    ('M34: the pedals do not put the law in force', 'tq_lim.h',
     [('            if (!ped) in_force = 0;', '            in_force = 0;')]),
    ('M34: in force without any command', 'tq_lim.h',
     [('            if (!ped) in_force = 0;', '')]),
    ('M34: mode 1 records against the fixed level', 'tq_lim.h',
     [('    if ((mode == TQ_LIM_MODE_ACT_SCALED) || (mode == TQ_LIM_MODE_DRY)) {', '    if (mode == TQ_LIM_MODE_ACT_SCALED) {')]),
    ('M34: mode 2 on the pedals too', 'tq_lim.h',
     [('    if ((mode == TQ_LIM_MODE_ACT_SCALED) || (mode == TQ_LIM_MODE_DRY)) {', '    if (mode != TQ_LIM_MODE_OFF) {')]),
    ('M34: the start value without the pedals', 'tq_lim.h',
     [('return ((thr_cmd & 1u) || ped) ?', 'return ((thr_cmd & 1u)) ?')]),
    ('M34: the start value for the pedals in mode 2', 'tq_lim.h',
     [('    if (m == TQ_LIM_MODE_ACT) return (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;',
       '    if (m == TQ_LIM_MODE_ACT) return ped ? 0u : (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;')]),
    ('M34: the pass does not hand the demand over', 'systick.c',
     [('    in.ped_dem = tq_ped_dem;                    // M34', '    in.ped_dem = 0;                    // M34')]),
    ('M34: the start rule without the demand', 'systick.c',
     [('!z_tq_grade.tq_latch, tq_ped_dem != 0u) << 8;', '!z_tq_grade.tq_latch, 0u) << 8;')]),
    ('M34: the constant 5 % low', 'tq_lim.h',
     [('#define TQ_LIM_PED_K            330u', '#define TQ_LIM_PED_K            314u')]),
    ('M34: no clamp at 900', 'ebike_app.c',
     [('		if (ui32_ped_dem > TQ_LIM_LEVEL_MAX) ui32_ped_dem = TQ_LIM_LEVEL_MAX;', '')]),
    ('M34: the demand outside the cadence gate', 'ebike_app.c',
     [('	uint32_t ui32_ped_dem = 0;          // M34: 0 unless the cadence gate below lets the pedals assist',
       '	uint32_t ui32_ped_dem = ((uint32_t) ui8_riding_mode_parameter * ui16_adc_pedal_torque_delta * TQ_LIM_PED_K) >> 11;')]),
    ('M34: the demand not written', 'ebike_app.c',
     [('	tq_ped_dem = (uint16_t) ui32_ped_dem;   // M34: one store a cycle (the 200 Hz pass reads it)', '	(void) ui32_ped_dem;')]),
    ('M34: the demand kept outside Power mode', 'ebike_app.c',
     [('		if (ui8_riding_mode != POWER_ASSIST_MODE) tq_ped_dem = 0;     // M34: only Power mode\'s pedals ask the law', '')]),
    ('M34: the demand kept in the testing mode', 'ebike_app.c',
     [('		tq_ped_dem = 0;                 // M34\n', '')]),
    ('M34: the battery target touched', 'ebike_app.c',
     [('		if (ui32_ped_dem > TQ_LIM_LEVEL_MAX) ui32_ped_dem = TQ_LIM_LEVEL_MAX;',
       '		if (ui32_ped_dem > TQ_LIM_LEVEL_MAX) ui32_ped_dem = TQ_LIM_LEVEL_MAX;\n		ui8_pedal_cadence_RPM += (ui8_pedal_cadence_RPM < 80u);')]),
    # ---- M34 commit 2: the raised battery target (form B; tq_lim.h, systick.c, ebike_app.c)
    ('M34-2: the gate without the setting', 'tq_lim.h',
     [('    return (setting != 0u) && (s->mode', '    return (s->mode')]),
    ('M34-2: the gate in any mode', 'tq_lim.h',
     [('(s->mode == TQ_LIM_MODE_ACT_SCALED) && (latch == 0u)', '(latch == 0u)')]),
    ('M34-2: the gate in mode 2 too', 'tq_lim.h',
     [('(s->mode == TQ_LIM_MODE_ACT_SCALED) && (latch == 0u)', '(s->mode >= TQ_LIM_MODE_ACT) && (latch == 0u)')]),
    ('M34-2: the gate while latched', 'tq_lim.h',
     [('(s->mode == TQ_LIM_MODE_ACT_SCALED) && (latch == 0u) &&', '(s->mode == TQ_LIM_MODE_ACT_SCALED) &&')]),
    ('M34-2: the gate above the edge', 'tq_lim.h',
     [('(latch == 0u) && (s->flags & TQ_LIM_F_BELOW_EDGE)\n        && !(rel_flags', '(latch == 0u)\n        && !(rel_flags')]),
    ('M34-2: the gate with R in', 'tq_lim.h',
     [('\n        && !(rel_flags & TQ_LIM_REL_OUT);', ';')]),
    ('M34-2: the gate on R active only', 'tq_lim.h',
     [('        && !(rel_flags & TQ_LIM_REL_OUT);', '        && !(rel_flags & 2u);')]),
    ('M34-2: the raise without a pedal demand', 'ebike_app.c',
     [('	if (tq_ped_dem && tq_lim_raise_ok(', '	if (tq_lim_raise_ok(')]),
    ('M34-2: the raise replaces a larger target', 'ebike_app.c',
     [('			&& (z_tq_up_target > ui8_adc_battery_current_target)) {', '			) {')]),
    ('M34-2: the duty target not raised with it', 'ebike_app.c',
     [('		ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;     // (as Power mode does for any target above 0)\n', '')]),
    ('M34-2: the raise before the lever (2b)', 'ebike_app.c',
     [("	apply_ped_raise();                  // M34 commit 2: after the lever's comparison (2b), before the speed fade\n", ''), ('    switch (ui8_optional_ADC_function) {   //  received from display', '	apply_ped_raise();\n    switch (ui8_optional_ADC_function) {   //  received from display')]),
    ('M34-2: the raise not called', 'ebike_app.c',
     [("	apply_ped_raise();                  // M34 commit 2: after the lever's comparison (2b), before the speed fade\n", '')]),
    ('M34-2: the raise after the speed fade', 'ebike_app.c',
     [("	apply_ped_raise();                  // M34 commit 2: after the lever's comparison (2b), before the speed fade\n", ''), ('    apply_speed_limit();\n', '    apply_speed_limit();\n	apply_ped_raise();\n')]),
    ('M34-2: 80 rpm -> 81', 'tq_lim.h',
     [('#define TQ_PED_RAISE_RPM        80u', '#define TQ_PED_RAISE_RPM        81u')]),
    ('M34-2: 80 rpm -> 79', 'tq_lim.h',
     [('#define TQ_PED_RAISE_RPM        80u', '#define TQ_PED_RAISE_RPM        79u')]),
    ('M34-2: + 12 -> + 11', 'tq_lim.h',
     [('#define TQ_PED_RAISE_ADD        12u', '#define TQ_PED_RAISE_ADD        11u')]),
    ('M34-2: + 12 -> + 13', 'tq_lim.h',
     [('#define TQ_PED_RAISE_ADD        12u', '#define TQ_PED_RAISE_ADD        13u')]),
    ('M34-2: no ceiling at 80', 'ebike_app.c',
     [('				if (c > TQ_PED_RAISE_RPM) c = TQ_PED_RAISE_RPM;\n', '')]),
    ('M34-2: raised at every cadence', 'ebike_app.c',
     [('			if (c < TQ_PED_RAISE_RPM) {\n				c += TQ_PED_RAISE_ADD;', '			{\n				c += TQ_PED_RAISE_ADD;')]),
    ('M34-2: the cadence variable written (2a)', 'ebike_app.c',
     [('				c += TQ_PED_RAISE_ADD;', '				c += TQ_PED_RAISE_ADD; ui8_pedal_cadence_RPM = (uint8_t) c;')]),
    ('M34-2: no truncation to 16 bits', 'ebike_app.c',
     [('			uint16_t a = (uint16_t) t / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;', '			uint32_t a = t / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;')]),
    ('M34-2: no battery maximum on the raise', 'ebike_app.c',
     [('			z_tq_up_target = (a > ui8_adc_battery_current_max) ? ui8_adc_battery_current_max : (uint8_t) a;', '			z_tq_up_target = (uint8_t) a;')]),
    ('M34-2: the startup assist raised too', 'ebike_app.c',
     [('		if (ui8_startup_assist_flag || !ui8_cadence_real) {', '		if (!ui8_cadence_real) {')]),
    ('M34-2: the raise kept from an earlier cycle', 'ebike_app.c',
     [('	z_tq_up_target = 0;                 // M34 commit 2: the same\n', '')]),
    # ---- M35 review fixes (M1: a step and a Save page never in one pass; r3: a stray step byte)
    ('M35-r: a step while a Save runs', 'diag_math.c',
     [('        if (diag_save_running()) return;                    // review M35 M1: the run waits for the Save\n', '')]),
    ('M35-r: the step not marked', 'diag_math.c',
     [('        m->ran = 1;                                         // review M35 M1: no Save page in this pass (diag_task)\n', '')]),
    ('M35-r: a page allowed after a step', 'diag_math.c',
     [('    if (z_zmath.ran) { z_zmath.ran = 0; return 0u; }', '    z_zmath.ran = 0;')]),
    ('M35-r: diag_task without the gate', 'diag.c',
     [('    if (!diag_math_page_ok()) return;   // review M35 M1', '    (void) 0;   // review M35 M1')]),
    ('M35-r: a stray step byte run', 'diag_math.c',
     [('        if (m->step >= DM_GROUPS * DM_STEPS_PER_G) { m->state = DM_REFUSED; return; }   // review M35 r3: a stray step byte\n', '')]),
    # ---- M36: reg-rel-limit-rec's power-on state (mode 1, recording; glue_rel_boot1)
    ('M36: limit-rec acting at power-on', 'systick.c',
     [('FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;', 'FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT;')]),
    ('M36: limit-rec in mode 1 after any reset', 'systick.c',
     [('    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;', '    tq_lim.mode = TQ_LIM_MODE_DRY;')]),
    ('M36: limit-rec on path 2', 'systick.c',
     [('    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;\n    tq_lim.path = TQ_LIM_PATH_RAMP;', '    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;\n    tq_lim.path = TQ_LIM_PATH_FF;')]),
    ('M36: limit-rec off at power-on', 'systick.c',
     [('#if DIAG_TQ_BOOT == 1\n', '#if DIAG_TQ_BOOT == 9\n')]),
    # ---- M37: reg-rel-limit-650 (DIAG_TQ_BOOT 3)
    ('M37: limit-650 starts at 900', 'systick.c',
     [('    tq_lim.level = TQ_LIM_LEVEL_BOOT_650;', '    tq_lim.level = TQ_LIM_LEVEL_MAX;')]),
    ('M37: limit-650 recording, not acting', 'systick.c',
     [('#if DIAG_TQ_BOOT == 1\n    // M36', '#if (DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 3)\n    // M36')]),
    # ---- M37 commit 2: the pedal leg's record (tq_lim.h tq_ped_step, its wiring in systick.c, its page in diag_store.c)
    ('M37c2: recorded in mode 2 too', 'tq_lim.h',
     [('    if ((mode != TQ_LIM_MODE_DRY) && (mode != TQ_LIM_MODE_ACT_SCALED)) return;', '    if (mode == TQ_LIM_MODE_OFF) return;')]),
    ('M37c2: the start window 100 passes', 'tq_lim.h',
     [('if (in->fresh && (r->from_rest >= TQ_PED_START_PASSES)) {', 'if (in->fresh && (r->from_rest >= 100u)) {')]),
    ('M37c2: the start window not reset at rest', 'tq_lim.h',
     [('    r->from_rest = (in->erps == 0u) ? 0u :', '    r->from_rest = (in->erps == 1u) ? 0u :')]),
    ('M37c2: the lever\'s passes counted as pedal passes', 'tq_lim.h',
     [('    if ((s->flags & TQ_LIM_F_IN_FORCE) && !in->thr_cmd) {\n        r->ped_in++;', '    if (s->flags & TQ_LIM_F_IN_FORCE) {\n        r->ped_in++;')]),
    ('M37c2: down counted from bind', 'tq_lim.h',
     [('        if (s->flags & TQ_LIM_F_DOWN) r->ped_down++;', '        if (s->flags & TQ_LIM_F_BIND) r->ped_down++;')]),
    ('M37c2: an overshoot of exactly 100 counted', 'tq_lim.h',
     [('            if (d > (int32_t) TQ_PED_DQ_OVER) r->dq_over++;', '            if (d >= (int32_t) TQ_PED_DQ_OVER) r->dq_over++;')]),
    ('M37c2: a stale mean taken', 'tq_lim.h',
     [('if (in->fresh && (r->from_rest >= TQ_PED_START_PASSES)) {', 'if ((r->from_rest >= TQ_PED_START_PASSES)) {')]),
    ('M37c2: the band on the larger speed', 'tq_lim.h',
     [('            uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;\n            int16_t *m', '            uint32_t erps = (in->erps_f > in->erps) ? in->erps_f : in->erps;\n            int16_t *m')]),
    ('M37c2: the overshoot against the uncapped demand', 'tq_lim.h',
     [('            int32_t d = (int32_t) s->q / 8 - (int32_t) s->level_used;', '            int32_t d = (int32_t) s->q / 8 - (int32_t) in->ped_dem;')]),
    ('M37c2: still from 250 ms', 'tq_lim.h',
     [('        if ((since > TQ_PED_STILL_MS) && (r->dem_still < 65535u)) r->dem_still++;', '        if ((since >= TQ_PED_STILL_MS) && (r->dem_still < 65535u)) r->dem_still++;')]),
    ('M37c2: counted with the brake', 'tq_lim.h',
     [('    if (!in->brake && in->mode_ok) {\n        uint32_t since', '    if (in->mode_ok) {\n        uint32_t since')]),      # (M37 review M2: also free_still)
    ('M37c2: the reading-0 counter on a turning crank', 'tq_lim.h',
     [('        if ((cad_ticks == 0u) && (r->dem_cad0 < 65535u)) r->dem_cad0++;', '        if ((cad_ticks != 0u) && (r->dem_cad0 < 65535u)) r->dem_cad0++;')]),
    ('M37c2: hold_max not stopped at 65535', 'tq_lim.h',
     [('r->hold_max = (uint16_t) ((since > 65535u) ? 65535u : since);', 'r->hold_max = (uint16_t) since;')]),
    ('M37c2: the crank edge\'s ms not kept', 'systick.c',
     [('            z_zz_ped_edge = ui32_ms_counter;', '            (void) 0;')]),
    ('M37c2: the record\'s pass given the ms counter as the edge', 'systick.c',
     [('ui32_ms_counter, z_zz_ped_edge, ui16_cadence_sensor_ticks);', 'ui32_ms_counter, ui32_ms_counter, ui16_cadence_sensor_ticks);')]),
    ('M37c2: the record not copied into the page', 'diag_store.c',
     [('            diag_copy_stable(t + DIAG_TRIP_PED_OFFSET, (const uint8_t *) &z_zz_ped, TQ_PED_RECORD_BYTES);    // M37 commit 2\n', '')]),
    ('M37c2: the page not written for a demand with the cranks still', 'diag_store.c',
     [('            rel_passes |= z_zz_ped.dem_still | z_zz_ped.dem_cad0;', '            rel_passes |= z_zz_ped.dem_cad0;')]),
    # ---- M37 commit 3: the k sums (ksum.h ksum_step, its wiring in systick.c, its page in diag_store.c / .h)
    ('M37c3: from 59 erps', 'ksum.h',
     [('#define KSUM_ERPS_MIN           60u', '#define KSUM_ERPS_MIN           59u')]),
    ('M37c3: 220 erps inside', 'ksum.h',
     [('(erps >= KSUM_ERPS_MAX)) return;', '(erps > KSUM_ERPS_MAX)) return;')]),
    ('M37c3: from 30 steps', 'ksum.h',
     [('    if (batt < KSUM_BATT_MIN) return;', '    if (batt < 30u) return;')]),
    ('M37c3: R\'s zone not gated', 'ksum.h',
     [('#define KSUM_REL_OUT            0x03u', '#define KSUM_REL_OUT            0x02u')]),
    ('M37c3: R\'s other flags gated too', 'ksum.h',
     [('    if (in->rel_flags & KSUM_REL_OUT) return;', '    if (in->rel_flags) return;')]),
    ('M37c3: the law acting not gated', 'ksum.h',
     [('    if (in->tq_flags & KSUM_TQ_ACT) return;\n', '')]),
    ('M37c3: a stale mean summed', 'ksum.h',
     [('    if (!in->enabled || !in->fresh) return;', '    if (!in->enabled) return;')]),
    ('M37c3: the drive off summed', 'ksum.h',
     [('    if (!in->enabled || !in->fresh) return;', '    if (!in->fresh) return;')]),
    ('M37c3: a change of 2 steps settles', 'ksum.h',
     [('    if (d > KSUM_TGT_STEP) {', '    if (d >= KSUM_TGT_STEP) {')]),
    ('M37c3: a fall of the target not measured', 'ksum.h',
     [('    uint32_t d = (t > r) ? (t - r) : (r - t);', '    uint32_t d = (t > r) ? (t - r) : 0u;')]),
    ('M37c3: settle 99 passes', 'ksum.h',
     [('#define KSUM_SETTLE_PASSES      100u', '#define KSUM_SETTLE_PASSES      99u')]),
    ('M37c3: settling spent only with the drive on', 'ksum.h',
     [('    if (settling) k->wait--;\n    if (!in->enabled || !in->fresh) return;', '    if (!in->enabled || !in->fresh) return;\n    if (settling) k->wait--;')]),
    ('M37c3: the reference follows every target', 'ksum.h',
     [('    uint32_t settling = (k->wait != 0u);', '    k->tgt = (uint8_t) t;\n    uint32_t settling = (k->wait != 0u);')]),
    ('M37c3: settling passes summed', 'ksum.h',
     [('        k->settle++;\n        return;', '        k->settle++;')]),
    ('M37c3: settling passes not counted', 'ksum.h',
     [('        k->settle++;\n        return;', '        return;')]),
    ('M37c3: a logical shift of Id', 'ksum.h',
     [('int32_t cd = (int32_t) in->id >> 3,', 'int32_t cd = (int32_t) (uint16_t) in->id >> 3,')]),
    ('M37c3: the reluctance product rounded to 0', 'ksum.h',
     [('((cd * cq) >> 12)', '((cd * cq) / 4096)')]),
    ('M37c3: copper on Iq alone', 'ksum.h',
     [('(uint32_t) (cd * cd + cq * cq)', '(uint32_t) (cq * cq)')]),
    ('M37c3: s_em on Id', 'ksum.h',
     [('    k->s_em += (int64_t) ((int32_t) erps * cq);', '    k->s_em += (int64_t) ((int32_t) erps * cd);')]),
    ('M37c3: the erps sum takes the battery', 'ksum.h',
     [('    k->erps += erps;', '    k->erps += batt;')]),
    ('M37c3: the voltage from the cut-off', 'systick.c',
     [('        ki.volt = ui16_adc_voltage;', '        ki.volt = ui16_adc_voltage_cut_off;')]),
    ('M37c3: the law\'s flags not passed', 'systick.c',
     [('        ki.tq_flags = tq_lim.flags;', '        ki.tq_flags = 0u;')]),
    ('M37c3: the sums not copied into the page', 'diag_store.c',
     [('            diag_copy_stable(t + DIAG_TRIP_KSUM_OFFSET, (const uint8_t *) &z_zz_ksum, KSUM_RECORD_BYTES);    // M37 commit 3\n', '')]),
    ('M37c3: the page not written for summed passes', 'diag_store.c',
     [('            rel_passes |= z_zz_ksum.n | z_zz_ksum.settle;', '            rel_passes |= z_zz_ksum.settle;')]),
    ('M37c3: form 0x33', 'diag_store.h',
     [('#define DIAG_TRIP_TQ_FORM    0x35u', '#define DIAG_TRIP_TQ_FORM    0x33u')]),
    # ---- M37 commit 4: the freeze (ksum.h, diag.c's Save, diag_store.c diag_kpick and the seal)
    ('M37c4: summed while frozen', 'ksum.h',
     [('    if (k->frozen) return;      // M37 commit 4: the part ended with a display Save (diag.c CMD_SAVE)\n', '')]),
    ('M37c4: a display Save does not freeze', 'diag.c',
     [('        z_zz_ksum.frozen = 1u;', '        (void) 0;')]),
    ('M37c4: the page never marked frozen', 'diag_store.c',
     [('            t[DIAG_TRIP_KFROZEN_OFFSET] = z_zz_ksum.frozen ? 1u : 0u;', '            t[DIAG_TRIP_KFROZEN_OFFSET] = 0u;')]),
    ('M37c4: an automatic save writes over a frozen part', 'diag_store.c',
     [('    return manual ? (uint8_t) fbest : (uint8_t) DIAG_KPICK_NONE;', '    return (uint8_t) fbest;')]),
    ('M37c4: a display Save with both frozen writes nothing', 'diag_store.c',
     [('    return manual ? (uint8_t) fbest : (uint8_t) DIAG_KPICK_NONE;', '    return (uint8_t) DIAG_KPICK_NONE;')]),
    ('M37c4: the freeze byte misread', 'diag_store.c',
     [('(fp[DIAG_TRIP_KFROZEN_OFFSET] == 1u);', '(fp[DIAG_TRIP_KFROZEN_OFFSET] == 2u);')]),
    ('M37c4: the newer frozen part replaced', 'diag_store.c',
     [('            if (s < fbest_s) { fbest_s = s; fbest = p; }', '            if ((s > fbest_s) || (fbest_s == 0xFFFFFFFFu)) { fbest_s = s; fbest = p; }')]),
    ('M37c4: the newer unfrozen page replaced', 'diag_store.c',
     [('        } else if (s < best_s) { best_s = s; best = p; }', '        } else if ((best == DIAG_KPICK_NONE) || (s > best_s)) { best_s = s; best = p; }')]),
    ('M37c4: the own page not taken first', 'diag_store.c',
     [('        if (s > session) s = 0;\n        if (s == session) return (uint8_t) p;\n        uint32_t frozen', '        if (s > session) s = 0;\n        uint32_t frozen')]),
    ('M37c4: the generic pick used for the trip page', 'diag_store.c',
     [('            uint8_t kp = diag_kpick(trip_addr, ride->session, sv->manual);', '            uint8_t kp = diag_page_pick(trip_addr, DIAG_TRIP_PLACES, DIAG_TRIP_MAGIC, ride->session, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u);')]),
    ('M37c4: the pick ignores the manual flag', 'diag_store.c',
     [('            uint8_t kp = diag_kpick(trip_addr, ride->session, sv->manual);', '            uint8_t kp = diag_kpick(trip_addr, ride->session, 1u);')]),
    ('M37c4: the freeze byte outside the checksum', 'diag_store.h',
     [('#define DIAG_TRIP_REC_BYTES  120u ', '#define DIAG_TRIP_REC_BYTES  119u ')]),
    ('M37c4: a page of a later session not free in the k pick', 'diag_store.c',
     [('        if (s > session) s = 0;\n        if (s == session) return (uint8_t) p;\n        uint32_t frozen',
       '        if (s == session) return (uint8_t) p;\n        uint32_t frozen')]),
    # ---- M37 delta review D1 / D2 (build 401): the kept part, the Save's answer
    ('M37d1: a kept part rewritten by its own power-on', 'diag_store.c',
     [('            if (z_zz_ksum.kept) return diag_save_next(sv);', '            if (0) return diag_save_next(sv);')]),
    ('M37d1: automatic saves rewrite the kept page', 'diag_store.c',
     [('            if (z_zz_ksum.kept) return diag_save_next(sv);', '            if (z_zz_ksum.kept && sv->manual) return diag_save_next(sv);')]),
    ('M37d1: a part never marked kept', 'diag_store.c',
     [('                    z_zz_ksum.kept = ((const uint8_t *) sv->trip)[DIAG_TRIP_KFROZEN_OFFSET];', '                    z_zz_ksum.kept = 0u;')]),
    ('M37d1: an unfrozen page marked kept', 'diag_store.c',
     [('                    z_zz_ksum.kept = ((const uint8_t *) sv->trip)[DIAG_TRIP_KFROZEN_OFFSET];', '                    z_zz_ksum.kept = 1u;')]),
    ('M37d1: kept before the page is written', 'diag_store.c',
     [('            if (still) {\n                sv->trip_done = 0;', '#if TQ_KSUM\n            z_zz_ksum.kept = z_zz_ksum.frozen;\n#endif\n            if (still) {\n                sv->trip_done = 0;')]),
    ('M37d2: a Save with nothing summed writes no page', 'diag_store.c',
     [('            rel_passes |= z_zz_ksum.frozen;', '            rel_passes |= 0u;')]),
    ('M37d2: Saved without a kept part', 'diag.c',
     [('    if (manual && !z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;', '    if (manual && !z_zz_ksum.kept) r |= 0u;')]),
    ('M37d2: an automatic save answers the display', 'diag.c',
     [('    if (manual && !z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;', '    if (!z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;')]),
    # ---- M37 review m6: the identity chain (variant name -> boot value -> build id -> identity text -> boot level)
    ('M37m6: build id of boot 3', 'diag.h',
     [('#define DIAG_BUILD_ID           385', '#define DIAG_BUILD_ID           386')]),
    ('M37m6: build id of the k image 401 -> 369', 'diag.h',
     [('#define DIAG_BUILD_ID           401', '#define DIAG_BUILD_ID           369')]),
    ('M37m6: the identity branch of boot 3', 'diag.c',
     [('#elif DIAG_TQ_BOOT == 3\n', '#elif DIAG_TQ_BOOT == 4\n')]),
    ('M37m6: the identity text LEVEL 600', 'diag.c',
     [('LEVEL 650; latch)', 'LEVEL 600; latch)')]),
    ('M37m6: the Makefile maps 650 to boot 2', 'Makefile',
     [('DIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 3\n', 'DIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 2\n')]),
    ('M37m6: the pedal record compiled into other images', 'diag.h',
     [('#if TQ_LIM_ON && ((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))', '#if TQ_LIM_ON && (DIAG_TQ_BOOT >= 1)')]),
    ('M37m6: the k sums compiled into other images', 'diag_store.h',
     [('#if TQ_LIM_ON && defined(DIAG_KSUM_VARIANT) && DIAG_KSUM_VARIANT\n', '#if TQ_LIM_ON\n')]),
    ('M37m6: both records allowed together', 'diag_store.h',
     [('#if TQ_KSUM && TQ_PED_REC\n', '#if 0\n')]),
    ('M37m6: the decoder reads s_em unsigned', 'tools/diag/decode.py',
     [('struct.unpack_from("<QqQqIIII", b, off)', 'struct.unpack_from("<QQQqIIII", b, off)')]),
    # ---- M41: reg-rel-limit-ped (DIAG_TQ_BOOT 4): mode 3 at power-on, start3 18, the raise off, the lever as 373's
    # ceiling (TQ_LIM_THR_FIXED), 405's record; glue_rel_boot4, tq_thr_fixed_test, variant_chain. (The switch tied to
    # another boot value does not compile: systick.c's tq_lim_thr_fixed_check - not a mutation this run can score)
    ('M41: limit-ped in mode 2 at power-on', 'systick.c',
     [('FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT_SCALED;', 'FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT;')]),
    ('M41: limit-ped in mode 3 after any reset', 'systick.c',
     [('    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT_SCALED;', '    tq_lim.mode = TQ_LIM_MODE_ACT_SCALED;')]),
    ('M41: limit-ped on path 1', 'systick.c',
     [('    tq_lim.path = TQ_LIM_PATH_FF;           //   path 2, as limit-on\'s', '    tq_lim.path = TQ_LIM_PATH_RAMP;           //   path 2, as limit-on\'s')]),
    ('M41: limit-ped start3 0', 'systick.c',
     [('    z_tq_start3 = TQ_LIM_START3_BOOT_PED;', '    (void) 0;')]),
    ('M41: limit-ped with the raise on', 'systick.c',
     [('    z_tq_start3 = TQ_LIM_START3_BOOT_PED;', '    z_tq_start3 = TQ_LIM_START3_BOOT_PED; z_tq_up = 1;')]),
    ("M41: the lever's level under full", 'tq_lim.h',
     [('            dem = 256u;                                 // M41', '            dem = 255u;                                 // M41')]),
    ("M41: the lever's level capped at 500 + 7 x erps", 'tq_lim.h',
     [('        if (!in->thr_cmd)                               // M41', '        if (1)                                          // M41')]),
    ("M41: the pedals' level not capped", 'tq_lim.h',
     [('        if (!in->thr_cmd)                               // M41', '        if (0)                                          // M41')]),
    ("M41: a lever start at start3", 'tq_lim.h',
     [('    if ((m == TQ_LIM_MODE_ACT_SCALED) && (thr_cmd & 1u)) return (s->start2', '    if (0 && (thr_cmd & 1u)) return (s->start2')]),
    ("M41: the lever's passes not counted", 'tq_lim.h',
     [('            dem = 256u;                                 // M41: the lever\'s command is the set level (mode 2\'s ceiling)\n            if (in_force && (s->thr_on < 65535u)) s->thr_on++;',
       '            dem = 256u;                                 // M41: the lever\'s command is the set level (mode 2\'s ceiling)')]),
    ('M41: build id 409 -> 410', 'diag.h',
     [('#define DIAG_BUILD_ID           409', '#define DIAG_BUILD_ID           410')]),
    ("M41: 409 without the pedal record (diag.h)", 'diag.h',
     [('#if TQ_LIM_ON && ((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))', '#if TQ_LIM_ON && ((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 5))')]),
    ("M41: 409 without the pedal record (diag_store.h)", 'diag_store.h',
     [('((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))', '((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 5))')]),
    ('M41: the identity names level 650', 'diag.c',
     [('#elif DIAG_TQ_BOOT == 4\n    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch)',
       '#elif DIAG_TQ_BOOT == 4\n    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 650; latch)')]),   # anchored on its #elif: the text is in 7 identities since M42
    ('M41: the Makefile maps ped to boot 2', 'Makefile',
     [('reg-rel-limit-ped)\nDIAG_VARIANT_SWITCH := 0\nDIAG_VARIANT_TRIM := 2\nDIAG_VARIANT_REG := 1\nDIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 4\n', 'reg-rel-limit-ped)\nDIAG_VARIANT_SWITCH := 0\nDIAG_VARIANT_TRIM := 2\nDIAG_VARIANT_REG := 1\nDIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 2\n')]),   # (M47: anchored on ped's own block; 461's repeats its lines)
    # ---- M41 fallback: reg-rel-limit-ped0 (DIAG_TQ_BOOT 5, build 413: 409 with start3 0); glue_rel_boot5, variant_chain
    ('M41f: ped0 with start3 18', 'systick.c',
     [('#if DIAG_TQ_BOOT == 4\n    z_tq_start3 = TQ_LIM_START3_BOOT_PED;', '#if DIAG_TQ_BOOT >= 4\n    z_tq_start3 = TQ_LIM_START3_BOOT_PED;')]),
    ('M41f: 409 with start3 0', 'systick.c',
     [('#if DIAG_TQ_BOOT == 4\n    z_tq_start3 = TQ_LIM_START3_BOOT_PED;', '#if DIAG_TQ_BOOT == 9\n    z_tq_start3 = TQ_LIM_START3_BOOT_PED;')]),
    ('M41f: ped0 in mode 2', 'systick.c',
     [('#elif (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5)\n', '#elif DIAG_TQ_BOOT == 4\n')]),
    ('M41f: build id 413 -> 409', 'diag.h',
     [('#define DIAG_BUILD_ID           413', '#define DIAG_BUILD_ID           409')]),
    ('M41f: the identity of 413 says start3 18', 'diag.c',
     [('start3 0, raise off', 'start3 18, raise off')]),
    ('M41f: the Makefile maps ped0 to boot 4', 'Makefile',
     [('DIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 5\n', 'DIAG_VARIANT_REG_REL := 1\nDIAG_VARIANT_TQ_BOOT := 4\n')]),
    ("M41f: ped0's record off", 'diag_store.h',
     [('((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))', '((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4))')]),
    # ---- M35 part 3: the MATH unit's self-check (diag_math.c)
    ('M35: a division mismatch not counted', 'diag_math.c',
     [('        if (q != r || c != r) dm_bad(g, a, b);', '        if (c != r) dm_bad(g, a, b);')]),
    ('M35: the signed reference rounds down', 'diag_math.c',
     [('    return ((a < 0) != (b < 0)) ? (int32_t) (0u - q) : (int32_t) q;', '    return ((a < 0) != (b < 0)) ? (int32_t) (0u - q - (ua != q * ub)) : (int32_t) q;')]),
    ('M35: no gain check on the rotation', 'diag_math.c',
     [(' || dm > 2u + (m_in >> 12))', ')')]),
    ('M35: the rotation tolerance halved', 'diag_math.c',
     [('* 25u >> 10) + 4u', '* 25u >> 11) + 4u')]),
    ('M35: the vectoring tolerance 0', 'diag_math.c',
     [('        if (dv > 2u + (r >> 12))', '        if (dv > 0u)')]),
    ('M35: no gain compensation', 'diag_math.c',
     [('#define DM_INV_K_Q15    19899', '#define DM_INV_K_Q15    32768')]),
    ('M35: not refused when moving at the start', 'diag_math.c',
     [('    m->req = 0;\n    if (!standstill) { m->state = DM_REFUSED; return; }', '    m->req = 0;')]),
    ('M35: not refused when moving during the run', 'diag_math.c',
     [('        if (!standstill) { m->state = DM_REFUSED; return; }\n        if (diag_save_running())', '        if (diag_save_running())')]),
    ('M35: req not cleared', 'diag_math.c',
     [('    m->req = 0;\n', '')]),
    ('M35: a different seed every run', 'diag_math.c',
     [('    m->seed = 0x4D333521u;              // the same cases every run\n', '')]),
    ('M35: one step short', 'diag_math.c',
     [('        if (++m->step >= DM_GROUPS * DM_STEPS_PER_G) {', '        if (++m->step >= DM_GROUPS * DM_STEPS_PER_G - 1u) {')]),
    ('M35: the interrupt mask not restored', 'diag_math.c',
     [('        s = dm_irq_off(); int32_t q = dm_hw_sdiv(a, b); dm_irq_restore(s);', '        s = dm_irq_off(); int32_t q = dm_hw_sdiv(a, b); (void) s;')]),
    ('M35: the first mismatch overwritten', 'diag_math.c',
     [('    if (m->bad_g == 255u) { m->bad_g', '    { m->bad_g')]),
    # ---- M34 review fixes (M1: the temperature limit scales the raised target; n3 / n4: no raise without a real cadence)
    ('M34-r: the raised target not scaled by the temperature', 'ebike_app.c',
     [('				z_tq_up_target,\n				0);', '				z_tq_up_target,\n				z_tq_up_target);')]),
    ('M34-r: the raised target kept when the limits are inverted', 'ebike_app.c',
     [('        z_tq_up_target = 0;             // M34 (review M1): the raised target limited as the target is\n', '')]),
    ('M34-r: a raise on a substituted cadence', 'ebike_app.c',
     [('		if (ui8_startup_assist_flag || !ui8_cadence_real) {', '		if (ui8_startup_assist_flag) {')]),
    ('M34-r: the real cadence read after the substitution', 'ebike_app.c',
     [('	uint8_t ui8_cadence_real = ui8_pedal_cadence_RPM;  // M34 (review n3 / n4): before the substitution below\n', '	uint8_t ui8_cadence_real = 1;\n')]),
    ('M34-r: the speed fade before the raise', 'ebike_app.c',
     [('    apply_speed_limit();\n', ''), ("	apply_ped_raise();                  // M34 commit 2", "	apply_speed_limit();\n	apply_ped_raise();                  // M34 commit 2")]),
]

class Done:
    def __init__(self, returncode, stdout, timed_out):
        self.returncode, self.stdout, self.timed_out = returncode, stdout, timed_out

RUNNING = set()                 # the process groups of the programs running now (killed at the end: kill_all)
RUNNING_LOCK = threading.Lock()
STOPPING = threading.Event()

def kill_group(proc):
    try: os.killpg(proc.pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError): pass

def kill_all():
    STOPPING.set()
    with RUNNING_LOCK:
        procs = list(RUNNING)
    for proc in procs: kill_group(proc)

def run(cmd, cwd, limit=TEST_LIMIT_S):
    """cmd in a shell in a process group of its own; at the limit the whole group is killed: returncode 124, timed_out"""
    if STOPPING.is_set(): return Done(125, 'stopped', False)
    proc = subprocess.Popen(cmd, cwd=cwd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)
    with RUNNING_LOCK: RUNNING.add(proc)
    try:
        try:
            out, _ = proc.communicate(timeout=limit)
            return Done(proc.returncode, out, False)
        except subprocess.TimeoutExpired:
            kill_group(proc)
            out, _ = proc.communicate()
            return Done(124, (out or '') + '\nFAILED: timed out after %d s' % limit, True)
    finally:
        kill_group(proc)        # whatever the shell left running (a forked test child) goes with it
        with RUNNING_LOCK: RUNNING.discard(proc)

COPY_IGNORE = shutil.ignore_patterns('.git', 'build', 'libs', 'rel', '*.o', 'glue_test', 'rel_test', 'glue_rel_test', 'tq_test',
                                     'glue_rel_off', 'glue_rel_305', 'ref305', '*.trace', '__pycache__',
                                     'capret_test', 'store_test_rel_m33', 'rel_m33_a', 'rel_m33_b', 'ped_test', 'math_test', 'math_sin.c')

def links_in(top, ignore=None):
    # every symbolic link under top, not following any (AGENTS.md 'Links and deletions': a link is a stop-and-report
    # event, never copied or followed; the hub's ruling of 2026-12-09); ignore: copytree's callable, the same skips
    found = []
    for d, dirs, files in os.walk(top, followlinks=False):
        skip = ignore(d, dirs + files) if ignore else set()
        for n in dirs + files:
            if n not in skip and os.path.islink(os.path.join(d, n)): found.append(os.path.join(d, n))
        dirs[:] = [n for n in dirs if n not in skip and not os.path.islink(os.path.join(d, n))]
    return found

# the unmutated copy: the reference traces (M27 systick.c without the law, M32 build 305's sources), then every suite once
BASELINE = ('make -s GITREPO=' + REPO + ' ped_ref.inc glue_rel_305 glue_rel_off rel_test tq_test glue_rel_test store_test_reg store_test_rel glue_rel_boot2 glue_rel_boot1 glue_rel_boot0 glue_rel_boot3 >/dev/null 2>&1'
            ' && ./glue_rel_off glue_rel_off.trace >/dev/null && ./glue_rel_305 glue_rel_305.trace >/dev/null && ./rel_test && ./tq_test'
            ' && ./glue_rel_test glue_rel_off.trace glue_rel_305.trace && ./store_test_reg >/dev/null && ./glue_rel_boot2 >/dev/null'
            ' && ./glue_rel_boot1 >/dev/null && ./glue_rel_boot0 >/dev/null && ./glue_rel_boot3 >/dev/null && make -s lube_rx8 >/dev/null 2>&1'
            ' && make -s capret_test store_m33_diff capret_wiring >/dev/null 2>&1 && ./capret_test >/dev/null'      # M33
            ' && make -s ped_test >/dev/null 2>&1 && ./ped_test >/dev/null'                                       # M34
            ' && make -s math_test >/dev/null 2>&1 && ./math_test >/dev/null'                                     # M35
            ' && make -s store_test_ped_run ped_wiring >/dev/null 2>&1'                                            # M37 commit 2
            ' && make -s ksum_test store_test_ksum_run ksum_wiring >/dev/null 2>&1 && ./ksum_test >/dev/null'     # M37 commit 3
            ' && make -s variant_chain >/dev/null 2>&1'                                                       # M37 review m6
            ' && mkdir -p rel && cd rel && ../store_test_rel >/dev/null')

def apply(src, f, edits):
    """the mutated text of f, or an error string (each old must occur exactly once)"""
    s = open(os.path.join(src, f)).read()
    for old, new in edits:
        if s.count(old) != 1:
            return None, 'the text to mutate occurs %d times in %s' % (s.count(old), f)
        s = s.replace(old, new)
    return s, None

# the killing suites: (name, command, limit), in the full run's order. BUILT: the tests the one make below builds first
# (a mutant that one make can not build is an error of this script, not a kill); the others build in their own command
# (a mutant they can not build counts against them, as before)
BUILT = ('rel_test tq_test glue_rel_test store_test_reg store_test_rel glue_rel_boot2 glue_rel_boot1 glue_rel_boot0'
         ' glue_rel_boot3 glue_rel_boot4 glue_rel_boot5')
BUILD = ('rm -f ' + BUILT + ' capret_test capret_ref.o capret_new.o store_test_rel_m33 && make -s ' + BUILT)
SUITES = [
    ('rel_test', './rel_test', TEST_LIMIT_S),
    ('glue_rel_test', './glue_rel_test glue_rel_off.trace glue_rel_305.trace', TEST_LIMIT_S),
    ('tq_test', './tq_test', TEST_LIMIT_S),
    ('store_test_reg', './store_test_reg', TEST_LIMIT_S),
    ('store_test_rel', 'mkdir -p rel && cd rel && ../store_test_rel', TEST_LIMIT_S),
    ('glue_rel_boot2', './glue_rel_boot2', TEST_LIMIT_S),
    ('glue_rel_boot0', './glue_rel_boot0', TEST_LIMIT_S),
    ('glue_rel_boot1', './glue_rel_boot1', TEST_LIMIT_S),
    ('glue_rel_boot3', './glue_rel_boot3', TEST_LIMIT_S),                                         # M37
    ('glue_rel_boot4', './glue_rel_boot4', TEST_LIMIT_S),                                         # M41
    ('glue_rel_boot5', './glue_rel_boot5', TEST_LIMIT_S),                                         # M41 fallback
    ('tq_thr_fixed_test', 'rm -f tq_thr_fixed_test tq_thr_fixed_test_m28 && make -s tq_thr_fixed_test && ./tq_thr_fixed_test', BUILD_LIMIT_S),   # M41
    ('lube_rx8', 'rm -f ../lube_sim/lube_sim ../lube_sim/*.inc && make -s lube_rx8', BUILD_LIMIT_S),
    # M33: the frame / hook test (its own build: a mutant it can not compile counts against it, as lube_rx8's), the
    # save differential, the wiring checked by its text
    ('capret_test', 'make -s capret_test && ./capret_test', BUILD_LIMIT_S),
    ('store_m33_diff', 'make -s store_m33_diff', BUILD_LIMIT_S),
    ('capret_wiring', 'make -s capret_wiring', TEST_LIMIT_S),
    ('ped_test', 'make -s ped_test && ./ped_test', BUILD_LIMIT_S),           # M34 (its ref from the baseline's git read)
    ('math_test', 'make -s math_test && ./math_test', BUILD_LIMIT_S),        # M35 part 3
    ('store_test_ped', 'make -s store_test_ped_run', BUILD_LIMIT_S),         # M37 commit 2 (make rebuilds it from the mutated copy)
    ('ped_wiring', 'make -s ped_wiring', TEST_LIMIT_S),                      # M37 commit 2
    ('ksum_test', 'make -s ksum_test && ./ksum_test', BUILD_LIMIT_S),        # M37 commit 3
    ('store_test_ksum', 'make -s store_test_ksum_run', BUILD_LIMIT_S),       # M37 commit 3 (make rebuilds it from the mutated copy)
    ('ksum_wiring', 'make -s ksum_wiring', TEST_LIMIT_S),                    # M37 commit 3
    ('variant_chain', 'make -s variant_chain', BUILD_LIMIT_S),               # M37 review m6
]
# --first-kill (the hub, 2026-12-09: development runs only; the FULL run stays the record before a commit that touches
# the files mutated here, and once per build generation): the greedy cover of the full run of 2026-12-09 (each suite the
# one that kills the most mutants the suites before it left alive), then the rest. A mutant stops at its first kill; a
# survivor runs every suite, so the kills and the survivors by name are the full run's
FIRST_KILL_ORDER = ['glue_rel_test', 'tq_test', 'store_test_ksum', 'ped_test', 'ksum_test', 'variant_chain', 'math_test',
                    'capret_test', 'rel_test', 'glue_rel_boot4', 'store_test_ped', 'ksum_wiring', 'glue_rel_boot3',
                    'glue_rel_boot1', 'lube_rx8', 'capret_wiring', 'ped_wiring', 'glue_rel_boot5', 'glue_rel_boot0',
                    'glue_rel_boot2', 'store_m33_diff', 'store_test_reg', 'store_test_rel', 'tq_thr_fixed_test']
assert sorted(FIRST_KILL_ORDER) == sorted(n for n, _, _ in SUITES)
FIRST_KILL = False
# the order the verdict lists its killers in (as since M41: the run's order, tq_test after the stores, tq_thr_fixed_test last)
LIST_ORDER = ['rel_test', 'glue_rel_test', 'store_test_reg', 'store_test_rel', 'tq_test', 'glue_rel_boot2', 'glue_rel_boot0',
              'glue_rel_boot1', 'glue_rel_boot3', 'glue_rel_boot4', 'glue_rel_boot5', 'lube_rx8', 'capret_test',
              'store_m33_diff', 'capret_wiring', 'ped_test', 'math_test', 'store_test_ped', 'ped_wiring', 'ksum_test',
              'store_test_ksum', 'ksum_wiring', 'variant_chain', 'tq_thr_fixed_test']
assert sorted(LIST_ORDER) == sorted(n for n, _, _ in SUITES)

def verdict(src, name, f, edits):
    """one mutation in one copy: ('killed', [suites]) / ('survived', []) / ('error', text); the copy is restored after"""
    d = os.path.join(src, 'tools', 'diag')
    p = os.path.join(src, f)
    orig = open(p).read()
    s, err = apply(src, f, edits)
    if err: return ('error', '%s: %s' % (name, err))
    open(p, 'w').write(s)
    try:
        b = run(BUILD, d, BUILD_LIMIT_S)
        if b.returncode != 0:
            return ('error', '%s: does not compile' % name)
        by = {n: (c, lim) for n, c, lim in SUITES}
        killed_by = []
        for n in (FIRST_KILL_ORDER if FIRST_KILL else [n for n, _, _ in SUITES]):
            t = run(by[n][0], d, by[n][1])
            if STOPPING.is_set(): return ('error', '%s: the run was interrupted' % name)
            if t.returncode != 0:
                killed_by.append(n + (' (timed out)' if t.timed_out else ''))
                if FIRST_KILL: break
        killed_by.sort(key=lambda k: LIST_ORDER.index(k.replace(' (timed out)', '')))
        return ('killed', killed_by) if killed_by else ('survived', [])
    finally:
        open(p, 'w').write(orig)

def select_touched(ref, uncovered):
    """(the mutations, None) of the files that differ from REF - commits, the working tree and new files - and of the
    files that include a changed header; or (None, why): never an empty selection, and never a changed firmware file
    (a .c / .h of the top folder) that no mutation tool covers, unless it is named in uncovered"""
    changed, users = mut_all.touched(ref)
    count = collections.Counter(f for _, f, _ in M)
    bare = []
    for f in sorted(changed | users):
        if count[f]: print('  %-22s %3d mutations%s' % (f, count[f], '' if f in changed else ' (includes a changed header)'))
        elif mut_all.other_tools(f): print('  %-22s run also: %s (mut_all.py runs all)' % (f, ', '.join(mut_all.other_tools(f))))
        elif f in changed and f.endswith(('.c', '.h')) and '/' not in f:
            print('  %-22s NO MUTATION in any tool' % f)
            if f not in uncovered: bare.append(f)
    sel = [t for t in M if t[1] in changed | users]
    print('mutate_rel: --touched %s: %d of %d mutations' % (ref, len(sel), len(M)), flush=True)
    if bare: return None, 'changed and covered by no mutation tool: %s (name each with --uncovered if that is meant)' % ', '.join(bare)
    if not sel: return None, 'the selection is empty (%d files differ from %s)' % (len(changed), ref)
    return sel, None

def main():
    ap = argparse.ArgumentParser(description='M22 mutation run of the release regime, the torque law, their hooks and (M33) reg-rel without captures')
    # the hub's rule (2026-12-07): sized from what is free NOW - max(2, cores - round(1-minute load)), at most 8 - since
    # several parties run sets at once; and the whole run (its children inherit it) under nice 10
    free = (os.cpu_count() or 2) - int(round(os.getloadavg()[0]))
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import runbudget                    # the machine's run budget (RUN_JOBS; the load) caps it too
    ap.add_argument('--jobs', '-j', type=int, default=runbudget.jobs(max(2, min(8, free))),
                    help='parallel workers, each on its own copy (default: max(2, cores - round(1-minute load average)),'
                         ' at most 8 - %(default)s now); the run renices itself to 10')
    ap.add_argument('--only', nargs='+', metavar='PREFIX',
                    help='run only the mutations whose name starts with one of these (e.g. M37d M37m6); the default is all')
    ap.add_argument('--first-kill', action='store_true',
                    help='development runs: each mutant stops at its first kill (the full run stays the record)')
    ap.add_argument('--touched', metavar='REF',
                    help='run only the mutations of the files that differ from REF and of the users of a changed header')
    ap.add_argument('--uncovered', nargs='+', default=[], metavar='FILE', help='with --touched: changed files known to have no mutation')
    ap.add_argument('--list', action='store_true', help='with --touched: print the selection and stop')
    a = ap.parse_args()
    global M, FIRST_KILL
    FIRST_KILL = a.first_kill
    if a.touched:
        sel, why = select_touched(a.touched, a.uncovered)
        if why:
            print('ERROR: --touched: %s: NOTHING RUN' % why); return 2
        M = sel
    if a.only:
        M = [t for t in M if t[0].startswith(tuple(a.only))]
        if not M: ap.error('no mutation starts with %s' % ' / '.join(a.only))
    if a.list: return 0
    # the hub (2026-12-09): a mutant whose text does not occur exactly once is an ERROR that fails the run - checked
    # here, before anything is built (a mutant that silently stops applying is a test that silently stops testing)
    stale = [(n, e) for n, f, ed in M for e in [apply(REPO, f, ed)[1]] if e]
    if stale:
        for n, e in stale: print('ERROR: %s: %s' % (n, e))
        print('mutate_rel: %d of %d mutations do not apply: NOTHING RUN' % (len(stale), len(M))); return 2
    if os.nice(0) < 10: os.nice(10 - os.nice(0))
    jobs = max(1, min(a.jobs, len(M)))
    t0 = time.time()
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    run_dir = os.path.join(base, time.strftime('%Y%m%d-%H%M%S') + '-%d' % os.getpid())
    os.makedirs(run_dir)
    keep = True
    try:
        # worker 0's copy is built and checked unmutated; the others are copies of it (traces and objects included)
        first = os.path.join(run_dir, 'w0')
        ln = links_in(REPO, COPY_IGNORE)
        if ln:
            print('ERROR: a symbolic link in the repository - NOTHING RUN; report it to the hub:\n  ' + '\n  '.join(ln)); return 2
        shutil.copytree(REPO, first, ignore=COPY_IGNORE)
        r = run(BASELINE, os.path.join(first, 'tools', 'diag'), BASELINE_LIMIT_S)
        if r.returncode != 0:
            print('ERROR: the unmutated copy does not pass:\n' + r.stdout); return 2
        print('mutate_rel: CONTROL passes: every suite once on the unmutated copy', flush=True)
        copies = queue.Queue()
        copies.put(first)
        for w in range(1, jobs):
            c = os.path.join(run_dir, 'w%d' % w)
            ln = links_in(first)
            if ln:
                print('ERROR: a symbolic link in the worker copy - NOTHING RUN; report it to the hub:\n  ' + '\n  '.join(ln)); return 2
            shutil.copytree(first, c)
            copies.put(c)
        def task(m):
            src = copies.get()
            try:
                return verdict(src, *m)
            finally:
                copies.put(src)
        survivors, errors = [], []
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
            try:
                for (name, f, edits), (kind, what) in zip(M, ex.map(task, M)):        # in the table's order
                    if kind == 'error': errors.append(what); continue
                    print('  %-58s %s' % (name, ('KILLED by ' + ', '.join(what)) if kind == 'killed' else 'SURVIVED'), flush=True)
                    if kind == 'survived': survivors.append(name)
            except BaseException:
                kill_all()      # the workers' programs die now and the mutations not started yet do not start
                raise
        for e in errors: print('  ERROR: ' + e)
        print('mutate_rel: %d mutations, %d killed, %d survived, %d errors: %s' % (
            len(M), len(M) - len(survivors) - len(errors), len(survivors), len(errors),
            'ALL KILLED' if not survivors and not errors else 'NOT ALL KILLED'))
        print('mutate_rel: %d workers, %.0f s, %s' % (jobs, time.time() - t0, 'FIRST-KILL (a development run, not the record)' if FIRST_KILL else 'a SELECTION (not the record)' if (a.touched or a.only) else 'the full run'))
        keep = bool(survivors or errors)
        return 0 if not survivors and not errors else 1
    except KeyboardInterrupt:
        print('mutate_rel: interrupted'); return 130
    finally:
        kill_all()              # no program of this run outlives it
        if keep: print('mutate_rel: the worker copies are kept in ' + run_dir)
        elif not safe_rm.remove_tree(run_dir, base): print('mutate_rel: the worker copies could not be removed: ' + run_dir)

def on_term(signum, frame):
    raise KeyboardInterrupt     # SIGTERM / SIGHUP end the run like ^C: main's finally kills every process group

if __name__ == '__main__':
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGHUP, on_term)
    sys.exit(main())
