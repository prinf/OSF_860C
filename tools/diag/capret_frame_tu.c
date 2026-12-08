// SPDX-License-Identifier: GPL-3.0-only
/*
 * M33 (stage 1 of the capture retirement): ONE translation unit around the type-5 frame's code of diag.c, compiled
 * twice by the Makefile - with DIAG_CAPTURE_RETIRED 0 (the text that builds 313 / 317 and still builds ride, trim and
 * stand) as TAG ref, and with DIAG_CAPTURE_RETIRED 1 (reg-rel from build 321) as TAG new. capret_frame.inc is diag.c's
 * own text (the Makefile extracts diag_busy, diag_execute, diag_page_p2, diag_page, diag_frame and the state / answer /
 * command numbers verbatim); everything they read is a stand-in here, set and read back by capret_test.c through
 * TAG_put / TAG_take. diag_seq_check is diag_store.c's own (capret_test.c).
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "diag_store.h"             // diag_save_t, diag_seq_t, DIAG_SEQ_*, DIAG_SUM_MIN_ON_PASSES (and diag_analysis.h)
#include "capret_world.h"
#include "capret_consts.inc"        // HALL_CALIBRATED, ERROR_NOT_INIT, DIAG_REPLY_PAYLOAD: the firmware's lines
#include "capret_hook_defs.inc"     // DIAG_ISR_OFF (313's CANCEL)

#define CAT2(a, b) a##_##b
#define CAT(a, b) CAT2(a, b)

// ---- stand-ins for what the frame's code reads and calls ----
static uint8_t diag_state, diag_answer;
#if DIAG_CAPTURE_RETIRED
// (diag_gen: diag.c's own line, capret_frame.inc)
#else
static uint8_t diag_gen;
static int16_t diag_res[DIAG_PAGES][DIAG_PAGE_VALUES];     // no capture was ever taken: 0
static uint8_t diag_capture_held, diag_state_before_arm, diag_arm_release;
static volatile uint8_t diag_isr_mode;
static volatile uint16_t diag_isr_idx;
static int capture_calls;
static void diag_peak_restart(void) { capture_calls++; }
static void diag_start_capture(uint8_t trigger, uint8_t decimation) { (void) trigger; (void) decimation; capture_calls++; diag_state = 2u; }
static void diag_discard(void) { capture_calls++; }
static uint8_t diag_decimation(uint8_t arg) { return arg; }
#endif
static diag_save_t diag_sv;
static diag_seq_t diag_seq;
static struct { uint32_t passes_on; } diag_ride;
static uint8_t hall_calib_state, ui8_m_system_state;
static uint16_t ui16_sector_angle_q8_8[6], hall_pattern_error_counter, irq0_max;
static struct { uint16_t m_irq1_max; } motor_isr;
static uint32_t ui32_ms_counter;
static uint16_t stack_free;
static uint8_t still;
static int seal_calls, save_calls;
static uint8_t save_args[4];
static uint16_t diag_stack_free(void) { return stack_free; }
static bool diag_standstill(void) { return still != 0u; }
static void diag_ride_seal(void) { seal_calls++; }
// as diag_store.c's: the arguments recorded, the phase set as it sets it (the frame's "busy" reads it)
#define diag_save_start CAT(TAG, save_start)
static void diag_save_start(diag_save_t *sv, uint8_t do_summary, uint8_t do_capture, uint8_t slot, uint8_t manual, uint32_t now_ms)
{
    (void) now_ms;
    save_calls++;
    save_args[0] = do_summary; save_args[1] = do_capture; save_args[2] = slot; save_args[3] = manual;
    sv->phase = do_summary ? 1u : (do_capture ? 2u : 0u);
}

#define diag_frame CAT(TAG, diag_frame)
#include "capret_frame.inc"

void CAT(TAG, put)(const capret_world_t *w)
{
    diag_state = w->state; diag_answer = w->answer;
    diag_sv.phase = w->phase; diag_sv.slot_valid[0] = w->slot_valid[0]; diag_sv.slot_valid[1] = w->slot_valid[1];
    diag_seq.stored_seq = w->stored_seq; diag_seq.base_taken = w->base_taken;
    diag_ride.passes_on = w->passes_on; still = w->still;
    hall_calib_state = w->calib; ui8_m_system_state = w->sys;
    memcpy(ui16_sector_angle_q8_8, w->sectors, sizeof(ui16_sector_angle_q8_8));
    hall_pattern_error_counter = w->hall_err; irq0_max = w->irq0; motor_isr.m_irq1_max = w->irq1;
    stack_free = w->stack; ui32_ms_counter = w->ms;
    seal_calls = w->seal_calls; save_calls = w->save_calls; memcpy(save_args, w->save_args, sizeof(save_args));
    diag_sv.cur_place = w->cur_place;
    if (w->cur_place >= 0) diag_sv.gen[w->cur_place] = w->cur_gen;
}

void CAT(TAG, take)(capret_world_t *w)
{
    w->state = diag_state; w->answer = diag_answer;
    w->phase = diag_sv.phase; w->slot_valid[0] = diag_sv.slot_valid[0]; w->slot_valid[1] = diag_sv.slot_valid[1];
    w->stored_seq = diag_seq.stored_seq; w->base_taken = diag_seq.base_taken;
    w->passes_on = diag_ride.passes_on; w->still = still;
    w->calib = hall_calib_state; w->sys = ui8_m_system_state;
    memcpy(w->sectors, ui16_sector_angle_q8_8, sizeof(w->sectors));
    w->hall_err = hall_pattern_error_counter; w->irq0 = irq0_max; w->irq1 = motor_isr.m_irq1_max;
    w->stack = stack_free; w->ms = ui32_ms_counter;
    w->seal_calls = seal_calls; w->save_calls = save_calls; memcpy(w->save_args, save_args, sizeof(save_args));
    w->gen = diag_gen;
    w->cur_place = diag_sv.cur_place;
    w->cur_gen = (diag_sv.cur_place >= 0) ? diag_sv.gen[diag_sv.cur_place] : w->cur_gen;
}

uint8_t CAT(TAG, frame)(const uint8_t *rx, uint8_t len, uint8_t *tx)
{
    return diag_frame(rx, len, tx);
}
