// SPDX-License-Identifier: GPL-3.0-only
/*
 * M48: ONE translation unit around diag.c's command code, compiled twice by the Makefile: with TQ_WAVE_REC 0 (469's
 * text, TAG ref) and TQ_WAVE_REC 1 (465's, TAG new). tqrec_frame.inc is diag.c's own text, extracted verbatim:
 * diag_busy, diag_rec_poll, diag_execute, the state / answer / command numbers,
 * diag_task's recorder block (from the erase mailbox's line), and the reply level: diag_page, diag_frame, diag_seq_reset,
 * the answer's start value and diag_store.c's diag_seq_check. Both are reg-rel images (the capture retired, no L2
 * record, not 457, no ksum part).
 * Everything else they read is a stand-in here, set and read back by tqrec_test.c through TAG_exec / TAG_task; the
 * recorder (TAG new) is the real rec_engine.c, linked once.
 */
#define DIAG_HOST 1
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define DIAG_REG_VARIANT 1
#define DIAG_REG_REL 1
#include "diag_store.h"             // diag_save_t, DIAG_SUM_MIN_ON_PASSES, diag_seq_t
#include "diag_analysis.h"          // DIAG_PAGE_VALUES
#if TQ_WAVE_REC
#include "rec_engine.h"
#include "rec_ring.h"
#endif
#include "tqrec_frame.h"

#define DIAG_CAPTURE_RETIRED 1      // 469 / 465: reg-rel
#define DIAG_L2_REC 0
#define DIAG_FV 0
#define TQ_KSUM 0

#define CAT2(a, b) a##_##b
#define CAT(a, b) CAT2(a, b)

static uint8_t diag_state;
static diag_save_t diag_sv;
static struct { uint32_t passes_on; } diag_ride;
static frame_world_t *W;
static uint8_t task_reached;
#define ui32_ms_counter (W->now)
static bool diag_standstill(void) { return W->still != 0u; }
static void diag_ride_seal(void) { W->seal_calls++; }
#define diag_save_start CAT(TAG, save_start)
static void diag_save_start(diag_save_t *sv, uint8_t do_summary, uint8_t do_capture, uint8_t slot, uint8_t manual, uint32_t now_ms)
{
    (void) now_ms;
    W->save_calls++;
    W->save_args[0] = do_summary; W->save_args[1] = do_capture; W->save_args[2] = slot; W->save_args[3] = manual;
    sv->phase = do_summary ? 1u : (do_capture ? 2u : 0u);      // as diag_store.c's
}

// the reply level: the firmware's state the frame reads (ebike_app.c's ui8_m_system_state: the world's), the stand-ins of
// what pages other than 5 read, and the two link-level names renamed per build
#define DIAG_REPLY_PAYLOAD 24u      // diag.h
#define ui8_m_system_state (W->sys_state)
static uint8_t diag_gen;
static diag_seq_t diag_seq;
static uint8_t hall_calib_state;
static void diag_page_p2(int16_t v[DIAG_PAGE_VALUES]) { for (uint8_t i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 0x2222; }
#define diag_frame CAT(TAG, frame_impl)
#define diag_seq_reset CAT(TAG, seq_reset_impl)
#define diag_seq_check CAT(TAG, seq_check_impl)
uint8_t diag_seq_check(diag_seq_t *q, uint8_t is_command, uint8_t seq, uint8_t ready);
uint8_t diag_frame(const volatile uint8_t *rx, uint8_t rx_len, volatile uint8_t *tx);
void diag_seq_reset(void);

#include "tqrec_frame.inc"

static void in(frame_world_t *w)
{
    W = w;
    diag_state = w->state;
    diag_sv.phase = w->phase;
    diag_sv.cur_session = w->session;
    diag_ride.passes_on = w->passes_on;
}
static void out(frame_world_t *w) { w->state = diag_state; w->phase = diag_sv.phase; }

uint8_t CAT(TAG, exec)(frame_world_t *w, uint8_t cmd, uint8_t arg)
{
    in(w);
    uint8_t a = diag_execute(cmd, arg);
    out(w);
    return a;
}

// diag_task's recorder block (465 only): 1 if the pass went on to the record's Save code, 0 if the block returned
uint8_t CAT(TAG, task)(frame_world_t *w)
{
    in(w);
#if TQ_WAVE_REC
    task_reached = 0;
    diag_task_rec();
#else
    task_reached = 1;
#endif
    out(w);
    return task_reached;
}

uint32_t CAT(TAG, rec_phase)(void)
{
#if TQ_WAVE_REC
    return DIAG_REC_PHASE;
#else
    return 0;
#endif
}

// a type-5 frame (rx: the request's payload as diag_frame reads it, len the frame's length byte) and its reply
uint8_t CAT(TAG, frame)(frame_world_t *w, const uint8_t *rx, uint8_t len, uint8_t *tx)
{
    in(w);
    uint8_t n = diag_frame(rx, len, tx);
    out(w);
    return n;
}

// the controller's reset as diag.c's statics have it: the answer's start value (as compiled: read before the first
// frame), the command freshness empty, the state ST_NO_DATA (the world's, set by the caller)
void CAT(TAG, reset)(void)
{
    static uint8_t answer_at_start = 0xFFu;
    if (answer_at_start == 0xFFu) answer_at_start = diag_answer;
    diag_answer = answer_at_start;
    memset(&diag_seq, 0, sizeof diag_seq);
}

// the firmware-version frame (ebike_app.c: the display sends it at every start)
void CAT(TAG, seq_reset)(void) { diag_seq_reset(); }
