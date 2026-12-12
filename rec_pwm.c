// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: recipe 6, PWM-RAW (rec_pwm.h has the rings, the rules and who writes what). Linked into
 * build 549 alone; tools/diag/rec_card_test.c runs this file on the host.
 */
#ifdef DIAG_HOST
#include "rec_signals_host.h"
#define PW_LEVEL()  pw_host_level
#else
#include "main.h"
#include "diag.h"
#include "motor.h"
#include "systick.h"
#include "lead_trim.h"
#include "tq_lim.h"
extern uint16_t ui16_motor_speed_erps;          // ebike_app.c
extern volatile uint32_t ui32_ms_counter;
extern tq_lim_t tq_lim;                        // systick.c
#define PW_LEVEL()  tq_lim.level_used
#endif
#include <string.h>
#include "rec_ring.h"
#include "rec_sample.h"
#include "rec_pwm.h"

#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
#endif

#ifdef DIAG_HOST
volatile uint8_t pw_on;
#else
volatile uint8_t pw_on BSS_TAIL(09);
#endif

// the catalogue's bytes (rec_catalogue.h signals 13, 14; lead_trim.h lead_trim_obs_t; motor.h motor_isr_t)
#define PW_U16(base, off)   (*(const volatile uint16_t *) (const volatile void *) ((const volatile uint8_t *) &(base) + (off)))
#define PW_SEQ()    (*(const volatile uint32_t *) (const volatile void *) &lead_trim_obs)
#define PW_ID()     ((int16_t) PW_U16(lead_trim_obs, 4))
#define PW_IQ()     ((int16_t) PW_U16(lead_trim_obs, 6))

static pw_evt_t *pw_evt(uint32_t k) { return (pw_evt_t *) (void *) &tqrec_ring[k * PW_WIN]; }

TQREC_CODE void pw_isr0(uint32_t angle, uint32_t duty, uint32_t hall, uint32_t en)
{
    pw_t *L = PW;
    __asm volatile ("" : "+l" (L));                 // one base register, the fields at small offsets from it
    // what this ISR0 leaves for the next record (first: the arguments are then dead)
    uint32_t m0 = (hall << 12) | ((duty & 0x80u) << 8) | ((en & 1u) << 28) | ((duty & 0x70u) << 25);
    uint32_t m1 = ((duty & 0x0Fu) << 12) | (angle << 16);
    __asm volatile ("" : "+l" (m0), "+l" (m1));     // (made here: else the compiler sinks them and spills the arguments)
    uint32_t run = L->run, idx = L->idx & (PW_N - 1u);
    if (run >= PW_WINDOWS) return;                  // (after the second freeze; the index is checked BEFORE the store)
    volatile uint32_t *r = L->ring + 2u * idx;
    r[0] = L->meta_w[0] | L->lat[0] | ((uint32_t) L->lat[1] << 16);
    r[1] = L->meta_w[1] | L->lat[2];
    L->meta_w[0] = m0;
    L->meta_w[1] = m1;
    idx = (idx + 1u) & (PW_N - 1u);
    L->idx = (uint16_t) idx;
    uint32_t post = L->post;
    if (post) {
        post--;
        if (!post) {                                // the freeze: the running ring is window `run`, the next one runs
            L->frz_idx[run] = (uint16_t) idx;       // its oldest record
            L->ring = L->ring + PW_WIN / 4u;
            L->run = (uint8_t) (run + 1u);
            L->frz = (uint8_t) (run + 1u);
        }
        L->post = (uint16_t) post;
    }
}

// in the main flash: the code pages' room is the area's (linker.ld)
void pw_pass(void)
{
    pw_t *L = PW;
    int32_t iq = PW_IQ();
    uint32_t k = L->frz;
    if ((rec_trig.on == REC_TRIG_FIRED) && !L->fired) {
        L->fired = 1u;
        if (!L->post && (k < PW_WINDOWS)) {         // (always so: the engine arms the trigger again only after the freeze)
            pw_evt_t *e = pw_evt(k);
            e->bias_u = PW_U16(motor_isr, 6);
            e->erps = ui16_motor_speed_erps;
            e->seq = PW_SEQ();
            e->ms = ui32_ms_counter;
            e->id_mean = PW_ID();
            e->iq_mean = (int16_t) iq;
            e->iq_prev = L->iq_prev;
            e->level = PW_LEVEL();
            e->bias_v = PW_U16(motor_isr, 8);
            e->duty = (uint8_t) (ui16_g_duty_cycle >> 8);
            e->target = ui8_controller_adc_battery_current_target;
            e->cordic = *(const volatile uint8_t *) (const volatile void *) &motor_isr;
            e->window = (uint8_t) k;
            e->bias_w = PW_U16(motor_isr, 10);
            REC_FENCE();
            L->post = (uint16_t) PW_POST;           // LAST: ISR0 sees no freeze or a whole one
        }
    }
    L->iq_prev = (int16_t) iq;
}

TQREC_CODE void pw_start(void)
{
    pw_on = 0;
    tqrec.on = REC_RING_OFF;
    REC_FENCE();
    memset(tqrec_ring, 0, PW_STATE_AT + sizeof(pw_t));
    PW->ring = (uint32_t *) (void *) &tqrec_ring[PW_EVT];
    tqrec.cnt = 0;
    tqrec.hole = 0;
    REC_FENCE();
    tqrec.on = REC_RING_PWM;                        // (a page operation now marks a hole: the block's `lost`)
    pw_on = 1u;
}

TQREC_CODE void pw_stop(void)
{
    pw_on = 0;
}

// records a ... b - 1 of a ring reversed
TQREC_CODE static void pw_rev(uint32_t *q, uint32_t a, uint32_t b)
{
    while (a + 1u < b) {
        b--;
        uint32_t x = q[2u * a], y = q[2u * a + 1u];
        q[2u * a] = q[2u * b];
        q[2u * a + 1u] = q[2u * b + 1u];
        q[2u * b] = x;
        q[2u * b + 1u] = y;
        a++;
    }
}

TQREC_CODE uint32_t pw_take(uint32_t taken)
{
    pw_t *L = PW;
    uint32_t frz = L->frz;
    for (; (taken < frz) && (taken < PW_WINDOWS); taken++) {
        uint32_t o = L->frz_idx[taken] & (PW_N - 1u);
        uint32_t *q = (uint32_t *) (void *) &tqrec_ring[taken * PW_WIN + PW_EVT];
        pw_evt(taken)->oldest = (uint16_t) o;
        pw_rev(q, 0, o);                            // record o first: three reversals
        pw_rev(q, o, PW_N);
        pw_rev(q, 0, PW_N);
    }
    return taken;
}

TQREC_CODE void pw_rearm(const uint8_t *arm)
{
    rec_trig.on = 0;
    REC_FENCE();
    PW->fired = 0;
    rec_trig_set(arm);
}
