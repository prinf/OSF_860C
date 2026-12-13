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

#ifndef DIAG_HOST
// the byte offsets read above, against the structures themselves (549's review, L7): a field moved fails the build
#include <stddef.h>
typedef char pw_offsets_check[((offsetof(motor_isr_t, m_cordic_offset) == 0u) && (offsetof(motor_isr_t, m_bias_u) == 6u)
                               && (offsetof(motor_isr_t, m_bias_v) == 8u) && (offsetof(motor_isr_t, m_bias_w) == 10u)
                               && (offsetof(lead_trim_obs_t, seq) == 0u) && (sizeof(lead_trim_obs.seq) == 4u)
                               && (offsetof(lead_trim_obs_t, id_corr) == 4u) && (offsetof(lead_trim_obs_t, iq_corr) == 6u)
                               && (sizeof(motor_isr.m_bias_u) == 2u) && (sizeof(motor_isr.m_cordic_offset) == 1u)) ? 1 : -1];
#endif

static pw_evt_t *pw_evt(uint32_t k) { return (pw_evt_t *) (void *) &tqrec_ring[k * PW_WIN]; }


// in the main flash: the code pages' room is the area's (linker.ld)
void pw_pass(void)
{
    pw_t *L = PW;
    int32_t iq = PW_IQ();
    uint32_t k = L->frz;
    if (L->late) {                                  // the pass after a fire: the lead the fire's own pass made
        pw_evt(L->late - 1u)->lead_next = ui16_lead_total_q8_8;
        L->late = 0;
    }
    if ((rec_trig.on == REC_TRIG_FIRED) && !L->fired) {
        L->fired = 1u;
        if (!L->post && (k < PW_WINDOWS)) {         // (always so: the engine arms the trigger again only after the freeze)
            pw_evt_t *e = pw_evt(k);
            e->bias_u = PW_U16(motor_isr, 6);
            e->erps = ui16_motor_speed_erps;
            e->seq = (uint16_t) PW_SEQ();
            e->lead = ui16_lead_total_q8_8;
            e->ms = (uint16_t) ui32_ms_counter;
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
            e->vbus = ui16_adc_voltage;
            L->late = (uint8_t) (k + 1u);
            REC_FENCE();
            L->post = (uint16_t) PW_POST;           // LAST: ISR0 sees no freeze or a whole one
        }
    }
    L->iq_prev = (int16_t) iq;
}

#if !defined(DIAG_HOST) && !defined(REC_ONLY_L3)
#error "rec_pwm.c: REC_ONLY_L3 is not defined (diag.h)"
#endif
#if defined(DIAG_HOST) || !REC_ONLY_L3
// (561, the critic of 2026-12-13: in the loop image, which holds recipe 8 alone, nothing calls these; the code pages
// keep them whether called or not, so they are left out there, as diag.h says. pw_stop stays: the card's end calls it)
TQREC_CODE void pw_start(void)
{
    pw_on = 0;
    rec_trig.on = 0;                                // the card before's trigger, FIRED if it ended normally (549's review, M1)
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
#endif

TQREC_CODE void pw_stop(void)
{
    pw_on = 0;
}

#if defined(DIAG_HOST) || !REC_ONLY_L3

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
    for (; (taken < frz) && (taken < PW_WINDOWS); taken++) pw_evt(taken)->oldest = (uint16_t) (L->frz_idx[taken] & (PW_N - 1u));
    return taken;
}

TQREC_CODE void pw_turn(uint32_t n)
{
    for (uint32_t k = 0; (k < n) && (k < PW_WINDOWS); k++) {
        uint32_t o = pw_evt(k)->oldest & (PW_N - 1u);
        uint32_t *q = (uint32_t *) (void *) &tqrec_ring[k * PW_WIN + PW_EVT];
        pw_rev(q, 0, o);                            // record o first: three reversals
        pw_rev(q, o, PW_N);
        pw_rev(q, 0, PW_N);
    }
}

TQREC_CODE void pw_rearm(const uint8_t *arm)
{
    rec_trig.on = 0;
    REC_FENCE();
    PW->fired = 0;
    rec_trig_set(arm);
}
#endif
