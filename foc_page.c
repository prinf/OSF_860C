/*
 * The Id regulator's ride page (foc_page.h has the description). Reg variant only.
 * No hardware access and no globals; tools/diag compiles this file on the host.
 */
#ifndef DIAG_HOST
#include "diag.h"       // DIAG_REG_VARIANT
#endif
#if defined(DIAG_HOST) || DIAG_REG_VARIANT
#include "foc_page.h"

static void inc16(uint16_t *p)
{
    if (*p < 0xFFFFu) (*p)++;
}

void foc_page_pass(foc_page_t *p, foc_page_prev_t *prev, const foc_act_t *a, const foc_page_in_t *in)
{
    uint32_t state = a->state, mode = a->mode;
    uint32_t ran = (prev->state == FOC_ACT_STATE_DRY) || (prev->state == FOC_ACT_STATE_ACT);
    uint32_t runs = (state == FOC_ACT_STATE_DRY) || (state == FOC_ACT_STATE_ACT);
    p->passes++;
    p->mode = (uint8_t) mode;
    if ((mode == FOC_ACT_MODE_DRY) || (mode == FOC_ACT_MODE_ACT)) p->passes_armed++;     // (any other number is off)
    if (runs && (state != prev->state)) inc16(&p->entries);
    if (ran && !runs) inc16(&p->exits[(a->why < FOC_PAGE_EXITS) ? a->why : (FOC_PAGE_EXITS - 1u)]);
    if (runs && a->hold && (a->hold < FOC_PAGE_HOLDS)) inc16(&p->holds[a->hold]);
    if (a->abort && !prev->abort) inc16(&p->hall_offs);
    int32_t delta = a->delta_q8_8;
    if (state == FOC_ACT_STATE_ACT) {
        p->passes_acting++;
        if (a->flags & FOC_ACT_F_PINNED) p->passes_pinned++;
        if (a->flags & FOC_ACT_F_GIVING) p->passes_giving++;
        if (a->flags & FOC_ACT_F_AT_BOUND) {
            // (both bounds 0: counted at the upper one)
            if (a->delta_wanted >= a->bound_hi) p->passes_at_hi++;
            else p->passes_at_lo++;
        }
        if ((in->speed_band < FOC_PAGE_SPEED_BANDS) && (in->batt_band < FOC_PAGE_BATT_BANDS)) {
            foc_page_cell_t *c = &p->cell[in->speed_band][in->batt_band];
            c->n++;                         // (cannot wrap: 2^32 passes are 248 days)
            c->angle_sum += delta;          // (at most 1638 per pass at the +-9 deg bound: wraps after ~1.31 M passes, ~109 min
                                            //  acting in one cell in one power-on)
        }
    }
    if (delta > p->angle_max) p->angle_max = (int16_t) delta;
    if (delta < p->angle_min) p->angle_min = (int16_t) delta;
    p->reversals = a->reversals;
    p->hunt_max = a->hunt_max;
    p->trips_acting = a->trips_acting;
    p->mech_reversals = a->mech_reversals;
    p->mech_max = a->mech_max;
    p->start = a->start;
    p->trips_counted = in->trips_counted;
    p->trips_release = in->trips_release;
    p->trip_cut_last = in->trip_cut_last;
    p->trip_cut_or = in->trip_cut_or;
    if (in->duty >= FOC_PAGE_CEIL_DUTY) {
        // at the voltage ceiling (foc_page.h, M19c). (2^32 passes are 248 days: the pass counts cannot wrap; ceil_deficit adds
        // up to 255 a pass and wraps after 16.8 M ceiling passes, about 23 h at the ceiling)
        if (((uint32_t) in->reading + FOC_PAGE_CEIL_MARGIN) <= in->target) {
            if (in->trim_corr < FOC_PAGE_NEG_Q8_8) p->ceil_trim_neg++;
            else if (delta < FOC_PAGE_NEG_Q8_8) p->ceil_reg_neg++;
            else p->ceil_rest++;
            p->ceil_deficit += (uint32_t) in->target - in->reading;
        }
        if ((in->target > 0) && (((uint32_t) in->target + FOC_PAGE_CEIL_MARGIN) < in->batt_max)) p->top_target_cut++;    // (target 0: a release, not a cut)
    }
    if (a->latch && !p->latch) {
        p->latch = a->latch;
        p->latch_duty = in->duty;
        p->latch_reading = in->reading;
        p->latch_pass = p->passes;
        p->latch_erps = in->erps;
        p->latch_id = in->id;
        p->latch_iq = in->iq;
        p->latch_angle = (int16_t) delta;
    }
    prev->state = (uint8_t) state;
    prev->abort = a->abort;
}
#endif /* DIAG_HOST || DIAG_REG_VARIANT */
