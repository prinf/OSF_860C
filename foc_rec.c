// SPDX-License-Identifier: GPL-3.0-only
/*
 * Record of the Id regulator's runs (foc_rec.h has the description). Stand variant only.
 * No hardware access and no globals; tools/diag compiles this file on the host.
 */
#ifndef DIAG_HOST
#include "diag.h"       // DIAG_FOC_REC
#endif
#if defined(DIAG_HOST) || DIAG_FOC_REC
#include <string.h>
#include <stddef.h>
#include "foc_rec.h"

void foc_rec_sample(foc_rec_t *r, const foc_rec_in_t *in)
{
    static const uint16_t edge[FOC_REC_SPEED_BANDS] = FOC_REC_ERPS;
    uint32_t erps = in->erps;
    if ((r->state & FOC_REC_STATE_FROZEN) || (erps < edge[0])) return;
    uint32_t sb = FOC_REC_SPEED_BANDS - 1u;
    while (erps < edge[sb]) sb--;
    int32_t iqm = in->iq_mean;
    uint32_t lb = (iqm < FOC_REC_IQ_1_15B) ? 0u : ((iqm <= FOC_REC_IQ_2_15B) ? 1u : 2u);
    foc_rec_cell_t *c = &r->cell[sb][lb];
    if (c->n >= FOC_REC_CELL_MAX) return;
    c->n++;
    if (in->at_bound) c->at_bound++;
    if (in->duty >= FOC_REC_DUTY_PIN) c->pinned++;
    if (in->acting) c->acting++;
    c->erps_sum += (erps > 4095u) ? 4095u : erps;
    c->id_sum += (in->id + 4) >> 3;
    c->iq_sum += (in->iq + 4) >> 3;
    c->vd_sum += (in->vd + 8) >> 4;
    c->vq_sum += (in->vq + 8) >> 4;
    c->batt_sum += in->battery;
    c->applied_sum += in->applied;
    c->wanted_sum += in->wanted;
}

static void inc16(uint16_t *p)
{
    if (*p < 0xFFFFu) (*p)++;
}

void foc_rec_pass(foc_rec_t *r, uint32_t state_before, uint32_t state, uint32_t why, uint32_t hold,
                  uint32_t abort_before, uint32_t abort)
{
    uint32_t cmd = r->cmd;
    if (cmd != FOC_REC_CMD_NONE) {
        if (cmd == FOC_REC_CMD_CLEAR) {
            uint8_t clears = (uint8_t) (r->clears + 1u);
            memset(r, 0, sizeof(*r));
            r->clears = clears;
        } else if (cmd == FOC_REC_CMD_FREEZE) {
            r->state |= FOC_REC_STATE_FROZEN;
        } else if (cmd == FOC_REC_CMD_RUN) {
            r->state &= (uint8_t) ~FOC_REC_STATE_FROZEN;
        }
        r->cmd = FOC_REC_CMD_NONE;      // also an unknown number: taken, nothing done
    }
    if (r->state & FOC_REC_STATE_FROZEN) return;
    inc16(&r->passes);
    uint32_t ran = (state_before == 1u) || (state_before == 2u), runs = (state == 1u) || (state == 2u);
    if (runs && (state != state_before)) inc16(&r->entries);
    if (ran && !runs) inc16(&r->exits[(why < FOC_REC_EXITS) ? why : (FOC_REC_EXITS - 1u)]);
    if (runs && hold && (hold < FOC_REC_HOLDS)) inc16(&r->holds[hold]);
    if (abort && !abort_before) {
        uint8_t *a = &r->aborts[(abort < FOC_REC_ABORTS) ? abort : 0u];
        if (*a < 0xFFu) (*a)++;
    }
}

void foc_rec_trip(foc_rec_t *r, uint32_t cut_flags, uint32_t state)
{
    if (r->state & FOC_REC_STATE_FROZEN) return;
    if (r->trips < 0xFFu) r->trips++;
    r->trip_cut_last = (uint8_t) cut_flags;
    r->trip_cut_or |= (uint8_t) cut_flags;
    r->trip_state_last = (uint8_t) state;
}
#endif /* DIAG_HOST || DIAG_FOC_REC */
