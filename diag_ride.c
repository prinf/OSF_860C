// SPDX-License-Identifier: GPL-3.0-only
/*
 * Ride summary: the 200 Hz step (diag_ride.h has the description and the layout).
 * Observe only. No hardware access and no globals; tools/diag compiles this file on the
 * host.
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include "diag_ride.h"

void diag_ride_step(diag_ride_t *r, const diag_ride_in_t *in)
{
    uint32_t batt = in->battery;
    r->passes++;
    r->batt_sum += batt;
    r->batt_raw_sum += in->battery_raw;
    r->energy_sum += (uint64_t) (batt * in->adc_voltage);
    if (batt > r->batt_max) r->batt_max = (uint8_t) batt;
    uint16_t v = in->adc_voltage;
    if (v) {                                    // 0 = not measured yet (start-up)
        if ((r->volt_min == 0u) || (v < r->volt_min)) r->volt_min = v;
        if (v > r->volt_max) r->volt_max = v;
    }
    r->why[in->why & 15u]++;
    r->trim_mode = in->mode;
    if (in->mode < 5u) r->mode_passes[in->mode]++;
    r->system_state_or |= in->system_state;
    r->faults_or |= in->faults;
    if (in->standstill) {
        r->passes_still++;
        r->batt_sum_still += batt;
    }
    if (!in->enabled) return;

    r->passes_on++;
    r->batt_sum_on += batt;
    r->corr_sum += in->corr_q8_8;
    uint32_t erps = in->erps;
    if (erps > r->erps_max) r->erps_max = (uint16_t) erps;
    if (in->duty > r->duty_max) r->duty_max = in->duty;
    if (erps > DIAG_RIDE_ERPS_HIGH) r->passes_erps_high++;
    if (in->duty > DIAG_RIDE_DUTY_A) {
        r->passes_duty_a++;
        if (in->duty > DIAG_RIDE_DUTY_B) r->passes_duty_b++;
    }
    if (in->acting == 1u) r->trim_acting++;
    if (in->flags & DIAG_RIDE_F_STOP_POS) r->trim_stop_pos++;
    if (in->flags & DIAG_RIDE_F_STOP_NEG) {
        r->trim_stop_neg++;
        // the same passes in three parts (M14 item 2): frozen by field weakening, at pinned duty, neither
        if (in->flags & DIAG_RIDE_F_FW_FREEZE) {
            if (++r->stop_frozen_lo == 0u) r->stop_frozen_hi++;
        } else if (in->duty >= DIAG_RIDE_DUTY_STOP) {
            if (++r->stop_pinned_lo == 0u) r->stop_pinned_hi++;
        }
    }
    if (in->flags & DIAG_RIDE_F_FW_FREEZE) r->fw_freeze++;
    if (in->flags & DIAG_RIDE_F_PINNED) r->trim_pinned++;

    if (in->fresh && (erps >= DIAG_RIDE_ERPS_0)) {
        diag_ride_cell_t *c = &r->cell[diag_ride_speed_band(erps)][diag_ride_batt_band(batt)];
        // x8 units -> raw counts, rounded. A sum that would leave 32 bits stops at its end
        // and the record says so (M8b, review N2): 6 h at a 500-count mean in one cell.
        int64_t d = (int64_t) c->id_sum + ((in->id_corr + 4) >> 3);
        int64_t q = (int64_t) c->iq_sum + ((in->iq_corr + 4) >> 3);
        if ((d > INT32_MAX) || (d < INT32_MIN) || (q > INT32_MAX) || (q < INT32_MIN)) {
            r->cell_saturated = 1;
        } else {
            c->id_sum = (int32_t) d;
            c->iq_sum = (int32_t) q;
            c->n++;
        }
    }
}

// extension page: the high-speed cells (diag_ride.h)
void diag_ext_add(diag_ext_t *x, uint32_t erps, uint32_t battery, uint32_t duty, const foc_shadow_out_t *o, uint32_t fw)
{
    if (erps < DIAG_EXT_ERPS_0) return;
    uint32_t band = (erps >= DIAG_EXT_ERPS_3) ? 3u : (erps >= DIAG_EXT_ERPS_2) ? 2u : (erps >= DIAG_EXT_ERPS_1) ? 1u : 0u;
    if (duty >= DIAG_EXT_DUTY_A) {
        uint16_t *ms = x->duty_ms[band];
        if (ms[0] < 0xFFFFu) ms[0]++;
        if ((duty >= DIAG_EXT_DUTY_B) && (ms[1] < 0xFFFFu)) ms[1]++;
    }
    diag_ext_cell_t *c = &x->cell[band][(battery >= DIAG_EXT_BATT) ? 1u : 0u];
    if (c->n >= DIAG_EXT_CELL_MAX) return;
    c->n++;
    c->erps_sum += (erps > 4095u) ? 4095u : erps;
    c->id_sum += (o->id + 4) >> 3;
    c->iq_sum += (o->iq + 4) >> 3;
    c->vd_sum += (o->vd + 8) >> 4;
    c->vq_sum += (o->vq + 8) >> 4;
    c->fw_sum += (fw > 4095u) ? 4095u : fw;
}
#endif /* DIAG_HOST || DIAG_BUILD */
