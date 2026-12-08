// SPDX-License-Identifier: GPL-3.0-only
/*
 * THE k SUMS (hub task M37 commit 3, 2026-12-08): the electrical balance at the motor's terminals, summed over the
 * whole power-on, for the counts-per-amp k from the road without a clamp meter. reg-rel-limit-k only (TQ_KSUM).
 * Specification: ebike-docs research/road-k-from-laps-2026-12-08.md section 3, as changed by
 * research/road-experiments-second-look-2026-12-08.md (no lap table: one set per power-on; both current levels in one
 * speed band with a power-cycle between them; 0.5 s gated out after a target change; s_rel only as a check).
 *
 *     P_in = V x I_batt = 1.5 x 2 pi x erps x (psi / k) x cq  +  1.5 x (R / k^2) x (cd^2 + cq^2)  (+ the reluctance term)
 *
 * so two power-ons at two current levels give psi / k and R / k^2 (tools/diag/kfit.py); psi is pinned apart (the
 * no-load top speed), the battery gain by the BMS's Ah.
 *
 * FREEZE (M37 commit 4, build 397; hub ruling 2026-12-08, the no-clear rule): a Save from the display that is accepted
 * sets `frozen`: nothing more is summed in that power-on, and the trip page carries byte 251 = 1 (form 0x35). The
 * page's place (diag_store.c diag_kpick): this power-on's own page; else the oldest page that is not frozen; else (both
 * frozen) a display Save takes the oldest frozen page and an automatic save writes no trip page. So a ride home and
 * any number of power-cycles after two Saves leave both parts as they are.
 * KEPT (M37 delta review D1 / D2): once this power-on's page has been written with the freeze byte and the ROM's
 * program-verify passed, `kept` is set and the trip page step does nothing more in this power-on - no erase, no
 * program - so riding on without a power-cycle never puts the only copy of the part at risk again. While `kept` is
 * not set (the page was skipped - the wheel moved - or failed), the next save writes it again. A display Save ends in
 * "Save failed" (state 7) unless `kept` is set at its end, so the display's word "Saved" means the part is in flash.
 *
 * Observe only: nothing here is read by the drive. One step per 200 Hz pass (systick.c tq_lim_pass, after the law's
 * pass). No hardware access and no globals: tools/diag/ksum_test.c compiles it on the host.
 *
 * GATES (all must hold for a pass to be summed):
 *   drive enabled; a fresh 64-cycle mean; 60 <= hall erps < 220 (below the base speed: no field weakening, R's speed
 *   edge out of the way); battery reading >= 31 steps (about 4.6 A real); R's ZONE and ACTIVE flags clear; the law
 *   not acting (TQ_LIM_F_ACT clear: never in this image, which has the law in mode 0); and not within 0.5 s (100
 *   passes) of a change of the battery target by more than 2 steps from the target the last settle started at.
 * SETTLE runs on every pass, whatever the other gates: a pass with the target more than 2 steps from `tgt` takes the
 *   new target as `tgt` and starts 100 passes of settling (this pass included). A pass that passes every other gate
 *   while settling is counted in `settle`, not summed.
 *
 * UNITS: cd, cq = the trim's corrected-frame means (lead_trim_obs id_corr / iq_corr, raw count x 8) shifted down by 3
 *   (arithmetic): counts, |c| <= 4096. batt = the filtered battery reading (steps, the zero removed), volt = the
 *   10-bit pack voltage reading (steps). Per pass at most: s_in 255 x 1023 = 260,865; |s_em| 219 x 4096 = 897,024;
 *   s_cu 2 x 4096^2 = 33,554,432; |s_rel| 219 x 4096 = 897,024. 64-bit sums: no overflow in any power-on (2^63 /
 *   33,554,432 passes = 1.4 x 10^12 h). n, Sum batt, Sum erps are 32-bit: 2^32 / (255 x 200) passes = 23 h at full
 *   reading, far beyond a power-on.
 */
#ifndef KSUM_H_
#define KSUM_H_

#include <stdint.h>

#define KSUM_ERPS_MIN           60u     // gate: hall erps >= 60 ...
#define KSUM_ERPS_MAX           220u    //        ... and < 220
#define KSUM_BATT_MIN           31u     // gate: battery reading >= 31 steps (5 A nominal, 4.6 A real)
#define KSUM_REL_OUT            0x03u   // R's flags that gate a pass out: ZONE | ACTIVE (= FOC_REL_F_ZONE | FOC_REL_F_ACTIVE: checked in systick.c)
#define KSUM_TQ_ACT             0x80u   // the law's flag that gates a pass out (= TQ_LIM_F_ACT: checked in systick.c)
#define KSUM_TGT_STEP           2u      // settle: a target change of MORE than 2 steps ...
#define KSUM_SETTLE_PASSES      100u    //         ... gates out this pass and the next 99 (0.5 s at 200 Hz)
#define KSUM_RECORD_BYTES       48u     // saved: bytes 0 ... 47 (the trip page, form 0x35, 203 ... 250; the freeze byte at 251)

typedef struct {
    uint64_t s_in;          //  0: Sum batt x volt (steps x steps; as diag_ride's energy_sum, gated)
    int64_t  s_em;          //  8: Sum erps x cq
    uint64_t s_cu;          // 16: Sum cd^2 + cq^2
    int64_t  s_rel;         // 24: Sum erps x ((cd x cq) >> 12): the reluctance check, near 0 below the base speed
    uint32_t n;             // 32: passes summed
    uint32_t batt;          // 36: Sum batt over them
    uint32_t erps;          // 40: Sum erps over them
    uint32_t settle;        // 44: passes that passed every other gate but were settling after a target change
    // working state, not saved
    uint8_t  tgt;           // 48: the target the last settle started from
    uint8_t  wait;          // 49: settling passes left
    uint8_t  frozen;        // 50: M37 commit 4: a display Save ended this part - nothing more is summed in this power-on
    uint8_t  kept;          // 51: M37 delta review D1: this power-on's page is written frozen and verified - no more
                            //     trip page operation in this power-on (diag_store.c); a display Save says "Saved"
                            //     only with it set (D2, diag.c diag_save_poll)
    uint8_t  res[4];
} ksum_t;                   // 56 bytes (8-aligned)
typedef char ksum_size_check[(sizeof(ksum_t) == 56u) ? 1 : -1];

typedef struct {
    int16_t  id, iq;        // lead_trim_obs.id_corr, iq_corr (raw, count x 8)
    uint16_t erps;          // ui16_motor_speed_erps (hall)
    uint16_t volt;          // ui16_adc_voltage (10-bit)
    uint8_t  batt;          // ui8_adc_battery_current_filtered
    uint8_t  target;        // ui8_controller_adc_battery_current_target
    uint8_t  enabled;       // ui8_motor_enabled
    uint8_t  fresh;         // a fresh mean in this pass
    uint8_t  rel_flags;     // foc_rel.flags
    uint8_t  tq_flags;      // tq_lim.flags after the law's pass
} ksum_in_t;

static inline void ksum_step(ksum_t *k, const ksum_in_t *in)
{
    if (k->frozen) return;      // M37 commit 4: the part ended with a display Save (diag.c CMD_SAVE)
    uint32_t t = in->target, r = k->tgt;
    uint32_t d = (t > r) ? (t - r) : (r - t);
    if (d > KSUM_TGT_STEP) {
        k->tgt = (uint8_t) t;
        k->wait = (uint8_t) KSUM_SETTLE_PASSES;
    }
    uint32_t settling = (k->wait != 0u);
    if (settling) k->wait--;
    if (!in->enabled || !in->fresh) return;
    uint32_t erps = in->erps;
    if ((erps < KSUM_ERPS_MIN) || (erps >= KSUM_ERPS_MAX)) return;
    uint32_t batt = in->batt;
    if (batt < KSUM_BATT_MIN) return;
    if (in->rel_flags & KSUM_REL_OUT) return;
    if (in->tq_flags & KSUM_TQ_ACT) return;
    if (settling) {
        k->settle++;
        return;
    }
    int32_t cd = (int32_t) in->id >> 3, cq = (int32_t) in->iq >> 3;
    k->s_in += (uint64_t) (batt * in->volt);
    k->s_em += (int64_t) ((int32_t) erps * cq);
    k->s_cu += (uint64_t) (uint32_t) (cd * cd + cq * cq);
    k->s_rel += (int64_t) ((int32_t) erps * ((cd * cq) >> 12));
    k->n++;
    k->batt += batt;
    k->erps += erps;
}

#endif
