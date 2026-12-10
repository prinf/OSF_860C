// SPDX-License-Identifier: GPL-3.0-only
// tqbench_ref.h - the pedal-torque replay bench (hub, 2026-12-09; ebike-docs active/proposals/pedal-torque-ripple.md):
// TODAY'S torque code, extracted VERBATIM at build time from the tree (the Makefile's m47w_*_extract rules, Part A's):
//   ebike_app.c  "// torque sensor" ... ui8_hybrid_torque_parameter   the torque statics
//   ebike_app.c  expou() ... "#endif // get_pedal_torque"              new_torque_sample, the linearisation,
//                                                                       get_pedal_torque (USE_SPIDER_LOGIC 3), and
//                                                                       465's recorder hooks (DIAG_BUILD && TQ_WAVE_REC)
//   common.c     map_ui16(), filter()
//   systick.c    the torque ADC's filter (3 x old + 1 x new) / 4, once a ms
// Included by tqbench_gen.c (with the real recorder, tq_rec.c) and tqbench_replay.c (the hooks captured).
#ifndef TQBENCH_REF_H_
#define TQBENCH_REF_H_
#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "common.h"
#include "tq_rec.h"
#undef DIAG_BUILD
#define DIAG_BUILD 1
#undef TQ_WAVE_REC
#define TQ_WAVE_REC 1

uint8_t ui8_pas_new_transition;             // systick.c: 1 = a reference edge (a sample), 0x80 = a reset
uint16_t ui16_adc_torque_filtered;          // systick.c: the torque ADC filtered once a ms
uint8_t ui8_riding_mode_parameter = 10, ui8_riding_mode = 1;    // the recorder's header (assist, mode)

#include "m47w_statics_extract.inc"
#include "m47w_common_extract.inc"
// the bench's blocks are 473's (tqrec473/): the firmware's tqrec_app_values fills 509's header (rec_store.h), so it is
// taken under another name, with the fields it writes, and 473's header is filled from them
typedef struct { uint16_t off_raw, off_clamp, vbat; uint8_t level, mode; } tqb_app_t;
static uint16_t ui16_battery_voltage_filtered_x1000 = 36000u;
#define tqrec_hdr_t tqb_app_t
#define tqrec_app_values tqb_app_values
#include "m47w_torque_extract.inc"
#undef tqrec_hdr_t
#undef tqrec_app_values
uint32_t tqrec_app_values(tqrec_hdr_t *h)
{
    tqb_app_t a;
    uint32_t r = tqb_app_values(&a);
    h->off_raw = a.off_raw; h->off_clamp = a.off_clamp; h->off_set = ui16_adc_pedal_torque_offset_set; h->range = ui16_adc_pedal_torque_range;
    h->assist = a.level; h->mode = a.mode;
    return r;
}
static void tqb_adc_ms(uint16_t ui16_adc_torque_raw)
{
#include "m47w_adcf_extract.inc"
}

// the firmware's norm of a filtered ADC value (the formula of new_torque_sample / get_pedal_torque, ebike_app.c)
static uint16_t tqb_norm(uint16_t adc)
{
    if (adc <= ui16_adc_pedal_torque_offset_set) return 0;
    uint32_t n = ((uint32_t) (adc - ui16_adc_pedal_torque_offset_set) * ADC_TORQUE_SENSOR_RANGE_TARGET) / ui16_adc_pedal_torque_range;
    return (uint16_t) ((n > ADC_TORQUE_SENSOR_RANGE_TARGET) ? ADC_TORQUE_SENSOR_RANGE_TARGET : n);
}
// a norm -> the assist input (the delta), exactly as get_pedal_torque's last step
static uint16_t tqb_delta(uint16_t norm)
{
    return (uint16_t) expo((int) torque_assist_linearize(norm), ((int) ui8_adc_pedal_torque_range_adj - 20) * 12);
}
// the settings: offset_set, range, range_adj; the boot zero learnt by the code's own first 3 s (120 cycles) at `rest`
static void tqb_setup(uint16_t off_set, uint16_t range, uint8_t range_adj, uint16_t rest)
{
    ui16_adc_pedal_torque_offset_set = off_set; ui16_adc_pedal_torque_range = range;
    ui8_adc_pedal_torque_range_adj = range_adj;
    ui16_adc_torque_filtered = rest;
    while (toffset_cycle_counter < TOFFSET_CYCLES) get_pedal_torque();
    ui8_pas_new_transition = 0x80; new_torque_sample();
}
#endif
