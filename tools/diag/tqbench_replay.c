// SPDX-License-Identifier: GPL-3.0-only
// tqbench_replay.c - the replay bench's engine: a ms stream in, TODAY'S torque code (tqbench_ref.h, verbatim) and the
// candidates (tqbench_cand.h) run on it, one line out per get_pedal_torque call. tqbench.py writes the stream.
//   stdin   "H off_set range off_raw range_adj"     the block's settings (the boot zero learnt by the code's own 3 s)
//           "M t raw10 flags [sample]"               one a ms, in order: raw10 into systick.c's filter; flags 1 a
//                                                    reference edge (new_torque_sample), 2 a 0x80 reset (before the
//                                                    edge), 4 a get_pedal_torque call after the main loop's sample,
//                                                    8 the edge's sample is GIVEN (EDGES: the ring's own norm; the
//                                                    filter is set to the ADC value of that norm for the sample alone,
//                                                    and the candidates get that norm at that ms)
//   stdout  "C t live ref_noexpo ref_delta  c1_norm c1_delta ..."    (the candidates in tqbench_cand.h's order)
//           "R t tsum n"                                             after every ring sample: the ring's sum, count
// The per-ms order is the firmware's: SysTick (the filter), then the main loop (the sample, then the call).
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tqbench_ref.h"
#include "tqbench_cand.h"

static uint16_t live_seen;
static int live_n;
void tqrec_stage_live(uint16_t norm) { live_seen = norm; live_n++; }
void tqrec_stage_sample(uint16_t norm) { (void) norm; }

int main(void)
{
    char line[128];
    unsigned off_set, range, off_raw, adj;
    if (!fgets(line, sizeof line, stdin) || sscanf(line, "H %u %u %u %u", &off_set, &range, &off_raw, &adj) != 4) {
        fprintf(stderr, "tqbench_replay: no H line\n"); return 2;
    }
    tqb_setup((uint16_t) off_set, (uint16_t) range, (uint8_t) adj, (uint16_t) off_raw);
    if (ui16_adc_pedal_torque_offset_init != off_raw) { fprintf(stderr, "tqbench_replay: the boot zero %u, not %u\n", ui16_adc_pedal_torque_offset_init, off_raw); return 1; }
    ui16_adc_torque_filtered = (uint16_t) off_raw;
    for (int c = 0; c < TQB_NCAND; c++) tqb_cands[c].reset();
    while (fgets(line, sizeof line, stdin)) {
        unsigned t, raw, fl, smp = 0;
        int n = sscanf(line, "M %u %u %u %u", &t, &raw, &fl, &smp);
        if (n < 3) { fprintf(stderr, "tqbench_replay: bad line %s", line); return 2; }
        tqb_adc_ms((uint16_t) raw);
        if (fl & 2u) { ui8_pas_new_transition = 0x80; new_torque_sample(); }
        double nrm = tqb_norm(ui16_adc_torque_filtered);
        if (fl & 1u) {
            uint16_t keep = ui16_adc_torque_filtered;
            if (fl & 8u) ui16_adc_torque_filtered = (uint16_t) (off_set + (smp ? (smp * range + 159u) / 160u : 0u));
            if (fl & 8u) {
                nrm = tqb_norm(ui16_adc_torque_filtered);               // the candidates see the given sample at its ms
                if (nrm != smp) { fprintf(stderr, "tqbench_replay: the sample %u does not invert (%u)\n", smp, (unsigned) nrm); return 1; }
            }
            ui8_pas_new_transition = 1; new_torque_sample();
            ui16_adc_torque_filtered = keep;
            printf("R %u %u %u\n", t, (unsigned) ui16_TSum, (unsigned) ui8_TSamplesNum);
        }
        for (int c = 0; c < TQB_NCAND; c++) tqb_cands[c].ms(nrm, (int) (fl & 1u), (int) ((fl & 2u) != 0u), t);
        if (fl & 4u) {
            live_n = 0;
            get_pedal_torque();
            if (live_n != 1) { fprintf(stderr, "tqbench_replay: the live hook ran %d times\n", live_n); return 1; }
            printf("C %u %u %u %u", t, (unsigned) live_seen, (unsigned) ui16_adc_pedal_torque_filtered_noExpo, (unsigned) ui16_adc_pedal_torque_delta);
            for (int c = 0; c < TQB_NCAND; c++) {
                double o = tqb_cands[c].out(t);
                uint16_t on = (uint16_t) ((o < 0.0) ? 0.0 : (o > 160.0 ? 160.0 : o + 0.5));
                printf(" %.2f %u", o, (unsigned) tqb_delta(on));
            }
            printf("\n");
        }
    }
    return 0;
}
