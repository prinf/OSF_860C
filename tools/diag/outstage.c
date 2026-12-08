// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of a FOC output stage against the daily table drive (hub task 2026-12-04,
 * ebike-docs research/foc/shadow-second-analysis-2026-12-04, section 4).
 * Host only: nothing in this file is linked into the firmware.
 *
 * Question: if a regulator, working in the frame of the measured currents, commanded
 * exactly the voltage vector the daily drive applies, would the output stage
 *     inverse Park -> SVM -> leg assignment
 * put the daily table's compare values on the three PWM legs?
 *
 * For every table index (stored angle + lead), duty step and angle:
 *   1. the daily compare values, with motor.c's own arithmetic (CCU80_0_IRQHandler);
 *   2. that vector in the naming and sign of the measured currents (channel-to-leg
 *      assignment A or B), Clarke, then Park at the angle the firmware uses for its
 *      Id / Iq (stored angle + cordic_offset): this is "Park the daily vector";
 *   3. inverse Park at the same angle, SVM, and the leg assignment that follows from
 *      A or B;
 *   4. compare with 1.
 *
 * Code under test, extracted verbatim by the Makefile:
 *   - mult_q15, park_transform_q15, sin_table, i16_LUT_SINUS: motor.c of this branch
 *     (the first two are byte-identical on foc_v2, checked by the Makefile);
 *   - inverse_park_q15, svpwm_center_clamp: motor.c of branch foc_v2.
 * Not taken from foc_v2 (the report marks them "do not reuse"): its Clarke, its angle
 * offset, its output assignment — the assignment is derived here instead.
 *
 * usage: outstage            exit 0 = every check passed
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define __RAM_FUNC
#define SIN_TABLE_SIZE          256
#define ANGLE_TO_INDEX_SHIFT    8
#include "outstage_defs_extract.inc"    // PWM_COUNTER_MAX, MIDDLE_SVM_TABLE (main.h)
#include "sin_table_extract.inc"        // sin_table (motor.c)
#include "svm_table_extract.inc"        // i16_LUT_SINUS (motor.c)
#include "park_extract.inc"             // mult_q15, park_transform_q15 (motor.c)
#include "foc_v2_extract.inc"           // inverse_park_q15, SQRT3_OVER_2_Q15, svpwm_center_clamp (foc_v2:motor.c)

#define CORDIC_OFFSET   128u            // motor.c cordic_offset: the firmware's Park angle = stored angle + 180 deg
#define PI 3.14159265358979323846

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

// motor.c CCU80_0_IRQHandler, compare values of PWM U, V, W for a table index and a duty step
static void daily_compare(uint8_t lut_index, uint16_t duty_step, int32_t cr[3])
{
    cr[0] = MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[(uint8_t) (lut_index + 171)] * duty_step) >> 8);
    cr[1] = MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[lut_index] * duty_step) >> 8);
    cr[2] = MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[(uint8_t) (lut_index + 85)] * duty_step) >> 8);
}

// channel-to-leg assignment: leg[c] = the PWM leg (0 U, 1 V, 2 W) whose current ADC channel c
// (0 I1 = "Iu", 1 I2 = "Iv", 2 I3 = "Iw" in the firmware's Clarke) measures; sign of the reading
typedef struct { const char *name; int leg[3]; int sign; } assign_t;
static const assign_t ASSIGN_A = { "A (I1 on U, I2 on W, I3 on V, sign +)", { 0, 2, 1 }, +1 };
static const assign_t ASSIGN_B = { "B (I1 on W, I2 on V, I3 on U, sign -)", { 2, 1, 0 }, -1 };

// the daily vector in the frame of the measured currents: alpha / beta in compare counts, rounded
static void daily_vector(const assign_t *as, const int32_t cr[3], int16_t *alpha, int16_t *beta)
{
    double p[3];
    for (int c = 0; c < 3; c++) p[c] = as->sign * (double) (cr[as->leg[c]] - MIDDLE_SVM_TABLE);
    *alpha = (int16_t) lround((2.0 * p[0] - p[1] - p[2]) / 3.0);
    *beta = (int16_t) lround((p[1] - p[2]) / sqrt(3.0));
}

// the output stage: (Vd, Vq) in the firmware's current frame -> compare values of PWM U, V, W
static void output_stage(const assign_t *as, int16_t vd, int16_t vq, uint16_t park_angle, int32_t out[3])
{
    int16_t va, vb;
    uint32_t pwm[3];
    inverse_park_q15(vd, vq, park_angle, &va, &vb);
    svpwm_center_clamp(va, vb, &pwm[0], &pwm[1], &pwm[2]);     // phases a, b, c in the currents' naming
    // leg assignment: phase c of the currents' naming drives leg as->leg[c]; a negative
    // sign mirrors the compare value about the middle
    for (int c = 0; c < 3; c++)
        out[as->leg[c]] = (as->sign > 0) ? (int32_t) pwm[c] : (int32_t) PWM_COUNTER_MAX - (int32_t) pwm[c];
}

typedef struct {
    int max_ll;         // largest difference of a leg-to-leg compare difference (what the motor sees)
    int max_leg;        // largest difference of one compare value
    int max_cm;         // largest difference of the common mode (mean of the three legs), x3
    long ll_hist[8];    // leg-to-leg errors by size (last bin: 7 and more)
    int clamped;        // SVM results at 0 or PWM_COUNTER_MAX
    double vq_angle_min, vq_angle_max;  // where the daily vector lies against the q axis at lead 0, deg
    long n;
} stat_t;

static void run(const assign_t *as, const assign_t *truth, stat_t *st)
{
    // lead: -7 deg .. +35 deg in q8.8 (the trim's limit and the base table's ceiling), with fractions
    static const int lead_frac[] = { 0x00, 0x55, 0xAA };
    static const int ang_frac[] = { 0x00, 0x40, 0x80, 0xC0 };
    st->max_ll = st->max_leg = st->max_cm = st->clamped = 0;
    for (int i = 0; i < 8; i++) st->ll_hist[i] = 0;
    st->vq_angle_min = 1e9; st->vq_angle_max = -1e9; st->n = 0;
    for (int lead_hi = -5; lead_hi <= 25; lead_hi++) {
        for (unsigned lf = 0; lf < 3; lf++) {
            uint16_t lead = (uint16_t) (lead_hi * 256 + lead_frac[lf]);
            for (unsigned ah = 0; ah < 256; ah++) {
                for (unsigned af = 0; af < 4; af++) {
                    uint16_t angle = (uint16_t) ((ah << 8) | ang_frac[af]);         // ui16_angle_no_lead_q8_8
                    uint8_t lut_index = (uint8_t) ((uint16_t) (angle + lead) >> 8); // motor.c ui8_lut_index
                    uint16_t park_angle = (uint16_t) (angle + (CORDIC_OFFSET << 8));
                    for (uint16_t duty = 0; duty <= 255; duty++) {
                        int32_t cr[3], out[3];
                        int16_t al, be, vd, vq;
                        daily_compare(lut_index, duty, cr);
                        // the vector as the measured currents' frame sees it (truth), then the stage under test
                        daily_vector(truth, cr, &al, &be);
                        park_transform_q15(al, be, park_angle, &vd, &vq);
                        output_stage(as, vd, vq, park_angle, out);
                        for (int i = 0; i < 3; i++) {
                            int j = (i + 1) % 3;
                            int dll = abs((int) ((out[i] - out[j]) - (cr[i] - cr[j])));
                            int dleg = abs((int) (out[i] - cr[i]));
                            if (dll > st->max_ll) st->max_ll = dll;
                            st->ll_hist[dll > 7 ? 7 : dll]++;
                            if (dleg > st->max_leg) st->max_leg = dleg;
                            if (out[i] <= 0 || out[i] >= PWM_COUNTER_MAX) st->clamped++;
                        }
                        int dcm = abs((int) ((out[0] + out[1] + out[2]) - (cr[0] + cr[1] + cr[2])));
                        if (dcm > st->max_cm) st->max_cm = dcm;
                        if (lead == 0 && duty == 255) {
                            double a = atan2((double) vq, (double) vd) * 180.0 / PI - 90.0;
                            while (a > 180.0) a -= 360.0;
                            while (a <= -180.0) a += 360.0;
                            if (a < st->vq_angle_min) st->vq_angle_min = a;
                            if (a > st->vq_angle_max) st->vq_angle_max = a;
                        }
                        st->n++;
                    }
                }
            }
        }
    }
}

int main(void)
{
    stat_t st;
    printf("output stage host test: daily table vector -> Park -> inverse Park -> SVM -> leg assignment\n");
    printf("  compare counts: %d per PWM half period, middle %d; one count = Vbat / %d\n",
           PWM_COUNTER_MAX, MIDDLE_SVM_TABLE, PWM_COUNTER_MAX);

    // 1. the stage with the leg assignment that belongs to the channel assignment
    const assign_t *both[2] = { &ASSIGN_A, &ASSIGN_B };
    for (int i = 0; i < 2; i++) {
        const assign_t *as = both[i];
        run(as, as, &st);
        printf("assignment %s: %ld cases (256 angles x 4 fractions, lead -7..+35 deg, duty 0..255)\n", as->name, st.n);
        printf("  leg mapping that follows: PWM U = %s%c, PWM V = %s%c, PWM W = %s%c (a, b, c = SVM outputs%s)\n",
               as->sign > 0 ? "" : "mirror of ", "abc"[as->leg[0] == 0 ? 0 : as->leg[1] == 0 ? 1 : 2],
               as->sign > 0 ? "" : "mirror of ", "abc"[as->leg[0] == 1 ? 0 : as->leg[1] == 1 ? 1 : 2],
               as->sign > 0 ? "" : "mirror of ", "abc"[as->leg[0] == 2 ? 0 : as->leg[1] == 2 ? 1 : 2],
               as->sign > 0 ? "" : "; mirror = 1680 - value");
        printf("  daily vector at lead 0, full duty: %.1f .. %.1f deg ahead of the firmware's q axis\n",
               st.vq_angle_min, st.vq_angle_max);
        printf("  leg-to-leg compare difference (the voltage the motor sees): max error %d counts\n", st.max_ll);
        printf("    share of leg pairs by error 0 / 1 / 2 / 3 / 4 / 5 / 6+ counts: ");
        for (int k = 0; k < 7; k++) printf("%.2f%s", 100.0 * (double) (k < 6 ? st.ll_hist[k] : st.ll_hist[6] + st.ll_hist[7]) / (3.0 * (double) st.n), k < 6 ? " / " : " %\n");
        printf("  single compare value: max difference %d counts; of it common to all three legs: up to %d counts\n",
               st.max_leg, (st.max_cm + 2) / 3);
        printf("  SVM results clamped at 0 or %d: %d\n", PWM_COUNTER_MAX, st.clamped);
        // rounding budget of the integer chain, worst case: alpha and beta each carry 0.5 (Clarke) + 1 (two
        // products of the Park) + 1 (inverse Park) = 2.5 counts; a leg-to-leg difference is at most
        // 1.5 alpha + 0.87 beta = 5.9 counts, plus the SVM's own halving. More than 6 would be an error
        // of the stage, not of its rounding.
        CHECK(st.max_ll <= 6, "leg-to-leg error %d counts is more than rounding", st.max_ll);
        CHECK(st.clamped == 0, "%d clamped SVM results inside the daily drive's range", st.clamped);
    }

    // 2. what a wrong leg assignment does: the stage wired for A while the hardware is B, and the reverse
    for (int i = 0; i < 2; i++) {
        const assign_t *truth = both[i], *wrong = both[1 - i];
        // one vector on the q axis, turned through all angles: where does it land?
        double worst_min = 1e9, worst_max = -1e9;
        for (unsigned ah = 0; ah < 256; ah++) {
            uint16_t park_angle = (uint16_t) (ah << 8);
            int32_t out[3];
            int16_t al, be, vd, vq;
            output_stage(wrong, 0, 600, park_angle, out);
            daily_vector(truth, out, &al, &be);
            park_transform_q15(al, be, park_angle, &vd, &vq);
            double a = atan2((double) vq, (double) vd) * 180.0 / PI - 90.0;
            while (a > 180.0) a -= 360.0;
            while (a <= -180.0) a += 360.0;
            if (a < worst_min) worst_min = a;
            if (a > worst_max) worst_max = a;
        }
        printf("stage wired for %c on hardware that is %c: a pure Vq command lands %.1f .. %.1f deg from the q axis\n",
               wrong->name[0], truth->name[0], worst_min, worst_max);
        CHECK(fabs(fabs(0.5 * (worst_min + worst_max)) - 60.0) < 1.5 && (worst_max - worst_min) < 3.0,
              "expected a constant 60 deg error");
    }
    printf("  (foc_v2's assignment U = a, V = c, W = b is the mapping of A)\n");

    printf("note: single compare values do NOT match the table - the difference is the same on all three legs.\n"
           "  The daily table is sin + 1/6 sin 3x; svpwm_center_clamp centres the largest and the smallest leg.\n"
           "  Same voltage between the legs, same reach (peak 800 of 840 at full duty), different common mode.\n");
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
