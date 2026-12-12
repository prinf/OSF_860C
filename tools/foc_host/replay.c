// SPDX-License-Identifier: GPL-3.0-only
// replay - a PWM-RAW block (recipe 6, the Currents card; rec_pwm.h) through the loop's own C on the host
// (ebike-docs active/best-assist/3-real-foc.md section 6, step 1). l1w.c is included whole: its Park convention, its
// frames (V_PER_DUTY, IDX_TO_V from the firmware's own table), its loop (fast_step) are used as they are.
//
// Input (stdin or a file): one line a record, as tools/foc_host/replay.py writes them from a block or from the model:
//     window record u v w zero_u zero_v zero_w angle duty lead vbus
// u, v, w: the 12-bit readings; angle: ISR1's Park angle (ui16_angle_for_id_prev_q8_8); duty: 8-bit; lead: ISR0's lead
// (ui16_lead_total_q8_8) in force at the record, -1 where it is not known (553's block: records 54-128 and 149-223 of a
// window have it, from 20 records after a pass: the 553 recheck's N1, rec_decode pw_lead; 549's: none); vbus: volts (553: the window state's; 549: replay.py's --vbus).
//
// For each record [calc, on the controller's nominal motor: 210 uH, 68 mOhm, 15 mWb, the frame at 33 deg]:
//   - Clarke as motor.c:1283-1284, the current -1/25 A a count (the S2 fit's polarity, l1w.c:653), the Park at the angle
//     + 33 deg + the speed x the sample's time, as the loop's (l1w.c:678); the speed from the angle's steps (1 ms low-pass);
//   - THE PROPOSED FAULT RULE (3-real-foc.md section 2) [proposal]:
//       the sum: |u + v + w| over SUM_A + SUM_K x |i| in two records running;
//       the voltage (only where the lead is known, only above 30 erps): the applied voltage in the loop's frame against the
//       motor's own, (R + j w L) i + j w psi + the dead time, low-passed 2 ms (as f2.h's rule_v), over 0.3 w psi + 0.5 V for
//       10 ms. The filter and the hold start again at each stretch with a lead; its level ratio counts from the stretch's
//       40th record (2 ms). A block's stretches are 75 records (3.9 ms): the rule's 10 ms hold cannot complete in one, so on
//       a block the ratio is what tells (over 1: the voltage does not fit the angle);
//   - the loop itself (fast_step) at 9.5 kHz, asked for the Id and Iq it measures (2 ms means), its state started as on a
//     motor already turning at the WINDOW'S MEAN current: its duty beside the record's (the two voltages: a fit, not a pass
//     line). (Until 2026-12-12 it started at record 0's current: the replay is open loop, so record 0's ripple stayed in
//     the integrators and the fit for the whole window, a swing of about 5 steps sd with the window's start. The hub's
//     ruling (b') of 14:36; research/foc/l1-duty-fit-shift-2026-12-12.md section 5.)
// --fault angle|sign|dead --at K: from record K of every window, the loop's angle 30 deg wrong / v's sign turned /
// u read as its zero; the first firing is printed in ms after K.
// Every number this prints is [calc] on an assumed motor; with a block from the bike the readings are [data].

#define main l1w_main
#include "l1w.c"
#undef main

#define SUM_A   5.0         // A
#define SUM_K   0.08        // of |i| (the reader of 2026-12-12: 8 % of 56 A is 4.5 A)
#define RULE_V_S 0.010
#define MAXREC  4096

typedef struct { int win, rec, u, v, w, zu, zv, zw, ang, duty, lead; double vbus; } row_t;
static row_t rows[MAXREC * 2];

int main(int argc, char **argv)
{
    const char *in = NULL, *fault = NULL; int at = -1, per = 0;
    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "--fault") && k + 1 < argc) fault = argv[++k];
        else if (!strcmp(argv[k], "--at") && k + 1 < argc) at = atoi(argv[++k]);
        else if (!strcmp(argv[k], "--rows")) per = 1;
        else in = argv[k];
    }
    if (fault && (at < 0 || (strcmp(fault, "angle") && strcmp(fault, "sign") && strcmp(fault, "dead")))) {
        fprintf(stderr, "replay: --fault angle|sign|dead needs --at K\n"); return 2;
    }
    FILE *f = in ? fopen(in, "r") : stdin;
    if (!f) { perror(in); return 2; }
    int n = 0;
    row_t r;
    while (fscanf(f, "%d %d %d %d %d %d %d %d %d %d %d %lf", &r.win, &r.rec, &r.u, &r.v, &r.w, &r.zu, &r.zv, &r.zw, &r.ang,
                  &r.duty, &r.lead, &r.vbus) == 12) {
        if (n == MAXREC * 2) { fprintf(stderr, "replay: more than %d records\n", MAXREC * 2); return 2; }
        rows[n++] = r;
    }
    if (!feof(f) || !n) { fprintf(stderr, "replay: the input is not rows of 12 numbers (%d read)\n", n); return 2; }
    const fast_cfg_t cfg = { 2, 0, 0, 0, 600, 210e-6, 0.068, 0.0150, 33.0 * DEG };
    for (int a = 0; a < n;) {
        int b = a; while (b < n && rows[b].win == rows[a].win) b++;
        VDC = rows[a].vbus; frames_init();
        fast_t fs; memset(&fs, 0, sizeof fs);
        double w = 0, iq_lp = 0, id_lp = 0, vf_s = 0, vr_max = 0, sum_max = 0, lvl_at = 0, d_sum = 0, d_sq = 0, idm = 0, iqm = 0, ratio_max = 0;
        cplx vf = 0; int over = 0, fire_sum = -1, fire_v = -1, loops = 0, vlead = 0, run = 0, nchk = 0;
        for (int k = a; k < b; k++) {
            const row_t *q = &rows[k]; int K = k - a, faulty = fault && K >= at;
            double cu = q->u - q->zu, cv = q->v - q->zv, cw = q->w - q->zw;
            if (faulty && !strcmp(fault, "dead")) cu = 0;
            if (faulty && !strcmp(fault, "sign")) cv = -cv;
            if (k + 1 < b || k > a) {           // the speed from the angle's steps (the PLL's own increments)
                int j = (k + 1 < b) ? k + 1 : k, i = j - 1;
                double we = TWO_PI * (int16_t) (uint16_t) (rows[j].ang - rows[i].ang) / 65536.0 / PWM_T;
                w = (K == 0) ? we : w + (we - w) * (PWM_T / 1e-3);
            }
            cplx ab = -((2 * cu - cv - cw) / 3 + I * (cv - cw) / sqrt(3.0)) / COUNTS_PER_A;
            double th = TWO_PI * q->ang / 65536.0 + cfg.delta_c + w * SAMPLE_FRAC * PWM_T + (faulty && !strcmp(fault, "angle") ? 30 * DEG : 0);
            cplx idq = ab * cexp(-I * th);
            idm += creal(idq); iqm += cimag(idq);
            // the sum
            double s = fabs(cu + cv + cw) / COUNTS_PER_A, lvl = SUM_A + SUM_K * cabs(ab);
            if (s > sum_max) { sum_max = s; lvl_at = lvl; }
            if (s / lvl > ratio_max) ratio_max = s / lvl;
            over = (s > lvl) ? over + 1 : 0;
            if (over >= 2 && fire_sum < 0) fire_sum = K;
            // the voltage, where the lead is known
            run = (q->lead >= 0) ? run + 1 : 0;
            if (run == 1) { vf = 0; vf_s = 0; }
            if (run) {
                vlead = 1;
                double chi = TWO_PI * ((q->ang + q->lead) / 65536.0 + IDX_TO_V) - (th + w * (1.5 - SAMPLE_FRAC) * PWM_T);
                cplx v = q->duty * V_PER_DUTY * cexp(I * chi);
                cplx want = (cfg.R + I * w * cfg.L) * idq + I * w * cfg.psi + (cabs(idq) > 1 ? 4.0 / M_PI * FW_VDT * idq / cabs(idq) : 0);
                vf += (PWM_T / 2e-3) * (v - want - vf);
                double vlim = 0.3 * fabs(w) * cfg.psi + 0.5;
                if (run >= 40) { nchk++; if (cabs(vf) / vlim > vr_max) vr_max = cabs(vf) / vlim; }
                vf_s = (fabs(w) > TWO_PI * 30 && cabs(vf) > vlim) ? vf_s + PWM_T : 0;
                if (vf_s >= RULE_V_S && fire_v < 0) fire_v = K;
            }
            // the loop, at 9.5 kHz, asked for what it measures
            iq_lp += (PWM_T / 2e-3) * (cimag(idq) - iq_lp);
            id_lp += (PWM_T / 2e-3) * (creal(idq) - id_lp);
            if (K == 0) {       // the loop's state as on a motor already turning at the window's mean current: its
                                // speeds, and its integrators holding the R drop and the dead time (the motor's own, not
                                // the record's voltage). The mean: each record Parked at its own angle (an offline replay
                                // looks ahead; record 0 alone carries its ripple into the whole fit)
                cplx sm = 0;
                for (int j = a; j < b; j++) {
                    const row_t *r2 = &rows[j];
                    double u2 = r2->u - r2->zu, v2 = r2->v - r2->zv, w2 = r2->w - r2->zw;
                    cplx ab2 = -((2 * u2 - v2 - w2) / 3 + I * (v2 - w2) / sqrt(3.0)) / COUNTS_PER_A;
                    sm += ab2 * cexp(-I * (TWO_PI * r2->ang / 65536.0 + cfg.delta_c + w * SAMPLE_FRAC * PWM_T));
                }
                cplx i0 = sm / (b - a);
                double ia = cabs(i0), vt = ia > 1 ? 4.0 / M_PI * FW_VDT / ia : 0;
                fs.w_ff = fs.w_fw = w; fs.wm_lp = fs.wm_f = w / POLE_PAIRS; iq_lp = cimag(i0); id_lp = creal(i0);
                fs.xd = (cfg.R + vt) * creal(i0); fs.xq = (cfg.R + vt) * cimag(i0);
            }
            if ((K % cfg.every) == 0) {
                int o[3]; double la, ld;
                fast_step(&cfg, &fs, ab, th, w, iq_lp, id_lp, 1.5 * PWM_T, o, &la, &ld);
                if (K >= 40) { d_sum += ld - q->duty; d_sq += (ld - q->duty) * (ld - q->duty); loops++; }
            }
            if (per) printf("  %d %3d %8.3f %8.3f %7.1f %6.2f\n", q->win, q->rec, creal(idq), cimag(idq), w / TWO_PI, s);
        }
        int m = b - a;
        printf("window %d: %d records, Id %.2f Iq %.2f A (means), %.0f erps at the end, vbus %.1f V\n", rows[a].win, m, idm / m,
               iqm / m, w / TWO_PI, rows[a].vbus);
        printf("  the sum: at most %.2f A (level there %.2f A), %.2f of the level at most; fires %s", sum_max, lvl_at, ratio_max,
               fire_sum < 0 ? "never" : "");
        if (fire_sum >= 0) printf("at record %d (%.2f ms after %d)", fire_sum + rows[a].rec, (fire_sum - (at < 0 ? 0 : at)) * PWM_T * 1e3, at < 0 ? 0 : at);
        printf("\n  the voltage: ");
        if (!vlead) printf("NOT CHECKABLE: the block holds no lead\n");
        else if (fire_v < 0) printf("fires never (%.2f of its level at most, over %d records)\n", vr_max, nchk);
        else printf("fires at record %d (%.2f ms after %d)\n", fire_v + rows[a].rec, (fire_v - (at < 0 ? 0 : at)) * PWM_T * 1e3, at < 0 ? 0 : at);
        if (loops) printf("  the loop (fast_step, 9.5 kHz, asked for the measured Id and Iq): its duty - the record's %.1f mean, %.1f rms steps\n",
                          d_sum / loops, sqrt(d_sq / loops));
        a = b;
    }
    return 0;
}
