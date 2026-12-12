// SPDX-License-Identifier: GPL-3.0-only
// f2.h - F2 (ebike-docs research/f2-loop-2026-12-11.md): the loop against 537's drive over every motor that fits. Included
// twice by l1w.c: the loop's failure rule and the faults it must see; then (F2_MAIN) the motors, the events, the runs
#ifndef F2_MAIN
enum { F2_NO_FAULT, F2_ANGLE, F2_READING, F2_PUSH_GONE, F2_RAMP };
// F2_BLIND=STEPS[,recompute]: a leg that stands over STEPS counts from the middle (of 840) has too short a window to be read:
// its reading is 0, or (recompute) the largest such is computed from the other two and the sum is looked at only in the rest
static double f2_sum; static int f2_sum_valid;           // the three readings' sum, A (0 in truth)
static double f2_read[3];
static double f2_fault(int fault, cplx *im, const int off[3])      // returns what the loop's angle is turned by
{
    static int at = -1, again;
    if (at < 0) { const char *e = getenv("F2_BLIND"); at = e ? atoi(e) : 9999; again = e && strchr(e, ','); }
    double i[3] = { creal(*im), creal(*im * conj(A1)), creal(*im * A1) };
    int most = 0, ph[3];
    for (int k = 0; k < 3; k++) ph[LEG_TO_PHASE[k]] = off[k];
    for (int k = 1; k < 3; k++) if (ph[k] > ph[most]) most = k;
    if (fault == F2_READING) i[0] = 0;
    static double gain = -1; if (gain < 0) gain = getenv("F2_GAIN") ? atof(getenv("F2_GAIN")) : 1; i[1] *= gain;      // (channel 2's: 0.92)
    f2_sum_valid = !again || ph[most] <= at;
    for (int k = 0; k < 3; k++) if (ph[k] > at) i[k] = 0;
    if (again && ph[most] > at) i[most] = -(i[(most + 1) % 3] + i[(most + 2) % 3]);
    f2_sum = i[0] + i[1] + i[2];
    memcpy(f2_read, i, sizeof i);
    if (fault == F2_READING || ph[most] > at || gain != 1) *im = (2.0 / 3.0) * (i[0] + i[1] * A1 + i[2] * conj(A1));
    return (fault == F2_ANGLE) ? 30.0 * DEG : 0;
}
static int f2_quiet;      // F2b's retry: the rotor's speed changes as in a slip: only the sum counts
// the failure rule: 1 = hand back
static int f2_rule(const fast_cfg_t *c, fast_t *f, cplx idq)
{
    double Ts = PWM_T * c->every, a = Ts / 2e-3, w = f->w_ff;
    cplx v = f->vd + I * f->vq;
    // what the voltage should be at this speed and current, the dead time with it
    cplx want = (c->R + I * w * c->L) * idq + I * w * c->psi + (cabs(idq) > 1 ? 4.0 / M_PI * FW_VDT * idq / cabs(idq) : 0);
    double id_ref = f->id_ref_now, iq_now = f->iq_ref_now;
    f->rule_err += a * ((id_ref + I * iq_now) - idq - f->rule_err);
    f->rule_v += a * (v - want - f->rule_v);
    f->rule_err_s = cabs(f->rule_err) > 5.0 ? f->rule_err_s + Ts : 0;
    f->rule_sat_s = (f->sat_periods && cabs(f->rule_err) > 3.0) ? f->rule_sat_s + Ts : 0;
    f->rule_v_s = cabs(f->rule_v) > 0.3 * fabs(w) * c->psi + 0.5 ? f->rule_v_s + Ts : 0;
    // added after the first runs (F2_SUM=1): the rule as written before them does not see a dead reading
    static int sum_on = -1; if (sum_on < 0) sum_on = getenv("F2_SUM") != NULL;
    static double sum_a = 3.0, sum_hold = 0.010, sum_tau = 2e-3;       // F2_SUM=A,hold s,low-pass s
    if (sum_on && f->rule_sum == 0) sscanf(getenv("F2_SUM"), "%lf,%lf,%lf", &sum_a, &sum_hold, &sum_tau);
    if (f2_sum_valid) f->rule_sum += (Ts / sum_tau < 1 ? Ts / sum_tau : 1) * (fabs(f2_sum) - f->rule_sum);
    f->rule_sum_s = sum_on && f->rule_sum > sum_a ? f->rule_sum_s + Ts : 0;
    if (f2_quiet) f->rule_err_s = f->rule_sat_s = f->rule_v_s = 0;
    f->rule_why = f->rule_err_s >= 0.010 ? 1 : f->rule_sat_s >= 0.020 ? 2 : f->rule_v_s >= 0.010 ? 3 : f->rule_sum_s >= sum_hold ? 4 : 0;
    return f->rule_why;
}
#else
static void f2_plants(void)
{
    static const double L[6] = { 150, 168, 190, 212, 235, 250 }, R[3] = { 52, 68, 78 }, V[3] = { 1.6, 1.8, 2.0 }, J[3] = { 1.5e-4, 3e-4, 5e-4 };
    static const struct { double r5, k5; } form[4] = { { 0, 0 }, { 0.106, 0 }, { 0, 1.15e-4 }, { 0.10, 0.98e-4 } };
    npl = 0;
    for (int l = 0; l < 6; l++) for (int r = 0; r < 3; r++) for (int v = 0; v < 3; v++) for (int k = 0; k < 4; k++) for (int j = 0; j < 3; j++) {
        g_Jr = J[j]; g_Jb = 0.03;       // (the bike and rider, 100 kg, on the motor's shaft)
        add_plant(L[l] * 1e-6, V[v], form[k].r5, form[k].k5, 84.8);
        plants[npl - 1].R = R[r] * 1e-3;
        snprintf(plants[npl - 1].name, sizeof plants[0].name, "%.0f,%.0f,%.1f,%d,%.1f", L[l], R[r], V[v], k, J[j] * 1e4);
    }
}
// the events: a run a line: L,R,Vdt,form,Jr,angle,event,erps,amps,drive, pre,stray,peak,swing,back ms,id max,fired ms,why
static int f2_main(int from, int to)
{
    static const struct { const char *name; scen_t s; int cure; double end; } ev[] = {
        { "up", { D_LOAD_UP }, 0, 1.2 }, { "down", { D_LOAD_DOWN }, 0, 1.2 }, { "zero", { D_RELEASE }, 0, 1.2 },
        { "slip15", { D_SLIP, 0, 0, 0.015 }, 0, 1.2 }, { "slip150", { D_SLIP, 0, 0, 0.150 }, 0, 1.5 },
        { "slipgone", { D_SLIP, 0, 0, 0.150, F2_PUSH_GONE }, 0, 1.5 },      // the same, the push gone after 40 ms
        { "false", { D_GLITCH_CURE }, 1, 1.2 }, { "nocure", { D_GLITCH_TODAY }, 0, 1.2 },
        { "still", { D_LOAD_UP, 0, 0, -1 }, 0, 1.2 }, { "wrong30", { D_LOAD_UP, 0, 0, -1, F2_ANGLE }, 0, 1.2 }, { "dead", { D_LOAD_UP, 0, 0, -1, F2_READING }, 0, 1.2 },
    };
    static const double ang[3] = { -6, 0, 6 };
    // F2_SET: "erps,erps,...:amps,amps" in place of the page's
    double erps[8] = { 60, 100, 150, 200, 260 }, amps[4] = { 15, 25 }; int nw = 5, na = 2;
    if (getenv("F2_SET")) {
        char *q = getenv("F2_SET");
        for (nw = 0; nw < 8; ) { erps[nw++] = strtod(q, &q); if (*q++ != ',') break; }
        for (na = 0; na < 4; ) { amps[na++] = strtod(q, &q); if (*q++ != ',') break; }
    }
    static const char *drive[3] = { "today", "loop9", "loop19" };
    f2_on = 1;
    f2_plants();
    for (int ip = from; ip < to && ip < npl; ip++) for (unsigned e = 0; e < sizeof ev / sizeof ev[0]; e++)
        for (int w = 0; w < nw; w++) for (int a = 0; a < na; a++) for (int c = 0; c < 3; c++) for (int d = 0; d < (c ? 3 : 1); d++) {
            int rule_only = e >= 8;
            if (c == 2 && plants[ip].R != 0.068) continue;
            if (getenv("F2_TODAY_ONLY") && c) continue;
            if (rule_only && c != 1 && !getenv("F2_ONLY")) continue;
            if (getenv("F2_ONLY") && strcmp(getenv("F2_ONLY"), ev[e].name)) continue;
            if (e == 7 && plants[ip].L * 1e6 != 212) continue;
            scen_t s = ev[e].s;
            s.erps0 = erps[w]; s.iq0 = amps[a];
            fast_cfg_t cfg = { c == 1 ? 2 : 1, 0, 0, 0, c == 1 ? 600 : 800, 210e-6, 0.068, 0.0150, (33.0 + (c ? ang[d] : 0)) * DEG };
            T_END = ev[e].end;
            if (getenv("F2_END")) T_END = atof(getenv("F2_END"));
            result_t r = run_forked(&plants[ip], &s, c > 0, &cfg, ev[e].cure);
            printf("%s,%.0f,%s,%.0f,%.0f,%s,%.2f,%.2f,%.1f,%.2f,%.0f,%.1f,%.1f,%d,%d\n", plants[ip].name, c ? ang[d] : 0, ev[e].name, erps[w], amps[a], drive[c],
                   r.iq_pre, r.excess, r.ipeak, r.swing, r.t_rec_ms, r.id_max, r.fire_ms, r.fire_why, r.ok);
            if (getenv("F2_EXTRA")) printf("X,%.1f,%.0f,%.0f,%.2f,%.2f\n", r.trip_ms, r.erps_min, r.erps_max, r.te_max, r.tc_max);
            if (getenv("F2_REGEN")) printf("REGEN,%s,%s,%.0f,%.0f,%.1f,%.1f,%.1f,%.0f,%.3f,%.2f,%.2f,%.2f,%.0f\n", ev[e].name, drive[c], erps[w], amps[a], r.ib_min, r.regen_j, r.erps_min, r.chain_ms, r.chain_ns, r.ibms_min, r.regen_net_j, r.vbus_max, r.ipeak);
            if (getenv("F2_TRIP")) printf("TRIP,%s,%s,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f\n", ev[e].name, drive[c], erps[w], amps[a], c ? ang[d] : 0, r.ipeak, r.trip_ms, r.fire_ms);
        }
    return 0;
}
// F2b (ebike-docs research/f2b-2026-12-11.md): V,kc,margin, then F2's line, jump,hands,loop_at. FROM TO: of the 20 motors
static int f2b_main(int from, int to)
{
    static const struct { const char *name; scen_t s; int cure; double end; } ev[] = {
        { "up", { D_LOAD_UP }, 0, 1.2 }, { "down", { D_LOAD_DOWN }, 0, 1.2 }, { "zero", { D_RELEASE }, 0, 1.2 },
        { "slip15", { D_SLIP, 0, 0, 0.015 }, 0, 1.2 }, { "slip150", { D_SLIP, 0, 0, 0.150 }, 0, 1.5 },
        { "slipgone", { D_SLIP, 0, 0, 0.150, F2_PUSH_GONE }, 0, 1.5 }, { "false", { D_GLITCH_CURE }, 1, 1.2 },
        { "ramp", { D_LOAD_UP, 0, 0, -1, F2_RAMP }, 0, 2.1 },
        { "still", { D_LOAD_UP, 0, 0, -1 }, 0, 1.2 }, { "wrong30", { D_LOAD_UP, 0, 0, -1, F2_ANGLE }, 0, 1.2 }, { "dead", { D_LOAD_UP, 0, 0, -1, F2_READING }, 0, 1.2 },
    };
    static const double volts[4] = { 42, 46, 50, 54 }, erps[7] = { 60, 100, 150, 180, 200, 230, 260 }, amps[3] = { 5, 15, 25 };
    static const double ang[3] = { -6, 0, 6 }, margin[2] = { 0.92, 1.0 };
    int list[32], nl = 0;
    for (int l = 1; l < 5; l++) for (int k = 0; k < 4; k++) for (int j = 0; j < 3; j++)
        if (l != 2 && (k == 0 || k == 3 || (l == 3 && j == 1))) list[nl++] = (((l * 3 + 1) * 3 + 1) * 4 + k) * 3 + j;
    f2_on = 1;
    f2_plants();
    for (int q = from; q < to && q < nl; q++) for (int iv = 0; iv < 4; iv++) for (int kc = 25; kc >= 10; kc -= 15)
        for (unsigned e = 0; e < sizeof ev / sizeof ev[0]; e++) for (int w = 0; w < 7; w++) for (int a = 0; a < 3; a++)
            for (int mg = -1; mg < 2; mg++) for (int d = 0; d < (mg < 0 ? 1 : 3); d++) {
                if (getenv("F2_ONLY") && strcmp(getenv("F2_ONLY"), ev[e].name)) continue;
                plant_t p = plants[list[q]];
                p.kc = kc; p.cc = 2 * g_zeta * sqrt(kc * p.Jr);
                VDC = volts[iv]; frames_init();
                scen_t s = ev[e].s;
                s.erps0 = erps[w]; s.iq0 = amps[a];
                double mm = mg < 0 ? 0.92 : margin[mg];
                char b[16]; snprintf(b, sizeof b, "%.2f", mm); setenv("L1W_FW_MARGIN", b, 1);
                f2b_border = 0.97 * 0.97 * 255 * mm;
                fast_cfg_t cfg = { 2, 0, 0, 0, 600, 210e-6, 0.068, 0.0150, (33.0 + (mg < 0 ? 0 : ang[d])) * DEG };
                T_END = ev[e].end;
                result_t r = run_forked(&p, &s, mg >= 0, &cfg, ev[e].cure);
                printf("%.0f,%d,%.2f,%s,%.0f,%s,%.0f,%.0f,%s,%.2f,%.2f,%.1f,%.2f,%.0f,%.1f,%.1f,%d,%d,%.2f,%d,%d,%d", VDC, kc, mm, p.name, mg < 0 ? 0 : ang[d], ev[e].name, erps[w], amps[a], mg < 0 ? "today" : "loop",
                       r.iq_pre, r.excess, r.ipeak, r.swing, r.t_rec_ms, r.id_max, r.fire_ms, r.fire_why, r.ok, r.jump, r.hands, r.loop_at, r.loop_100);
                if (getenv("F2_RETRY")) printf(",%.1f,%d", r.off_ms, r.off_why);
                printf("\n");
            }
    return 0;
}
#endif
