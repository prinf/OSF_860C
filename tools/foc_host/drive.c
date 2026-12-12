// SPDX-License-Identifier: GPL-3.0-only
// drive - the fast current loop as the ONLY drive, with 3-real-foc.md section 3's stops (ebike-docs active/best-assist,
// section 6 step 2, the desk model). l1w.c is included whole: the plant (the S2 model with its mechanics and one-way
// clutch), the real PLL and hall block, fast_step (the loop: PI from L and R, decoupling, the voltage circle's
// weakening), the high-side short. Nothing of today's drive runs here.
//
// THE DRIVE [proposal, as section 3 and 2 write it]:
//   - the push (A of Iq asked) times the governor's factor: the reference the larger of a follower (up at most 200 erps/s,
//     down with the rotor at once) and the cranks' speed (the chainring side, as erps); the factor (ref + 12 - speed) / 6
//     held to 0..1, back up over 50 ms; on positive demand only;
//   - THE STOP: the demand to 0 at once (a brake, the feet stopping); Iq's command never negative and falling no faster
//     than speed x flux / L (nominal: 15 mWb, 210 uH); Id from the weakening, held while the speed needs it (also at
//     Iq 0); the bus term: Iq's floor raised by 1 A a volt over the line (the pack at rest + 1.5 V), to 2 A at most;
//     the timers stopped (the high-side short, today's stop) once the rotor is under 30 erps;
//   - the bus: 1 mF behind 0.1 ohm to the pack; a pack that takes nothing (no charge current at all), or one that does.
// THE EVENTS: brake (the push gone, a brake on the bike side: the bike from its speed to rest in about 1.2 s); release
// (the push gone, the bike coasting, the clutch letting the rotor go); start (rest, the push on, a light load); catch
// (the rotor at rest behind a chainring the rider turns at 150 erps); noise (215 erps, steady, the governor's speed
// reading jumping +-7.5 erps at every hall edge). Every number is [calc] on an assumed plant.
// CONTROLS (--ctl): nofall (Iq's command stepped to 0), dropid (Id let go at the stop), nocrank (no crank term),
// nobus (no bus term), nonoise (the noise event without its noise), oldstop (the first run's stop: the bus floor holds the
// timers on).
// Output: one line a run, "key=value" pairs (drive_test.py reads them).

#define main l1w_main
#include "l1w.c"
#undef main

enum { E_BRAKE, E_RELEASE, E_START, E_CATCH, E_NOISE };
static const char *E_NAME[] = { "brake", "release", "start", "catch", "noise" };

typedef struct { int nofall, dropid, nocrank, nobus, nonoise, oldstop; } opt_t;

typedef struct {
    double ipeak, tc_max, vbus_max, ipack_min, iq2_min, t_engage, overshoot, short_j, t_stop, help, gov_min, p_held, id_held,
           t30, t100, erps_end, trip_ms, pre_iq, t_help, pre_tc, vb10, ip10, iq10, back10;
} res_t;

#define T_SET   0.30        // the bike side held at its speed, the loop settles
#define T_EV    0.40        // the event
#define LINE_DV 1.5         // the bus term's line over the pack at rest, V
#define GOV_DW  12.0
#define STOP_ERPS 30.0

static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }

static res_t drive(const plant_t *p, int ev, double erps0, double push, int block, const opt_t *o, double t_end)
{
    res_t r; memset(&r, 0, sizeof r);
    r.t_engage = r.t_stop = r.t30 = r.t100 = r.trip_ms = r.t_help = -1;
    const double noise_a = getenv("DRIVE_NOISE") ? atof(getenv("DRIVE_NOISE")) : 7.5; r.gov_min = 1; r.iq2_min = 1e9;
    const fast_cfg_t cfg = { 2, 0, 0, 0, 600, 210e-6, 0.068, 0.0150, 33.0 * DEG };
    pstate_t s; memset(&s, 0, sizeof s);
    double w0 = TWO_PI * erps0 / POLE_PAIRS;
    int rest = (ev == E_START || ev == E_CATCH);
    s.wr = rest ? 0 : w0; s.wb = s.ww = (ev == E_CATCH) ? TWO_PI * 150 / POLE_PAIRS : rest ? 0 : w0;
    s.phi = 0.37;
    double te0 = 1.5 * POLE_PAIRS * p->psi1 * push;
    s.d = rest ? (ev == E_START ? 1e-4 : 0) : te0 / p->kc;
    g_t = 0; g_cure = 1;
    oos_pending = false; fix_a_next = false;
    g_sector = sector_of(s.phi);
    ui8_curr_hall_pattern = sector_to_pattern[g_sector]; ui8_prev_hall_pattern = ui8_curr_hall_pattern;
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[g_sector];
    valid_prev_hall_ticks = false; hall_event_pending = false; hall_pattern_error_counter = 0;
    hall_calib_state = HALL_TO_CALIBRATE;
    memset(&pll, 0, sizeof pll); pll_init();
    // the halls read once at the power-on: the angle the sector's middle (motor.c's timeout branch, from the sector's base)
    pll.ui16_last_hall_phase_q8_8 = ui16_base_sector_q8_8[g_sector];
    pll.ui32_phase_acc_q8_24 = ((uint32_t) (uint16_t) (ui16_base_sector_q8_8[g_sector] + HALL_OFFSET_Q8_8)) << SPEED_FRAC_BITS;
    pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
    g_off = 0; g_short = 0; g_rng = 777;
    fast_t f; memset(&f, 0, sizeof f);
    f.w_fw = f.w_ff = TWO_PI * (rest ? 0 : erps0); f.wm_lp = f.wm_f = f.w_fw / POLE_PAIRS;
    mech_in_t m; memset(&m, 0, sizeof m);
    if (ev == E_CATCH) { m.locked_speed = 1; m.w_set = s.wb; }
    else if (!rest) { m.locked_speed = 1; m.w_set = w0; }
    else m.Tload = 0.5;                                   // E_START: a light net load on the bike side (N m on the shaft)
    const double vpack = VDC, cap = 1e-3;
    double vbus0 = VDC, vbus_ev = VDC;
    int off_now[3] = { 0 }, off_next[3] = { 0 }, pend[3] = { 0 }, pend_ok = 0;
    long n_end = (long) (t_end / PWM_T), n_set = (long) (T_SET / PWM_T), n_ev = (long) (T_EV / PWM_T);
    double tc_sum = 0; long tc_n = 0, n_tc_pre = 0;
    double iq_cmd = rest ? 0 : push, gov_ref = 0, gov_k = 1, gnoise = 0; int gov_on = 0, demand = 1;
    double ms_acc = 0, ipk_unused = 0, ip_ms = 0; long ip_n = 0;
    cplx iq2 = 0; double ph_sum = 0, id_sum = 0; long ph_n = 0;
    double help_sum = 0; long help_n = 0, over = 0;
    double fang, fduty, crank_rd = 0, floor_a = 0; int ms_n = 0;
    const int trace = getenv("DRIVE_TRACE") ? atoi(getenv("DRIVE_TRACE")) : 0;
    for (long n = 0; n < n_end; n++) {
        double t = n * PWM_T;
        if (n == n_set && m.locked_speed && ev != E_CATCH) { m.locked_speed = 0; m.Tload = tc_n ? tc_sum / tc_n : te0; }
        if (n == n_ev) {
            if (ev == E_BRAKE || ev == E_RELEASE) demand = 0;
            if (ev == E_BRAKE) m.Tload += p->Jb * (s.wb > 0 ? s.wb : 0) / 1.2;
        }
        // the load only holds back: the bike at rest stays there while the chain pulls less than the load (and under the brake)
        if (!m.locked_speed) m.held = s.wb <= 0 && p->kc * s.d < m.Tload;
        double target = (n < n_ev && rest) ? 0 : demand ? push : 0;
        // ---- ISR0
        g_t = t;
        isr0_hall();
        uint16_t ang = pll_get_angle_q8_8();
        if (g_short) off_next[0] = off_next[1] = off_next[2] = CNT_MAX;
        else if (pend_ok) memcpy(off_next, pend, sizeof pend);
        pend_ok = 0;
        // ---- the period
        double *pk = n >= n_ev ? &r.ipeak : &ipk_unused;
        int ne; double et[4]; int es[4];
        cplx im = plant_period(p, &s, off_now, &m, pk, &ne, et, es, t);
        double pdc = s.pdc_sum / SUB, ii = pdc / VDC, ipack = 0;
        for (int k = 0; k < 4; k++) { ipack = (vpack - VDC) / 0.1; if (block && ipack < 0) ipack = 0; VDC += (ipack - ii) * PWM_T / 4 / cap; }
        ip_ms += ipack; ip_n++;
        if (n >= n_ev && VDC > r.vbus_max) r.vbus_max = VDC;
        // the first 10 ms after the event: the bus over its value at the event, the pack's current a period, the energy
        // the bridge sends back (what a fall faster than speed x flux / L must cost)
        if (n == n_ev) vbus_ev = VDC;
        if (n >= n_ev && n < n_ev + (long) (0.010 / PWM_T)) {
            if (VDC - vbus_ev > r.vb10) r.vb10 = VDC - vbus_ev;
            if (ipack < r.ip10) r.ip10 = ipack;
            if (pdc < 0) r.back10 -= pdc * PWM_T;
        }
        double tcn = s.d > 0 ? p->kc * s.d : 0;
        if (n >= n_ev && tcn > r.tc_max) r.tc_max = tcn;
        if (n >= n_set - (long) (0.02 / PWM_T) && n < n_set && s.d > 0) { tc_sum += tcn; tc_n++; }
        if (g_short && n >= n_ev) r.short_j += 1.5 * p->R * cabs(s.i) * cabs(s.i) * PWM_T;
        for (int k = 0; k < ne; k++) {
            g_t = et[k]; g_sector = es[k]; posif_irq(now_us(), sector_to_pattern[g_sector]);
            if (ev == E_NOISE && !o->nonoise) gnoise = (2 * urand() - 1) * noise_a;
        }
        memcpy(off_now, off_next, sizeof off_now);
        // ---- ISR1: the readings with the channels' noise; the trip (the readings over 56 A in two cycles running)
        cplx im_true = im;
        if (g_noise > 0) {
            double n0 = g_noise * gauss(), n1 = g_noise * gauss(), n2 = g_noise * gauss(), cm = (n0 + n1 + n2) / 3;
            im += (2.0 / 3.0) * ((n0 - cm) + (n1 - cm) * A1 + (n2 - cm) * conj(A1));
        }
        {
            double a0 = fabs(creal(im)), a1 = fabs(creal(im * conj(A1))), a2 = fabs(creal(im * A1));
            over = (a0 > TRIP_A || a1 > TRIP_A || a2 > TRIP_A) ? over + 1 : 0;
            if (over >= 2 && r.trip_ms < 0 && n >= n_ev) r.trip_ms = (t - T_EV) * 1e3;
        }
        if ((n % cfg.every) == 0 && !g_short) {
            double Ts = PWM_T * cfg.every, w_hat = pll_w_el();
            double th_hat = TWO_PI * ang / 65536.0 + cfg.delta_c + w_hat * SAMPLE_FRAC * PWM_T;
            double e = fabs(w_hat) / TWO_PI + gnoise;
            // the governor
            double crank = o->nocrank ? 0 : crank_rd;
            if (!gov_on || n < n_set) { gov_on = 1; gov_ref = rest ? 0 : e; }   // (the follower has been running: at the riding speed)
            gov_ref = (e < gov_ref) ? e : fmin(e, gov_ref + 200 * Ts);
            double ref = fmax(gov_ref, crank);
            double kk = sat((ref + GOV_DW - e) / (GOV_DW / 2), 0, 1);
            gov_k = fmin(kk, gov_k + Ts / 0.050);
            if (n >= n_ev && gov_k < r.gov_min) r.gov_min = gov_k;
            double want = target > 0 ? target * gov_k : target;
            // the stop rules
            double fall = fabs(w_hat) * cfg.psi / cfg.L;                 // A/s
            if (o->nofall) iq_cmd = want;
            else iq_cmd = (want >= iq_cmd) ? want : fmax(want, iq_cmd - fall * Ts);
            if (iq_cmd < 0) iq_cmd = 0;
            // the bus term: a floor on what the loop is asked, not on the stop rule's command (the hub's ruling (a): under
            // 30 erps the timers' stop ignores it; control oldstop: the floor holds the timers on, as the first run)
            floor_a = o->nobus ? 0 : sat((VDC - vbus0 - LINE_DV) * 1.0, 0, 2.0);
            double iq_out = fmax(iq_cmd, floor_a);
            double id_in = (o->dropid && !demand && n >= n_ev) ? 1e-9 : 0;   // (a positive id_ref_in: fast_step takes it as Id_ref, ~0)
            int out[3];
            double delay_mid = (1.0 - SAMPLE_FRAC) * PWM_T + PWM_T + 0.5 * cfg.every * PWM_T;
            fast_step(&cfg, &f, im, th_hat, w_hat, iq_out, id_in, delay_mid, out, &fang, &fduty);
            memcpy(pend, out, sizeof pend); pend_ok = 1;
        }
        // the timers stop under 30 erps once nothing is asked (but the bus floor, (a))
        if (!g_short && n >= n_ev && !demand && (o->oldstop ? fmax(iq_cmd, floor_a) : iq_cmd) <= 0.01 && fabs(pll_w_el()) / TWO_PI < STOP_ERPS && fabs(s.wr) * POLE_PAIRS / TWO_PI < STOP_ERPS + 10) {
            g_short = 1; r.t_stop = (t - T_EV) * 1e3; memset(f.pend_off, 0, sizeof f.pend_off);
        }
        // ---- the measurements (the true rotor frame)
        double th_s = TWO_PI * s.phi + p->delta_p - s.wr * POLE_PAIRS * PWM_T * (1.0 - SAMPLE_FRAC);
        cplx idq = im_true * cexp(-I * th_s);
        iq2 += (idq - iq2) * (PWM_T / 2e-3);
        double er = fabs(s.wr) * POLE_PAIRS / TWO_PI;
        if (n >= n_ev && n < n_ev + (long) (0.010 / PWM_T) && cimag(idq) < r.iq10) r.iq10 = cimag(idq);
        if (n >= n_ev + (long) (0.002 / PWM_T) && !g_short && cimag(iq2) < r.iq2_min) r.iq2_min = cimag(iq2);
        if (n < n_ev && n >= n_ev - (long) (0.05 / PWM_T)) { r.pre_iq += cimag(idq); r.pre_tc += tcn; n_tc_pre++; }
        if (n >= n_ev) {
            if (r.t_help < 0 && tcn >= 0.5 * te0) r.t_help = (t - T_EV) * 1e3;
            if (r.t30 < 0 && er >= 30) r.t30 = (t - T_EV) * 1e3;
            if (r.t100 < 0 && er >= 100) r.t100 = (t - T_EV) * 1e3;
            if (ev == E_CATCH && r.t_engage < 0 && tcn > 0.1) r.t_engage = (t - T_EV) * 1e3;
            if (ev == E_CATCH && er - 150 > r.overshoot) r.overshoot = er - 150;
            if (!demand && !g_short && iq_cmd <= 0.01 && creal(iq2) < -1.0) { ph_sum += pdc; id_sum += creal(idq); ph_n++; }
            if (ev == E_NOISE && t >= t_end - 0.5) { help_sum += tcn; help_n++; }
        }
        ms_acc += PWM_T;
        if (ms_acc >= 1e-3) {
            ms_acc -= 1e-3; ms_n++;
            // the cadence reading (ebike_app.c's 25 ms cycle, whole rpm; 151 erps a crank turn a second = 2.52 erps an rpm):
            // the chainring side's speed while the chain is on the cog
            if (ms_n % 25 == 0) crank_rd = floor(fmax(s.wb, 0) * POLE_PAIRS / TWO_PI / 2.52) * 2.52;
            if (trace && ms_n % trace == 0) {
                double th_t = TWO_PI * s.phi + p->delta_p; cplx q = im_true * cexp(-I * th_t);
                double pe = (double) (int16_t) (ang - (uint16_t) (int64_t) llround(fmod(s.phi, 1.0) * 65536.0)) * 360.0 / 65536.0;
                printf("T %7.1f erps %6.1f pll %6.1f (err %+6.1f) bike %6.1f crank %6.1f ref %6.1f k %4.2f cmd %5.1f id %6.1f iq %6.1f duty %6.1f bus %5.2f tc %5.2f\n",
                       (t - T_EV) * 1e3, er, pll_w_el() / TWO_PI, pe, s.wb * POLE_PAIRS / TWO_PI, crank_rd, gov_ref, gov_k, iq_cmd, creal(q), cimag(q), fduty, VDC, tcn);
            }
            double ipm = ip_n ? ip_ms / ip_n : 0;
            if (n >= n_ev && ipm < r.ipack_min) r.ipack_min = ipm;
            ip_ms = 0; ip_n = 0;
        }
        r.erps_end = er;
    }
    if (n_tc_pre) { r.pre_iq /= n_tc_pre; r.pre_tc /= n_tc_pre; }
    r.help = help_n ? help_sum / help_n : 0;
    r.p_held = ph_n ? ph_sum / ph_n : 0; r.id_held = ph_n ? id_sum / ph_n : 0;
    r.vbus_max -= vbus0;                                   // reported as the rise
    if (r.iq2_min > 1e8) r.iq2_min = 0;
    return r;
}

static res_t drive_forked(const plant_t *p, int ev, double erps0, double push, int block, const opt_t *o, double t_end)
{
    int fd[2]; res_t r; memset(&r, 0, sizeof r); r.trip_ms = -2;
    if (pipe(fd)) return r;
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) { close(fd[0]); res_t x = drive(p, ev, erps0, push, block, o, t_end); ssize_t w = write(fd[1], &x, sizeof x); (void) w; fflush(stdout); _exit(0); }
    close(fd[1]);
    ssize_t got = read(fd[0], &r, sizeof r); close(fd[0]);
    int st; waitpid(pid, &st, 0);
    if (got != (ssize_t) sizeof r) { memset(&r, 0, sizeof r); r.trip_ms = -2; }
    return r;
}

// usage: drive EVENT ERPS PUSH PACK L_UH R_MOHM PSI_MWB [CTL]   (PACK: block | warm)
int main(int argc, char **argv)
{
    if (argc < 8) { fprintf(stderr, "usage: drive brake|release|start|catch|noise ERPS PUSH block|warm L_uH R_mOhm psi_mWb [nofall|dropid|nocrank|nobus|nonoise|oldstop]\n"); return 2; }
    int ev = -1;
    for (int k = 0; k < 5; k++) if (!strcmp(argv[1], E_NAME[k])) ev = k;
    if (ev < 0) { fprintf(stderr, "drive: no event %s\n", argv[1]); return 2; }
    double erps = atof(argv[2]), push = atof(argv[3]);
    int block = !strcmp(argv[4], "block");
    opt_t o; memset(&o, 0, sizeof o);
    if (argc > 8 && strcmp(argv[8], "-")) {
        if (!strcmp(argv[8], "nofall")) o.nofall = 1; else if (!strcmp(argv[8], "dropid")) o.dropid = 1;
        else if (!strcmp(argv[8], "nocrank")) o.nocrank = 1; else if (!strcmp(argv[8], "nobus")) o.nobus = 1;
        else if (!strcmp(argv[8], "nonoise")) o.nonoise = 1; else if (!strcmp(argv[8], "oldstop")) o.oldstop = 1; else { fprintf(stderr, "drive: no control %s\n", argv[8]); return 2; }
    }
    if (getenv("F2_VDC")) VDC = atof(getenv("F2_VDC"));
    frames_init();
    g_Jr = 3e-4; g_Jb = 0.03;
    add_plant(atof(argv[5]) * 1e-6, 1.76, 0, 0, 84.8);
    plant_t p = plants[0];
    p.R = atof(argv[6]) * 1e-3; p.psi1 = atof(argv[7]) * 1e-3;
    double t_end = (ev == E_BRAKE) ? 2.2 : (ev == E_RELEASE) ? 1.6 : (ev == E_NOISE) ? 1.6 : 1.4;
    res_t r = drive_forked(&p, ev, erps, push, block, &o, t_end);
    double base = V_PER_DUTY * 255 * 0.97 / (TWO_PI * p.psi1);
    printf("event=%s erps=%.0f push=%.0f pack=%s L=%s R=%s psi=%s ctl=%s base=%.0f pre_iq=%.2f ipeak=%.1f tc_max=%.2f vbus_rise=%.2f "
           "ipack_min=%.2f iq2_min=%.2f t_engage=%.1f overshoot=%.1f short_j=%.3f t_stop=%.1f help=%.3f gov_min=%.2f p_held=%.1f "
           "id_held=%.1f t30=%.1f t100=%.1f erps_end=%.1f trip_ms=%.1f t_help=%.1f pre_tc=%.3f te0=%.3f noise=%.1f vb10=%.3f ip10=%.2f iq10=%.2f back10=%.4f\n",
           E_NAME[ev], erps, push, block ? "block" : "warm", argv[5], argv[6], argv[7], argc > 8 ? argv[8] : "-", base, r.pre_iq, r.ipeak,
           r.tc_max, r.vbus_max, r.ipack_min, r.iq2_min, r.t_engage, r.overshoot, r.short_j, r.t_stop, r.help, r.gov_min, r.p_held,
           r.id_held, r.t30, r.t100, r.erps_end, r.trip_ms, r.t_help, r.pre_tc, 1.5 * POLE_PAIRS * p.psi1 * push,
           getenv("DRIVE_NOISE") ? atof(getenv("DRIVE_NOISE")) : 7.5, r.vb10, r.ip10, r.iq10, r.back10);
    return 0;
}
