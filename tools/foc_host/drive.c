// SPDX-License-Identifier: GPL-3.0-only
// drive - the fast current loop as the ONLY drive, with 3-real-foc.md section 3's stops (ebike-docs active/best-assist,
// section 6 step 2, the desk model; research/row6-desk-drive-2026-12-12.md). l1w.c is included whole: the plant (the S2
// model with its mechanics and one-way clutch), the real PLL and hall block, fast_step (the loop), the high-side short,
// the open bridge. Nothing of today's drive runs here.
//
// THE DRIVE, the third run's [proposal] (the page's section 6: the reader's design and the hub's rulings):
//   - the loop takes THIS motor's measured flux and L (each with an error: DRIVE_ERR none | fast (flux +10 %, L -10 %) |
//     slow (flux -10 %, L +10 %)); R the true one;
//   - the weakening: l1w.c's design 2 - Id an integrator on the voltage asked, budget DRIVE_BUDGET A (15);
//   - the speed cap: the loop's usable volts (0.92 vm - the dead time - R x 10 A) over (flux - L x budget), never over the
//     bus line's 57 V / (0.163 x flux / 15 mWb); the governor's factor fades to 0 over the last 10 erps under it;
//   - the governor: factor (ref + 20 - speed) / 10 in 0..1, back up over 50 ms; ref the larger of the follower (the mean of
//     the last six hall readings, up at most 200 erps/s, down at once) and the cranks' reading (rate-limited the same way);
//     the fast speed the PLL's with the edge's noise;
//   - THE STOP: the demand 0 at once; Iq's command never negative, falling no faster than 0.8 x speed x flux / L (measured);
//     Id held by the weakening; the bus term (the reading through 5 ms; 1 A a volt over the pack + 1.5 V, at most 2 A; 0
//     under 30 erps) a floor on what the loop is asked; the timers stop (the high-side short) once nothing is asked but
//     the floor and the rotor has been under 30 erps for DRIVE_HOLD ms (0);
//   - the bus: 1 mF behind 0.1 ohm to the pack, a 2 W drain (the controller and display); the pack blocked or warm.
// EVENTS: brake, release (the push gone at speed), start (rest, 25 A), catch (the rotor at rest behind cranks at 150
// erps), noise (215 erps, the speed's readings +-DRIVE_NOISE erps, new at each hall edge), slip15 / slip150 (the chain
// slips 15 / 150 ms with the push held), slip15g / slip150g (the push gone 10 / 40 ms in), top (release at cap - 5 erps),
// fault (at cap - 5 erps the bridge opens: a fault's answer). A stop asked above the motor's cap runs at cap - 5.
// CONTROLS: nofall, dropid, nocrank, nobus, nonoise, oldstop (the floor holds the timers on), crankfast (the cranks' term
// not rate-limited), narrow (the 6-12 erps fade, the follower on the fast speed: the first run's governor).
// Output: one line a run, "key=value" pairs (drive_test.py reads them). Every number is [calc] on an assumed plant.

#define main l1w_main
#include "l1w.c"
#undef main

enum { E_BRAKE, E_RELEASE, E_START, E_CATCH, E_NOISE, E_SLIP15, E_SLIP150, E_SLIP15G, E_SLIP150G, E_TOP, E_FAULT, E_N };
static const char *E_NAME[E_N] = { "brake", "release", "start", "catch", "noise", "slip15", "slip150", "slip15g", "slip150g", "top", "fault" };

typedef struct { int nofall, dropid, nocrank, nobus, nonoise, oldstop, crankfast, narrow; } opt_t;
static const char *CTL_NAME[] = { "nofall", "dropid", "nocrank", "nobus", "nonoise", "oldstop", "crankfast", "narrow" };

typedef struct {
    double ipeak, tc_max, vbus_max, ipack_min, iq2_min, t_engage, overshoot, short_j, t_stop, help, gov_min, erps_end, trip_ms,
           pre_iq, t_help, pre_tc, back, tc_short, ipk_short, slip_over, cap, erps_run, cu_pre, id_pre, back_open, pback;
} res_t;

#define T_SET   0.30        // the bike side held at its speed, the loop settles
#define T_EV    0.40        // the event
#define LINE_DV 1.5         // the bus term's line over the pack at rest, V
#define STOP_ERPS 30.0
#define DRAIN_W 2.0

static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }

// the speed cap, erps, from the measured flux and L (the page's section 6, item 4)
static double speed_cap(double psi_m, double L_m, double R, double budget)
{
    double vm = V_PER_DUTY * 255.0 * 0.97, vlim = 0.92 * vm - 4.0 / M_PI * FW_VDT - R * 10.0;
    double c = vlim / (psi_m - L_m * budget) / TWO_PI;
    double cb = 57.0 / (0.163 * psi_m / 0.015);
    return c < cb ? c : cb;
}

static res_t drive(const plant_t *p, int ev, double erps0, double push, int block, const opt_t *o, double t_end, double psi_m, double L_m)
{
    res_t r; memset(&r, 0, sizeof r);
    r.t_engage = r.t_stop = r.trip_ms = r.t_help = -1; r.gov_min = 1; r.iq2_min = 1e9;
    const double noise_a = getenv("DRIVE_NOISE") ? atof(getenv("DRIVE_NOISE")) : 7.5;
    const double hold = getenv("DRIVE_HOLD") ? atof(getenv("DRIVE_HOLD")) * 1e-3 : 0;
    fast_cfg_t cfg = { 2, 0, 0, 0, 600, L_m, p->R, psi_m, 33.0 * DEG };
    r.cap = speed_cap(psi_m, L_m, p->R, g_fw_budget);
    if (ev == E_TOP || ev == E_FAULT || ((ev == E_BRAKE || ev == E_RELEASE) && erps0 > r.cap - 5)) erps0 = r.cap - 5;
    r.erps_run = erps0;
    const int slip = ev >= E_SLIP15 && ev <= E_SLIP150G;
    const double slip_s = (ev == E_SLIP15 || ev == E_SLIP15G) ? 0.015 : 0.150, gone_s = ev == E_SLIP15G ? 0.010 : ev == E_SLIP150G ? 0.040 : -1;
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
    const double vbus0 = VDC;                             // the pack's reading before the first enable
    int off_now[3] = { 0 }, off_next[3] = { 0 }, pend[3] = { 0 }, pend_ok = 0;
    long n_end = (long) (t_end / PWM_T), n_set = (long) (T_SET / PWM_T), n_ev = (long) (T_EV / PWM_T);
    double tc_sum = 0; long tc_n = 0, n_pre = 0;
    double iq_cmd = rest ? 0 : push, gov_ref = 0, gov_k = 1, gnoise = 0; int demand = 1;
    double rd6[6] = { 0 }; int rd_i = 0, rd_n = 0;        // the last six hall readings
    double crank_rd = 0, crank_l = 0; int crank_on = 0;
    double blk_e = 0, blk_t = 0, vb_f = VDC, floor_a = 0, under = 0, net_back = 0, net_open = 0, slip_until = -1, e_ev = 0;
    double ms_acc = 0, ipk_unused = 0, ip_ms = 0; long ip_n = 0;
    cplx iq2 = 0; double help_sum = 0, cu_sum = 0, id_sum = 0; long help_n = 0, over = 0;
    double fang, fduty; int ms_n = 0;
    const int trace = getenv("DRIVE_TRACE") ? atoi(getenv("DRIVE_TRACE")) : 0;
    for (long n = 0; n < n_end; n++) {
        double t = n * PWM_T;
        if (n == n_set && m.locked_speed && ev != E_CATCH) { m.locked_speed = 0; m.Tload = tc_n ? tc_sum / tc_n : te0; }
        if (n == n_ev) {
            if (ev == E_BRAKE || ev == E_RELEASE || ev == E_TOP || ev == E_FAULT) demand = 0;
            if (ev == E_BRAKE) m.Tload += p->Jb * (s.wb > 0 ? s.wb : 0) / 1.2;
            if (ev == E_FAULT) g_off = 1;                   // a fault's answer: the six pins released
            if (slip) { m.slip = 1; slip_until = t + slip_s; }
            e_ev = fabs(s.wr) * POLE_PAIRS / TWO_PI;
        }
        if (slip && gone_s > 0 && n == n_ev + (long) (gone_s / PWM_T)) demand = 0;
        if (m.slip && t >= slip_until) {                    // the bite (l1w.c's): the chainring side takes the wheel's speed
            m.slip = 0;
            s.wb = (p->Jc * s.wb + p->Jb * s.ww) / (p->Jc + p->Jb);
            s.ww = s.wb;
        }
        // the load only holds back: the bike at rest stays there while the chain pulls less than the load (and under the brake)
        if (!m.locked_speed && !m.slip) m.held = s.wb <= 0 && p->kc * s.d < m.Tload;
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
        double pk_before = r.ipeak;
        int ne; double et[4]; int es[4];
        cplx im = plant_period(p, &s, off_now, &m, pk, &ne, et, es, t);
        if (g_short && n >= n_ev && r.ipeak > pk_before && r.ipeak > r.ipk_short) r.ipk_short = r.ipeak;
        double pdc = s.pdc_sum / SUB, ii = (pdc + DRAIN_W) / VDC, ipack = 0;
        for (int k = 0; k < 4; k++) { ipack = (vpack - VDC) / 0.1; if (block && ipack < 0) ipack = 0; VDC += (ipack - ii) * PWM_T / 4 / cap; }
        ip_ms += ipack; ip_n++;
        if (n >= n_ev && VDC > r.vbus_max) r.vbus_max = VDC;
        // the energy the bridge sends back since the event: the most the bus has taken net at any time (J)
        if (n >= n_ev) {
            net_back -= pdc * PWM_T;
            if (net_back > r.back) r.back = net_back;
            blk_e -= pdc * PWM_T; blk_t += PWM_T;             // the power back, its mean over each 100 ms
            if (blk_t >= 0.1) { if (blk_e / blk_t > r.pback) r.pback = blk_e / blk_t; blk_e = 0; blk_t = 0; }
            if (g_off) { net_open -= pdc * PWM_T; if (net_open > r.back_open) r.back_open = net_open; }
        }
        double tcn = s.d > 0 ? p->kc * s.d : 0;
        if (n >= n_ev && tcn > r.tc_max) r.tc_max = tcn;
        if (g_short && n >= n_ev && tcn > r.tc_short) r.tc_short = tcn;
        if (n >= n_set - (long) (0.02 / PWM_T) && n < n_set && s.d > 0) { tc_sum += tcn; tc_n++; }
        if (g_short && n >= n_ev) r.short_j += 1.5 * p->R * cabs(s.i) * cabs(s.i) * PWM_T;
        for (int k = 0; k < ne; k++) {
            g_t = et[k]; g_sector = es[k]; posif_irq(now_us(), sector_to_pattern[g_sector]);
            if (ev == E_NOISE && !o->nonoise) gnoise = (2 * urand() - 1) * noise_a;
            rd6[rd_i] = fabs(pll_w_el()) / TWO_PI + gnoise; rd_i = (rd_i + 1) % 6; if (rd_n < 6) rd_n++;
        }
        memcpy(off_now, off_next, sizeof off_now);
        // ---- ISR1: the readings; the trip (the readings over 56 A in two cycles running)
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
        double e_fast = fabs(pll_w_el()) / TWO_PI;
        if ((n % cfg.every) == 0 && !g_short && !g_off) {
            double Ts = PWM_T * cfg.every, w_hat = pll_w_el();
            double th_hat = TWO_PI * ang / 65536.0 + cfg.delta_c + w_hat * SAMPLE_FRAC * PWM_T;
            double e = e_fast + gnoise;
            // the governor
            double mean6 = 0; for (int k = 0; k < rd_n; k++) mean6 += rd6[k]; mean6 = rd_n ? mean6 / rd_n : e;
            double fol = o->narrow ? e : mean6;
            if (n < n_set) gov_ref = rest ? 0 : fol;
            else gov_ref = (fol < gov_ref) ? fol : fmin(fol, gov_ref + 200 * Ts);
            if (o->crankfast) crank_l = crank_rd;
            else if (crank_on) crank_l = (crank_rd < crank_l) ? crank_rd : fmin(crank_rd, crank_l + 200 * Ts);
            double ref = fmax(gov_ref, o->nocrank ? 0 : crank_l);
            double kk = o->narrow ? sat((ref + 12 - e) / 6, 0, 1) : sat((ref + 20 - e) / 10, 0, 1);
            kk = fmin(kk, sat((r.cap - e) / 10, 0, 1));
            gov_k = fmin(kk, gov_k + Ts / 0.050);
            if (n >= n_ev && gov_k < r.gov_min) r.gov_min = gov_k;
            double want = target > 0 ? target * gov_k : target;
            // the stop rules
            double fall = 0.8 * fabs(w_hat) * psi_m / L_m;                 // A/s, from the measured flux and L
            if (o->nofall) iq_cmd = want;
            else iq_cmd = (want >= iq_cmd) ? want : fmax(want, iq_cmd - fall * Ts);
            if (iq_cmd < 0) iq_cmd = 0;
            vb_f += (VDC - vb_f) * (Ts / 5e-3);
            floor_a = (o->nobus || e_fast < STOP_ERPS) ? 0 : sat((vb_f - vbus0 - LINE_DV) * 1.0, 0, 2.0);
            double iq_out = fmax(iq_cmd, floor_a);
            double id_in = (o->dropid && !demand && n >= n_ev) ? 1e-9 : 0;   // (a positive id_ref_in: fast_step takes it as Id_ref, ~0)
            int out[3];
            double delay_mid = (1.0 - SAMPLE_FRAC) * PWM_T + PWM_T + 0.5 * cfg.every * PWM_T;
            fast_step(&cfg, &f, im, th_hat, w_hat, iq_out, id_in, delay_mid, out, &fang, &fduty);
            memcpy(pend, out, sizeof pend); pend_ok = 1;
        }
        if (g_off) off_next[0] = off_next[1] = off_next[2] = 0;
        // the timers stop under 30 erps once nothing is asked (but the bus floor, ruling (a)), after DRIVE_HOLD there
        double er = fabs(s.wr) * POLE_PAIRS / TWO_PI;
        int low = e_fast < STOP_ERPS && er < STOP_ERPS + 10;
        under = low ? under + PWM_T : 0;
        if (!g_short && !g_off && n >= n_ev && !demand && (o->oldstop ? fmax(iq_cmd, floor_a) : iq_cmd) <= 0.01 && low && under >= hold) {
            g_short = 1; r.t_stop = (t - T_EV) * 1e3; memset(f.pend_off, 0, sizeof f.pend_off);
        }
        // ---- the measurements (the true rotor frame)
        double th_s = TWO_PI * s.phi + p->delta_p - s.wr * POLE_PAIRS * PWM_T * (1.0 - SAMPLE_FRAC);
        cplx idq = im_true * cexp(-I * th_s);
        iq2 += (idq - iq2) * (PWM_T / 2e-3);
        if (n >= n_ev + (long) (0.002 / PWM_T) && !g_short && !g_off && !demand && cimag(iq2) < r.iq2_min) r.iq2_min = cimag(iq2);
        if (n < n_ev && n >= n_ev - (long) (0.05 / PWM_T)) {
            r.pre_iq += cimag(idq); r.pre_tc += tcn; r.id_pre += creal(idq); cu_sum += 1.5 * p->R * cabs(idq) * cabs(idq); n_pre++;
        }
        if (n >= n_ev) {
            if (r.t_help < 0 && tcn >= 0.5 * te0) r.t_help = (t - T_EV) * 1e3;
            if (ev == E_CATCH && r.t_engage < 0 && tcn > 0.1) r.t_engage = (t - T_EV) * 1e3;
            if (ev == E_CATCH && er - 150 > r.overshoot) r.overshoot = er - 150;
            if (slip && er - e_ev > r.slip_over) r.slip_over = er - e_ev;
            if (ev == E_NOISE && t >= t_end - 0.5) { help_sum += tcn; help_n++; }
        }
        ms_acc += PWM_T;
        if (ms_acc >= 1e-3) {
            ms_acc -= 1e-3; ms_n++;
            // the cadence reading (ebike_app.c's 25 ms cycle, whole rpm; 2.52 erps an rpm): the chainring side's speed
            // (in a slip the feet fall through with it)
            if (ms_n % 25 == 0) {
                crank_rd = floor(fmax(s.wb, 0) * POLE_PAIRS / TWO_PI / 2.52) * 2.52;
                if (!crank_on) { crank_on = 1; crank_l = crank_rd; }   // the cranks were turning: their first reading
            }
            double ipm = ip_n ? ip_ms / ip_n : 0;
            if (n >= n_ev && ipm < r.ipack_min) r.ipack_min = ipm;
            ip_ms = 0; ip_n = 0;
            if (trace && ms_n % trace == 0) {
                double pe = (double) (int16_t) (ang - (uint16_t) (int64_t) llround(fmod(s.phi, 1.0) * 65536.0)) * 360.0 / 65536.0;
                printf("T %7.1f erps %6.1f pll %6.1f (err %+6.1f) bike %6.1f crank %6.1f/%6.1f ref %6.1f k %4.2f cmd %5.1f id %6.1f iq %6.1f duty %6.1f bus %5.2f tc %5.2f\n",
                       (t - T_EV) * 1e3, er, pll_w_el() / TWO_PI, pe, s.wb * POLE_PAIRS / TWO_PI, crank_rd, crank_l, gov_ref, gov_k, iq_cmd,
                       creal(idq), cimag(idq), fduty, VDC, tcn);
            }
        }
        r.erps_end = er;
    }
    if (n_pre) { r.pre_iq /= n_pre; r.pre_tc /= n_pre; r.id_pre /= n_pre; r.cu_pre = cu_sum / n_pre; }
    r.help = help_n ? help_sum / help_n : 0;
    r.vbus_max -= vbus0;                                   // reported as the rise
    if (r.iq2_min > 1e8) r.iq2_min = 0;
    return r;
}

static res_t drive_forked(const plant_t *p, int ev, double erps0, double push, int block, const opt_t *o, double t_end, double psi_m, double L_m)
{
    int fd[2]; res_t r; memset(&r, 0, sizeof r); r.trip_ms = -2;
    if (pipe(fd)) return r;
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) { close(fd[0]); res_t x = drive(p, ev, erps0, push, block, o, t_end, psi_m, L_m); ssize_t w = write(fd[1], &x, sizeof x); (void) w; fflush(stdout); _exit(0); }
    close(fd[1]);
    ssize_t got = read(fd[0], &r, sizeof r); close(fd[0]);
    int st; waitpid(pid, &st, 0);
    if (got != (ssize_t) sizeof r) { memset(&r, 0, sizeof r); r.trip_ms = -2; }
    return r;
}

// usage: drive EVENT ERPS PUSH PACK L_UH R_MOHM PSI_MWB [CTL|-]   (PACK: block | warm); env DRIVE_ERR, DRIVE_BUDGET, DRIVE_HOLD,
// DRIVE_NOISE, DRIVE_TRACE
int main(int argc, char **argv)
{
    if (argc < 8) { fprintf(stderr, "usage: drive EVENT ERPS PUSH block|warm L_uH R_mOhm psi_mWb [CTL|-]\n"); return 2; }
    int ev = -1;
    for (int k = 0; k < E_N; k++) if (!strcmp(argv[1], E_NAME[k])) ev = k;
    if (ev < 0) { fprintf(stderr, "drive: no event %s\n", argv[1]); return 2; }
    double erps = atof(argv[2]), push = atof(argv[3]);
    int block = !strcmp(argv[4], "block");
    opt_t o; memset(&o, 0, sizeof o);
    if (argc > 8 && strcmp(argv[8], "-")) {
        int *fl = (int *) &o, found = 0;
        for (unsigned k = 0; k < sizeof CTL_NAME / sizeof CTL_NAME[0]; k++) if (!strcmp(argv[8], CTL_NAME[k])) { fl[k] = 1; found = 1; }
        if (!found) { fprintf(stderr, "drive: no control %s\n", argv[8]); return 2; }
    }
    if (getenv("F2_VDC")) VDC = atof(getenv("F2_VDC"));
    frames_init();
    g_fw_design = 2;
    if (getenv("DRIVE_BUDGET")) g_fw_budget = atof(getenv("DRIVE_BUDGET"));
    g_Jr = 3e-4; g_Jb = 0.03;
    add_plant(atof(argv[5]) * 1e-6, 1.76, 0, 0, 84.8);
    plant_t p = plants[0];
    p.R = atof(argv[6]) * 1e-3; p.psi1 = atof(argv[7]) * 1e-3;
    const char *err = getenv("DRIVE_ERR") ? getenv("DRIVE_ERR") : "none";
    double kpsi = !strcmp(err, "fast") ? 1.1 : !strcmp(err, "slow") ? 0.9 : 1.0, kl = !strcmp(err, "fast") ? 0.9 : !strcmp(err, "slow") ? 1.1 : 1.0;
    if (kpsi == 1.0 && strcmp(err, "none")) { fprintf(stderr, "drive: no DRIVE_ERR %s\n", err); return 2; }
    double t_end = (ev == E_BRAKE) ? 2.2 : (ev == E_RELEASE || ev == E_NOISE || ev == E_SLIP150 || ev == E_SLIP150G) ? 1.6 : 1.4;
    if (getenv("DRIVE_TEND")) t_end = atof(getenv("DRIVE_TEND"));       // s
    res_t r = drive_forked(&p, ev, erps, push, block, &o, t_end, p.psi1 * kpsi, p.L * kl);
    printf("event=%s erps=%.0f push=%.0f pack=%s L=%s R=%s psi=%s ctl=%s err=%s budget=%.0f hold=%s cap=%.1f erps_run=%.1f pre_iq=%.2f ipeak=%.1f "
           "tc_max=%.2f vbus_rise=%.2f ipack_min=%.2f iq2_min=%.2f t_engage=%.1f overshoot=%.1f short_j=%.3f t_stop=%.1f help=%.3f "
           "gov_min=%.2f erps_end=%.1f trip_ms=%.1f t_help=%.1f pre_tc=%.3f te0=%.3f noise=%.1f back=%.4f tc_short=%.3f ipk_short=%.1f "
           "slip_over=%.1f cu_pre=%.1f id_pre=%.1f back_open=%.4f pback=%.3f\n",
           E_NAME[ev], erps, push, block ? "block" : "warm", argv[5], argv[6], argv[7], argc > 8 ? argv[8] : "-", err, g_fw_budget,
           getenv("DRIVE_HOLD") ? getenv("DRIVE_HOLD") : "0", r.cap, r.erps_run, r.pre_iq, r.ipeak, r.tc_max, r.vbus_max, r.ipack_min,
           r.iq2_min, r.t_engage, r.overshoot, r.short_j, r.t_stop, r.help, r.gov_min, r.erps_end, r.trip_ms, r.t_help, r.pre_tc,
           1.5 * POLE_PAIRS * p.psi1 * push, getenv("DRIVE_NOISE") ? atof(getenv("DRIVE_NOISE")) : 7.5, r.back, r.tc_short,
           r.ipk_short, r.slip_over, r.cu_pre, r.id_pre, r.back_open, r.pback);
    return 0;
}
