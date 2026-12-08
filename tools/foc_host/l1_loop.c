// SPDX-License-Identifier: GPL-3.0-only
// l1_loop — L1 of the fast-loop plan (ebike-docs research/foc/l1-loop-on-host-2026-12-09.md): a current loop closed
// in the S2 motor model at 9.5 kHz and 19 kHz, against today's drive, on a set of disturbances, over the range of
// motor parameters the S2 fit leaves open.
//
// THE PLANT (the S2 model of tools/foc_host/h1_model.py, re-typed in C):
//   L di/dt = v - R i - e - v_dead in the stator frame (amps, volts), 8 sub-steps per PWM period;
//   e = w [psi1 j e^{j th} + c5 e^{-j5 th} + c7 e^{j7 th}] (the back-EMF with its 5th and 7th);
//   v_dead per leg = Vdt clamp(i_k / I0) against the leg's current;
//   the legs from compare values: (cmp - 840) x Vdc / 1680; the table sin + sin3 / 6 (fundamental 923.8 per unit);
//   the speed PRESCRIBED by the scenario (a mid-drive: the crank and the bike's mass set it; the motor's torque
//   does not move it within the 0.3 s of a case).
// THE SAMPLING: the current is read at 0.5 T + 5 us into a period (ISR1's instant); new compare values take effect
//   at the start of the next period.
// THE CONTROLLERS:
//   today   — the duty-mode drive (voltage magnitude and lead; see today_drive(): re-typed, the glue documented there);
//   fast    — a PI current loop in the rotor frame at 19 kHz (every period) or 9.5 kHz (every other), with the
//             back-EMF and cross-coupling fed forward, a voltage circle limit with anti-windup, the angle advanced
//             to the middle of the period the voltage applies in, an 8-bit (today's table: 256 angles x duty 0..255)
//             or 16-bit (angle 16 bits, amplitude to one compare count) modulator, and optionally dead-time
//             compensation from the reference current's direction with a band.
// Every number this prints is [calc] on an assumed plant; the plant's range is the point (see the page).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>

#define PWM_T      (1.0 / 19047.6)
#define SUB        8
#define CNT_MID    840
#define CNT_MAX    1680
#define FUND_SCALE 923.8
#define SAMPLE_FRAC (0.5 + 5e-6 / PWM_T)
#define COUNTS_PER_A 25.0
#define TRIP_A     56.0      // phase trip, 1,400 counts at 25 counts / A
#define VDC        49.0
#define TWO_PI     (2.0 * M_PI)

typedef double complex cplx;
static const cplx A1 = -0.5 + 0.86602540378443865 * I;     // e^{j 2pi/3}

// ---------------------------------------------------------------------------------------------------------------
// the plant
// ---------------------------------------------------------------------------------------------------------------
typedef struct {
    const char *name;
    double psi1, L, R, Vdt, I0;
    cplx c5, c7;          // the constant back-EMF 5th (backward) and 7th, Wb
    cplx k5;              // the load-dependent backward 5th: Wb per amp of |i| (round 5 of the critique)
} plant_t;

typedef struct {
    cplx i;             // stator current, amps
    double th;          // rotor electrical angle
    double w;           // rotor electrical speed, rad/s
} plant_state_t;

static double sat(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

// one PWM period with the given per-leg compare offsets (counts about the middle); returns the current sampled at
// SAMPLE_FRAC. w_end: the speed at the end of the period (linear in between).
static cplx plant_period(const plant_t *p, plant_state_t *s, const int off[3], double w_end, double *ipeak)
{
    double vleg[3];
    for (int k = 0; k < 3; k++) vleg[k] = off[k] * VDC / CNT_MAX;
    double dt = PWM_T / SUB, w0 = s->w;
    cplx sampled = s->i;
    int got = 0;
    for (int j = 0; j < SUB; j++) {
        double w = w0 + (w_end - w0) * (j + 0.5) / SUB;
        double th = s->th + w * dt * 0.5;
        cplx i = s->i;
        double ik[3] = { creal(i), creal(i * conj(A1)), creal(i * A1) };   // i_k = Re(i a^-k)
        double vk0 = vleg[0] - p->Vdt * sat(ik[0] / p->I0, -1, 1);
        double vk1 = vleg[1] - p->Vdt * sat(ik[1] / p->I0, -1, 1);
        double vk2 = vleg[2] - p->Vdt * sat(ik[2] / p->I0, -1, 1);
        cplx v = (2.0 / 3.0) * (vk0 + vk1 * A1 + vk2 * conj(A1));
        cplx ej = cexp(I * th);
        cplx ej5 = conj(ej * ej * ej * ej * ej);
        cplx ej7 = ej * ej * ej * ej * ej * ej * ej;
        cplx e = w * (p->psi1 * I * ej + (p->c5 + p->k5 * cabs(i)) * ej5 + p->c7 * ej7);
        s->i = i + dt * (v - p->R * i - e) / p->L;
        s->th += w * dt;
        cplx ni = s->i;
        double a0 = fabs(creal(ni)), a1 = fabs(creal(ni * conj(A1))), a2 = fabs(creal(ni * A1));
        double am = a0 > a1 ? a0 : a1; if (a2 > am) am = a2;
        if (am > *ipeak) *ipeak = am;
        if (!got && (j + 1) * dt >= SAMPLE_FRAC * PWM_T - 1e-12) { sampled = s->i; got = 1; }
    }
    s->w = w_end;
    return sampled;
}

// ---------------------------------------------------------------------------------------------------------------
// the modulator: a voltage vector (volts, stator frame) to three compare offsets
// ---------------------------------------------------------------------------------------------------------------
static double table_shape(double x) { return FUND_SCALE * (sin(x) + sin(3 * x) / 6.0); }   // peak 800
static int lut8[256];
static void lut_init(void) { for (int i = 0; i < 256; i++) lut8[i] = (int) lround(table_shape(TWO_PI * i / 256.0)); }

// v_k = A cos(thv - 2 pi k / 3) is sin(thv + pi/2 - 2 pi k / 3): the table read at thv + 90 deg, legs 120 deg apart
static void modulate(cplx v, int bits16, int off[3], double *duty_used)
{
    double amp_counts = cabs(v) / VDC * CNT_MAX / FUND_SCALE;     // per unit of the table's fundamental
    double thv = carg(v) + M_PI / 2;
    if (!bits16) {
        int duty = (int) lround(amp_counts * 256.0);
        if (duty > 255) duty = 255;
        int idx = (int) lround(thv * 256.0 / TWO_PI) & 0xFF;
        off[0] = (lut8[idx] * duty) >> 8;
        off[1] = (lut8[(idx + 171) & 0xFF] * duty) >> 8;          // -120 deg
        off[2] = (lut8[(idx + 85) & 0xFF] * duty) >> 8;           // +120 deg
        if (duty_used) *duty_used = duty;
    } else {
        double a = amp_counts;
        if (a > 255.0 / 256.0) a = 255.0 / 256.0;
        double th16 = round(thv * 65536.0 / TWO_PI) * TWO_PI / 65536.0;
        for (int k = 0; k < 3; k++) {
            int o = (int) lround(a * table_shape(th16 - TWO_PI * k / 3.0));
            off[k] = o > CNT_MID ? CNT_MID : o < -CNT_MID ? -CNT_MID : o;
        }
        if (duty_used) *duty_used = a * 256.0;
    }
}

// the largest fundamental the modulator gives, volts
static double v_max(void) { return 255.0 / 256.0 * FUND_SCALE * VDC / CNT_MAX; }

// ---------------------------------------------------------------------------------------------------------------
// the scenarios: speed, target and angle-error profiles
// ---------------------------------------------------------------------------------------------------------------
enum { D_SPEED_STEP, D_CHAIN_BITE, D_RELEASE, D_GLITCH_TODAY, D_GLITCH_CURE, D_HELD_STEP, D_FIXED_VECTOR, D_COUNT };
static const char *d_name[D_COUNT] = {
    "speed +10 erps in 5 ms", "chain bite -25 erps in 3 ms", "release from 10 A at 1.05 x base speed",
    "hall glitch, today's PLL", "hall glitch, the cure", "held wheel, Iq step", "fixed-vector step (d axis)",
};

#define T_DIST 0.15          // the disturbance's time
#define T_END  0.30

// a hall glitch's PLL-minus-rotor angle after the event (degrees, per PWM period), from hall_cure_sim's case 1 at
// 100 erps (today: the real block and PLL; the cure: its gate). Loaded from files if present, else a fitted shape.
#define GL_MAX 4096
static double gl_today[GL_MAX], gl_cure[GL_MAX];
static int gl_n_today, gl_n_cure;
static void load_glitch(const char *path, double *dst, int *n)
{
    FILE *f = fopen(path, "r");
    *n = 0;
    if (!f) return;
    while (*n < GL_MAX && fscanf(f, "%lf", &dst[*n]) == 1) (*n)++;
    fclose(f);
}

typedef struct {
    int dist;
    double erps0;          // the speed before the disturbance
    double iq0;            // the operating current before it, amps (driving positive)
} scen_t;

static double erps_at(const scen_t *sc, const plant_t *p, double t)
{
    (void) p;
    double e = sc->erps0;
    if (sc->dist == D_SPEED_STEP && t > T_DIST) e += 10.0 * sat((t - T_DIST) / 0.005, 0, 1);
    if (sc->dist == D_CHAIN_BITE && t > T_DIST) e -= 25.0 * sat((t - T_DIST) / 0.003, 0, 1);
    if (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) e = 0;
    return e;
}

static double iq_target_at(const scen_t *sc, double t)
{
    if (sc->dist == D_RELEASE && t > T_DIST) return 0;
    if (sc->dist == D_HELD_STEP) return t > T_DIST ? sc->iq0 : 0;
    if (sc->dist == D_FIXED_VECTOR) return 0;
    return sc->iq0;
}

static double id_target_fixed(const scen_t *sc, double t)
{
    return (sc->dist == D_FIXED_VECTOR && t > T_DIST) ? sc->iq0 : 0;
}

static double angle_err_at(const scen_t *sc, double t)
{
    if (t <= T_DIST) return 0;
    long n = (long) ((t - T_DIST) / PWM_T);
    if (sc->dist == D_GLITCH_TODAY) return (n < gl_n_today ? gl_today[n] : 0) * M_PI / 180;
    if (sc->dist == D_GLITCH_CURE) return (n < gl_n_cure ? gl_cure[n] : 0) * M_PI / 180;
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------
// the fast loop
// ---------------------------------------------------------------------------------------------------------------
typedef struct {
    int every;            // 1 = 19 kHz, 2 = 9.5 kHz
    int bits16;
    int comp;             // dead-time compensation from the reference current's direction
    double fc_hz;         // the design bandwidth
    double L, R, psi;     // the controller's (nominal) motor parameters
    double comp_v, comp_band;
} fast_cfg_t;

typedef struct {
    double xd, xq;        // integrators, volts
    double id_fw;         // field weakening's d reference, amps (a slow integrator on the voltage margin)
    int off[3];
    cplx v_last;
    int sat_periods;
} fast_t;

static void fast_step(const fast_cfg_t *c, fast_t *f, cplx i_meas, double th_ctrl, double w, double iq_ref,
                      double id_ref_in)
{
    double Ts = PWM_T * c->every;
    double wc = TWO_PI * c->fc_hz;
    double kp = c->L * wc, ki = c->R * wc;
    cplx idq = i_meas * cexp(-I * th_ctrl);
    double id = creal(idq), iq = cimag(idq);
    double id_ref = id_ref_in + f->id_fw;
    double ed = id_ref - id, eq = iq_ref - iq;
    double vd_ff = -w * c->L * iq;
    double vq_ff = w * c->L * id + w * c->psi;
    double vd = kp * ed + f->xd + vd_ff;
    double vq = kp * eq + f->xq + vq_ff;
    double vm = v_max() * 0.97, mag = hypot(vd, vq);
    int saturated = mag > vm;
    if (saturated) {        // keep d first (field weakening), q gets the rest
        double vd_c = sat(vd, -vm, vm);
        double vq_lim = sqrt(vm * vm - vd_c * vd_c);
        vd = vd_c;
        vq = sat(vq, -vq_lim, vq_lim);
    }
    // anti-windup: integrate only while the output is not limited in the direction of the error
    if (!saturated || ed * f->xd < 0) f->xd += ki * ed * Ts;
    if (!saturated || eq * f->xq < 0) f->xq += ki * eq * Ts;
    f->xd = sat(f->xd, -vm, vm);
    f->xq = sat(f->xq, -vm, vm);
    // field weakening: when the voltage asks above 95 % of the limit, d goes negative; back when below 90 %
    double want = hypot(kp * ed + f->xd + vd_ff, kp * eq + f->xq + vq_ff);
    if (want > 0.95 * vm) f->id_fw -= 2000.0 * Ts * (want / vm - 0.95);
    else if (want < 0.90 * vm) f->id_fw += 400.0 * Ts;
    f->id_fw = sat(f->id_fw, -30.0, 0.0);
    f->sat_periods = saturated ? f->sat_periods + 1 : 0;
    // the voltage applies from the next period start for `every` periods: rotate to its middle
    double adv = w * (PWM_T * (1.0 - SAMPLE_FRAC) + 0.5 * Ts);
    cplx v = (vd + I * vq) * cexp(I * (th_ctrl + adv));
    f->v_last = v;
    modulate(v, c->bits16, f->off, NULL);
    if (c->comp) {
        // compensation per leg, in the direction of the REFERENCE current at the application angle
        cplx iref = (id_ref + I * iq_ref) * cexp(I * (th_ctrl + adv));
        double band = c->comp_band + 0.2 * cabs(iref);
        for (int k = 0; k < 3; k++) {
            double ik = creal(iref * cpow(conj(A1), k));
            int o = f->off[k] + (int) lround(c->comp_v / VDC * CNT_MAX * sat(ik / band, -1, 1));
            f->off[k] = o > CNT_MID ? CNT_MID : o < -CNT_MID ? -CNT_MID : o;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// today's drive (re-typed; filled from the glue map in the page): the duty and the lead at 200 Hz
// ---------------------------------------------------------------------------------------------------------------
#include "l1_today.inc"

// ---------------------------------------------------------------------------------------------------------------
// one run
// ---------------------------------------------------------------------------------------------------------------
typedef struct {
    double iq_pre;         // the mean Iq over 20 ms before the disturbance
    double excess;         // the extreme 1 ms mean of (Iq - target) after the disturbance, amps, in the case's direction
                           // (a step up: above the target; a release: below it; the rest: the larger magnitude)
    double t_rec_ms;       // time until the 1 ms mean |Iq - target| stays within max(10 % of the operating current, 1 A)
    double ipeak;          // the largest phase current after the disturbance, amps
    double rip6;           // the six-per-turn ripple of Iq before the disturbance (amplitude, amps)
    double err_max_f;      // the failure rule's signal: the largest window mean |Iq - target| after the disturbance
    int sat_ms;            // the longest voltage saturation, ms
    double raw_over;       // the largest raw (Iq - target) after a step (no averaging: the loop's own overshoot)
    double osc;            // the rms of the raw error about its window mean over the last 50 ms (a ringing loop)
} result_t;

// the current sensor's noise, amps rms per channel (L1_NOISE; default 0.25 A, about 6 counts: the H1 plateaus'
// 3-15 counts), from a fixed-seed generator so every controller sees the same noise
static double g_noise = 0.25;
static unsigned long long g_rng;
static double gauss(void)
{
    double u1, u2;
    g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; u1 = ((g_rng >> 11) + 0.5) / 9007199254740992.0;
    g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; u2 = ((g_rng >> 11) + 0.5) / 9007199254740992.0;
    return sqrt(-2 * log(u1)) * cos(TWO_PI * u2);
}

// ctrl: 0 = today's drive; 1 = the fast loop with cfg
static result_t run(const plant_t *p, const scen_t *sc, int ctrl, const fast_cfg_t *cfg)
{
    plant_state_t s = { 0, 0, TWO_PI * erps_at(sc, p, 0) };
    fast_t f; memset(&f, 0, sizeof(f));
    today_t td; today_init(&td, p, sc);
    result_t r; memset(&r, 0, sizeof(r));
    int off[3] = { 0, 0, 0 };
    double ipeak_unused = 0;
    long n_end = (long) (T_END / PWM_T), n_d = (long) (T_DIST / PWM_T);
    double sum_pre = 0; long n_pre = 0;
    cplx rip = 0; long n_rip = 0;
    // the window mean of the error: one period of the six-per-turn ripple at the present speed (so the ripple
    // averages out), 4 periods at standstill; up to 128 periods
    double win[128] = { 0 }; int wi = 0; long n_in = 0; double osc_sum = 0; long osc_n = 0;
    long t_last_out = -1; int satrun = 0, satmax = 0;
    double ref_scale = fabs(sc->iq0) > 1 ? fabs(sc->iq0) : 1;
    g_rng = 12345;
    // start from the steady state: the plant's own current at the operating point would take ~20 ms to settle;
    // the first 0.15 s settle it (the pre-disturbance window is the last 20 ms of that)
    for (long n = 0; n < n_end; n++) {
        double t = n * PWM_T;
        double w_end = TWO_PI * erps_at(sc, p, t + PWM_T);
        double *pk = (n >= n_d) ? &r.ipeak : &ipeak_unused;
        cplx im = plant_period(p, &s, off, w_end, pk);
        cplx im_true = im;
        if (g_noise > 0) {         // the three channels' noise, as a space vector
            double n0 = g_noise * gauss(), n1 = g_noise * gauss(), n2 = g_noise * gauss();
            double cm = (n0 + n1 + n2) / 3;     // the firmware removes the common mode
            im += (2.0 / 3.0) * ((n0 - cm) + (n1 - cm) * A1 + (n2 - cm) * conj(A1));
        }
        // the controller's angle: the rotor's at the sample instant, plus the hall/PLL error
        double th_s = s.th - s.w * PWM_T * (1.0 - SAMPLE_FRAC);
        double th_ctrl = th_s + angle_err_at(sc, t);
        double iq_ref = iq_target_at(sc, t), id_ref = id_target_fixed(sc, t);
        if (ctrl == 0) {
            today_period(&td, p, sc, im, th_ctrl, s.w, iq_ref, id_ref, t, off);
        } else if ((n % cfg->every) == 0) {
            fast_step(cfg, &f, im, th_ctrl, s.w, iq_ref, id_ref);
            memcpy(off, f.off, sizeof(off));
        }
        if (ctrl && f.sat_periods) satrun++; else satrun = 0;
        if (satrun > satmax && n >= n_d) satmax = satrun;
        // measurements in the true rotor frame
        cplx idq = im_true * cexp(-I * th_s);
        double iq = cimag(idq), id = creal(idq);
        double tgt = (sc->dist == D_FIXED_VECTOR) ? id_ref : iq_ref;
        double val = (sc->dist == D_FIXED_VECTOR) ? id : iq;
        if (n >= n_d - (long) (0.02 / PWM_T) && n < n_d) {
            sum_pre += val; n_pre++;
            rip += iq * cexp(-6.0 * I * th_s); n_rip++;
        }
        if (n >= n_d) {
            double e = val - tgt;
            win[wi] = e; wi = (wi + 1) & 127; n_in++;
            double er = fabs(s.w) / TWO_PI;
            int W = (er > 5) ? (int) lround(1.0 / (6.0 * er * PWM_T)) : 4;
            if (W > 128) W = 128;
            if (W < 4) W = 4;
            if (e > r.raw_over) r.raw_over = e;
            if (n_in >= W) {
                double m = 0;
                for (int k = 1; k <= W; k++) m += win[(wi - k) & 127];
                m /= W;
                if (n >= n_end - (long) (0.05 / PWM_T)) { osc_sum += (e - m) * (e - m); osc_n++; }
                int dir = (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) ? 1 : (sc->dist == D_RELEASE) ? -1 : 0;
                if ((dir > 0 && m > r.excess) || (dir < 0 && m < r.excess) || (dir == 0 && fabs(m) > fabs(r.excess)))
                    r.excess = m;
                if (fabs(m) > fmax(0.1 * ref_scale, 1.0)) t_last_out = n;
                if (fabs(m) > r.err_max_f) r.err_max_f = fabs(m);
            }
        }
    }
    r.iq_pre = n_pre ? sum_pre / n_pre : 0;
    r.t_rec_ms = t_last_out < 0 ? 0 : (t_last_out - n_d + 1) * PWM_T * 1000;
    if (t_last_out >= n_end - 2) r.t_rec_ms = -1;     // never recovered
    r.rip6 = (n_rip && sc->erps0 > 0) ? 2 * cabs(rip / (double) n_rip) : 0;    // (meaningless at standstill)
    r.sat_ms = (int) (satmax * PWM_T * 1000);
    r.osc = osc_n ? sqrt(osc_sum / osc_n) : 0;
    return r;
}

// ---------------------------------------------------------------------------------------------------------------
// the plant range
// ---------------------------------------------------------------------------------------------------------------
#define NPL 128
static plant_t plants[NPL];
static char pnames[NPL][64];
static int npl;

static void add_plant(double psi1, double L, double Vdt, double I0, double r5, double k5, double ph5, double r7,
                      double ph7)
{
    plant_t *p = &plants[npl];
    snprintf(pnames[npl], 64, "L %3.0f uH Vdt %.1f E5 %2.0f%% k5 %.1e @%+4.0f", L * 1e6, Vdt, r5 * 100, k5, ph5);
    p->name = pnames[npl];
    p->psi1 = psi1; p->L = L; p->R = 0.068; p->Vdt = Vdt; p->I0 = I0;
    p->c5 = r5 * psi1 * cexp(I * ph5 * M_PI / 180);        // r5: E5 / E1 (the back-EMF voltage's ratio)
    p->k5 = k5 * cexp(I * ph5 * M_PI / 180);
    p->c7 = r7 * psi1 * cexp(I * ph7 * M_PI / 180);
    npl++;
}

static void build_plants(void)
{
    // the range the data cannot decide (critique round 5, 2026-12-09): psi1 pinned at 15.0 mWb; L 150 / 210 /
    // 290 uH (the fits' 135-292); Vdt 1.5 / 2.2 / 3.3 V (the pinned fit's 1.5-2.2, the free fits' up to 3.3); the
    // backward 5th as below (the pinned refit of 2026-12-09, h1_model.py), at the fitted phase and the opposite one;
    // the 7th at the fit's 5.8 %, I0 0.2 A.
    double Ls[3] = { 150e-6, 210e-6, 290e-6 }, vdts[3] = { 1.5, 2.2, 3.3 };
    // the 5th's forms: none; constant 5 / 10.6 % (the pinned refit's); load-proportional alone 1.15e-4 Wb/A (the refit's);
    // both as the refit has them (10 % + 0.98e-4); and a STRESS case three times the refit's k5 (3.5e-4), kept apart
    struct { double r5, k5; } h[6] = { { 0, 0 }, { 0.05, 0 }, { 0.106, 0 }, { 0, 1.15e-4 }, { 0.10, 0.98e-4 },
                                       { 0, 3.5e-4 } };
    for (int l = 0; l < 3; l++)
        for (int v = 0; v < 3; v++)
            for (int k = 0; k < 6; k++)
                for (int ph = 0; ph < (k ? 2 : 1); ph++)
                    add_plant(0.0150, Ls[l], vdts[v], 0.20, h[k].r5, h[k].k5, 82.3 + 180.0 * ph, 0.058, 60.1);
}

// ---------------------------------------------------------------------------------------------------------------
int main(int argc, char **argv)
{
    lut_init();
    build_plants();
    if (getenv("L1_NOISE")) g_noise = atof(getenv("L1_NOISE"));
    if (getenv("L1_PLANT")) {               // one plant only (its index in `plants`)
        int k = atoi(getenv("L1_PLANT"));
        plants[0] = plants[k]; npl = 1;
    }
    load_glitch(getenv("L1_GLITCH_TODAY") ? getenv("L1_GLITCH_TODAY") : "l1_glitch_today.txt", gl_today, &gl_n_today);
    load_glitch(getenv("L1_GLITCH_CURE") ? getenv("L1_GLITCH_CURE") : "l1_glitch_cure.txt", gl_cure, &gl_n_cure);
    const char *mode = argc > 1 ? argv[1] : "dist";
    if (!strcmp(mode, "bw")) {
        // the achievable bandwidth: the held-wheel Iq step (10 A) and the same at 100 erps, every plant; the largest
        // design bandwidth whose worst overshoot stays under 20 % and recovers within 10 ms
        double fcs[] = { 100, 200, 300, 400, 600, 800, 1000, 1300, 1600, 2000 };
        for (int every = 1; every <= 2; every++)
            for (int b16 = 0; b16 <= 1; b16++) {
                printf("== %s, %s modulator ==\n", every == 1 ? "19 kHz" : "9.5 kHz", b16 ? "16-bit" : "8-bit");
                for (unsigned q = 0; q < sizeof(fcs) / sizeof(fcs[0]); q++) {
                    fast_cfg_t c = { every, b16, 0, fcs[q], 210e-6, 0.068, 0.0150, 0, 0 };
                    double worst_os = 0, worst_rec = 0, worst_rip = 0, worst_osc = 0; int fails = 0;
                    for (int ip = 0; ip < npl; ip++) {
                        for (int sp = 0; sp < 2; sp++) {
                            scen_t sc = { D_HELD_STEP, 0, 15.0 };
                            result_t r = run(&plants[ip], &sc, 1, &c);
                            if (sp == 1) { scen_t s2 = { D_SPEED_STEP, 100, 15.0 }; r = run(&plants[ip], &s2, 1, &c); }
                            double os = r.raw_over / 15.0;
                            if (sp == 0 && r.osc > worst_osc) worst_osc = r.osc;
                            if (sp == 0 && os > worst_os) worst_os = os;
                            if (sp == 0 && (r.t_rec_ms < 0 || r.t_rec_ms > worst_rec)) worst_rec = r.t_rec_ms < 0 ? 999 : r.t_rec_ms;
                            if (sp == 1 && r.rip6 > worst_rip) worst_rip = r.rip6;
                            if (r.t_rec_ms < 0) fails++;
                        }
                    }
                    printf("  design %5.0f Hz: worst raw step overshoot %5.1f %%, worst settling %6.2f ms, worst ringing %5.2f A rms, worst 6th ripple at 100 erps %5.2f A, %d unsettled\n",
                           fcs[q], 100 * worst_os, worst_rec, worst_osc, worst_rip, fails);
                }
            }
        return 0;
    }
    if (!strcmp(mode, "plants")) {
        for (int ip = 0; ip < npl; ip++) printf("%2d %s\n", ip, plants[ip].name);
        return 0;
    }
    // "dist FC9 FC19": every disturbance, every controller, every plant: the range of each metric over the plants
    double fc9 = argc > 2 ? atof(argv[2]) : 300, fc19 = argc > 3 ? atof(argv[3]) : 600;
    struct { const char *name; int ctrl; fast_cfg_t c; } ctl[] = {
        { "today (200 Hz)", 0, { 0 } },
        { "9.5k  8-bit", 1, { 2, 0, 0, 0, 210e-6, 0.068, 0.0150, 0, 0 } },
        { "9.5k 16-bit", 1, { 2, 1, 0, 0, 210e-6, 0.068, 0.0150, 0, 0 } },
        { "9.5k 16-bit +comp", 1, { 2, 1, 1, 0, 210e-6, 0.068, 0.0150, 2.2, 0.6 } },
        { "19k   8-bit", 1, { 1, 0, 0, 0, 210e-6, 0.068, 0.0150, 0, 0 } },
        { "19k  16-bit", 1, { 1, 1, 0, 0, 210e-6, 0.068, 0.0150, 0, 0 } },
        { "19k  16-bit +comp", 1, { 1, 1, 1, 0, 210e-6, 0.068, 0.0150, 2.2, 0.6 } },
    };
    int nctl = sizeof(ctl) / sizeof(ctl[0]);
    for (int i = 1; i < nctl; i++) ctl[i].c.fc_hz = ctl[i].c.every == 2 ? fc9 : fc19;
    scen_t scs[D_COUNT] = {
        { D_SPEED_STEP, 100, 15 }, { D_CHAIN_BITE, 60, 15 }, { D_RELEASE, 0, 10 }, { D_GLITCH_TODAY, 100, 15 },
        { D_GLITCH_CURE, 100, 15 }, { D_HELD_STEP, 0, 15 }, { D_FIXED_VECTOR, 0, 15 },
    };
    printf("design bandwidth: 9.5 kHz %.0f Hz, 19 kHz %.0f Hz; %d plants; ranges are min .. max over the plants\n",
           fc9, fc19, npl);
    for (int d = 0; d < D_COUNT; d++) {
        if (getenv("L1_DIST") && atoi(getenv("L1_DIST")) != d) continue;
        printf("\n== %s ==\n", d_name[d]);
        printf("  %-20s | %-15s | %-15s | %-17s | %-13s | %-13s | %s\n", "controller", "Iq before (A)",
               "excess (A)", "recovery (ms)", "peak phase A", "6th ripple A", "trip / 1 ms err max");
        for (int c = 0; c < nctl; c++) {
            if (getenv("L1_CTL") && atoi(getenv("L1_CTL")) != c) continue;
            double mn[6], mx[6]; int trips = 0, never = 0;
            for (int k = 0; k < 6; k++) { mn[k] = 1e9; mx[k] = -1e9; }
            for (int ip = 0; ip < npl; ip++) {
                scen_t sc = scs[d];
                if (d == D_RELEASE) sc.erps0 = 1.05 * v_max() / (TWO_PI * plants[ip].psi1);   // above base speed
                result_t r = run(&plants[ip], &sc, ctl[c].ctrl, &ctl[c].c);
                double v[6] = { r.iq_pre, r.excess, r.t_rec_ms, r.ipeak, r.rip6, r.err_max_f };
                if (getenv("L1_LIST"))
                    printf("      %-40s pre %6.1f excess %6.1f rec %6.1f peak %5.1f sat %3d ms\n", plants[ip].name, r.iq_pre,
                           r.excess, r.t_rec_ms, r.ipeak, r.sat_ms);
                if (r.t_rec_ms < 0) never++;
                if (r.ipeak > TRIP_A) trips++;
                for (int k = 0; k < 6; k++) { if (v[k] < mn[k]) mn[k] = v[k]; if (v[k] > mx[k]) mx[k] = v[k]; }
            }
            printf("  %-20s | %6.1f .. %6.1f | %6.1f .. %6.1f | %6.1f .. %6.1f%s | %5.1f .. %5.1f | %5.2f .. %5.2f | %d trip, %4.1f A\n",
                   ctl[c].name, mn[0], mx[0], mn[1], mx[1], mn[2], mx[2], never ? "*" : " ", mn[3], mx[3], mn[4], mx[4],
                   trips, mx[5]);
        }
    }
    printf("\n(* some plants never recovered within the run)\n");
    return 0;
}
