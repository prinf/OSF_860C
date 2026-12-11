// SPDX-License-Identifier: GPL-3.0-only
// l1w - L1's world (critique round 6, host steps 1-3; ebike-docs research/foc/l1-loop-on-host-2026-12-09.md):
// the current loop and today's drive closed in the S2 motor model, with
//   - THE REAL PLL AND HALL BLOCK (tools/feel_sim/hall_isr0_world.inc: motor.c's extracts; the hall timestamp cure's
//     gate optional), fed by hall edges from the rotor's own angle, and the controllers' angle and speed from it;
//   - THE ROTOR DRIVEN BY THE MOTOR'S TORQUE: rotor inertia, a one-way clutch, a compliant drivetrain to the bike-side
//     inertia, a load torque (the speed is no longer prescribed; a chain bite is a slip and a re-engagement, a load
//     step is a load-torque step);
//   - TODAY'S DRIVE = systick.c COMPILED WHOLE in build 409's variant (l1w_today.c), with ISR0's compare values and
//     ISR1's Id / Iq sums and battery reading re-typed here from motor.c (the lines are cited);
//   - the firmware's frames: the voltage from i16_LUT_SINUS (extracted) at the PLL angle + lead, the legs placed on
//     the motor's phases in the S2 fit's order, ISR1's Park at the PLL angle + 180 deg; the plant's rotor frame
//     delta_p from the firmware angle (the S2 fit: 34.4 deg; the firmware's own frame correction is 33 deg).
// Every number this prints is [calc] on an assumed plant.

#define HALL_WORLD_SYSTICK_LINKED 1
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/wait.h>
#include "hall_isr0_world.inc"
#include "l1w_lut.inc"                 // motor.c's i16_LUT_SINUS (extracted by the Makefile)
#include "l1w_today.h"
#include <complex.h>
typedef double complex cplx;

#define PWM_T       (1.0 / 19047.6)
#define SUB         8
#define CNT_MAX     1680
#define SAMPLE_FRAC (0.5 + 5e-6 / PWM_T)
#define COUNTS_PER_A 25.0
#define TRIP_A      56.0
#define TWO_PI      (2.0 * M_PI)
#define POLE_PAIRS  4
#define DEG         (M_PI / 180.0)
static const cplx A1 = -0.5 + 0.86602540378443865 * I;
static double VDC = 49.0;

// ---------------------------------------------------------------------------------------------------------------
// the plant (electrical: the S2 model as l1_loop.c; mechanical: new)
// ---------------------------------------------------------------------------------------------------------------
typedef struct {
    char name[96];
    double psi1, L, R, Vdt, I0;
    cplx c5, c7, k5;          // in the rotor frame th = phi + delta_p (h1_model's convention)
    double delta_p;           // the rotor frame against the firmware angle, rad
    // mechanics (on the motor shaft, mechanical radians)
    double Jr, Jb, kc, cc;    // rotor inertia, bike-side inertia (reflected), drivetrain stiffness and damping
    double Tfr;               // the rotor's dry friction, N m
    double Jc;                // the chainring, crank and the rider's legs, reflected (on their own during a slip)
} plant_t;

// the legs U, V, W (ISR0: U at index + 171, V at index, W at index + 85, motor.c:930-941) on the motor's phases in the
// S2 fit's order (h1_model.py PERMS[3] = (2, 1, 0): U on phase 2, V on phase 1, W on phase 0)
static const int LEG_TO_PHASE[3] = { 2, 1, 0 };

typedef struct {
    cplx i;                   // stator current (phase frame), amps
    double phi;               // the rotor's firmware angle, turns (electrical): th = 2 pi phi + delta_p
    double wr, wb;            // rotor / bike-side speed, mechanical rad/s on the motor shaft
    double ww;                // the wheel's side while the chain is off the cog (a slip): its own speed
    double d;                 // drivetrain deflection, rad (rotor ahead > 0; < 0 = the clutch freewheels)
    double te_sum; int te_n;  // the electromagnetic torque's mean over the period
    double pdc_sum;           // electrical power from the inverter over the period (for the battery reading)
} pstate_t;

typedef struct {
    double Tload;             // bike side: the load (rider's net), N m on the motor shaft
    int held;                 // the bike side held (rear brake)
    int slip;                 // the chain off the cog: the motor drives the chainring, crank and legs only (Jc, no load)
    int locked_speed;         // settling: the bike side forced to w_set
    double w_set;
} mech_in_t;

static double sat(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

// the hall sector of a firmware angle (turns): the sectors' base angles (motor.c's table, as hall_cure_harness.c)
static int sector_at(double th, const double err[6])
{
    double q = fmod(th, 1.0);
    if (q < 0) q += 1.0;
    q *= 65536.0;
    if (q < ui16_base_sector_q8_8[0] + err[0]) q += 65536.0;
    for (int i = 0; i < 5; i++)
        if (q >= ui16_base_sector_q8_8[i] + err[i] && q < ui16_base_sector_q8_8[i + 1] + err[i + 1]) return i;
    return 5;
}
static double hall_err[6];         // F2_HALL: each front's own error, degrees
static int sector_of(double th) { return sector_at(th, hall_err); }

// F2b's retry: the bridge open. The diodes carry what current is left, and what the rotor drives above the battery's voltage
static int g_off;
static unsigned long long s_rng = 1;   // f2v: the bus reading's noise (F2_NOISE), its own sequence per F2_SEED (not the model's g_rng)
static void gauss_seed(int k) { s_rng = 0x9E3779B97F4A7C15ull * (unsigned) (k + 1); }
static double unif1(void) { s_rng = s_rng * 6364136223846793005ull + 1442695040888963407ull; return ((s_rng >> 11) + 0.5) / 9007199254740992.0; }
static double gauss1(void) { return sqrt(-2 * log(unif1())) * cos(TWO_PI * unif1()); }
static int g_short;                // F2_BRAKE: the bridge held in a high-side short (no switching, so no dead time)
static cplx open_bridge(const plant_t *p, cplx i, cplx e, double dt)
{
    const cplx ax[3] = { 1, A1, conj(A1) };
    double lim = VDC / 2 + 0.9, ik[3], ek[3], vk[3], vn = 0;
    int on[3], n = 0;
    for (int k = 0; k < 3; k++) {
        ik[k] = creal(i * conj(ax[k])); ek[k] = creal(e * conj(ax[k]));
        on[k] = fabs(ik[k]) > 1e-6; n += on[k];
        vk[k] = ik[k] > 0 ? -lim : lim;            // a current into the motor comes up through the lower diode
    }
    if (n < 2) {
        int hi = 0, lo = 0;
        for (int k = 1; k < 3; k++) { if (ek[k] > ek[hi]) hi = k; if (ek[k] < ek[lo]) lo = k; }
        if (ek[hi] - ek[lo] <= 2 * lim) return 0;
        for (int k = 0; k < 3; k++) { ik[k] = 0; on[k] = k == hi || k == lo; vk[k] = k == hi ? lim : -lim; }
        n = 2;
    }
    for (int k = 0; k < 3; k++) if (on[k]) vn += (vk[k] - ek[k]) / n;
    if (n == 2)
        for (int k = 0; k < 3; k++) if (!on[k] && fabs(vn + ek[k]) > lim) {
            vk[k] = vn + ek[k] > 0 ? lim : -lim; on[k] = 1; n = 3; vn = 0;
            for (int q = 0; q < 3; q++) vn += (vk[q] - ek[q]) / 3;
            break;
        }
    int live[3], nl = 0;
    for (int k = 0; k < 3; k++) {
        double x = on[k] ? ik[k] + dt * (vk[k] - ek[k] - vn - p->R * ik[k]) / p->L : 0;
        if ((vk[k] > 0 && x > 0) || (vk[k] < 0 && x < 0)) x = 0;          // a diode does not turn its current round
        ik[k] = x; live[k] = fabs(x) > 1e-6; nl += live[k];
    }
    if (nl < 2) return 0;
    double sum = (ik[0] + ik[1] + ik[2]) / nl;
    for (int k = 0; k < 3; k++) if (live[k]) ik[k] -= sum;
    return (2.0 / 3.0) * (ik[0] + ik[1] * A1 + ik[2] * conj(A1));
}

// one PWM period with the compare offsets (counts about the middle, per LEG); returns the current at ISR1's instant
static cplx plant_period(const plant_t *p, pstate_t *s, const int off_leg[3], const mech_in_t *m, double *ipeak,
                         int *edges_out, double *edge_t, int *edge_sector, double t0)
{
    double vph[3];
    for (int k = 0; k < 3; k++) vph[LEG_TO_PHASE[k]] = off_leg[k] * VDC / CNT_MAX;
    double dt = PWM_T / SUB;
    cplx sampled = s->i;
    int got = 0;
    s->te_sum = 0; s->te_n = 0; s->pdc_sum = 0;
    *edges_out = 0;
    for (int j = 0; j < SUB; j++) {
        double th = TWO_PI * s->phi + p->delta_p;
        double w_el = s->wr * POLE_PAIRS;
        cplx i = s->i;
        double ik[3] = { creal(i), creal(i * conj(A1)), creal(i * A1) };
        double vk[3];
        for (int k = 0; k < 3; k++) vk[k] = vph[k] - (g_short ? 0 : p->Vdt * sat(ik[k] / p->I0, -1, 1));
        cplx v = (2.0 / 3.0) * (vk[0] + vk[1] * A1 + vk[2] * conj(A1));
        cplx ej = cexp(I * th);
        cplx ej5 = conj(ej * ej * ej * ej * ej);
        cplx ej7 = ej * ej * ej * ej * ej * ej * ej;
        cplx ef = p->psi1 * I * ej + (p->c5 + p->k5 * cabs(i)) * ej5 + p->c7 * ej7;   // e / w_el
        cplx e = w_el * ef;
        if (g_off) { s->i = open_bridge(p, i, e, dt); { const cplx ax[3] = { 1, A1, conj(A1) }; double lim = VDC / 2 + 0.9; v = 0; for (int k = 0; k < 3; k++) { double ik = creal(s->i * conj(ax[k])); if (fabs(ik) > 1e-6) v += (2.0 / 3.0) * (ik > 0 ? -lim : lim) * ax[k]; } } } else s->i = i + dt * (v - p->R * i - e) / p->L;
        double te = 1.5 * POLE_PAIRS * creal(ef * conj(i));                          // P_mech / w_mech
        s->te_sum += te; s->te_n++;
        s->pdc_sum += 1.5 * creal(v * conj(i)) + 0;                                // (the inverter's output power)
        // mechanics
        double tc;
        if (m->held) {
            s->wb = 0;
        }
        // the one-way clutch: a ratchet that engages as soon as the rotor catches up (d never below 0), a compliant
        // drivetrain while engaged, the torque one-sided
        if (s->d > 0) { tc = p->kc * s->d + p->cc * (s->wr - s->wb); if (tc < 0) tc = 0; }
        else tc = 0;
        double tfr = (fabs(s->wr) > 1e-3) ? (s->wr > 0 ? p->Tfr : -p->Tfr) : 0;
        if (fabs(s->wr) <= 1e-3 && fabs(te - tc) <= p->Tfr) tfr = te - tc;          // stiction
        s->wr += dt * (te - tc - tfr) / p->Jr;
        if (m->locked_speed) s->wb = s->ww = m->w_set;
        else if (m->held) s->wb = s->ww = 0;
        else if (m->slip) {                        // the chainring side alone, the wheel coasting on the load
            s->wb += dt * tc / p->Jc;
            s->ww += dt * (-m->Tload) / p->Jb;
        } else { s->wb += dt * (tc - m->Tload) / p->Jb; s->ww = s->wb; }
        s->d += dt * (s->wr - s->wb);
        if (s->d < 0) s->d = 0;
        double phi0 = s->phi;
        s->phi += dt * s->wr * POLE_PAIRS / TWO_PI;
        // hall edges: the sector of the firmware angle
        int s0 = sector_of(phi0), s1 = sector_of(s->phi);
        if (s0 != s1 && *edges_out < 4) {
            edge_t[*edges_out] = t0 + (j + 1) * dt;
            edge_sector[*edges_out] = s1;
            (*edges_out)++;
        }
        cplx ni = s->i;
        double a0 = fabs(creal(ni)), a1 = fabs(creal(ni * conj(A1))), a2 = fabs(creal(ni * A1));
        double am = a0 > a1 ? a0 : a1; if (a2 > am) am = a2;
        if (am > *ipeak) *ipeak = am;
        if (!got && (j + 1) * dt >= SAMPLE_FRAC * PWM_T - 1e-12) { sampled = s->i; got = 1; }
    }
    return sampled;
}

// ---------------------------------------------------------------------------------------------------------------
// the modulator: ISR0's compare values (motor.c:927-941) from an angle (16 bit, the firmware's) and a duty
// ---------------------------------------------------------------------------------------------------------------
static void isr0_compares(uint16_t angle_q8_8, uint16_t duty_q8, int off[3])
{
    uint8_t idx = (uint8_t) (angle_q8_8 >> 8);
    uint16_t d = (uint16_t) ((duty_q8 + 0x80) >> 8);
    off[0] = (i16_LUT_SINUS[(uint8_t) (idx + 171)] * d) >> 8;
    off[1] = (i16_LUT_SINUS[idx] * d) >> 8;
    off[2] = (i16_LUT_SINUS[(uint8_t) (idx + 85)] * d) >> 8;
}
// the same table at a 16-bit angle and amplitude to one count (the 16-bit modulator): the LUT interpolated
static double lut_interp(double idx)
{
    double f = idx - floor(idx); int a = ((int) floor(idx)) & 0xFF;
    return i16_LUT_SINUS[a] * (1 - f) + i16_LUT_SINUS[(a + 1) & 0xFF] * f;
}
static void compares16(double angle_turns, double duty, int off[3])
{
    double idx = fmod(angle_turns, 1.0) * 256.0; if (idx < 0) idx += 256.0;
    double cap = 255.0;
    if (duty > cap) duty = cap;
    if (duty < 0) duty = 0;
    off[0] = (int) lround(lut_interp(idx + 171) * duty / 256.0);
    off[1] = (int) lround(lut_interp(idx) * duty / 256.0);
    off[2] = (int) lround(lut_interp(idx + 85) * duty / 256.0);
}
static double V_PER_DUTY;          // volts of fundamental per duty step (measured at start-up from the table)
static double IDX_TO_V;            // the voltage vector's angle minus the table index's angle, turns (measured)

// ---------------------------------------------------------------------------------------------------------------
// the world's ISR0 / ISR1 and the hall side
// ---------------------------------------------------------------------------------------------------------------
static double g_t;
static uint16_t now_us(void) { return (uint16_t) (uint64_t) (g_t * 1e6); }

typedef struct {
    int every;                // 1 = 19 kHz, 2 = 9.5 kHz
    int bits16;
    int write_isr1;           // 1: ISR1 writes the compares itself (restructured); 0: ISR0 writes them (one period more)
    int true_angle;           // 1: the true rotor angle and speed (the first run's idealisation)
    double fc_hz;
    double L, R, psi;         // the controller's motor parameters (nominal)
    double delta_c;           // the controller's frame correction (the firmware's 33 deg)
} fast_cfg_t;

// field weakening (step 4): 1 = the design below (default), 0 = round 6's sketch (L1W_FW=sketch)
static int g_fw_design = 1;
#define FW_VMARGIN   (getenv("L1W_FW_MARGIN") ? atof(getenv("L1W_FW_MARGIN")) : 0.92)     // the voltage circle used: 92 % of the modulator's reach (8 % for the loop's own action)
#define FW_ID_MAX    30.0     // the most negative Id_ref, A
#define FW_I_MAX     35.0     // the current circle, A: Iq_ref is cut to sqrt(I_MAX^2 - Id_ref^2)
#define FW_K_TRIM    300.0    // the trim's integral gain, A per volt-second of demand over the circle
#define FW_TRIM_MAX  10.0     // the trim's reach either way, A
#define FW_W_TAU     (getenv("L1W_FW_TAU") ? atof(getenv("L1W_FW_TAU")) : 10e-3)     // the low-pass on the PLL's speed for the feed-forward, s (a hall glitch moves the PLL's
                              // speed for a period or two; at 2 ms the glitch still costs 10-15 A of Iq at 200 erps
                              // through Id_ref, at 10 ms 4-6 A; the bike's own speed changes are slower than 10 ms)
// round 7 (critic and hub, 2026-12-09):
//   - the decoupling feed-forward takes a low-passed speed (default 5 ms; L1W_FF_TAU, 0 = the PLL's raw speed): with
//     the raw speed a hall glitch's 400-erps sector reached the voltage directly (the glitch peak of steps 1-4);
//   - DAMPING ON THE TORQUE REFERENCE: Iq_cmd = Iq_ref - B (w_m - w_m,slow) / kt, kt = 1.5 pp psi; w_m from the PLL;
//     w_m,slow its low-pass (DAMP_TAU); B in N m s / rad (L1W_DAMP_B; a voltage source gets about 1.5 pp^2 psi^2 / R
//     = 0.08 from the back-EMF; 0 = off, the default until ruled); the term is limited to +-DAMP_MAX A
static double g_ff_tau = 5e-3, g_damp_b = 0.0, g_damp_tau = 0.05, g_damp_lp = 0.0;   // g_damp_lp: a low-pass on the PLL's
                                                                                    // speed before the damping (s; 0 = raw)
#define DAMP_MAX     10.0
#define FW_VDT       1.76     // the controller's dead-time voltage (the refit's): its fundamental, 4 / pi x Vdt, and
                              // the R drop come off the circle in the feed-forward

typedef struct {
    double xd, xq, id_fw;
    double w_fw;              // the speed the field weakening uses: the PLL's, low-passed (FW_W_TAU)
    double w_ff;              // the speed the decoupling feed-forward uses: the PLL's, low-passed (FF_W_TAU)
    double wm_lp;             // the damping term's slow mechanical speed (DAMP_TAU)
    double wm_f;              // the damping term's filtered mechanical speed (g_damp_lp)
    double iq_damp;           // the damping term's last value, A
    double vd, vq;            // the last output (d integrator's voltage etc. for the check)
    int sat_periods;
    double id_ref_now, iq_ref_now;       // what it is asked for, after the field weakening's circle
    cplx rule_err, rule_v; double rule_err_s, rule_sat_s, rule_v_s, rule_sum, rule_sum_s; int rule_why;   // the failure rule (f2.h)
    int pend_valid; double pend_angle, pend_duty; int pend_off[3];   // waiting for ISR0 (write_isr1 = 0)
} fast_t;

static void fast_step(const fast_cfg_t *c, fast_t *f, cplx i_ab, double th_hat, double w_hat, double iq_ref,
                      double id_ref_in, double delay_mid, int off_out[3], double *ang_out, double *duty_out)
{
    double Ts = PWM_T * c->every;
    double wc = TWO_PI * c->fc_hz;
    double kp = c->L * wc, ki = c->R * wc;
    cplx idq = i_ab * cexp(-I * th_hat);
    double id = creal(idq), iq = cimag(idq);
    double vm = V_PER_DUTY * 255.0 * 0.97;
    double id_ref = id_ref_in + f->id_fw;
    {   // damping on the torque reference
        double wm = w_hat / POLE_PAIRS;
        if (g_damp_lp > 0) { f->wm_f += (wm - f->wm_f) * (Ts / g_damp_lp < 1 ? Ts / g_damp_lp : 1); wm = f->wm_f; }
        f->wm_lp += (wm - f->wm_lp) * (Ts / g_damp_tau < 1 ? Ts / g_damp_tau : 1);
        f->iq_damp = (g_damp_b > 0 && id_ref_in <= 0) ? sat(-g_damp_b * (wm - f->wm_lp) / (1.5 * POLE_PAIRS * c->psi), -DAMP_MAX, DAMP_MAX) : 0;
        iq_ref += f->iq_damp;
    }
    if (g_fw_design) {
        // Id_ref from the voltage circle (steady state, R neglected): (w L iq)^2 + (w (psi + L id))^2 <= Vlim^2, so
        // id <= (sqrt((Vlim / w)^2 - (L iq)^2) - psi) / L; plus a slow trim on the measured demand (f->id_fw), so an
        // error in L, psi or the speed is taken out; then the current circle cuts Iq_ref
        f->w_fw += (w_hat - f->w_fw) * (Ts / FW_W_TAU < 1 ? Ts / FW_W_TAU : 1);
        double vlim = FW_VMARGIN * vm - 4.0 / M_PI * FW_VDT - c->R * hypot(iq_ref, 10.0), w = fabs(f->w_fw), id_ff = 0;
        if (w > 1.0) {
            double a = (vlim / w) * (vlim / w) - (c->L * iq_ref) * (c->L * iq_ref);
            id_ff = a > 0 ? (sqrt(a) - c->psi) / c->L : -FW_ID_MAX;
            if (id_ff > 0) id_ff = 0;
        }
        id_ref = sat(id_ref_in + id_ff + f->id_fw, -FW_ID_MAX, 0.0);
        if (id_ref_in > 0) id_ref = id_ref_in;           // (the fixed-vector case: a positive d current, no weakening)
        double iq_max = sqrt(FW_I_MAX * FW_I_MAX - id_ref * id_ref);
        iq_ref = sat(iq_ref, -iq_max, iq_max);
    }
    f->id_ref_now = id_ref; f->iq_ref_now = iq_ref;
    double ed = id_ref - id, eq = iq_ref - iq;
    if (g_ff_tau > 0) f->w_ff += (w_hat - f->w_ff) * (Ts / g_ff_tau < 1 ? Ts / g_ff_tau : 1);
    else f->w_ff = w_hat;
    double vd_ff = -f->w_ff * c->L * iq;
    double vq_ff = f->w_ff * c->L * id + f->w_ff * c->psi;
    double vd = kp * ed + f->xd + vd_ff;
    double vq = kp * eq + f->xq + vq_ff;
    double mag = hypot(vd, vq);
    int saturated = mag > vm;
    if (saturated) {
        double vd_c = sat(vd, -vm, vm);
        double vq_lim = sqrt(vm * vm - vd_c * vd_c);
        vd = vd_c; vq = sat(vq, -vq_lim, vq_lim);
    }
    if (!saturated || ed * f->xd < 0) f->xd += ki * ed * Ts;
    if (!saturated || eq * f->xq < 0) f->xq += ki * eq * Ts;
    f->xd = sat(f->xd, -vm, vm); f->xq = sat(f->xq, -vm, vm);
    double want = hypot(kp * ed + f->xd + vd_ff, kp * eq + f->xq + vq_ff);
    if (g_fw_design) {
        // the trim: integrate the demand over the circle; bleed back toward 0 under it (only as far as the trim is
        // negative: it never pushes Id_ref positive)
        double over = want - FW_VMARGIN * vm;
        if (over > 0 || f->id_fw < 0) f->id_fw -= FW_K_TRIM * over * Ts;
        f->id_fw = sat(f->id_fw, -FW_TRIM_MAX, over > 0 ? 0.0 : 0.0);
    } else {
        if (want > 0.95 * vm) f->id_fw -= 2000.0 * Ts * (want / vm - 0.95);
        else if (want < 0.90 * vm) f->id_fw += 400.0 * Ts;
        f->id_fw = sat(f->id_fw, -30.0, 0.0);
    }
    f->sat_periods = saturated ? f->sat_periods + 1 : 0;
    f->vd = vd; f->vq = vq;
    // the voltage vector's angle at the middle of the period(s) it applies in; the table index that gives it
    double chi = th_hat + w_hat * delay_mid + atan2(vq, vd);
    double ang = chi / TWO_PI - IDX_TO_V;
    double duty = hypot(vd, vq) / V_PER_DUTY;
    *ang_out = ang; *duty_out = duty;
    if (c->bits16) compares16(ang, duty, off_out);
    else {
        uint16_t a16 = (uint16_t) (int64_t) llround(fmod(ang, 1.0) * 65536.0 + 65536.0);
        uint16_t d16 = (uint16_t) sat(lround(duty * 256.0), 0, 255 * 256);
        isr0_compares(a16, d16, off_out);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// the scenarios
// ---------------------------------------------------------------------------------------------------------------
enum { D_LOAD_UP, D_LOAD_DOWN, D_SLIP, D_RELEASE, D_GLITCH_TODAY, D_GLITCH_CURE, D_HELD_STEP, D_FIXED_VECTOR,
       D_COUNT };
static const char *d_name[D_COUNT] = {
    "load torque +50 % (a load step)", "load torque -50 % (a relief)", "chain slip 15 ms and bite",
    "release from 10 A above base speed", "hall glitch, today's block", "hall glitch, the cure",
    "held wheel, Iq step", "fixed-vector step (d axis, wheel free)",
};
#define T_SETTLE 0.80          // the bike side held at the case's speed until here; the controllers settle (the regulator
                               // acts only after 0.5 s of driving: foc_act.h:147)
#define T_DIST   1.00
static double T_END = 1.20;
static int f2_on;
static double f2b_border;      // F2b (f2b-2026-12-11.md): the duty at which the loop hands over to today's drive, 0: no F2b

typedef struct { int dist; double erps0, iq0; double slip_s; int fault; } scen_t;     // fault (f2.h): the loop's angle or a reading, from the event on

typedef struct {
    double iq_pre, excess, t_rec_ms, ipeak, rip6, err_max_f, raw_over, osc;
    int sat_ms;
    double te_pre, te_min, te_max;       // torque (true), N m: before, and its extremes after the disturbance
    double erps_min, erps_max;           // the rotor's speed after the disturbance
    double id_max;                       // |Id| (true frame) after the disturbance
    double vd_int_max;                   // the fast loop's d-integrator voltage: its largest |value| after
    int ok;
    double swing;                        // the ripple-mean error's rms about its own mean, the last 50 ms
    double fire_ms;                      // the failure rule: ms after the event, -1 never, -2 before the event
    int fire_why;
    double jump;                         // F2b: the ripple-mean current's largest change in 10 ms
    int hands, loop_at, loop_100; double off_ms; int off_why;                  // F2b: hand-overs after the event; 1: the loop drives at the event
    double chain_ms, chain_ns;           // F2_REGEN: the chain's torque after the event: ms until under 0.1 N m, and its impulse (N m s)
    double ib_min, regen_j, ibms_min, regen_net_j, drive_j, erps_end, stop_ms;   // f2v: energy into the bridge after a release; the rotor's speed at the end   // ... and the same over each ms's mean (what the pack sees)
    double vbus_max;                     // F2_CAP: the bus's highest voltage after the event (V)
    double ib_min_unused;              // F2_REGEN: the inverter's least current from the bus (A, < 0: back into it), the energy back (J)
    double trip_ms;                      // F2_TRIP: the phase trip, ms after the event (-1 never); the peak is then the one up to it
} result_t;

static double g_noise = 0.25;
static unsigned long long g_rng;
static double gauss(void)
{
    double u1, u2;
    g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; u1 = ((g_rng >> 11) + 0.5) / 9007199254740992.0;
    g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; u2 = ((g_rng >> 11) + 0.5) / 9007199254740992.0;
    return sqrt(-2 * log(u1)) * cos(TWO_PI * u2);
}

static double pll_w_el(void) { return (double) pll.ui32_hall_step_q8_24 / 4294967296.0 * TWO_PI / PWM_T; }
static double pll_turns(void) { return pll_get_angle_q8_8() / 65536.0; }

// battery current reading (motor.c:1107-1121): the 15-bit reading's moving average of 64, >> 5 (0.16 A a step)
static double bat_win[64]; static int bat_i; static double bat_sum;

#include "f2.h"

// ctrl 0 = today (systick.c whole); 1 = the fast loop
static result_t run(const plant_t *p, const scen_t *sc, int ctrl, const fast_cfg_t *cfg, int cure)
{
    result_t r; memset(&r, 0, sizeof(r));
    r.te_min = 1e9; r.te_max = -1e9; r.erps_min = 1e9; r.erps_max = -1e9;
    pstate_t s; memset(&s, 0, sizeof(s));
    double w0_mech = TWO_PI * sc->erps0 / POLE_PAIRS;
    s.wr = s.wb = s.ww = w0_mech;
    s.phi = 0.37;                                   // any start angle
    // the deflection that carries the load at the operating point
    double te0 = 1.5 * POLE_PAIRS * p->psi1 * sc->iq0;
    s.d = (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) ? 0 : te0 / p->kc;
    // the hall side: the real PLL, started at speed (as the harness's world_start, then let it lock)
    g_t = 0;
    g_cure = cure;
    oos_pending = false; fix_a_next = false;
    g_sector = sector_of(s.phi);
    ui8_curr_hall_pattern = sector_to_pattern[g_sector];
    ui8_prev_hall_pattern = ui8_curr_hall_pattern;
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[g_sector];
    valid_prev_hall_ticks = false;
    hall_event_pending = false;
    hall_pattern_error_counter = 0;
    hall_calib_state = HALL_TO_CALIBRATE;
    memset(&pll, 0, sizeof(pll));
    pll_init();
    memset(bat_win, 0, sizeof(bat_win)); bat_i = 0; bat_sum = 0;
    // today's world: ebike_app.c's outputs (Power mode, the pedals' demand; the battery target from its formula,
    // here a fixed 18 A; the release: about 10 A at speed, then 0)
    l1w_app_t app; memset(&app, 0, sizeof(app));
    app.batt_target = (uint8_t) (18.0 / 0.16);
    app.duty_target = 254;
    app.ramp_up_inv = 24; app.ramp_down_inv = 9;
    app.lever = 0;
    app.ped_dem = (uint16_t) lround(sc->iq0 * COUNTS_PER_A);
    app.riding_mode = 1;                           // POWER_ASSIST_MODE
    app.brake = 0;
    app.adc_voltage = (uint16_t) lround(VDC * 1000 / 87);
    app.vbat_x1000 = (uint16_t) lround(VDC * 1000);
    app.enabled = 1;
    if (sc->dist == D_RELEASE) {
        double pw = 1.5 * TWO_PI * sc->erps0 * p->psi1 * sc->iq0;
        app.batt_target = (uint8_t) sat(lround(pw / VDC / 0.16), 1, 143);
    }
    if (f2_on) {   // the ramps as the cranks' speed gives them (ebike_app.c: set_motor_ramp, the wheel slow)
        double k = sat((sc->erps0 / 151 * 60 - 20) / 50, 0, 1);
        app.ramp_up_inv = (uint8_t) lround(194 - k * (194 - 24)); app.ramp_down_inv = (uint8_t) lround(73 - k * (73 - 9));
    }
    if (f2_on) app.batt_target = (uint8_t) sat(lround(1.5 * (TWO_PI * sc->erps0 * p->psi1 + p->R * sc->iq0) * sc->iq0 / VDC / 0.16), 1, 143);   // f2: the power asked for
    if (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) app.enabled = 0;
    // the held wheel as stand-build245 ran it (fast_20261206_204724.csv): the lever's path, a battery target of 29
    // steps (4.6 A), no pedals' demand; the record held 890-937 counts (36 A) at duty 38-39 with the rotor still
    if (sc->dist == D_HELD_STEP && getenv("L1W_HELD245")) { app.lever = 1; app.ped_dem = 0; app.batt_target = 29; }
    // the power-on: 1.2 s of SysTick at standstill with the drive off, so that 409's power-on actions have happened
    // (the torque law's mode 3 and the Id regulator armed one second after the start: foc_act.h, tq_lim.h)
    int f2b = ctrl && f2b_border > 0, drv = ctrl != 0, gone = 0;      // drv: the loop drives; gone: the rule has handed back
    long n_hand = -1000000; double fade = 0; int at_border = 0, inside = 0;
    cplx idq_lp = 0, i_start = 0;
    double jw[256] = { 0 };
    if (ctrl == 0 || f2b) {
        l1w_power_on();
        l1w_app_t off = app; off.enabled = 0; off.ped_dem = 0; off.batt_target = 0;
        for (int k = 0; k < 1200; k++) { if (k % 25 == 0) l1w_ebike_speed_tick(); l1w_today_ms(&off); }
    }
    // the duty's start value: the steady voltage at the operating point, so the settle is short
    {
        double w_el = TWO_PI * sc->erps0;
        cplx i0 = I * sc->iq0;
        cplx v = p->R * i0 + I * w_el * p->L * i0 + I * w_el * p->psi1;
        double dv = cabs(v) + (sc->iq0 > 0 ? 2.0 : 0);
        if ((ctrl == 0 || f2b) && app.enabled) l1w_set_duty((uint16_t) (sat(dv / V_PER_DUTY, 0, 254) * 256));
    }
    fast_t f; memset(&f, 0, sizeof(f));
    f.w_fw = f.w_ff = TWO_PI * sc->erps0;
    f.wm_lp = f.wm_f = TWO_PI * sc->erps0 / POLE_PAIRS;
    int off_now[3] = { 0, 0, 0 }, off_next[3] = { 0, 0, 0 };
    double ipk_unused = 0;
    long n_end = (long) (T_END / PWM_T), n_d = (long) (T_DIST / PWM_T), n_settle = (long) (T_SETTLE / PWM_T);
    double ms_acc = 0; int ms_count = 0;
    double sum_pre = 0, te_pre = 0; long n_pre = 0;
    cplx rip = 0; long n_rip = 0;
    double win[128] = { 0 }; int wi = 0; long n_in = 0; double osc_sum = 0; long osc_n = 0;
    long t_last_out = -1; int satrun = 0, satmax = 0;
    double ref_scale = fabs(sc->iq0) > 1 ? fabs(sc->iq0) : 1;
    double tc_sum = 0; long tc_n = 0;
    double f2_turn = 0, fr_iq = 0; long fr_n = 0;
    if (getenv("F2_HALL")) { double *h = hall_err; sscanf(getenv("F2_HALL"), "%lf,%lf,%lf,%lf,%lf,%lf", h, h + 1, h + 2, h + 3, h + 4, h + 5); for (int k = 0; k < 6; k++) h[k] *= 65536.0 / 360; }
    double sw1 = 0, sw2 = 0;
    r.fire_ms = -1; r.trip_ms = -1; r.off_ms = -1;
    static int retry = -1; if (retry < 0) retry = getenv("F2_RETRY") != NULL;
    g_off = 0;
    const double vpack = VDC, cap = getenv("F2_CAP") ? atof(getenv("F2_CAP")) * 1e-3 : 0, berr = getenv("F2_BERR") ? atof(getenv("F2_BERR")) : 0;
    const int block = getenv("F2_BLOCK") != NULL;    // F2_CAP: the bus a capacitor (mF) behind 0.1 ohm to the pack; F2_BLOCK: the pack takes no current
    r.vbus_max = VDC;
    double ib_ms = 0; long ib_ms_n = 0; uint16_t z_prev = 0; double v_stop = -1; int lead_stop = -1; g_short = 0;
    // f2v (the review of C, 2026-12-11): F2_BOFF=A the battery reading that much LOW (C reads ib - BOFF); F2_RTRUE=ohm the pack's
    // true resistance (0.1 unless set); F2_LIM=G the ruled limiter; F2_FWOFF the weakening off once the line is passed
    const double boff = getenv("F2_BOFF") ? atof(getenv("F2_BOFF")) : 0, rtrue = getenv("F2_RTRUE") ? atof(getenv("F2_RTRUE")) : 0.1;
    double sv_hist[64] = {0}, sv_on = -1; int sv_run = 0; gauss_seed(getenv("F2_SEED") ? atoi(getenv("F2_SEED")) : 1);
    int lim_seen = 0; double lim_prev = 0; r.drive_j = 0; r.erps_end = 0; r.stop_ms = -1;
    const long n_brk = getenv("F2_BRAKE") ? (long) ((T_DIST + atof(getenv("F2_BRAKE")) * 1e-3) / PWM_T) : -1;   // F2_BRAKE=ms: the brake at the event, the stop (a high-side short) ms later     // F2_ZERO: the bus current's mean over the last ms, with its sign
    double ew[20] = { 0 }, elp = sc->erps0; int quick_ms = 0, quick_now = 0;       // the speed each ms, and how long it still counts as quick
    int over = 0, tripped = 0;
    mech_in_t m; memset(&m, 0, sizeof(m));
    m.locked_speed = 1; m.w_set = w0_mech;
    m.held = (sc->dist == D_HELD_STEP);
    if (sc->dist == D_HELD_STEP) { m.locked_speed = 0; }
    if (sc->dist == D_FIXED_VECTOR) { m.locked_speed = 0; m.Tload = 0; }
    int glitch_state = 0; double glitch_t = 0;
    double slip_until = -1;
    g_rng = 12345;
    double fast_ang = 0, fast_duty = 0;
    double hum = 0, hum_hz = 9, hum_load = 0;
    if (getenv("F2_HUM")) sscanf(getenv("F2_HUM"), "%lf,%lf", &hum, &hum_hz);      // a share of the load, Hz
    for (long n = 0; n < n_end; n++) {
        double t = n * PWM_T;
        // ---- the case's events
        if (n == n_settle && m.locked_speed) {   // free the bike side with the load the coupling carried
            m.locked_speed = 0;
            m.Tload = tc_n ? tc_sum / tc_n : te0;
        }
        if (n == n_d) {
            if (sc->dist == D_LOAD_UP && sc->slip_s >= 0) m.Tload *= 1.5;       // (f2's undisturbed runs: slip_s -1)
            if (sc->dist == D_LOAD_DOWN) m.Tload *= 0.5;
            if (sc->dist == D_SLIP) { m.slip = 1; slip_until = t + (sc->slip_s > 0 ? sc->slip_s : 0.015); }
            if (sc->dist == D_RELEASE) { app.batt_target = 0; app.ped_dem = 0; if (getenv("F2_DUTY0")) app.duty_target = 0; }   // F2_DUTY0: ebike_app.c:1122-1126, the duty target 0 with the current target
            if (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) {
                app.enabled = 1;
                if (ctrl == 0) l1w_set_duty(0);    // motor.c:810-813: ISR0's first pass after motor_enable
            }
            if (sc->dist == D_GLITCH_TODAY || sc->dist == D_GLITCH_CURE) glitch_state = 1;
        }
        if (m.slip && t >= slip_until) {   // the bite: the chain catches the cog, the chainring side takes the wheel's
            m.slip = 0;                    // speed at once (an inelastic catch; Jc << Jb), the motor sees it through kc
            s.wb = (p->Jc * s.wb + p->Jb * s.ww) / (p->Jc + p->Jb);
            s.ww = s.wb;
        }
        double iq_ref = sc->iq0, id_ref = 0;
        if (sc->fault == F2_RAMP && n >= n_d) {        // the speed forced 80 erps up and down again
            double u = (t - T_DIST) / 0.5;
            m.locked_speed = 1;
            m.w_set = w0_mech + TWO_PI * 80 / POLE_PAIRS * (u < 1 ? u : u < 2 ? 2 - u : 0);
        }
        if (sc->dist == D_RELEASE && n >= n_d) iq_ref = 0;
        if (sc->dist == D_HELD_STEP) iq_ref = (n >= n_d) ? sc->iq0 : 0;
        if (sc->dist == D_FIXED_VECTOR) { iq_ref = 0; id_ref = (n >= n_d) ? sc->iq0 : 0; }
        if (sc->fault == F2_PUSH_GONE && t >= T_DIST + 0.040) { app.batt_target = 0; app.ped_dem = 0; iq_ref = 0; }
        int drive_on = !((sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) && n < n_d);
        if (hum > 0 && !m.locked_speed) { if (hum_load == 0) hum_load = m.Tload; m.Tload = hum_load * (1 + hum * sin(TWO_PI * hum_hz * (t - T_SETTLE))); }   // f2: a load that swings
        // ---- ISR0 at the period start: the hall side, the PLL, the compare values for the next period
        g_t = t;
        isr0_hall();
        uint16_t ang = pll_get_angle_q8_8();
        double true_turns = fmod(s.phi, 1.0);
        if (ctrl == 0 && sc->dist == D_FIXED_VECTOR) {
            // no firmware counterpart: the step design's open-loop vector on the estimated d axis (the PLL angle +
            // the firmware's 33 deg), at R I + 1.75 V (the dead time assumed), as the first run
            double mag = drive_on ? (p->R * sc->iq0 + 1.75) : 0;
            compares16(ang / 65536.0 + 33.0 / 360.0 - IDX_TO_V, mag / V_PER_DUTY, off_next);
        } else if (!drv) {
            double left = f2b ? fmax(0, 1 - (n - n_hand) * PWM_T / 0.020) : 0;
            if (g_short) off_next[0] = off_next[1] = off_next[2] = CNT_MAX;
            else if (drive_on) isr0_compares((uint16_t) (ang + l1w_lead() + (int) lround(fade * left * 65536)), l1w_duty(), off_next);
            else off_next[0] = off_next[1] = off_next[2] = 0;
        } else if (!cfg->write_isr1) {
            if (f.pend_valid) memcpy(off_next, f.pend_off, sizeof(off_next));
            f.pend_valid = 0;
            if (!drive_on) off_next[0] = off_next[1] = off_next[2] = 0;
        }
        // ---- the period
        int off_was[3]; memcpy(off_was, off_now, sizeof off_was);       // what the pins do in this period
        double *pk = (n >= n_d && !tripped) ? &r.ipeak : &ipk_unused;
        int ne; double et[4]; int es[4];
        cplx im = plant_period(p, &s, off_now, &m, pk, &ne, et, es, t);
        double pdc = s.pdc_sum / SUB;
        ib_ms += pdc / VDC; ib_ms_n++;
        if (cap > 0) {                                  // the bus: C dV/dt = pack current - the bridge's
            double ii = pdc / VDC + (getenv("F2_LOAD") ? atof(getenv("F2_LOAD")) / VDC : 0);   // f2v F2_LOAD=W: the controller's own draw (the review's finding 7)
            for (int k = 0; k < 4; k++) { double ip = (vpack - VDC) / rtrue; if (block && ip < 0) ip = 0; VDC += (ip - ii) * PWM_T / 4 / cap; }
            if (n >= n_d && VDC > r.vbus_max) r.vbus_max = VDC;
        }
        if (n >= n_d) { double tcn = s.d > 0 ? p->kc * s.d : 0; if (tcn > 0.1) r.chain_ms = (n - n_d) * PWM_T * 1000; r.chain_ns += tcn * PWM_T; }
        if (n >= n_d) { if (pdc / VDC < r.ib_min) r.ib_min = pdc / VDC; if (pdc < 0) r.regen_j -= pdc * PWM_T; if (pdc > 0 && sc->dist == D_RELEASE) r.drive_j += pdc * PWM_T; }
        if (n == n_end - 1) r.erps_end = s.wr * POLE_PAIRS / TWO_PI;
        if (n == n_d && getenv("F2_OPEN")) { g_off = 1; app.enabled = 0; }
        if (n == n_d && n_brk >= 0) app.brake = 1;
        if (n == n_brk) g_short = 1;      // the bridge opened at the event (a brake, a fault)
        double te = s.te_n ? s.te_sum / s.te_n : 0;
        if (!m.slip && s.d > 0) { if (n >= n_settle - (long) (0.02 / PWM_T) && n < n_settle) { tc_sum += p->kc * s.d; tc_n++; } }
        // hall edges of this period, with their own time stamps (the POSIF capture)
        for (int k = 0; k < ne; k++) {
            g_t = et[k];
            g_sector = es[k];
            posif_irq(now_us(), sector_to_pattern[g_sector]);
        }
        // the glitch (as hall_cure_harness case 1): 30 % into the sector after the disturbance's time, the previous
        // pattern for one period, then back
        if (glitch_state == 1 && ne > 0) { glitch_state = 2; glitch_t = t; }
        if (glitch_state == 2) {
            double sector_s = 1.0 / (6.0 * fmax(fabs(s.wr) * POLE_PAIRS / TWO_PI, 1.0));
            if (t >= glitch_t + 0.3 * sector_s) {
                g_t = t + PWM_T;
                posif_irq(now_us(), sector_to_pattern[(g_sector + 5) % 6]);
                glitch_state = 3;
            }
        } else if (glitch_state == 3) {
            g_t = t + PWM_T;
            posif_irq(now_us(), sector_to_pattern[g_sector]);
            glitch_state = 4;
        }
        // the shadow transfer (requested in ISR1 of this period): the compares written in this ISR0 act next period
        memcpy(off_now, off_next, sizeof(off_now));
        // ---- ISR1: the sample (with the channels' noise), the Park transform at the ISR0 angle + 180 deg
        cplx im_true = im;
        if (g_noise > 0) {
            double n0 = g_noise * gauss(), n1 = g_noise * gauss(), n2 = g_noise * gauss();
            double cm = (n0 + n1 + n2) / 3;
            im += (2.0 / 3.0) * ((n0 - cm) + (n1 - cm) * A1 + (n2 - cm) * conj(A1));
        }
        if (f2_on) {
            f2_turn = f2_fault(n >= n_d ? sc->fault : 0, &im, off_was);
            // the phase trip (motor.c): the readings less their mean, over 1,400 counts in two cycles running
            double fm = f2_sum / 3;
            int o1 = 0;
            for (int k = 0; k < 3; k++) o1 |= fabs(f2_read[k] - fm) > TRIP_A;
            over = o1 ? over + 1 : 0;
            if (n >= n_d && over >= 2 && r.trip_ms < 0) { r.trip_ms = (n - n_d) * PWM_T * 1000; tripped = getenv("F2_TRIP") != NULL; }
            if (retry && n >= n_d && over >= 2 && !g_off) { g_off = 1; r.off_ms = (n - n_d) * PWM_T * 1000; r.off_why = 3; drv = 0; }
        }
        if (ctrl == 0 || f2b) {
            // motor.c:1208-1219: the raw frame, 15-bit (counts x 8); counts = -25 x amps (the S2 fit's polarity),
            // Park at the ISR0 angle + 180 deg: 200 x i x e^(-j angle)
            if (ui8_id_iq_counter) {
                cplx q = 8.0 * COUNTS_PER_A * im * cexp(-I * TWO_PI * ang / 65536.0);
                i32_id_sum += (int32_t) lround(creal(q));
                i32_iq_sum += (int32_t) lround(cimag(q));
                ui8_id_iq_counter--;
            }
            // the battery reading: the period's inverter power over the pack voltage, in 15-bit (0.005 A a count)
            double ib = pdc / VDC; if (ib < 0) ib = 0;
            double rd = ib / 0.005;
            bat_sum += rd - bat_win[bat_i]; bat_win[bat_i] = rd; bat_i = (bat_i + 1) & 63;
            double avg = bat_sum / 64; if (avg > 255 * 32) avg = 255 * 32;
            l1w_set_battery((uint8_t) (avg / 32));
            if (f2_on) l1w_set_battery_15b((uint32_t) rd);
        }
        if (ctrl && (n % cfg->every) == 0) {
            double th_hat, w_hat;
            double t_samp = SAMPLE_FRAC * PWM_T;
            if (cfg->true_angle) {
                w_hat = s.wr * POLE_PAIRS;
                th_hat = TWO_PI * s.phi + p->delta_p - w_hat * PWM_T * (1.0 - SAMPLE_FRAC);
                th_hat -= p->delta_p - cfg->delta_c;      // (the frame error kept: the controller's constant)
            } else {
                w_hat = pll_w_el();
                th_hat = TWO_PI * ang / 65536.0 + cfg->delta_c + w_hat * t_samp;
            }
            // the voltage acts from the next period start (ISR1 writes, restructured) or the one after (ISR0 writes,
            // today's structure), for `every` periods: to its middle from the sample
            double delay_mid = (1.0 - SAMPLE_FRAC) * PWM_T + (cfg->write_isr1 ? 0 : PWM_T) + 0.5 * cfg->every * PWM_T;
            int o[3];
            th_hat += f2_turn;
            if (f2b) idq_lp += (im * cexp(-I * th_hat) - idq_lp) * (cfg->every * PWM_T / 2e-3);
            if (f2b && !drv && !gone && !g_off) {         // today's drive to the loop: with today's voltage and current
                // the voltage the loop would need at this speed, for what it is asked: today's duty may fall at a high speed
                double need = hypot(w_hat * cfg->L * iq_ref, fabs(w_hat) * cfg->psi + cfg->R * iq_ref) + 4.0 / M_PI * FW_VDT;
                inside = need / V_PER_DUTY <= f2b_border - 20 ? inside + cfg->every : 0;
                if (inside * PWM_T >= 0.020) {
                    double left = fmax(0, 1 - (n - n_hand) * PWM_T / 0.020);
                    double chi = TWO_PI * ((ang + l1w_lead()) / 65536.0 + fade * left + IDX_TO_V) - (th_hat + w_hat * (1.5 - SAMPLE_FRAC) * PWM_T);
                    cplx v = l1w_duty() / 256.0 * V_PER_DUTY * cexp(I * chi);
                    memset(&f, 0, sizeof f);
                    f.w_fw = f.w_ff = w_hat; f.wm_lp = f.wm_f = w_hat / POLE_PAIRS;
                    f.xd = creal(v) + w_hat * cfg->L * cimag(idq_lp);
                    f.xq = cimag(v) - w_hat * (cfg->L * creal(idq_lp) + cfg->psi);
                    i_start = idq_lp;
                    drv = 1; n_hand = n; at_border = 0; r.hands += n >= n_d;
                }
            }
            if (f2b && drv) {
                double left = fmax(0, 1 - (n - n_hand) * PWM_T / 0.050);
                iq_ref += (cimag(i_start) - iq_ref) * left; id_ref += creal(i_start) * left;
            }
            if (drv && !g_off) {
            fast_step(cfg, &f, im, th_hat, w_hat, iq_ref, id_ref, delay_mid, o, &fast_ang, &fast_duty);
            if (n >= n_settle && !r.fire_why && f2_rule(cfg, &f, im * cexp(-I * th_hat))) {
                r.fire_why = f.rule_why; r.fire_ms = (n >= n_d) ? (n - n_d) * PWM_T * 1000 : -2;
                if (getenv("F2_TRIP")) tripped = 1;        // (the peak is the one up to the hand-back)
                gone = f2b;
            }
            if (retry && (gone || (at_border * PWM_T >= 0.003 - cfg->every * PWM_T && quick_now && n >= n_d && fast_duty >= 0 && (fast_duty >= f2b_border || f.id_ref_now < fmin(0, id_ref) - 3.0)))) {
                g_off = 1; r.off_ms = n >= n_d ? (n - n_d) * PWM_T * 1000 : -2; r.off_why = gone ? 1 : 2; gone = 0; drv = 0;
            }
            at_border = fast_duty >= f2b_border || f.id_ref_now < fmin(0, id_ref) - 3.0 ? at_border + cfg->every : 0;
            if (f2b && !g_off && (gone || at_border * PWM_T >= 0.003)) {      // the loop to today's drive: with the loop's duty and voltage angle
                fade = fmod(fast_ang - 0.5 * w_hat * PWM_T / TWO_PI - (ang + l1w_lead()) / 65536.0 - w_hat * PWM_T / TWO_PI, 1.0);
                if (fade > 0.5) fade -= 1;
                if (fade < -0.5) fade += 1;
                l1w_set_duty((uint16_t) sat(lround(fast_duty * 256), 0, 254 * 256));
                if (getenv("F2_HANDS")) printf("HAND %.1f ms, why %d, erps %.0f: duty %.0f, the angle's difference %.1f deg; today's lead %.1f = regulator %.1f (state %08x) + law %.1f + weakening %.1f; tq mode %u flags %02x\n", (t - T_DIST) * 1000, r.fire_why, s.wr * POLE_PAIRS / TWO_PI, fast_duty,
                                                fade * 360, l1w_lead() * 360.0 / 65536, l1w_reg() * 360.0 / 65536, l1w_reg_state(), l1w_r() * 360.0 / 65536, l1w_fw() * 360.0 / 65536, l1w_tq_mode(), l1w_tq_flags());
                drv = 0; n_hand = n; inside = 0; f.pend_valid = 0; r.hands += n >= n_d;
            }
            if (!drive_on) { o[0] = o[1] = o[2] = 0; f.xd = f.xq = 0; }
            if (cfg->write_isr1) memcpy(off_now, o, sizeof(off_now));    // before the transfer request
            else { memcpy(f.pend_off, o, sizeof(o)); f.pend_valid = 1; }
            }
        }
        if (n == n_d) r.loop_at = drv;
        if (n == n_d + (long) (0.1 / PWM_T)) r.loop_100 = drv;
        // ---- SysTick at 1 kHz (today); ebike_app.c's 25 ms cycle for the speed
        ms_acc += PWM_T;
        if (ms_acc >= 1e-3) {
            ms_acc -= 1e-3; ms_count++;
            {   // f2v: the bus reading each ms (true bus x (1 + berr) + noise), kept 64 ms for S's late reading
                double nz = getenv("F2_NOISE") ? atof(getenv("F2_NOISE")) * gauss1() : 0;
                sv_hist[ms_count % 64] = VDC * (1 + berr) + nz;
                if (sv_on < 0) sv_on = vpack * (1 + berr) + (getenv("F2_NOISE") ? atof(getenv("F2_NOISE")) * gauss1() : 0);
            }
            if (g_off) app.enabled = 0;
            elp += ((double) pll_w_el() / TWO_PI - elp) * 0.2;
            quick_now = n >= n_settle + 400 && fabs(elp - ew[ms_count % 10]) > 5.0;      // 500 erps/s over 10 ms
            quick_ms = quick_now ? 50 : quick_ms > 0 ? quick_ms - 1 : 0;                  // the rule stays quiet 50 ms more
            ew[ms_count % 10] = elp;
            f2_quiet = retry && quick_ms > 0;
            if (ctrl == 0 || f2b) {
                if (ms_count % 25 == 0) l1w_ebike_speed_tick();
                l1w_today_ms(&app);
                if (getenv("F2_ZERO") && n >= n_d && sc->dist == D_RELEASE) {     // the prevention, second form: with the target 0 the duty does not
                    double ib = ib_ms_n ? ib_ms / ib_ms_n : 0, lim = atof(getenv("F2_ZERO"));    // fall while current goes back (the signed
                    if (ib < -lim && l1w_duty() < z_prev) l1w_set_duty(z_prev);                    // battery reading, under -lim A)
                }
                if (getenv("F2_BUSHOLD") && VDC * (1 + berr) > atof(getenv("F2_BUSHOLD")) && l1w_duty() < z_prev) l1w_set_duty(z_prev);   // cure A: no fall over the line
                if (getenv("F2_LEAD0") && n >= n_d && sc->dist == D_RELEASE) {      // cure B: with the target 0, the speed's own duty and the lead's speed part
                    double fl = (1 - atof(getenv("F2_LEAD0"))) * TWO_PI * pll_get_erps() * 0.0150 / (V_PER_DUTY * VDC * (1 + berr) / vpack) * 256;
                    if (l1w_duty() < fl) l1w_set_duty((uint16_t) sat(fl, 0, 254 * 256));
                    l1w_set_lead(l1w_lead_rpm());
                }
                if (getenv("F2_ZL") && n >= n_d && sc->dist == D_RELEASE) {       // cure C: with the target 0 the lead's speed part, and the duty
                    double ib = (ib_ms_n ? ib_ms / ib_ms_n : 0) - boff, thr = atof(getenv("F2_ZL"));     // never falls while the battery current is
                    if (v_stop < 0) v_stop = VDC * (1 + berr) + (getenv("F2_ZLR") ? atof(getenv("F2_ZLR")) * ib : 0);   // the bus reading at the stop (F2_ZLR=ohm: + the current x the pack's resistance, the pack at rest)
                    int over_line = getenv("F2_ZLB") && VDC * (1 + berr) > v_stop + atof(getenv("F2_ZLB"));
                    if (ib < thr || over_line) {                                                 // under thr A; under 0 it rises 0.5 step an A a ms;
                        double up = z_prev + (ib < 0 ? -ib * 0.5 * 256 : 0) + (over_line ? (getenv("F2_ZLBG") ? atof(getenv("F2_ZLBG")) * (VDC * (1 + berr) - v_stop - atof(getenv("F2_ZLB"))) : 0.5) * 256 : 0);   // F2_ZLB: over the line, half a step a ms
                        if (l1w_duty() < up) l1w_set_duty((uint16_t) sat(up, 0, 254 * 256));
                    }
                    if (!getenv("F2_ZLKEEP")) l1w_set_lead(l1w_lead_rpm());     // F2_ZLKEEP: today's lead kept
                    if (lead_stop < 0) lead_stop = l1w_lead();
                    if (getenv("F2_ZLW") && l1w_duty() >= atof(getenv("F2_ZLW")) * 256 && l1w_lead() < lead_stop) l1w_set_lead((uint16_t) lead_stop);   // F2_ZLW=duty: the weakening held near the duty's top
                }
                if (getenv("F2_LIM") && n >= n_d && sc->dist == D_RELEASE) {     // f2v: the ruled limiter (hub 21:55): the line alone
                    double rd = VDC * (1 + berr), line = fmin(vpack * (1 + berr) + 1.5, 57.0), g = atof(getenv("F2_LIM"));   // the reading at power-on + 1.5 V, <= 57
                    // F2_LIMH: the rise only while the reading still rises (else the duty is held), and not under 20 erps (the PLL's 0)
                    int hold = getenv("F2_LIMH") != NULL, turning = pll_get_erps() >= 20;
                    if (rd > line && (!hold || turning)) {
                        lim_seen = 1;
                        double up = z_prev + ((!hold || rd > lim_prev) ? g * (rd - line) * 256 : 0);
                        if (l1w_duty() < up) l1w_set_duty((uint16_t) sat(up, 0, 254 * 256));
                    }
                    lim_prev = rd;
                    // F2_LIMS=erps: over the line with the rotor under it, the bridge stopped as the brake stops it (motor_disable_pwm: the short)
                    if (getenv("F2_LIMS") && rd > line && pll_get_erps() < atof(getenv("F2_LIMS")) && !g_short) { g_short = 1; r.stop_ms = (n - n_d) * PWM_T * 1000; }
                }
                if (getenv("F2_STOP") && n >= n_d && sc->dist == D_RELEASE && !g_short) {     // f2v S (hub 22:26): with the target 0, the reading over the
                    // line -> today's stop (motor_disable_pwm, as the brake) at any speed. F2_STOP=L: the reading L ms late; F2_STOPN=k: k readings
                    // running over the line; F2_NOISE=V: the reading's noise, V rms, each ms and in the power-on reading (the line's base)
                    int late = atoi(getenv("F2_STOP")), need = getenv("F2_STOPN") ? atoi(getenv("F2_STOPN")) : 1;
                    int avg = getenv("F2_STOPAVG") ? atoi(getenv("F2_STOPAVG")) : 1;      // F2_STOPAVG=k: the mean of k readings (k <= 32)
                    double rd = 0, line = fmin(sv_on + 1.5, 57.0);
                    for (int q = 0; q < avg; q++) rd += sv_hist[(ms_count + 64 - late - q) % 64] / avg;
                    sv_run = rd > line ? sv_run + 1 : 0;
                    if (getenv("F2_SDBG") && sv_run >= need) fprintf(stderr, "S stop: ms %d rd %.3f line %.3f on %.3f\n", ms_count, rd, line, sv_on);
                    if (sv_run >= need) { g_short = 1; r.stop_ms = (n - n_d) * PWM_T * 1000; }
                }
                if (getenv("F2_FWOFF") && lim_seen && l1w_fw()) { l1w_set_lead((uint16_t) (l1w_lead() - l1w_fw())); l1w_set_fw(0); }
                z_prev = l1w_duty();
                if (getenv("F2_FLOOR") && n >= n_d && sc->dist == D_RELEASE) {      // the overvoltage design's prevention: with the target 0 the duty
                    double fl = (1 - atof(getenv("F2_FLOOR"))) * TWO_PI * pll_get_erps() * 0.0150 / V_PER_DUTY * 256;   // no lower than the speed's
                    if (l1w_duty() < fl) l1w_set_duty((uint16_t) sat(fl, 0, 254 * 256));                                  // no-current duty, less a margin
                }
                if (drv && f2b) l1w_set_duty((uint16_t) sat(lround(fast_duty * 256), 0, 254 * 256));
            }
            if (n >= n_d && ib_ms_n) { double m = ib_ms / ib_ms_n; if (m < r.ibms_min) r.ibms_min = m; if (m < 0) r.regen_net_j -= m * VDC * 1e-3; }
            ib_ms = 0; ib_ms_n = 0;
            if (getenv("F2_FRAMES") && ctrl == 0 && ms_count % 5 == 0 && n >= n_settle) {
                printf("FR %u %.6f %.3f %u %.3f %.1f\n", (unsigned) ang, s.phi, fr_n ? fr_iq / fr_n : 0, (unsigned) l1w_duty(), s.wr * POLE_PAIRS / TWO_PI, (double) l1w_lead());
                fr_iq = 0; fr_n = 0;
            }
            if (getenv("L1W_TRACE") && ms_count % atoi(getenv("L1W_TRACE")) == 0) {
                double th_s = TWO_PI * s.phi + p->delta_p;
                cplx q = im_true * cexp(-I * th_s);
                double pe = (double) (int16_t) (pll_get_angle_q8_8() - (uint16_t) (int64_t) llround(fmod(s.phi, 1.0) * 65536.0)) * 360.0 / 65536.0;
                if (ctrl == 0)
                    printf("    t %6.1f ms erps %6.1f pll %4u (err %+6.1f deg) duty %6.2f lead %5.1f (reg %5.1f r %5.1f fw %4.1f) id %6.1f iq %6.1f Te %5.2f d %+.3f batt %u tq %u/%02x reg %08x bus %.1f\n",
                           (t - T_DIST) * 1000, s.wr * POLE_PAIRS / TWO_PI, pll_get_erps(), pe, l1w_duty() / 256.0, l1w_lead() * 360.0 / 65536,
                           l1w_reg() * 360.0 / 65536, l1w_r() * 360.0 / 65536, l1w_fw() * 360.0 / 65536, creal(q), cimag(q), te, s.d,
                           bat_sum / 64 / 32 > 255 ? 255 : (unsigned) (bat_sum / 64 / 32), l1w_tq_mode(), l1w_tq_flags(), l1w_reg_state(), VDC);
                else
                    printf("    t %6.1f ms erps %6.1f pll %4u (err %+6.1f deg) duty %6.2f id %6.1f iq %6.1f Te %5.2f d %+.3f xd %5.2f xq %5.2f idfw %5.1f\n",
                           (t - T_DIST) * 1000, s.wr * POLE_PAIRS / TWO_PI, pll_get_erps(), pe, fast_duty, creal(q), cimag(q), te, s.d,
                           f.xd, f.xq, f.id_fw);
            }
        }
        // ---- measurements in the true rotor frame at the sample instant
        double th_s = TWO_PI * s.phi + p->delta_p - s.wr * POLE_PAIRS * PWM_T * (1.0 - SAMPLE_FRAC);
        cplx idq = im_true * cexp(-I * th_s);
        double iq = cimag(idq), id = creal(idq);
        fr_iq += iq; fr_n++;
        double tgt = (sc->dist == D_FIXED_VECTOR) ? id_ref : iq_ref;
        // today has no current reference of its own (the law sets a level, the duty follows): its error is taken
        // against its own mean over the 20 ms before the disturbance, except where the reference itself steps
        if ((f2b ? !r.loop_at : ctrl == 0) && n >= n_d && n_pre && sc->dist != D_RELEASE && sc->dist != D_HELD_STEP && sc->dist != D_FIXED_VECTOR)
            tgt = sum_pre / n_pre;
        double val = (sc->dist == D_FIXED_VECTOR) ? id : iq;
        if (n >= n_d - (long) (0.02 / PWM_T) && n < n_d) {
            sum_pre += val; te_pre += te; n_pre++;
            rip += iq * cexp(-6.0 * I * th_s); n_rip++;
        }
        if (ctrl && f.sat_periods) satrun++; else satrun = 0;
        if (satrun > satmax && n >= n_d) satmax = satrun;
        if (n >= n_d) {
            double er = fabs(s.wr) * POLE_PAIRS / TWO_PI;
            if (er < r.erps_min) r.erps_min = er;
            if (er > r.erps_max) r.erps_max = er;
            if (te < r.te_min) r.te_min = te;
            if (te > r.te_max) r.te_max = te;
            if (fabs(id) > r.id_max && sc->dist != D_FIXED_VECTOR) r.id_max = fabs(id);
            if (ctrl && fabs(f.xd) > r.vd_int_max) r.vd_int_max = fabs(f.xd);
            double e = val - tgt;
            win[wi] = e; wi = (wi + 1) & 127; n_in++;
            int W = (er > 5) ? (int) lround(1.0 / (6.0 * er * PWM_T)) : 4;
            if (W > 128) W = 128;
            if (W < 4) W = 4;
            if (e > r.raw_over) r.raw_over = e;
            if (n_in >= W) {
                double mm = 0;
                for (int k = 1; k <= W; k++) mm += win[(wi - k) & 127];
                mm /= W;
                if (n >= n_end - (long) (0.05 / PWM_T)) { sw1 += mm; sw2 += mm * mm; osc_sum += (e - mm) * (e - mm); osc_n++; }
                int dir = (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) ? 1 : (sc->dist == D_RELEASE) ? -1 : 0;
                if ((dir > 0 && mm > r.excess) || (dir < 0 && mm < r.excess) || (dir == 0 && fabs(mm) > fabs(r.excess)))
                    r.excess = mm;
                if (fabs(mm) > fmax(0.1 * ref_scale, 1.0)) t_last_out = n;
                if (fabs(mm) > r.err_max_f) r.err_max_f = fabs(mm);
                double mi = mm + tgt; int jn = (int) (n_in & 255);       // 10 ms = 190 cycles
                if (n_in > W + 190 && fabs(mi - jw[(jn - 190) & 255]) > r.jump) r.jump = fabs(mi - jw[(jn - 190) & 255]);
                jw[jn] = mi;
            }
        }
        (void) true_turns;
    }
    r.iq_pre = n_pre ? sum_pre / n_pre : 0;
    r.te_pre = n_pre ? te_pre / n_pre : 0;
    r.t_rec_ms = t_last_out < 0 ? 0 : (t_last_out - n_d + 1) * PWM_T * 1000;
    if (t_last_out >= n_end - 2) r.t_rec_ms = -1;
    r.rip6 = (n_rip && sc->erps0 > 0) ? 2 * cabs(rip / (double) n_rip) : 0;
    r.sat_ms = (int) (satmax * PWM_T * 1000);
    r.osc = osc_n ? sqrt(osc_sum / osc_n) : 0;
    r.swing = osc_n ? sqrt(fmax(0, sw2 / osc_n - (sw1 / osc_n) * (sw1 / osc_n))) : 0;
    r.ok = 1;
    return r;
}

// every run in its own process: systick.c's and the PLL's statics start from their power-on values
static result_t run_forked(const plant_t *p, const scen_t *sc, int ctrl, const fast_cfg_t *cfg, int cure)
{
    int fd[2];
    result_t r; memset(&r, 0, sizeof(r));
    if (pipe(fd)) return r;
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        close(fd[0]);
        result_t x = run(p, sc, ctrl, cfg, cure);
        ssize_t w = write(fd[1], &x, sizeof(x)); (void) w;
        fflush(stdout);
        _exit(0);
    }
    close(fd[1]);
    ssize_t got = read(fd[0], &r, sizeof(r));
    close(fd[0]);
    int st; waitpid(pid, &st, 0);
    if (got != (ssize_t) sizeof(r)) { memset(&r, 0, sizeof(r)); r.ok = 0; }
    return r;
}

// ---------------------------------------------------------------------------------------------------------------
// the frames, measured once from the table (the self-check of the 120 deg: h1_model's PERMS[3] and delta)
// ---------------------------------------------------------------------------------------------------------------
static void frames_init(void)
{
    double sum_mag = 0; cplx acc = 0;
    for (int a = 0; a < 256; a += 8) {
        int off[3];
        isr0_compares((uint16_t) (a << 8), 200 << 8, off);
        double vph[3];
        for (int k = 0; k < 3; k++) vph[LEG_TO_PHASE[k]] = off[k] * 49.0 / CNT_MAX;
        cplx v = (2.0 / 3.0) * (vph[0] + vph[1] * A1 + vph[2] * conj(A1));
        sum_mag += cabs(v);
        acc += v * cexp(-I * TWO_PI * a / 256.0);
    }
    V_PER_DUTY = sum_mag / 32 / 200.0 * VDC / 49.0;
    IDX_TO_V = carg(acc) / TWO_PI;
}

// ---------------------------------------------------------------------------------------------------------------
// the plant range
// ---------------------------------------------------------------------------------------------------------------
#define NPL 1024
static plant_t plants[NPL];
static int npl;

// the mechanics' nominal and range (on the motor shaft): see the page for the sources
static double g_Jc = 1e-4;
// round 7: the nominal rotor 1e-4 kg m2 (the critic's estimate for a rotor of this size: 1-2.5e-4 [est]); the drivetrain
// stiffness on the motor shaft from stand-build245's held wheel (fast_20261206_204724.csv: 890-937 counts, 36 A, at
// speed 0 for 170 ms, erps 0 throughout; in this model today's drive holds at erps 0 from kc ~25 up: 10 creeps to 9
// erps, 6 to 52, 2.5 runs away; at 25 the twist under 3.1 N m is 28 deg electrical, inside one sector);
// L1W_KC sets it directly, L1W_FDRIVE (Hz, with the rotor inertia) as before
static double g_Jr = 1e-4, g_Jb = 4e-3, g_fdrive = 0, g_kc = 25.0, g_zeta = 0.15;

static void add_plant(double L, double Vdt, double r5, double k5, double ph5)
{
    plant_t *p = &plants[npl];
    memset(p, 0, sizeof(*p));
    snprintf(p->name, sizeof(p->name), "L %3.0f uH Vdt %.2f E5 %4.1f%% k5 %.1e @%+4.0f", L * 1e6, Vdt, r5 * 100, k5, ph5);
    p->psi1 = 0.0150; p->L = L; p->R = 0.068; p->Vdt = Vdt; p->I0 = 0.25;
    p->c5 = r5 * p->psi1 * cexp(I * ph5 * DEG);
    p->k5 = k5 * cexp(I * ph5 * DEG);
    p->c7 = 0.054 * p->psi1 * cexp(I * 43.3 * DEG);     // the pinned refit's 7th (E7 / E1 5.4 % at 43.3 deg)
    p->delta_p = 34.4 * DEG;                            // the pinned refit's delta
    p->Jr = g_Jr; p->Jb = g_Jb;
    double wn = TWO_PI * g_fdrive;
    p->kc = g_fdrive > 0 ? g_Jr * wn * wn : g_kc;
    p->cc = 2 * g_zeta * sqrt(p->kc * g_Jr);
    p->Tfr = 0.02;
    p->Jc = g_Jc;
    npl++;
}

static void build_plants(void)
{
    // the pinned refit's range (h1_model.py, 2026-12-09): the 5th at its fitted phase (84.8 deg) and the opposite
    // the grid screened against the capture table (l1w_screen.py, 2026-12-09): the open-loop replay pins the dead time
    // near the refit's 1.76 V (1.5 and 2.2 V miss the low-current captures' Iq by 1.4-2x), so the range is about it;
    // L1W_GRID=round6 gives the round-6 grid (L 150 / 210 / 290 uH, Vdt 1.5 / 2.2 / 3.3 V), which the screen drops whole
    double Ls[3] = { 180e-6, 212e-6, 250e-6 }, vdts[3] = { 1.65, 1.76, 1.87 };
    if (getenv("L1W_GRID") && !strcmp(getenv("L1W_GRID"), "round6")) {
        Ls[0] = 150e-6; Ls[1] = 210e-6; Ls[2] = 290e-6; vdts[0] = 1.5; vdts[1] = 2.2; vdts[2] = 3.3;
    }
    struct { double r5, k5; } h[6] = { { 0, 0 }, { 0.05, 0 }, { 0.106, 0 }, { 0, 1.15e-4 }, { 0.10, 0.98e-4 },
                                       { 0, 3.5e-4 } };
    for (int l = 0; l < 3; l++)
        for (int v = 0; v < 3; v++)
            for (int k = 0; k < 6; k++)
                for (int ph = 0; ph < (k ? 2 : 1); ph++)
                    add_plant(Ls[l], vdts[v], h[k].r5, h[k].k5, 84.8 + 180.0 * ph);
}

static int plant_selected(int ip)
{
    const char *f = getenv("L1W_PLANTS");          // a comma list of indices (the screened set), or all
    if (!f) return 1;
    char buf[4096]; snprintf(buf, sizeof(buf), ",%s,", f);
    char key[16]; snprintf(key, sizeof(key), ",%d,", ip);
    return strstr(buf, key) != NULL;
}

#define F2_MAIN
#include "f2.h"

int main(int argc, char **argv)
{
    if (getenv("F2_VDC")) VDC = atof(getenv("F2_VDC"));     // the pack's voltage (49 V unless set)
    frames_init();
    if (getenv("L1W_JR")) g_Jr = atof(getenv("L1W_JR"));
    if (getenv("L1W_JB")) g_Jb = atof(getenv("L1W_JB"));
    if (getenv("L1W_JC")) g_Jc = atof(getenv("L1W_JC"));
    if (getenv("L1W_FDRIVE")) g_fdrive = atof(getenv("L1W_FDRIVE"));
    if (getenv("L1W_KC")) g_kc = atof(getenv("L1W_KC"));
    if (getenv("L1W_FF_TAU")) g_ff_tau = atof(getenv("L1W_FF_TAU"));
    if (getenv("L1W_DAMP_B")) g_damp_b = atof(getenv("L1W_DAMP_B"));
    if (getenv("L1W_DAMP_TAU")) g_damp_tau = atof(getenv("L1W_DAMP_TAU"));
    if (getenv("L1W_DAMP_LP")) g_damp_lp = atof(getenv("L1W_DAMP_LP"));
    if (getenv("L1W_NOISE")) g_noise = atof(getenv("L1W_NOISE"));
    if (getenv("L1W_FW") && !strcmp(getenv("L1W_FW"), "sketch")) g_fw_design = 0;
    build_plants();
    const char *mode = argc > 1 ? argv[1] : "dist";
    if (!strcmp(mode, "frames")) {
        printf("the table: %.4f V of fundamental per duty step at %.1f V; the voltage vector leads the index by %.2f deg\n",
               V_PER_DUTY, VDC, IDX_TO_V * 360);
        return 0;
    }
    if (!strcmp(mode, "f2")) return f2_main(atoi(argv[2]), atoi(argv[3]));
    if (!strcmp(mode, "f2b")) return f2b_main(atoi(argv[2]), atoi(argv[3]));
    if (!strcmp(mode, "plants")) {
        for (int ip = 0; ip < npl; ip++) printf("%3d %s\n", ip, plants[ip].name);
        return 0;
    }
    // dist ERPS [FC9 FC19]: every case at this speed, every controller, every selected plant
    double erps = argc > 2 ? atof(argv[2]) : 100;
    double fc9 = argc > 3 ? atof(argv[3]) : 600, fc19 = argc > 4 ? atof(argv[4]) : 800;
    int wr1 = getenv("L1W_WRITE_ISR1") ? atoi(getenv("L1W_WRITE_ISR1")) : 0;
    int tru = getenv("L1W_TRUE_ANGLE") ? atoi(getenv("L1W_TRUE_ANGLE")) : 0;
    struct { const char *name; int ctrl; fast_cfg_t c; } ctl[] = {
        { "today (409, systick.c)", 0, { 0 } },
        { "9.5k  8-bit", 1, { 2, 0, wr1, tru, fc9, 210e-6, 0.068, 0.0150, 33.0 * DEG } },
        { "9.5k 16-bit", 1, { 2, 1, wr1, tru, fc9, 210e-6, 0.068, 0.0150, 33.0 * DEG } },
        { "19k   8-bit", 1, { 1, 0, wr1, tru, fc19, 210e-6, 0.068, 0.0150, 33.0 * DEG } },
        { "19k  16-bit", 1, { 1, 1, wr1, tru, fc19, 210e-6, 0.068, 0.0150, 33.0 * DEG } },
    };
    int nctl = sizeof(ctl) / sizeof(ctl[0]);
    printf("l1w: %.0f erps; fast loops at 9.5 kHz %.0f Hz, 19 kHz %.0f Hz; compares written by %s; angle %s; Jr %.1e Jb %.1e drive %.0f Hz\n",
           erps, fc9, fc19, wr1 ? "ISR1 (restructured)" : "ISR0 (today's structure)", tru ? "TRUE" : "the real PLL", g_Jr, g_Jb,
           g_fdrive > 0 ? g_fdrive : sqrt(g_kc / g_Jr) / TWO_PI);
    printf("     kc %.1f N m / rad; feed-forward speed low-pass %.1f ms; damping B %.3f N m s / rad (slow speed %.0f ms)\n",
           g_fdrive > 0 ? g_Jr * pow(TWO_PI * g_fdrive, 2) : g_kc, g_ff_tau * 1e3, g_damp_b, g_damp_tau * 1e3);
    for (int d = 0; d < D_COUNT; d++) {
        if (getenv("L1W_DIST") && atoi(getenv("L1W_DIST")) != d) continue;
        scen_t sc = { d, erps, 15.0 };
        if (d == D_HELD_STEP || d == D_FIXED_VECTOR) sc.erps0 = 0;
        if (d == D_RELEASE) { sc.erps0 = 1.05 * V_PER_DUTY * 255 / (TWO_PI * 0.0150); sc.iq0 = 10; }
        printf("\n== %s (%.0f erps) ==\n", d_name[d], sc.erps0);
        printf("  %-22s | %-13s | %-13s | %-15s | %-11s | %-11s | %-13s | %-11s | %s\n", "controller", "Iq before A",
               "excess A", "recovery ms", "peak phase A", "6th ripple", "torque Nm min..max", "|Id| max A", "trips");
        for (int c = 0; c < nctl; c++) {
            if (getenv("L1W_CTL") && atoi(getenv("L1W_CTL")) != c) continue;
            double mn[8], mx[8]; double emn = 1e9, emx = -1e9; int trips = 0, never = 0, cnt = 0, bad = 0;
            for (int k = 0; k < 8; k++) { mn[k] = 1e9; mx[k] = -1e9; }
            for (int ip = 0; ip < npl; ip++) {
                if (!plant_selected(ip)) continue;
                result_t r = run_forked(&plants[ip], &sc, ctl[c].ctrl, &ctl[c].c, d == D_GLITCH_CURE);
                if (!r.ok) { bad++; continue; }
                cnt++;
                double v[8] = { r.iq_pre, r.excess, r.t_rec_ms, r.ipeak, r.rip6, r.te_min, r.te_max, r.id_max };
                if (getenv("L1W_LIST"))
                    printf("      %3d %-44s pre %6.1f excess %6.1f rec %6.1f peak %5.1f T %5.2f..%5.2f erps %5.0f..%5.0f vd_int %5.2f\n",
                           ip, plants[ip].name, r.iq_pre, r.excess, r.t_rec_ms, r.ipeak, r.te_min, r.te_max, r.erps_min,
                           r.erps_max, r.vd_int_max);
                if (r.t_rec_ms < 0) never++;
                if (r.ipeak > TRIP_A) trips++;
                for (int k = 0; k < 8; k++) { if (v[k] < mn[k]) mn[k] = v[k]; if (v[k] > mx[k]) mx[k] = v[k]; }
                if (r.erps_min < emn) emn = r.erps_min;
                if (r.erps_max > emx) emx = r.erps_max;
            }
            printf("  %-22s | %5.1f..%5.1f | %5.1f..%5.1f | %6.1f..%6.1f%s | %5.1f..%5.1f | %4.2f..%4.2f | %5.2f..%5.2f | %5.1f..%5.1f | %d trips of %d, erps %.0f..%.0f%s\n",
                   ctl[c].name, mn[0], mx[0], mn[1], mx[1], mn[2], mx[2], never ? "*" : " ", mn[3], mx[3], mn[4], mx[4],
                   mn[5], mx[6], mn[7], mx[7], trips, cnt, emn, emx, bad ? " (some runs failed)" : "");
        }
    }
    printf("\n(* some plants never recovered within the run)\n");
    return 0;
}
