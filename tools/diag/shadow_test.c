// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the FOC shadow (hub task M2, 2026-12-04): firmware files foc_shadow.h /
 * foc_shadow.c unchanged (-DDIAG_HOST), with diag_analysis.c (the Park transform) and
 * the two tables extracted from motor.c.
 *   - against floating point over random samples: currents, daily vector, feed-forward,
 *     forced integrator (the physics written out in volts, amps and radians)
 *   - a motor model: currents and voltages that satisfy  V = R i + j w L i + j w psi
 *     must give I_f = R i, at every speed and load, both signs of Id
 *   - rail to rail: no overflow anywhere
 *   - cell and window statistics against sums written the plain way
 * usage: shadow_test               exit 0 = every check passed
 *        shadow_test HEX56         the 28 bytes of foc_shadow.last_in read from the controller,
 *                                  as 56 hex digits: prints the result to compare with last_out
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "foc_shadow.h"
#include "lead_trim.h"

#include "sin_table_extract.inc"        // sin_table (motor.c)
#include "svm_table_extract.inc"        // i16_LUT_SINUS (motor.c)

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 25) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)

static uint32_t rng = 20261204u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

// ---- the constants as physics (foc_shadow.h says where each comes from)
#define DELTA_DEG   33.0
#define T_PWM       52.5e-6
#define PSI         0.01526
#define LD          150e-6
#define LQ          270e-6
#define K_COUNTS_A  25.0
#define R_V_COUNT   0.0027      // resistance of the loop, volts per count of phase current (M14 item 3)
#define KP_D_V_A    (1998.0 / 131072.0 * 8.0 * K_COUNTS_A * 49.6 / 1680.0)   // foc_v2 format back to V/A at 49.6 V
#define KP_Q_V_A    (3597.0 / 131072.0 * 8.0 * K_COUNTS_A * 49.6 / 1680.0)

typedef struct { double id, iq, vd, vq, ffd, ffq, ifd, ifq; } ref_t;    // 15b and c16, as the firmware's

static void rot(double *d, double *q, double a)
{
    double c = cos(a), s = sin(a), x = *d * c + *q * s, y = *q * c - *d * s;
    *d = x; *q = y;
}

// the same sample in floating point
static void reference(const foc_shadow_in_t *in, ref_t *r)
{
    double erps = in->velocity / 67.0, w = 2 * M_PI * erps;
    double theta = (((in->angle + (in->cordic_offset << 8)) & 0xFFFF) >> 8) * 2 * M_PI / 256.0;     // the table's resolution
    double frame = DELTA_DEG * M_PI / 180.0 + 0.5 * T_PWM * w;
    double a = (in->raw[0] - in->bias[0]) * 8.0, b = (in->raw[1] - in->bias[1]) * 8.0, c = (in->raw[2] - in->bias[2]) * 8.0;
    double al = (2 * a - b - c) / 3, be = (b - c) / sqrt(3.0);
    r->id = al; r->iq = be;
    rot(&r->id, &r->iq, theta + frame);

    int step = (int) floor(in->velocity * 3365.0 / 65536.0);
    unsigned idx = ((in->angle - step + in->lead) & 0xFFFF) >> 8;
    double cu = floor(i16_LUT_SINUS[(idx + 171) & 255] * (double) in->duty / 256.0);
    double cv = floor(i16_LUT_SINUS[idx & 255] * (double) in->duty / 256.0);
    double cw = floor(i16_LUT_SINUS[(idx + 85) & 255] * (double) in->duty / 256.0);
    a = -cw * 16; b = -cv * 16; c = -cu * 16;       // assignment B, sign -
    r->vd = (2 * a - b - c) / 3; r->vq = (b - c) / sqrt(3.0);
    rot(&r->vd, &r->vq, theta + frame);

    double f = 1680.0 * 16.0 / (in->vbat_mv / 1000.0);          // c16 per volt
    double id_a = r->id / (8 * K_COUNTS_A), iq_a = r->iq / (8 * K_COUNTS_A);
    r->ffd = (R_V_COUNT * r->id / 8 - w * LQ * iq_a) * f;
    r->ffq = (R_V_COUNT * r->iq / 8 + w * LD * id_a + w * PSI) * f;
    // the firmware's values are 16 bit: a feed-forward beyond +-32767 c16 (more than twice the pack
    // voltage - not a state a running drive can be in) stops there
    r->ffd = fmax(-32767, fmin(32767, r->ffd));
    r->ffq = fmax(-32767, fmin(32767, r->ffq));
    // Kp in the firmware is fixed in counts: V/A at 49.6 V, so in c16 it does not follow the pack voltage
    double f496 = 1680.0 * 16.0 / 49.6;
    double kpe_d = KP_D_V_A * (0 - id_a) * f496;
    double kpe_q = KP_Q_V_A * (in->iq_mean / (8 * K_COUNTS_A) - iq_a) * f496;
    r->ifd = fmax(-32767, fmin(32767, r->vd - r->ffd - kpe_d));
    r->ifq = fmax(-32767, fmin(32767, r->vq - r->ffq - kpe_q));
}

static foc_shadow_in_t random_in(int amp_counts)
{
    foc_shadow_in_t in;
    memset(&in, 0, sizeof(in));
    for (int c = 0; c < 3; c++) in.bias[c] = (uint16_t) (2020 + rnd() % 60);
    // three phase currents that sum to about zero
    double ph = (rnd() % 3600) * M_PI / 1800.0, amp = rnd() % (unsigned) (amp_counts + 1);
    for (int c = 0; c < 3; c++) {
        int v = in.bias[c] + (int) lround(amp * cos(ph - c * 2 * M_PI / 3)) + (int) (rnd() % 5) - 2;
        in.raw[c] = (uint16_t) (v < 0 ? 0 : (v > 4095 ? 4095 : v));
    }
    in.angle = (uint16_t) rnd();
    in.lead = (uint16_t) (rnd() % 8192);
    in.duty = (uint8_t) rnd();
    in.cordic_offset = 128;
    in.vbat_mv = (uint16_t) (38000 + rnd() % 20000);
    in.velocity = (int32_t) (rnd() % (420 * 67));
    in.iq_mean = (int16_t) ((int) (rnd() % 12000) - 2000);
    return in;
}

static void against_float(void)
{
    double worst[4] = { 0, 0, 0, 0 };
    for (long n = 0; n < 400000; n++) {
        foc_shadow_in_t in = random_in(1600);
        foc_shadow_out_t o;
        ref_t r;
        foc_shadow_sample(&in, i16_LUT_SINUS, &o);
        reference(&in, &r);
        double e_i = fmax(fabs(o.id - r.id), fabs(o.iq - r.iq));
        double e_v = fmax(fabs(o.vd - r.vd), fabs(o.vq - r.vq));
        double e_f = fmax(fabs(o.ffd - r.ffd), fabs(o.ffq - r.ffq));
        double e_if = fmax(fabs(o.ifd - r.ifd), fabs(o.ifq - r.ifq));
        // tolerances: rounding of the Q15 products and of the 256-entry tables; the feed-forward's
        // constants are 3 significant digits
        // tolerances: rounding of the Q15 products; the frame's speed term is applied as a small angle
        // (d + q eps, as the lead trim does: 0.25 % of the vector at 420 erps); the feed-forward's constants
        // have 3 significant digits
        double mi = hypot(r.id, r.iq), mv = hypot(r.vd, r.vq), mf = fmax(fabs(r.ffd), fabs(r.ffq));
        CHECK(e_i <= 14 + 0.003 * mi, "sample %ld: current off by %.1f (15b) of %.0f", n, e_i, mi);
        CHECK(e_v <= 14 + 0.003 * mv, "sample %ld: daily vector off by %.1f c16 of %.0f", n, e_v, mv);
        CHECK(e_f <= 14 + 0.015 * mf, "sample %ld: feed-forward off by %.1f c16 (ref %.0f %.0f, got %d %d)", n, e_f, r.ffd, r.ffq, o.ffd, o.ffq);
        CHECK(e_if <= 50 + 0.015 * mf + 0.003 * (mv + mi), "sample %ld: I_f off by %.1f c16", n, e_if);
        if (e_i > worst[0]) worst[0] = e_i;
        if (e_v > worst[1]) worst[1] = e_v;
        if (e_f > worst[2]) worst[2] = e_f;
        if (e_if > worst[3]) worst[3] = e_if;
    }
    printf("against floating point, 400000 random samples (0-420 erps, 38-58 V, currents to 1600 counts):\n"
           "  worst difference: currents %.1f of 15b units (%.2f counts), daily vector %.1f c16 (%.2f compare counts),\n"
           "  feed-forward %.1f c16, forced integrator %.1f c16 (%.2f V at 50 V)\n",
           worst[0], worst[0] / 8, worst[1], worst[1] / 16, worst[2], worst[3], worst[3] / (1680.0 * 16 / 50));
}

// A motor that obeys V = R i + j w L i + j w psi in the rotor frame, driven so that the shadow's
// reconstruction sees exactly that vector: I_f must come out as R i (the Kp term is 0 with iq = iq_mean, id as set).
static void motor_model(void)
{
    const double R = 0.090;
    // the fundamental of ISR0's table, compare counts at duty 256
    double fa = 0, fb = 0;
    for (int k = 0; k < 256; k++) { fa += i16_LUT_SINUS[k] * cos(2 * M_PI * k / 256); fb += i16_LUT_SINUS[k] * sin(2 * M_PI * k / 256); }
    double fundamental = hypot(fa, fb) / 128;
    CHECK(fabs(fundamental * 16 - FOC_SH_LIMIT_C16) < 1.0, "FOC_SH_LIMIT_C16 is not the table's fundamental (%.1f compare counts)", fundamental);
    double worst = 0;
    long n = 0;
    for (int erps = 60; erps <= 300; erps += 40) {
        for (int ia = -4; ia <= 12; ia += 4) {              // rotor-frame Iq, amps (negative: generating)
            for (int ida = -3; ida <= 3; ida += 3) {        // rotor-frame Id, amps
                foc_shadow_in_t in;
                memset(&in, 0, sizeof(in));
                in.bias[0] = in.bias[1] = in.bias[2] = 2048;
                in.cordic_offset = 128;
                in.vbat_mv = 50000;
                in.velocity = erps * 67;
                double w = 2 * M_PI * erps, frame = DELTA_DEG * M_PI / 180.0 + 0.5 * T_PWM * w;
                double vd = R * ida - w * LQ * ia, vq = R * ia + w * LD * ida + w * PSI;        // volts
                double f = 1680.0 / 50.0;                                                        // compare counts per volt
                double mag = hypot(vd, vq) * f, varg = atan2(vq, vd);
                double sum_d = 0, sum_q = 0;
                int cnt = 0;
                for (int k = 0; k < 256; k++) {             // every table position: the table's harmonics average out
                    in.angle = (uint16_t) (k << 8);
                    double theta = ((in.angle + (128 << 8)) & 0xFFFF) / 65536.0 * 2 * M_PI;
                    // currents: rotor frame -> firmware frame -> phases -> channels
                    double d = ida * 8 * K_COUNTS_A, q = ia * 8 * K_COUNTS_A;
                    rot(&d, &q, -(theta + frame));
                    double a = d, b = -d / 2 + q * sqrt(3.0) / 2, c = -d / 2 - q * sqrt(3.0) / 2;  // inverse Clarke
                    in.raw[0] = (uint16_t) lround(2048 + a / 8); in.raw[1] = (uint16_t) lround(2048 + b / 8); in.raw[2] = (uint16_t) lround(2048 + c / 8);
                    in.iq_mean = (int16_t) lround(ia * 8 * K_COUNTS_A);
                    // voltage: a duty and a lead that put the table's fundamental on the wanted vector.
                    // The reconstruction turns the table vector by -(theta + frame) with sign - and the leg order W V U.
                    long duty = lround(mag / fundamental * 256.0);
                    if (duty < 8 || duty > 255) continue;       // a vector the output stage cannot make, or too coarse
                    in.duty = (uint8_t) duty;
                    // find the lead by trying all 256 table positions for this angle (the test does not re-derive the table's phase)
                    double best = 1e9; uint16_t best_lead = 0;
                    for (int l = 0; l < 256; l++) {
                        in.lead = (uint16_t) (l << 8);
                        ref_t r;
                        reference(&in, &r);
                        double err = fabs(atan2(r.vq, r.vd) - varg);
                        if (err > M_PI) err = 2 * M_PI - err;
                        if (err < best) { best = err; best_lead = in.lead; }
                    }
                    in.lead = best_lead;
                    foc_shadow_out_t o;
                    foc_shadow_sample(&in, i16_LUT_SINUS, &o);
                    sum_d += o.ifd; sum_q += o.ifq; cnt++;
                }
                if (!cnt) continue;
                double ifd_v = sum_d / cnt / (f * 16), ifq_v = sum_q / cnt / (f * 16);
                // id is not at the regulator's reference 0, so Kp e_d = -Kp id belongs to I_f as well
                // the shadow's own resistance term (2.7 mV per count = 67.5 mOhm at 25 counts per amp) is taken off
                const double R_SH = R_V_COUNT * K_COUNTS_A;
                double want_d = (R - R_SH) * ida + KP_D_V_A * (50.0 / 49.6) * ida, want_q = (R - R_SH) * ia;
                double e = fmax(fabs(ifd_v - want_d), fabs(ifq_v - want_q));
                // the lead is found in steps of 1.4 deg and the duty in steps of 1/256: allow that much of the vector
                double tol = 0.15 + hypot(vd, vq) * (0.5 * 2 * M_PI / 256 + 0.5 / in.duty);
                CHECK(e <= tol, "%d erps, Iq %d A, Id %d A: I_f %.2f %.2f V, wanted %.2f %.2f V (vector %.1f V, tol %.2f)", erps, ia, ida, ifd_v, ifq_v, want_d, want_q, hypot(vd, vq), tol);
                if (e > worst) worst = e;
                n++;
            }
        }
    }
    printf("motor model (R 90 mOhm, the header's L and flux): %ld points 60-300 erps, Iq -4..12 A, Id -3..3 A:\n"
           "  mean I_f = (R - the shadow's 67.5 mOhm) i (+ Kp id) within %.2f V - frame, signs, leg order and timing term hang together\n", n, worst);
}

static void rails(void)
{
    long n = 0;
    for (int v = 0; v < 2; v++) for (int raw = 0; raw < 8; raw++) for (int duty = 0; duty < 256; duty += 51)
        for (int vel = 0; vel <= 2; vel++) for (int mean = -32767; mean <= 32767; mean += 32767) for (int ang = 0; ang < 65536; ang += 4099) {
        foc_shadow_in_t in;
        memset(&in, 0, sizeof(in));
        for (int c = 0; c < 3; c++) { in.raw[c] = (raw >> c) & 1 ? 4095 : 0; in.bias[c] = (uint16_t) (v ? 4095 : 0); }
        in.angle = (uint16_t) ang; in.lead = 65535; in.duty = (uint8_t) duty; in.cordic_offset = 255;
        in.vbat_mv = (uint16_t) (v ? 65535 : 0);
        in.velocity = vel == 0 ? 0 : (vel == 1 ? 420 * 67 : 65535);
        in.iq_mean = (int16_t) mean;
        foc_shadow_out_t o;
        foc_shadow_sample(&in, i16_LUT_SINUS, &o);
        const int16_t *p = &o.id;
        for (int i = 0; i < 8; i++) CHECK(p[i] >= -32767 && p[i] <= 32767, "rail case: value %d", p[i]);
        // currents and voltage cannot leave their ranges whatever the rest does
        CHECK(abs(o.id) <= 32767 && abs(o.vd) <= 18200 && abs(o.vq) <= 18200, "rail case: vector %d %d", o.vd, o.vq);
        n++;
    }
    printf("rail to rail: %ld cases with every input at its end (raw 0 / 4095, pack 0 / 65 V, 0 and 978 erps, duty 0-255): no overflow\n", n);
}

static long long cell_sum(uint32_t lo, int8_t hi) { return (long long) hi * 4294967296LL + (long long) lo; }

// ---- M12 (second independent review F1): a cell over hours ---------------------------------
// One cell fed at 1 kHz for `hours`; I_f = mean +- a random part of `spread` (c16). The sums
// against 64-bit arithmetic, the deviation sum against the exact mean. Returns the sample
// count at which the cell said "at my end" (0: never).
static long long long_cell(const char *name, double hours, int mean_d, int mean_q, int spread, int alternate)
{
    foc_shadow_cell_t c, frozen;
    memset(&c, 0, sizeof(c));
    long long sd = 0, sq = 0, n = 0, full_at = 0;
    double dev_d = 0, dev_q = 0;        // deviation against the exact running mean, c16
    long long total = (long long) (hours * 3600.0 * 1000.0);
    for (long long k = 0; k < total; k++) {
        foc_shadow_out_t o;
        memset(&o, 0, sizeof(o));
        int rd = spread ? (int) (rnd() % (2u * (unsigned) spread + 1u)) - spread : 0;
        int rq = spread ? (int) (rnd() % (2u * (unsigned) spread + 1u)) - spread : 0;
        int vd = mean_d + rd, vq = mean_q + rq;
        if (alternate && (k & 1)) { vd = -vd; vq = -vq; }
        if (vd > 32767) vd = 32767;
        if (vd < -32768) vd = -32768;
        if (vq > 32767) vq = 32767;
        if (vq < -32768) vq = -32768;
        o.ifd = (int16_t) vd; o.ifq = (int16_t) vq;
        o.vd = o.ifd; o.vq = o.ifq;     // output = the cell's mean: the limit test sees the mean alone
        if (full_at) {
            CHECK(foc_shadow_cell_add(&c, &o) == 1 && !memcmp(&c, &frozen, sizeof(c)), "%s: a cell at its end changed", name);
            if (k > full_at + 2000) break;
            continue;
        }
        if (foc_shadow_cell_add(&c, &o)) {
            full_at = n;
            frozen = c;
            continue;
        }
        if (n) {
            dev_d += fabs(vd - (double) sd / (double) n);
            dev_q += fabs(vq - (double) sq / (double) n);
        }
        sd += vd; sq += vq; n++;
        if ((n & 0xFFFFF) == 0 || k == total - 1) {
            CHECK(c.n == (uint32_t) n && cell_sum(c.ifd_lo, c.ifd_hi) == sd && cell_sum(c.ifq_lo, c.ifq_hi) == sq,
                  "%s: after %lld samples the cell has n %u, sums %lld %lld (wanted %lld %lld)", name, n, (unsigned) c.n,
                  cell_sum(c.ifd_lo, c.ifd_hi), cell_sum(c.ifq_lo, c.ifq_hi), sd, sq);
        }
    }
    // the cell as it stands (at its end or after the last sample): count and sums exact
    CHECK(c.n == (uint32_t) n && cell_sum(c.ifd_lo, c.ifd_hi) == sd && cell_sum(c.ifq_lo, c.ifq_hi) == sq, "%s: final sums", name);
    // deviation sums: units of 16 c16; against the exact mean within 1 % + half a unit per sample
    double got_d = (double) c.dev_d_sum * 16.0, got_q = (double) c.dev_q_sum * 16.0;
    CHECK(fabs(got_d - dev_d) <= 0.01 * dev_d + 8.0 * (double) n && fabs(got_q - dev_q) <= 0.01 * dev_q + 8.0 * (double) n,
          "%s: deviation sums %.0f %.0f c16, exact %.0f %.0f", name, got_d, got_q, dev_d, dev_q);
    printf("  %-34s %5.1f h asked: %lld samples taken (%.2f h)%s; mean I_f %.1f / %.1f c16 exact, mean deviation %.1f / %.1f (exact %.1f / %.1f)\n",
           name, hours, n, (double) n / 3.6e6, full_at ? ", then AT ITS END" : "", (double) sd / (double) n, (double) sq / (double) n,
           got_d / (double) n, got_q / (double) n, dev_d / (double) n, dev_q / (double) n);
    return full_at;
}

static void long_cells(void)
{
    printf("a cell over hours (format 1: 40-bit sums, deviation sums in units of 16 c16):\n");
    // what wrapped in format 0: 2000 c16 after 18 minutes, 537 c16 after 66 minutes
    CHECK(long_cell("cruise, mean 2000 / -537 c16", 8.0, 2000, -537, 600, 0) == 0, "an 8 h cruise reached the end of the cell");
    CHECK(long_cell("large I_f, mean 12000 / -9000 c16", 6.0, 12000, -9000, 3000, 0) == 0, "6 h at 12000 c16 reached the end");
    // full-scale I_f: several hours, and the end is announced, not wrapped
    long long at = long_cell("full scale +32767 / -32768", 6.0, 32767, -32768, 0, 0);
    CHECK(at >= 4LL * 3600000LL, "full scale: at its end after %.2f h, wanted 4 h at least", (double) at / 3.6e6);
    // the deviation sums' end: I_f alternating between the two full-scale values
    at = long_cell("alternating +-32767 (deviation)", 6.0, 32767, 32767, 0, 1);
    CHECK(at >= 15LL * 60000LL, "full-scale deviation: at its end after %.1f min", (double) at / 60000.0);
    at = long_cell("deviation 2000 c16 on a mean of 0", 8.0, 2000, 2000, 0, 1);
    CHECK(at == 0, "a mean deviation of 2000 c16 reached the end within 8 h");
}

static void statistics(void)
{
    foc_shadow_cell_t c;
    memset(&c, 0, sizeof(c));
    long long sd = 0, sq = 0, dd = 0, dq = 0;
    long hits = 0, n = 0;
    for (; n < 300000; n++) {
        foc_shadow_out_t o;
        memset(&o, 0, sizeof(o));
        o.ifd = (int16_t) (400 + (int) (rnd() % 601) - 300);
        o.ifq = (int16_t) (900 + (int) (rnd() % 1201) - 600);
        o.vd = (int16_t) ((int) (rnd() % 3000) - 1500);
        o.vq = (int16_t) ((n % 1000 == 0) ? 17000 : (int) (rnd() % 12000));
        long md = n ? sd / n : 0, mq = n ? sq / n : 0;
        if (n) {
            long x = o.vd - o.ifd + md, y = o.vq - o.ifq + mq;
            if ((double) x * x + (double) y * y > (double) FOC_SH_LIMIT_C16 * FOC_SH_LIMIT_C16) hits++;
            dd += (labs(o.ifd - md) + 8) >> 4; dq += (labs(o.ifq - mq) + 8) >> 4;     // units of 16 c16, rounded (format 1)
        }
        sd += o.ifd; sq += o.ifq;
        foc_shadow_cell_add(&c, &o);
    }
    CHECK(c.n == (uint32_t) n && cell_sum(c.ifd_lo, c.ifd_hi) == sd && cell_sum(c.ifq_lo, c.ifq_hi) == sq && c.dev_d_sum == (uint32_t) dd && c.dev_q_sum == (uint32_t) dq && c.limit_hits == hits,
          "cell: n %u sums %lld %lld dev %u %u hits %u (wanted %ld %lld %lld %lld %lld %ld)", (unsigned) c.n, cell_sum(c.ifd_lo, c.ifd_hi), cell_sum(c.ifq_lo, c.ifq_hi),
          (unsigned) c.dev_d_sum, (unsigned) c.dev_q_sum, c.limit_hits, n, sd, sq, dd, dq, hits);
    CHECK(hits >= 250 && hits <= 400, "limit hits %ld", hits);

    foc_shadow_t s;
    memset(&s, 0, sizeof(s));
    foc_shadow_in_t in = random_in(500);
    long long acc[8] = { 0 };
    int mn = 32767, mx = -32767;
    for (unsigned k = 0; k < 3 * FOC_SH_WINDOW + 17; k++) {
        foc_shadow_out_t o;
        int16_t *p = &o.id;
        for (int i = 0; i < 8; i++) p[i] = (int16_t) ((int) (rnd() % 20001) - 10000 + i * 100);
        if (k >= 2 * FOC_SH_WINDOW && k < 3 * FOC_SH_WINDOW) {
            for (int i = 0; i < 8; i++) acc[i] += p[i];
            if (o.ifd < mn) mn = o.ifd;
            if (o.ifd > mx) mx = o.ifd;
        }
        foc_shadow_window_add(&s, &in, &o);
        CHECK((s.seq & 1u) == 0, "sequence counter odd after a sample");
        if (k == 3 * FOC_SH_WINDOW + 16) CHECK(!memcmp(&s.last_out, &o, sizeof(o)) && !memcmp(&s.last_in, &in, sizeof(in)), "last sample not kept");
    }
    for (int i = 0; i < 8; i++) CHECK(s.mean[i] == (int16_t) (acc[i] / (long long) FOC_SH_WINDOW), "window mean %d", i);
    CHECK(s.windows == 3 && s.samples == 3 * FOC_SH_WINDOW + 17 && s.run_n == 17 && s.if_min[0] == mn && s.if_max[0] == mx, "window bookkeeping");
    printf("statistics: a cell's sums, deviations and limit count over 300000 samples, and the 1024-sample window: equal to the plain sums\n");
}

int main(int argc, char **argv)
{
    if (argc == 2) {
        foc_shadow_in_t in;
        if (strlen(argv[1]) != 2 * sizeof(in)) { printf("need %zu hex digits (foc_shadow.last_in)\n", 2 * sizeof(in)); return 2; }
        for (size_t i = 0; i < sizeof(in); i++) { unsigned b; sscanf(argv[1] + 2 * i, "%2x", &b); ((uint8_t *) &in)[i] = (uint8_t) b; }
        foc_shadow_out_t o;
        foc_shadow_sample(&in, i16_LUT_SINUS, &o);
        printf("in : raw %u %u %u  angle %u  lead %u  duty %u  offset %u  bias %u %u %u  pack %u mV  velocity %d (%.1f erps)  iq_mean %d\n",
               in.raw[0], in.raw[1], in.raw[2], in.angle, in.lead, in.duty, in.cordic_offset, in.bias[0], in.bias[1], in.bias[2], in.vbat_mv,
               (int) in.velocity, in.velocity / 67.0, in.iq_mean);
        printf("out: id %d iq %d  vd %d vq %d  ffd %d ffq %d  ifd %d ifq %d\n", o.id, o.iq, o.vd, o.vq, o.ffd, o.ffq, o.ifd, o.ifq);
        printf("hex: ");
        for (size_t i = 0; i < sizeof(o); i++) printf("%02x", ((uint8_t *) &o)[i]);
        printf("   (= the 16 bytes of foc_shadow.last_out if the controller computes the same)\n");
        double f = 1680.0 * 16 / (in.vbat_mv / 1000.0);
        printf("     I_f %.2f %.2f V   daily vector %.2f %.2f V   current %.1f %.1f counts\n", o.ifd / f, o.ifq / f, o.vd / f, o.vq / f, o.id / 8.0, o.iq / 8.0);
        return 0;
    }
    printf("FOC shadow host test - firmware files foc_shadow.h, foc_shadow.c (-DDIAG_HOST)\n");
    against_float();
    motor_model();
    rails();
    statistics();
    long_cells();
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
