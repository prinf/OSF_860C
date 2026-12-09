// SPDX-License-Identifier: GPL-3.0-only
// tqbench_cand.h - the pedal-torque CANDIDATES behind one interface (the replay bench; ebike-docs
// active/proposals/pedal-torque-ripple.md and research/pedal-torque-treatment-prior-art-2026-12-09.md section 3).
// Host functions for COMPARISON, not for flashing: doubles, no fixed point, no cost limit.
//
// THE INTERFACE: every ms  ms(norm, edge, reset, t)   norm = the firmware's norm (0-160) of the 1 ms-filtered torque
//                                                     ADC (systick.c's filter, the verbatim one, upstream of all);
//                                                     edge = a reference PAS edge (the firmware's ring sample, 20 a
//                                                     turn); reset = the firmware's 0x80 (the stop timeout, a back-pedal)
//                every get_pedal_torque call (26 ms)  out(t) -> a norm; the bench maps it to the assist delta through
//                                                     the firmware's own linearisation (tqb_delta), as get_pedal_torque
// So every candidate sees exactly what today's code sees, and its demand goes the same way to the motor.
//
// THE READINGS CHOSEN where the pages are not exact (each a constant below):
// - "fast" (the noise-filtered instantaneous torque, stage 1 of W / A / B): a first-order low-pass on the ms norm, time
//   constant 16 ms (a 10 Hz corner: the motor session's "8-10 Hz"; the researcher's 15-20 Hz would be 8-10 ms).
// - the cadence: 3000 / the ms between two reference edges (20 a turn), smoothed 1/4 a sample; unknown (0 = the slow,
//   follow end) after a reset until the second sample.
// - the blend 35 -> 65 rpm (both pages), linear.
// - T  today's full-turn mean, its smallest form: the mean of the last 20 samples (fewer: of those so far), no >= 100
//   branch; before the first sample the live value (as today's "no samples yet" path).
// - W  the cadence-length window: target length 2 samples at <= 35 rpm, WIN at >= 65 rpm (WIN 10: the half turn;
//   the proposal's road end), linear and fractional between (the oldest sample weighted by the fraction). Grow only
//   forward: a new sample lengthens the window by at most 1 (drops none); a shorter target shortens it by 1 a sample
//   (adds 1, drops 2). The 90-degree release: more than 5 samples in a row under 25 % of the window's mean when the run
//   began -> the window collapses to the newest sample (then grows forward again). The samples are "fast" at the edge.
//   Before the first sample: fast. A reset empties it.
// - A  the researcher's crossfade: smooth = the mean of the last WIN samples of fast (fewer: so far); w = 0 until WIN
//   samples since the reset and the cadence is known, then the blend; base = fast + w (smooth - fast); out = max(base,
//   fast) ("a rise always wins", no margin: the literal pseudo-code); the release: the part above fast may last one
//   half-turn time (10 edge periods) in a row, then halves every 25 ms; a reset drops it at once (smooth empty, w 0).
// - B  the envelope: out = max(fast, out x exp(-1 ms / tau)), tau 60 ms at <= 35 rpm to 500 ms at >= 65 (linear), no
//   gain correction (the researcher: "unless corrected" - the bench shows how far it rides the peaks); no reset (its
//   decay bounds it); the cadence's last value while the cranks stand.
#ifndef TQBENCH_CAND_H_
#define TQBENCH_CAND_H_
#include <math.h>
#include <string.h>

#define TQC_FAST_TAU    16.0
#define TQC_LO          35.0
#define TQC_HI          65.0
#define TQC_WIN         10
#define TQC_W_LO        2.0
#define TQC_REL_FRAC    0.25
#define TQC_REL_N       5
#define TQC_B_TAU_LO    60.0
#define TQC_B_TAU_HI    500.0

typedef struct {
    const char *name;
    void (*reset)(void);                                    // the bench's start
    void (*ms)(double norm, int edge, int reset, uint32_t t);
    double (*out)(uint32_t t);
} tqb_cand_t;

static double tqc_clamp01(double x) { return x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x); }

// the cadence and fast, shared state each candidate keeps its own copy of
typedef struct { double fast, rpm; uint32_t last_edge; int n_since; } tqc_common_t;
static void tqc_common_ms(tqc_common_t *c, double norm, int edge, int reset, uint32_t t)
{
    c->fast += (norm - c->fast) / TQC_FAST_TAU;
    if (reset) { c->rpm = 0.0; c->last_edge = 0; c->n_since = 0; }
    if (edge) {
        if (c->n_since > 0 && t > c->last_edge) {
            double r = 3000.0 / (double) (t - c->last_edge);
            c->rpm = (c->n_since == 1) ? r : c->rpm + (r - c->rpm) / 4.0;
        }
        c->last_edge = t; c->n_since++;
    }
}
static double tqc_blend(const tqc_common_t *c) { return (c->n_since < 2) ? 0.0 : tqc_clamp01((c->rpm - TQC_LO) / (TQC_HI - TQC_LO)); }

// ---- T: today's full-turn mean
static struct { double s[20]; int n, pos; double live; } tc_t;
static void t_reset(void) { memset(&tc_t, 0, sizeof tc_t); }
static void t_ms(double norm, int edge, int reset, uint32_t t)
{
    (void) t;
    tc_t.live = norm;
    if (reset) { tc_t.n = 0; tc_t.pos = 0; }
    if (edge) { tc_t.s[tc_t.pos] = norm; tc_t.pos = (tc_t.pos + 1) % 20; if (tc_t.n < 20) tc_t.n++; }
}
static double t_out(uint32_t t)
{
    (void) t;
    if (!tc_t.n) return tc_t.live;
    double s = 0.0; for (int i = 0; i < tc_t.n; i++) s += tc_t.s[i];
    return s / tc_t.n;
}

// ---- W: the cadence-length window, grow forward, the 90-degree release
static struct { tqc_common_t c; double s[64]; int n; double len, out, run_ref; int low; } tc_w;
static void w_reset(void) { memset(&tc_w, 0, sizeof tc_w); }
static double w_mean(void)
{
    double L = tc_w.len, s = 0.0;
    int full = (int) floor(L);
    if (full > tc_w.n) full = tc_w.n;
    for (int i = 0; i < full; i++) s += tc_w.s[(tc_w.n - 1 - i) & 63];
    double fr = L - full;
    if (fr > 1e-9 && full < tc_w.n) s += fr * tc_w.s[(tc_w.n - 1 - full) & 63]; else fr = 0.0;
    return s / (full + fr);
}
static void w_ms(double norm, int edge, int reset, uint32_t t)
{
    tqc_common_ms(&tc_w.c, norm, edge, reset, t);
    if (reset) { tc_w.n = 0; tc_w.len = 0.0; tc_w.low = 0; }
    if (!edge) return;
    double x = tc_w.c.fast;
    double tgt = TQC_W_LO + (TQC_WIN - TQC_W_LO) * tqc_blend(&tc_w.c);
    double prev = tc_w.n ? w_mean() : 0.0;
    tc_w.s[tc_w.n & 63] = x; tc_w.n++;
    if (tc_w.len < tgt) tc_w.len = fmin(tgt, tc_w.len + 1.0);
    else if (tc_w.len > tgt) tc_w.len = fmax(tgt, tc_w.len - 1.0);
    if (tc_w.len > tc_w.n) tc_w.len = tc_w.n;
    if (tc_w.len < 1.0) tc_w.len = 1.0;
    if (x < TQC_REL_FRAC * (tc_w.low ? tc_w.run_ref : prev)) {
        if (!tc_w.low) tc_w.run_ref = prev;
        if (++tc_w.low > TQC_REL_N) tc_w.len = 1.0;         // the release: the window collapses to the newest sample
    } else tc_w.low = 0;
}
static double w_out(uint32_t t) { (void) t; return tc_w.n ? w_mean() : tc_w.c.fast; }

// ---- A: the crossfade, a rise wins, a time-bounded release
static struct { tqc_common_t c; double s[TQC_WIN]; int n, pos; uint32_t above_ms; double out; } tc_a;
static void a_reset(void) { memset(&tc_a, 0, sizeof tc_a); }
static void a_ms(double norm, int edge, int reset, uint32_t t)
{
    tqc_common_ms(&tc_a.c, norm, edge, reset, t);
    if (reset) { tc_a.n = 0; tc_a.pos = 0; tc_a.above_ms = 0; }
    if (edge) { tc_a.s[tc_a.pos] = tc_a.c.fast; tc_a.pos = (tc_a.pos + 1) % TQC_WIN; if (tc_a.n < TQC_WIN) tc_a.n++; }
    double fast = tc_a.c.fast, out = fast;
    if (tc_a.n) {
        double sm = 0.0; for (int i = 0; i < tc_a.n; i++) sm += tc_a.s[i];
        sm /= tc_a.n;
        double w = (tc_a.n >= TQC_WIN) ? tqc_blend(&tc_a.c) : 0.0;
        double base = fast + w * (sm - fast);
        if (base > fast) {
            tc_a.above_ms++;
            double half = (tc_a.c.rpm > 0.0) ? 10.0 * 3000.0 / tc_a.c.rpm : 1000.0;    // half a turn, ms
            double ex = base - fast;
            if (tc_a.above_ms > half) ex *= pow(0.5, (tc_a.above_ms - half) / 25.0);
            out = fast + ex;
        } else tc_a.above_ms = 0;
    }
    tc_a.out = out;
}
static double a_out(uint32_t t) { (void) t; return tc_a.out; }

// ---- B: the envelope, a cadence-scheduled release
static struct { tqc_common_t c; double out; } tc_b;
static void b_reset(void) { memset(&tc_b, 0, sizeof tc_b); }
static void b_ms(double norm, int edge, int reset, uint32_t t)
{
    (void) reset;                                           // no reset: the cadence keeps its last value
    tqc_common_ms(&tc_b.c, norm, edge, 0, t);
    double k = tqc_blend(&tc_b.c), tau = TQC_B_TAU_LO + (TQC_B_TAU_HI - TQC_B_TAU_LO) * k;
    double d = tc_b.out * exp(-1.0 / tau);
    tc_b.out = (tc_b.c.fast > d) ? tc_b.c.fast : d;
}
static double b_out(uint32_t t) { (void) t; return tc_b.out; }

static const tqb_cand_t tqb_cands[] = {
    { "T full-turn mean", t_reset, t_ms, t_out },
    { "W cadence window", w_reset, w_ms, w_out },
    { "A crossfade", a_reset, a_ms, a_out },
    { "B envelope", b_reset, b_ms, b_out },
};
#define TQB_NCAND ((int) (sizeof tqb_cands / sizeof tqb_cands[0]))
#endif
