// SPDX-License-Identifier: GPL-3.0-only
// tq_test (M26, step (a); M27: the acting mode, the agreed hook's down-step, the speed feed-forward; M28: mode 3, the
// torque throttle - the lever's position, the curve, the rise limit, the scaled level, the start value): the torque law's rule (tq_lim.h) on the host - every gate row, the settings poked out of
// range, the 220 / 230 erps edge with min(hall, filtered), the release regime's flags, not-fresh passes, the step against
// a reference, the amplitude against an exact root, the record (three levels at once, q_max and where, the trip window,
// the edge count, saturation), mode 0 leaving the record at 0, and random invariants over 2 000 000 passes.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>

static uint32_t isqrt_ref(uint32_t v)          // floor(sqrt(v)), exact
{
    uint32_t r = (uint32_t) sqrt((double) v);
    while ((uint64_t) r * r > v) r--;
    while ((uint64_t) (r + 1u) * (r + 1u) <= v) r++;
    return r;
}
static long root_calls = 0;
static uint32_t host_isqrt(uint32_t v) { root_calls++; return isqrt_ref(v); }
#define TQ_LIM_ISQRT(v) host_isqrt(v)
#include "tq_lim.h"

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { if (failures++ < 30) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t rs = 12345u;
static uint32_t rnd(void) { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

static void fresh_law(tq_lim_t *s, uint8_t mode)
{
    memset(s, 0, sizeof(*s));
    s->mode = mode; s->gain = TQ_LIM_GAIN_DEFAULT; s->level = TQ_LIM_LEVEL_MAX; s->step = TQ_LIM_NO_LIMIT; s->since_bind = 255u;
    s->path = TQ_LIM_PATH_RAMP; s->ff_k = TQ_LIM_FF_K_DEFAULT; s->ff_max = TQ_LIM_FF_MAX_DEFAULT;
    s->thr_half = TQ_LIM_THR_HALF_DEFAULT; s->thr_rise = TQ_LIM_THR_RISE_DEFAULT; s->start2 = TQ_LIM_START_TODAY;
}
// in force: 100 erps, everything on, Iq 1000 counts (8000 raw)
static tq_lim_in_t base_in(void)
{
    tq_lim_in_t in;
    memset(&in, 0, sizeof(in));
    in.id = -800; in.iq = 8000; in.erps = 100; in.erps_f = 100; in.up_step = 486; in.fresh = 1; in.enabled = 1; in.brake = 0;
    in.duty_top = 1; in.mode_ok = 1; in.rel_flags = 0; in.trips = 0;
    in.thr_cmd = 0; in.thr_raw = 168; in.thr_lo = 46; in.thr_hi = 184;     // M28: the stand's lever at rest, its settings
    in.ped_dem = 900;       // M34: the pedals command at full, so modes 1 / 3 work at the level setting as mode 1 did before
    return in;
}
static int32_t step_ref(int32_t level, int32_t q, int32_t gain)
{
    int64_t st = ((int64_t) level * 8 - q) * gain;
    st /= 512;                                   // truncation toward 0, as C's /
    if (st > 32767) st = 32767;
    if (st < -32767) st = -32767;
    return (int32_t) st;
}
// the record's counters (the saved block without the M27 settings at its end and the M28 settings inside it) all 0
#define TQ_COUNTER_BYTES (offsetof(tq_lim_t, path) - TQ_LIM_RECORD_OFFSET)
static int record_zero(const tq_lim_t *s)
{
    static const uint8_t z[TQ_LIM_RECORD_BYTES];
    tq_lim_t c = *s;
    c.thr_rise = 0; c.thr_half = 0; c.start2 = 0;
    return !memcmp((const uint8_t *) &c + TQ_LIM_RECORD_OFFSET, z, TQ_COUNTER_BYTES);
}
// M28 references: the lever's position (in double, then the firmware's floor), the curve (double), the demand
static uint32_t pos_ref(uint32_t raw, uint32_t lo8, uint32_t hi8)
{
    int32_t lo = (int32_t) lo8 * 4, hi = (int32_t) hi8 * 4;
    if (hi - lo < 64) return 0u;
    int32_t top = (hi - lo) - (hi - lo) / 64;
    if ((int32_t) raw <= lo) return 0u;
    if ((int32_t) raw - lo >= top) return 256u;
    return (uint32_t) floor(((double) raw - lo) * 256.0 / top);
}
static double curve_d(double x, double h) { return x * x + (4.0 * h - 1.0) * x * (1.0 - x); }   // x, h, y in 0 ... 1
// force: the pass was in force by its other gates (with the lever commanding, the flag after the step says so)
// M31 item 3 (M4): out of command the demand is the present q's share of the level, x 256, at most 256 (q raw = counts
// x 8; the level in counts, bounded 300 ... 900 at the read) - in double, then the firmware's floor
static uint32_t share_ref(int32_t q, const tq_lim_t *settings)
{
    double l = settings->level < 300u ? 300.0 : (settings->level > 900u ? 900.0 : (double) settings->level);
    if (q <= 0) return 0u;
    double v = floor((double) q * 256.0 / (l * 8.0));
    return (v > 256.0) ? 256u : (uint32_t) v;
}
static uint32_t dem_ref(const tq_lim_t *before, const tq_lim_in_t *in, uint32_t force, int32_t q_after)
{
    uint32_t h = before->thr_half < 64u ? 64u : (before->thr_half > 128u ? 128u : before->thr_half);
    uint32_t r = before->thr_rise < 1u ? 1u : (before->thr_rise > 64u ? 64u : before->thr_rise);
    if (!in->thr_cmd) return share_ref(q_after, before);
    uint32_t x = pos_ref(in->thr_raw, in->thr_lo, in->thr_hi);
    uint32_t y = tq_lim_thr_curve(x, h);
    uint32_t d = before->thr_dem > 256u ? 256u : before->thr_dem;
    if (y <= d) return y;
    if (!force) return d;                   // M29 (review m3): out of force the demand is held, it does not rise
    return (y - d > r) ? d + r : y;
}
// M34: the level in modes 1 / 3 - the pedals (bounded by the level setting) or the lever's scaled level (in command),
// the larger, at most 500 + 7 x the smaller of the two speeds; written out with its own arithmetic
static uint32_t lvl_ref(const tq_lim_t *before, const tq_lim_in_t *in, uint32_t dem)
{
    uint32_t L = tq_lim_level(before);
    uint32_t ped = in->ped_dem < L ? in->ped_dem : L;
    uint32_t lever = in->thr_cmd ? (uint32_t) ((uint64_t) L * dem / 256u) : 0u;
    uint32_t v = ped > lever ? ped : lever;
    uint64_t e = in->erps < in->erps_f ? in->erps : in->erps_f;
    uint64_t cap = 500u + 7u * e;
    return (v > cap) ? (uint32_t) cap : v;
}
typedef char tq_layout_check[((offsetof(tq_lim_t, acted) == 48u) && (offsetof(tq_lim_t, ff_taken) == 52u)
    && (offsetof(tq_lim_t, ff_passes) == 56u) && (offsetof(tq_lim_t, fall_max) == 58u) && (offsetof(tq_lim_t, path) == 59u)
    && (offsetof(tq_lim_t, ff_k) == 60u) && (offsetof(tq_lim_t, ff_max) == 61u) && (offsetof(tq_lim_t, ff_due) == 62u)
    && (TQ_LIM_RECORD_OFFSET + TQ_LIM_RECORD_BYTES == 62u)
    && (offsetof(tq_lim_t, over_0) == 24u) && (offsetof(tq_lim_t, thr_on) == 28u) && (offsetof(tq_lim_t, thr_dem) == 30u)
    && (offsetof(tq_lim_t, over_2) == 32u) && (offsetof(tq_lim_t, q_max) == 36u) && (offsetof(tq_lim_t, thr_rise) == 39u)
    && (offsetof(tq_lim_t, stale) == 40u) && (offsetof(tq_lim_t, thr_half) == 42u) && (offsetof(tq_lim_t, start2) == 43u)
    && (offsetof(tq_lim_t, trips_bind) == 44u) && (offsetof(tq_lim_t, level_used) == 46u)) ? 1 : -1];
// the feed-forward's duty for one pass, by the rule (tq_lim.h): path 2, acting, a fall, q >= level - 100 counts, bounded
static uint32_t ff_ref(const tq_lim_t *before, uint32_t act, int32_t q, uint32_t level, uint32_t prev, uint32_t erps_f)
{
    uint32_t now = (erps_f > 255u) ? 255u : erps_f;
    uint32_t path = (before->path == 2u) ? 2u : 1u;
    uint32_t k = (before->ff_k > 240u) ? 240u : before->ff_k;
    uint32_t lim = ((before->ff_max > 32u) ? 32u : before->ff_max) * 32u;
    uint32_t band = (level / 2u < 100u) ? level / 2u : 100u;       // M29 (review m1): min(100, level / 2)
    if (!act || path != 2u || prev <= now || q < ((int32_t) level - (int32_t) band) * 8) return 0;
    uint32_t ff = (prev - now) * k;
    return (ff > lim) ? lim : ff;
}

int main(void)
{
    tq_lim_t s;
    tq_lim_in_t in;

    // ---- 1. the settings, poked: every mode byte; level and gain over their whole range, applied at the read
    for (uint32_t m = 0; m < 256u; m++) {
        fresh_law(&s, (uint8_t) m);
        in = base_in(); in.ped_dem = 0;                             // M34: neither the lever nor the pedals
        int32_t st = tq_lim_step(&s, &in);
        int on = (m == TQ_LIM_MODE_ACT);    // (M34: modes 1 and 3 with neither the lever nor the pedals commanding: not in force)
        CHECK(on == !!(s.flags & TQ_LIM_F_IN_FORCE), "mode byte %u: in force %d", m, !!(s.flags & TQ_LIM_F_IN_FORCE));
        CHECK((m == TQ_LIM_MODE_ACT) == !!(s.flags & TQ_LIM_F_ACT), "mode byte %u: ACT flag %d", m, !!(s.flags & TQ_LIM_F_ACT));
        CHECK(tq_lim_act_step(&s) == ((m == TQ_LIM_MODE_ACT) ? st : TQ_LIM_NO_LIMIT), "mode byte %u: the duty controller's step", m);
        {   // M31 item 3 (M4): mode 3 out of command writes the demand (q's share), nothing else of the record
            tq_lim_t c = s;
            if (m == TQ_LIM_MODE_ACT_SCALED || m == TQ_LIM_MODE_DRY) {    // M34: mode 1 as mode 3
                CHECK(c.thr_dem == share_ref(c.q, &c) && c.thr_dem > 0u, "mode byte %u, lever out of command: demand %u (want %u)", m, c.thr_dem, share_ref(c.q, &c));
                c.thr_dem = 0;
            }
            // (modes 1 / 3 out of command compute q and count the pass's sequence; nothing else of the record)
            if (m == TQ_LIM_MODE_ACT_SCALED || m == TQ_LIM_MODE_DRY) CHECK(st == TQ_LIM_NO_LIMIT && record_zero(&c), "mode byte %u, no command: step %d, record not 0", m, st);
            else CHECK(on || (st == TQ_LIM_NO_LIMIT && record_zero(&c)), "mode byte %u read as off: step %d, record not 0", m, st);
        }
        CHECK(!!(s.flags & TQ_LIM_F_IGNORED) == (m > TQ_LIM_MODE_TOP), "mode byte %u: IGNORED flag", m);
        CHECK(s.mode == m, "mode byte %u written back as %u", m, s.mode);
        fresh_law(&s, (uint8_t) m);                                 // M28: the lever in command, at full
        in = base_in(); in.thr_cmd = 1; in.thr_raw = 736; in.ped_dem = 0;
        st = tq_lim_step(&s, &in);
        on = (m >= TQ_LIM_MODE_DRY) && (m <= TQ_LIM_MODE_ACT_SCALED);
        CHECK(on == !!(s.flags & TQ_LIM_F_IN_FORCE), "mode byte %u, lever in command: in force %d", m, !!(s.flags & TQ_LIM_F_IN_FORCE));
        CHECK(((m == TQ_LIM_MODE_ACT) || (m == TQ_LIM_MODE_ACT_SCALED)) == !!(s.flags & TQ_LIM_F_ACT), "mode byte %u, lever: ACT", m);
        CHECK((m == TQ_LIM_MODE_ACT_SCALED || m == TQ_LIM_MODE_DRY) == (s.thr_on == 1u && s.thr_dem == TQ_LIM_THR_RISE_DEFAULT),
              "mode byte %u, lever: thr_on %u, thr_dem %u", m, s.thr_on, s.thr_dem);
        CHECK(on || (st == TQ_LIM_NO_LIMIT && record_zero(&s)), "mode byte %u read as off, lever: record not 0", m);
    }
    printf("  settings: mode bytes 0 ... 255 - 1 (dry) and 3 (acts) on the lever's and the pedals' level, only while one of\n"
           "  them commands (M34); 2 (acts at the level) always; every other byte reads as off (flag IGNORED above 3);\n"
           "  nothing written back\n");
    for (uint32_t v = 0; v < 256u; v++) {                           // M28: thr_half, thr_rise applied at the read
        fresh_law(&s, TQ_LIM_MODE_ACT_SCALED);
        s.thr_half = (uint8_t) v; s.thr_rise = (uint8_t) v;
        CHECK(tq_lim_thr_half(&s) == ((v < 64u) ? 64u : ((v > 128u) ? 128u : v)), "thr_half byte %u read as %u", v, tq_lim_thr_half(&s));
        CHECK(tq_lim_thr_rise(&s) == ((v < 1u) ? 1u : ((v > 64u) ? 64u : v)), "thr_rise byte %u read as %u", v, tq_lim_thr_rise(&s));
        in = base_in(); in.thr_cmd = 1; in.thr_raw = 736; in.iq = 30000;     // binds
        tq_lim_t before = s;
        tq_lim_step(&s, &in);
        CHECK(s.thr_dem == dem_ref(&before, &in, 1u, s.q), "thr byte %u: thr_dem %u (want %u)", v, s.thr_dem, dem_ref(&before, &in, 1u, s.q));
        CHECK(s.thr_half == v && s.thr_rise == v, "thr byte %u written back", v);
    }
    printf("  settings (M28): thr_half 0 ... 255 as 64 ... 128 (25 ... 50 %% at half lever), thr_rise as 1 ... 64; at the read,\n"
           "  nothing written back\n");
    for (uint32_t v = 0; v < 256u; v++) {                           // M27: path, ff_k, ff_max applied at the read
        fresh_law(&s, TQ_LIM_MODE_ACT);
        s.path = (uint8_t) v; s.ff_k = (uint8_t) v; s.ff_max = (uint8_t) v;
        CHECK(tq_lim_path(&s) == ((v == 2u) ? 2u : 1u), "path byte %u read as %u", v, tq_lim_path(&s));
        CHECK(tq_lim_ff_k(&s) == ((v > 240u) ? 240u : v), "ff_k byte %u read as %u", v, tq_lim_ff_k(&s));
        CHECK(tq_lim_ff_max(&s) == ((v > 32u) ? 32u : v) * 32u, "ff_max byte %u read as %u", v, tq_lim_ff_max(&s));
        in = base_in(); in.spd_prev = 200; in.erps_f = 100; in.erps = 100;     // a fall of 100 erps in force at q 1000
        tq_lim_step(&s, &in);
        CHECK(s.ff_due == ff_ref(&s, 1u, 8000, 900u, 200u, 100u), "settings byte %u: ff_due %u", v, s.ff_due);
        CHECK(s.path == v && s.ff_k == v && s.ff_max == v, "settings byte %u written back", v);
    }
    printf("  settings (M27): path 2 = the feed-forward, any other byte the agreed hook; ff_k 0 ... 255 as 0 ... 240; ff_max\n"
           "  0 ... 255 as 0 ... 32 (x 1/8 duty step); at the read, nothing written back\n");
    for (uint32_t l = 0; l < 65536u; l += 1u) {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        s.level = (uint16_t) l;
        in = base_in();
        in.iq = (int16_t) ((int32_t) (rnd() % 20000u) - 2000);
        int32_t st = tq_lim_step(&s, &in);
        uint32_t lu = (l < 300u) ? 300u : ((l > 900u) ? 900u : l);
        CHECK(TQ_LIM_LEVEL_MAX == 900u, "the compiled level");
        CHECK(st == step_ref((int32_t) lu, in.iq, 21) && s.level_used == lu && s.level == l,
              "level %u: step %d (want %d), level used %u", l, st, step_ref((int32_t) lu, in.iq, 21), s.level_used);
    }
    for (uint32_t g = 0; g < 256u; g++) {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        s.gain = (uint8_t) g;
        in = base_in();
        int32_t st = tq_lim_step(&s, &in);
        uint32_t gu = (g < 5u) ? 5u : ((g > 21u) ? 21u : g);
        CHECK(st == step_ref(900, in.iq, (int32_t) gu) && s.gain == g, "gain %u: step %d", g, st);
    }
    printf("  settings: level 0 ... 65535 taken as 300 ... 900 (settable downward only), gain 0 ... 255 as 5 ... 21; at the read,\n"
           "  every pass\n");

    // ---- 2. every gate row: each input alone takes the law out (the step "no limit", nothing counted but the pass)
    {
        static const char *row[] = { "drive disabled", "brake", "duty target not at its top", "riding / testing mode",
                                     "R's ZONE", "R's ACTIVE", "above the edge (hall and filtered)" };
        for (unsigned r = 0; r < 7u; r++) {
            fresh_law(&s, TQ_LIM_MODE_DRY);
            in = base_in();
            switch (r) {
            case 0: in.enabled = 0; break;
            case 1: in.brake = 1; break;
            case 2: in.duty_top = 0; break;
            case 3: in.mode_ok = 0; break;
            case 4: in.rel_flags = 0x01; break;
            case 5: in.rel_flags = 0x02; break;
            case 6: in.erps = 300; in.erps_f = 300; break;
            }
            int32_t st = tq_lim_step(&s, &in);
            CHECK(st == TQ_LIM_NO_LIMIT && !(s.flags & (TQ_LIM_F_IN_FORCE | TQ_LIM_F_BIND | TQ_LIM_F_DOWN)) && s.in_force == 0u
                  && s.bind == 0u && s.over_0 == 0u && s.q_max == 0u, "gate row '%s': in force", row[r]);
            CHECK(s.q == in.iq || r == 6u, "gate row '%s': q not taken for the poll", row[r]);
        }
        for (uint32_t b = 0x04u; b < 0x100u; b <<= 1) {            // R's other flags do not take it out
            fresh_law(&s, TQ_LIM_MODE_DRY);
            in = base_in(); in.rel_flags = (uint8_t) b;
            tq_lim_step(&s, &in);
            CHECK(s.flags & TQ_LIM_F_IN_FORCE, "R's flag %02X takes the law out", b);
        }
        fresh_law(&s, TQ_LIM_MODE_DRY);
        in = base_in();
        int32_t st = tq_lim_step(&s, &in);
        CHECK((s.flags & TQ_LIM_F_IN_FORCE) && st == step_ref(900, 8000, 21) && s.in_force == 1u, "all rows on: not in force");
    }
    printf("  gate: drive off, brake, duty target below its top, riding / testing mode, R's ZONE, R's ACTIVE, above the edge -\n"
           "  each alone takes the law out; R's other flags do not\n");

    // ---- 3. the edge: in force below 220, out at 230 and above, the band between keeps the state; min(hall, filtered)
    {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        static const uint16_t up[] = { 0, 100, 219, 220, 225, 229, 230, 231, 400, 229, 225, 220, 219, 100 };
        static const uint8_t want[] = { 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1 };
        for (unsigned i = 0; i < sizeof(up) / sizeof(up[0]); i++) {
            in = base_in(); in.erps = up[i]; in.erps_f = up[i];
            tq_lim_step(&s, &in);
            CHECK(!!(s.flags & TQ_LIM_F_IN_FORCE) == want[i], "edge: %u erps, in force %d (want %d)", up[i], !!(s.flags & TQ_LIM_F_IN_FORCE), want[i]);
        }
        fresh_law(&s, TQ_LIM_MODE_DRY);                             // the smaller of the two counts
        in = base_in(); in.erps = 400; in.erps_f = 150; tq_lim_step(&s, &in);
        CHECK(s.flags & TQ_LIM_F_IN_FORCE, "edge: hall 400, filtered 150: out");
        fresh_law(&s, TQ_LIM_MODE_DRY);
        in = base_in(); in.erps = 150; in.erps_f = 400; tq_lim_step(&s, &in);
        CHECK(s.flags & TQ_LIM_F_IN_FORCE, "edge: hall 150, filtered 400: out");
        fresh_law(&s, TQ_LIM_MODE_DRY);                             // the edge's state is followed in mode 0 too
        s.mode = 0;
        in = base_in(); in.erps = 300; in.erps_f = 300; tq_lim_step(&s, &in);
        in.erps = 225; in.erps_f = 225; tq_lim_step(&s, &in);
        s.mode = 1; tq_lim_step(&s, &in);
        CHECK(!(s.flags & TQ_LIM_F_IN_FORCE), "edge: switched on at 225 erps after 300 in mode 0: in force");
    }
    printf("  edge: in force under 220 erps, out at 230, the band keeps the state (followed in mode 0 too); the smaller of hall\n"
           "  and filtered speed (M28: the edge_out count is gone, its bytes are the lever's)\n");

    // ---- 4. the quantity: Iq at 50 erps and above, the amplitude below (exact root, clamped); the step against the reference
    {
        long bad = 0, n = 0;
        for (int32_t e = 0; e < 120; e += 1) {
            for (int k = 0; k < 2000; k++) {
                fresh_law(&s, TQ_LIM_MODE_DRY);
                s.level = (uint16_t) (300u + rnd() % 601u); s.gain = (uint8_t) (5u + rnd() % 17u);
                in = base_in(); in.erps = (uint16_t) e; in.erps_f = (uint16_t) (e + (int32_t) (rnd() % 5u));
                in.id = (int16_t) ((int32_t) (rnd() % 65535u) - 32767); in.iq = (int16_t) ((int32_t) (rnd() % 65535u) - 32767);
                long calls = root_calls;
                int32_t st = tq_lim_step(&s, &in);
                int32_t q = in.iq;
                if (e < 50) { uint32_t a = isqrt_ref((uint32_t) (in.id * in.id) + (uint32_t) (in.iq * in.iq)); q = (a > 32767u) ? 32767 : (int32_t) a; }
                n++;
                int32_t lv = ((int32_t) s.level < 500 + 7 * e) ? (int32_t) s.level : 500 + 7 * e;     // M34: the cap
                if (s.q != q || st != step_ref(lv, q, s.gain) || ((e < 50) != (root_calls == calls + 1))
                        || (!!(s.flags & TQ_LIM_F_AMP) != (e < 50))) bad++;
            }
        }
        CHECK(bad == 0, "quantity / step: %ld of %ld wrong", bad, n);
        printf("  quantity and step: %ld passes over 0 ... 119 erps, any Id / Iq, level, gain: q = Iq from 50 erps, the exact root\n"
               "  of Id^2 + Iq^2 below (clamped to 32767, the root called only there); step = (level x 8 - q) x gain / 512 exactly,\n"
               "  the level (M34: the pedals at full in mode 1) at most 500 + 7 x erps\n", n);
    }

    // ---- 5. not fresh: the last step kept, counted; q not changed; the first pass in force without a mean: no limit
    {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        in = base_in(); in.iq = 9000;
        int32_t st1 = tq_lim_step(&s, &in);
        in.fresh = 0; in.iq = 100; in.id = 100;
        int32_t st2 = tq_lim_step(&s, &in);
        CHECK(st2 == st1 && s.q == 9000 && s.stale == 1u && (s.flags & TQ_LIM_F_STALE) && s.in_force == 2u && s.bind == 2u,
              "not fresh: step %d (want %d), q %d, stale %u", st2, st1, s.q, s.stale);
        fresh_law(&s, TQ_LIM_MODE_DRY);
        in = base_in(); in.fresh = 0;
        int32_t st3 = tq_lim_step(&s, &in);
        CHECK(st3 == TQ_LIM_NO_LIMIT && !(s.flags & TQ_LIM_F_BIND) && s.stale == 1u, "first pass not fresh: step %d", st3);
        fresh_law(&s, TQ_LIM_MODE_DRY);                             // a kept step from before the law went out is not used
        in = base_in(); in.iq = 9000; tq_lim_step(&s, &in);
        in.brake = 1; tq_lim_step(&s, &in);
        in.brake = 0; in.fresh = 0; int32_t st4 = tq_lim_step(&s, &in);
        CHECK(st4 == TQ_LIM_NO_LIMIT, "not fresh after an exit: the step from before kept (%d)", st4);
    }
    printf("  not fresh: the last step kept and counted (stale), q unchanged; none kept across an exit\n");

    // ---- 6. the record: three levels at once, would-bind against the ramp-up step, down, q_max and where, trips
    {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        s.level = 700;
        static const int16_t qs[] = { 3000, 3999, 4000, 5599, 5600, 7199, 7200, 9000, -500 };
        for (unsigned i = 0; i < sizeof(qs) / sizeof(qs[0]); i++) {
            in = base_in(); in.iq = qs[i]; in.erps = (uint16_t) (60u + i); in.erps_f = 200;
            tq_lim_step(&s, &in);
        }
        CHECK(s.over_0 == 6u && s.over_2 == 2u, "over: %u %u (want 6 2)", s.over_0, s.over_2);
        CHECK(s.q_max == 9000u && s.q_max_erps == 67u, "q_max %u at %u erps", s.q_max, s.q_max_erps);
        CHECK(s.level_used == 700u && s.in_force == 9u, "level_used %u, in_force %u", s.level_used, s.in_force);
        // would bind: step < up_step; down: step < 0 (level 700 = 5600 raw, gain 21)
        uint32_t bind = 0, down = 0;
        for (unsigned i = 0; i < sizeof(qs) / sizeof(qs[0]); i++) {
            int32_t st = step_ref(700, qs[i], 21);
            bind += (st < 486); down += (st < 0);
        }
        CHECK(s.bind == bind && s.down == down, "bind %u (want %u), down %u (want %u)", s.bind, bind, s.down, down);
        // the trip window: a trip 50 passes after the last binding pass counts, 51 does not; a trip in force counts in trips_in
        for (unsigned gap = 49; gap <= 52; gap++) {
            fresh_law(&s, TQ_LIM_MODE_DRY);
            in = base_in(); in.iq = 9000; tq_lim_step(&s, &in);     // binding
            in.iq = 0; in.up_step = 100;                            // step 295: not binding
            for (unsigned k = 1; k < gap; k++) tq_lim_step(&s, &in);   // in force, not binding
            in.trips = 1; tq_lim_step(&s, &in);                     // the trip, `gap` passes after
            CHECK(s.trips_bind == ((gap <= 50u) ? 1u : 0u) && s.trips_in == 1u, "trip %u passes after binding: trips_bind %u", gap, s.trips_bind);
        }
        fresh_law(&s, TQ_LIM_MODE_DRY);                             // a trip out of force: not in trips_in; counts once
        in = base_in(); in.brake = 1; in.trips = 3; tq_lim_step(&s, &in); tq_lim_step(&s, &in);
        CHECK(s.trips_in == 0u && s.trips_bind == 0u, "trip with the brake: trips_in %u, trips_bind %u", s.trips_in, s.trips_bind);
        fresh_law(&s, TQ_LIM_MODE_DRY);                             // a trip in the first pass after power-on: no binding before
        in = base_in(); in.iq = 0; in.up_step = 100; in.trips = 1; tq_lim_step(&s, &in);
        CHECK(s.trips_bind == 0u, "a trip at the first pass counted as after binding");
        // saturation
        fresh_law(&s, TQ_LIM_MODE_DRY);
        s.stale = 65534; s.trips_bind = 254; s.trips_in = 255;
        in = base_in(); in.iq = 9000; in.trips = 1; tq_lim_step(&s, &in);      // binding, a trip: trips_bind 254 -> 255
        in.fresh = 0; in.trips = 2; tq_lim_step(&s, &in);                    // not fresh (stale 65534 -> 65535), another trip
        CHECK(s.stale == 65535u && s.trips_bind == 255u && s.trips_in == 255u, "saturation: stale %u, trips %u / %u", s.stale, s.trips_bind, s.trips_in);
    }
    printf("  record: passes over 500 / 900 counts at once (M28: 700 gone); would-bind (step under the ramp-up step) and down;\n"
           "  q_max with its speed; the level used; a trip <= 50 passes (250 ms) after a binding pass in trips_bind, 51 not; trips\n"
           "  in force in trips_in; counters stop at their top\n");

    // ---- 7. mode 0: over 1 000 000 random passes, the record stays 0, the step "no limit", q untouched
    {
        fresh_law(&s, TQ_LIM_MODE_OFF);
        long bad = 0;
        for (long k = 0; k < 1000000; k++) {
            in = base_in();
            in.id = (int16_t) rnd(); in.iq = (int16_t) rnd(); in.erps = (uint16_t) (rnd() % 500u); in.erps_f = (uint16_t) (rnd() % 500u);
            in.fresh = rnd() & 1u; in.enabled = rnd() & 1u; in.brake = rnd() & 1u; in.duty_top = rnd() & 1u; in.mode_ok = rnd() & 1u;
            in.rel_flags = (uint8_t) rnd(); in.trips = (uint8_t) (rnd() % 3u);
            in.spd_prev = (uint8_t) rnd(); in.thr_cmd = rnd() & 1u; in.thr_raw = (uint16_t) (rnd() % 1024u);
            in.ped_dem = (uint16_t) ((rnd() & 1u) ? rnd() % 1000u : rnd());        // M34
            if (tq_lim_step(&s, &in) != TQ_LIM_NO_LIMIT || !record_zero(&s) || s.q != 0 || s.seq != 0 || s.ff_due != 0u
                    || tq_lim_start(&s, in.thr_cmd, 12u, 1u, in.ped_dem != 0u) != 30u || tq_lim_start(&s, 3u, 18u, 1u, 1u) != 30u
                    || (s.flags & TQ_LIM_F_ACT) || tq_lim_act_step(&s) != TQ_LIM_NO_LIMIT || tq_lim_holding(&s)) bad++;
        }
        CHECK(bad == 0, "mode 0: %ld passes changed the record or the step", bad);
        printf("  mode 0: 1 000 000 random passes - the record stays 0 (stand step S0), the step 'no limit', nothing computed;\n"
               "  no ACT, no feed-forward, the duty controller's step 'no limit', not holding field weakening, no lowered start value\n");
    }

    // ---- 8. random invariants over 2 000 000 passes, the settings poked at random
    {
        fresh_law(&s, TQ_LIM_MODE_DRY);
        long bad = 0;
        tq_lim_t prev;
        for (long k = 0; k < 2000000; k++) {
            if ((rnd() % 1000u) == 0u) { s.mode = (uint8_t) rnd(); s.level = (uint16_t) rnd(); s.gain = (uint8_t) rnd(); }
            if ((rnd() % 50u) == 0u) s.mode = (uint8_t) (rnd() % 4u);
            if ((rnd() % 500u) == 0u) { s.thr_half = (uint8_t) rnd(); s.thr_rise = (uint8_t) rnd(); s.start2 = (uint8_t) rnd(); }
            if ((rnd() % 5000u) == 0u) s.thr_dem = (uint16_t) rnd();
            if ((rnd() % 8u) == 0u) { in.thr_cmd = (rnd() % 4u) != 0u; in.thr_lo = (uint8_t) ((rnd() % 4u) ? 46u : rnd());
                                       in.thr_hi = (uint8_t) ((rnd() % 4u) ? 184u : rnd()); }
            in.thr_raw = (uint16_t) (((rnd() % 3u) == 0u) ? (rnd() % 1024u) : ((in.thr_raw + rnd() % 21u + 1014u) % 1024u));
            if ((rnd() % 6u) == 0u) in.ped_dem = (uint16_t) (((rnd() % 3u) == 0u) ? 0u : ((rnd() % 8u) == 0u) ? rnd() : rnd() % 950u);  // M34
            if ((rnd() % 500u) == 0u) { s.path = (uint8_t) rnd(); s.ff_k = (uint8_t) rnd(); s.ff_max = (uint8_t) rnd(); }
            if ((rnd() % 100u) == 0u) s.path = (uint8_t) (1u + rnd() % 2u);
            in.spd_prev = (uint8_t) (in.erps_f > 255u ? 255u : in.erps_f);
            in.id = (int16_t) rnd(); in.iq = (int16_t) rnd(); in.erps = (uint16_t) (rnd() % 400u); in.erps_f = (uint16_t) (rnd() % 400u);
            in.up_step = (uint16_t) (rnd() % 5000u); in.fresh = (rnd() % 4u) != 0u; in.enabled = (rnd() % 8u) != 0u; in.brake = (rnd() % 8u) == 0u;
            in.duty_top = (rnd() % 8u) != 0u; in.mode_ok = (rnd() % 8u) != 0u; in.rel_flags = (uint8_t) (((rnd() % 8u) == 0u) ? rnd() : 0u);
            in.trips = (uint8_t) (in.trips + ((rnd() % 100u) == 0u));
            prev = s;
            int32_t st = tq_lim_step(&s, &in);
            int force = !!(s.flags & TQ_LIM_F_IN_FORCE);
            if (st < -32767 || st > 32767) bad++;
            if (!force && st != TQ_LIM_NO_LIMIT) bad++;
            uint32_t act = !!(s.flags & TQ_LIM_F_ACT);
            uint32_t m3 = tq_lim_mode(&prev) == 3u;
            uint32_t m13 = m3 || (tq_lim_mode(&prev) == 1u);         // M34: mode 1 computes what mode 3 does
            if (act != (force && (tq_lim_mode(&prev) == 2u || m3))) bad++;
            uint32_t lvl = m13 ? lvl_ref(&prev, &in, dem_ref(&prev, &in, force, s.q)) : tq_lim_level(&prev);
            if (m13 && s.thr_dem != dem_ref(&prev, &in, force, s.q)) bad++;
            if (!m13 && s.thr_dem != prev.thr_dem) bad++;
            if ((uint32_t) (s.thr_on - prev.thr_on) != ((m13 && in.thr_cmd && force && prev.thr_on < 65535u) ? 1u : 0u)) bad++;
            if (force && s.level_used != lvl) bad++;
            if (s.ff_due != ff_ref(&prev, act, s.q, lvl, in.spd_prev, in.erps_f)) bad++;
            if (tq_lim_start(&s, in.thr_cmd, 0u, 1u, in.ped_dem != 0u) != ((m3 && (in.thr_cmd || in.ped_dem)) ? 0u : (tq_lim_mode(&prev) == 2u)
                    ? (prev.start2 < 30u ? prev.start2 : 30u) : 30u)) bad++;
            if (s.ff_due > tq_lim_ff_max(&prev) || s.ff_taken - prev.ff_taken != s.ff_due
                    || s.ff_passes - prev.ff_passes != (s.ff_due != 0u)) bad++;
            if (tq_lim_act_step(&s) != (act ? st : TQ_LIM_NO_LIMIT)) bad++;
            if (tq_lim_holding(&s) != (act && (st <= 0))) bad++;                   // M32 (M27: act and BIND)
            if (tq_lim_holding(&s) && !(s.flags & TQ_LIM_F_BIND)) bad++;          // M32: never more than M27's
            if (force && ((tq_lim_mode(&prev) < 1u || tq_lim_mode(&prev) > 3u) || (m13 && !in.thr_cmd && !in.ped_dem) || !in.enabled || in.brake || !in.duty_top || !in.mode_ok || (in.rel_flags & 3u)
                          || ((in.erps < in.erps_f ? in.erps : in.erps_f) >= TQ_LIM_ERPS_OUT))) bad++;
            if (s.in_force < prev.in_force || s.bind < prev.bind || s.down < prev.down || s.over_0 < prev.over_0
                    || s.q_max < prev.q_max || s.stale < prev.stale || s.trips_bind < prev.trips_bind) bad++;
            if (s.over_2 > s.over_0 || s.over_0 > s.in_force || s.bind > s.in_force || s.down > s.bind) bad++;
            if (s.mode != prev.mode || s.level != prev.level || s.gain != prev.gain || s.path != prev.path || s.ff_k != prev.ff_k
                    || s.ff_max != prev.ff_max || s.thr_half != prev.thr_half || s.thr_rise != prev.thr_rise
                    || s.start2 != prev.start2) bad++;
            if (s.acted != prev.acted) bad++;                       // (the duty controller's counter: not the pass's)
            if (force && s.q_max_erps >= TQ_LIM_ERPS_OUT) bad++;
            // M34: in force in modes 1 / 3 whenever the other rows hold and the lever or the pedals command
            if (m13 && !force && (in.thr_cmd || in.ped_dem) && in.enabled && !in.brake && in.duty_top && in.mode_ok && !(in.rel_flags & 3u)
                    && (s.flags & TQ_LIM_F_BELOW_EDGE)) bad++;
        }
        CHECK(bad == 0, "random invariants: %ld violations", bad);
        printf("  random: 2 000 000 passes with the settings poked at random: the step within +-32767 and 'no limit' out of force;\n"
               "  in force only with every row on (mode 3: and the lever in command); counters never fall; over nested,\n"
               "  down <= bind <= in_force; settings never written; ACT only in modes 2 / 3 in force; the feed-forward by its rule\n"
               "  every pass at the level in force; mode 3: the demand by its rule, the level scaled, the lowered start value;\n"
               "  in force %u passes, binding %u, feed-forward in %u passes, the lever in command %u\n",
               s.in_force, s.bind, s.ff_passes, s.thr_on);
    }

    // ---- 9. M27: the agreed hook's down-step (tq_lim_down): alone min(today, -step); beside another reason today's
    {
        long bad = 0, n = 0;
        for (uint32_t today = 0; today <= 1100u; today += 1u) {
            for (int32_t st = -32767; st < 0; st += (st < -2000) ? 97 : 1) {
                uint32_t want = (uint32_t) -st;
                n++;
                if (tq_lim_down(today, st, 0u) != ((want < today) ? want : today)) bad++;
                if (tq_lim_down(today, st, 1u) != today) bad++;
            }
        }
        CHECK(bad == 0, "the down-step: %ld of %ld wrong", bad, n);
        printf("  the agreed hook (M27): %ld cases - the law alone ramps down at min(today's step, -step), never faster than\n"
               "  today's ramp-down; beside another reason the step is today's\n", n);
    }

    // ---- 10. M27: the speed feed-forward - only path 2, only acting, only a fall, only near the level, bounded, counted
    {
        static const char *row[] = { "path 1", "mode 1 (dry)", "out of force (brake)", "no fall (same speed)", "a rise",
                                     "q one raw unit under level - 100" };
        for (unsigned r = 0; r < 6u; r++) {
            fresh_law(&s, TQ_LIM_MODE_ACT); s.path = TQ_LIM_PATH_FF;
            in = base_in(); in.spd_prev = 150; in.erps_f = 140; in.erps = 140; in.iq = 8000;
            switch (r) {
            case 0: s.path = TQ_LIM_PATH_RAMP; break;
            case 1: s.mode = TQ_LIM_MODE_DRY; break;
            case 2: in.brake = 1; break;
            case 3: in.spd_prev = 140; break;
            case 4: in.spd_prev = 130; break;
            case 5: in.iq = (int16_t) ((900 - 100) * 8 - 1); break;
            }
            tq_lim_step(&s, &in);
            CHECK(s.ff_due == 0u && s.ff_taken == 0u && s.ff_passes == 0u, "feed-forward row '%s': it took %u", row[r], s.ff_due);
        }
        fresh_law(&s, TQ_LIM_MODE_ACT); s.path = TQ_LIM_PATH_FF;   // at q = level - 100 exactly: it acts, k x fall
        in = base_in(); in.spd_prev = 150; in.erps_f = 148; in.erps = 148; in.iq = (900 - 100) * 8;
        tq_lim_step(&s, &in);
        CHECK(s.ff_due == 2u * 220u && s.ff_taken == 440u && s.ff_passes == 1u, "feed-forward at the band's edge: %u", s.ff_due);
        in.spd_prev = 148; in.erps_f = 100; tq_lim_step(&s, &in);  // a fall of 48: bounded to 2 duty steps (512)
        CHECK(s.ff_due == 512u && s.ff_taken == 952u && s.ff_passes == 2u, "feed-forward bound: %u", s.ff_due);
        in.spd_prev = 100; tq_lim_step(&s, &in);                    // no fall: 0 this pass (not kept from the last)
        CHECK(s.ff_due == 0u && s.ff_passes == 2u, "feed-forward kept from the last pass: %u", s.ff_due);
        s.ff_max = 0; in.spd_prev = 120; tq_lim_step(&s, &in);      // bound 0: nothing
        CHECK(s.ff_due == 0u && s.ff_passes == 2u, "feed-forward with ff_max 0: %u", s.ff_due);
        s.ff_max = 16; s.ff_k = 0; in.spd_prev = 120; tq_lim_step(&s, &in);     // k 0: nothing, not counted
        CHECK(s.ff_due == 0u && s.ff_passes == 2u, "feed-forward with ff_k 0: %u", s.ff_due);
        fresh_law(&s, TQ_LIM_MODE_ACT); s.path = TQ_LIM_PATH_FF;   // the speed above 255 clamps: a fall from 255
        in = base_in(); in.spd_prev = 255; in.erps_f = 300; in.erps = 100; tq_lim_step(&s, &in);
        CHECK(s.ff_due == 0u, "feed-forward with the filtered speed above 255: %u", s.ff_due);
        s.ff_passes = 65535u; in.spd_prev = 150; in.erps_f = 149; tq_lim_step(&s, &in);
        CHECK(s.ff_passes == 65535u && s.ff_due == 220u, "feed-forward passes saturation");
        fresh_law(&s, TQ_LIM_MODE_ACT); s.path = TQ_LIM_PATH_FF;   // a stale pass: the kept q decides
        in = base_in(); in.iq = 8000; tq_lim_step(&s, &in);
        in.fresh = 0; in.iq = 0; in.spd_prev = 100; in.erps_f = 99; tq_lim_step(&s, &in);
        CHECK(s.ff_due == 220u, "feed-forward in a stale pass: %u", s.ff_due);
        printf("  feed-forward (M27, path 2): not on path 1, not in mode 1, not out of force, not without a fall, not on a rise,\n"
               "  not under level - 100 counts (acts at it exactly); k x fall, at most ff_max / 8 duty steps a pass; set anew\n"
               "  every pass; ff_taken and ff_passes count it\n");
        // fall_max: only while binding
        fresh_law(&s, TQ_LIM_MODE_DRY);
        in = base_in(); in.iq = 0; in.up_step = 100; in.spd_prev = 200; in.erps_f = 150; tq_lim_step(&s, &in);   // not binding
        CHECK(s.fall_max == 0u, "fall_max counted without binding");
        in.iq = 9000; in.spd_prev = 160; tq_lim_step(&s, &in);
        CHECK(s.fall_max == 10u, "fall_max %u (want 10)", s.fall_max);
        in.spd_prev = 153; tq_lim_step(&s, &in);
        CHECK(s.fall_max == 10u, "fall_max fell to %u", s.fall_max);
        printf("  fall_max: the largest fall of the filtered speed between two passes, only while binding (dry included)\n");
    }

    // ---- 11. M28: the lever's position, the curve, the demand's rise and fall, the scaled level, the start value
    {
        long bad = 0, n = 0;                                        // the position: every reading, every min / max pair
        for (uint32_t lo = 0; lo < 256u; lo++)
            for (uint32_t hi = 0; hi < 256u; hi++) {
                uint32_t last = 0;
                for (uint32_t raw = 0; raw < 1024u; raw++) {
                    uint32_t x = tq_lim_thr_pos(raw, lo, hi);
                    n++;
                    if (x != pos_ref(raw, lo, hi) || x > 256u || x < last) bad++;
                    last = x;
                }
                if (hi * 4u >= lo * 4u + 64u && tq_lim_thr_pos(1023u, lo, hi) != 256u) bad++;
            }
        CHECK(bad == 0, "the lever's position: %ld of %ld wrong", bad, n);
        CHECK(tq_lim_thr_pos(167, 46, 184) == 0u && tq_lim_thr_pos(172, 46, 184) == 0u && tq_lim_thr_pos(184, 46, 184) == 0u,
              "the stand's lever at rest (167 ... 172) not 0");
        CHECK(tq_lim_thr_pos(728, 46, 184) == 256u && tq_lim_thr_pos(732, 46, 184) == 256u && tq_lim_thr_pos(739, 46, 184) == 256u
              && tq_lim_thr_pos(727, 46, 184) == 255u, "the stand's lever at full (732 ... 739) not 256: %u", tq_lim_thr_pos(727, 46, 184));
        CHECK(tq_lim_thr_pos(1023, 47, 50) == 0u, "a span under 64 counts reads a position");
        printf("  lever (M28): %ld readings over every min / max - 0 up to min x 4, 256 from max x 4 - span / 64, rising, exact;\n"
               "  the stand's lever (min 46, max 184): rest 167 ... 184 reads 0, 728 ... 739 reads 256 (full 732 ... 739)\n", n);
        bad = 0; n = 0;                                             // the curve: every setting, every position, against double
        for (uint32_t h = 64; h <= 128u; h++) {
            uint32_t last = 0;
            for (uint32_t x = 0; x <= 256u; x++) {
                uint32_t y = tq_lim_thr_curve(x, h);
                double yd = 256.0 * curve_d(x / 256.0, h / 256.0);
                n++;
                if (y > 256u || y < last || fabs((double) y - yd) > 1.0 || (double) y > yd + 1e-9) bad++;
                last = y;
            }
            if (tq_lim_thr_curve(0, h) != 0u || tq_lim_thr_curve(256, h) != 256u) bad++;
        }
        for (uint32_t x = 0; x <= 256u; x++) if (tq_lim_thr_curve(x, 128) != x) bad++;
        CHECK(bad == 0, "the curve: %ld of %ld wrong", bad, n);
        CHECK(tq_lim_thr_curve(128, 96) == 96u && tq_lim_thr_curve(128, 64) == 64u, "the curve at half lever: %u", tq_lim_thr_curve(128, 96));
        printf("  curve (M28): 64 ... 128 x 0 ... 256 - the floor of y = x^2 + (4h - 1) x (1 - x), rising, 0 -> 0, 256 -> 256; h 128\n"
               "  linear exactly; the start value 96 gives 96 / 256 = 37.5 %% at half lever (slope 0.5 at rest, 1.5 at full)\n");
        // the demand: the rise limited (4 / 256 a pass), the fall at once; out of command 0; a poked demand above 256
        fresh_law(&s, TQ_LIM_MODE_ACT_SCALED);
        in = base_in(); in.thr_cmd = 1; in.thr_raw = 736; in.iq = 0; in.ped_dem = 0;   // (M34: the lever alone)
        unsigned k;
        for (k = 1; k <= 64u; k++) {
            tq_lim_step(&s, &in);
            if (s.thr_dem != 4u * k || s.level_used != (900u * 4u * k) >> 8) break;
        }
        CHECK(k == 65u && s.level_used == 900u, "the rise: pass %u, demand %u, level %u", k, s.thr_dem, s.level_used);
        tq_lim_step(&s, &in);
        CHECK(s.thr_dem == 256u && s.level_used == 900u, "the demand above full");
        in.thr_raw = 184u + 272u;                                   // half lever: position 128, demand 128 (M29: linear at
        tq_lim_step(&s, &in);                                       // power-on), the fall at once
        CHECK(tq_lim_thr_pos(456, 46, 184) == 128u && s.thr_dem == 128u && s.level_used == (900u * 128u) >> 8,
              "the fall: demand %u, level %u", s.thr_dem, s.level_used);
        in.thr_raw = 168; tq_lim_step(&s, &in);                    // to rest: 0 at once, the law in force at level 0
        CHECK(s.thr_dem == 0u && s.level_used == 0u && (s.flags & TQ_LIM_F_ACT) && s.step == 0, "lever at rest in command: %u", s.thr_dem);
        in.iq = 800; tq_lim_step(&s, &in);                          // (any current then ramps it down)
        CHECK(s.step == -(800 * 21) / 512 && s.level_used == 0u, "level 0: step %d", s.step);
        in.iq = 0;
        in.thr_raw = 736; in.thr_cmd = 0; tq_lim_step(&s, &in);   // out of command: no limit, demand 0
        CHECK(s.thr_dem == 0u && !(s.flags & (TQ_LIM_F_IN_FORCE | TQ_LIM_F_ACT)) && s.step == TQ_LIM_NO_LIMIT
              && tq_lim_act_step(&s) == TQ_LIM_NO_LIMIT, "lever out of command: in force");
        uint32_t on = s.thr_on;
        in.thr_cmd = 1; tq_lim_step(&s, &in);                       // back in command: from 0 again
        CHECK(s.thr_dem == 4u && s.thr_on == on + 1u, "back in command: demand %u", s.thr_dem);
        s.thr_dem = 60000u; tq_lim_step(&s, &in);                   // poked: read as 256
        CHECK(s.thr_dem == 256u, "a poked demand: %u", s.thr_dem);
        s.thr_dem = 60000u; in.thr_raw = 168; tq_lim_step(&s, &in);
        CHECK(s.thr_dem == 0u, "a poked demand, lever at rest: %u", s.thr_dem);
        s.thr_on = 65535u; tq_lim_step(&s, &in);
        CHECK(s.thr_on == 65535u, "thr_on wrapped");
        fresh_law(&s, TQ_LIM_MODE_ACT_SCALED);                      // M29 (m3): the brake - not in force, the demand does not rise
        in = base_in(); in.thr_cmd = 1; in.thr_raw = 736; in.brake = 1; tq_lim_step(&s, &in);
        CHECK(!(s.flags & TQ_LIM_F_IN_FORCE) && s.thr_dem == 0u && s.thr_on == 0u, "brake in mode 3: demand %u, thr_on %u", s.thr_dem, s.thr_on);
        in.brake = 0; for (int k = 0; k < 25; k++) tq_lim_step(&s, &in);                     // in force: 25 passes, 100
        CHECK(s.thr_dem == 100u && s.thr_on == 25u, "in force again: demand %u, thr_on %u", s.thr_dem, s.thr_on);
        in.erps = 300; in.erps_f = 300; tq_lim_step(&s, &in);                               // above the edge: held
        CHECK(!(s.flags & TQ_LIM_F_IN_FORCE) && s.thr_dem == 100u && s.thr_on == 25u, "above the edge: demand %u held", s.thr_dem);
        in.thr_raw = 320; tq_lim_step(&s, &in);                                             // eased above the edge: falls
        CHECK(s.thr_dem == tq_lim_thr_curve(tq_lim_thr_pos(320, 46, 184), TQ_LIM_THR_HALF_DEFAULT), "above the edge, eased: demand %u", s.thr_dem);
        in.thr_raw = 736; in.erps = 100; in.erps_f = 100; tq_lim_step(&s, &in);            // back below: rises from there
        CHECK(s.thr_dem == tq_lim_thr_curve(tq_lim_thr_pos(320, 46, 184), TQ_LIM_THR_HALF_DEFAULT) + 4u, "back below the edge: demand %u", s.thr_dem);
        printf("  demand (M29, review m3): rises and thr_on counts only in force; out of force (brake, above the edge) held or\n"
               "  falling, from there again when back in force\n");
        printf("  demand (M28): rises 4 / 256 a pass to full in 64 passes (320 ms), falls at once (half lever 128, rest 0 with the\n"
               "  law in force at level 0), 0 and no limit out of command (and from 0 again after), a poked value read as 256\n");
        // M29: the start value - mode 3 with the lever's bit 0: start3 bounded to 18 (S2); mode 2: start2 bounded to 30;
        // else 30; outside the riding modes 1 ... 5 30 (m6) - every mode byte x every lever byte x start2 x start3 x mode_ok,
        // with and without what a pass leaves (the rule reads none of it)
        long sv_bad = 0, sv_n = 0;
        static const uint32_t st3[] = { 0, 1, 12, 14, 17, 18, 19, 255 };
        for (uint32_t m = 0; m < 256u; m++)
            for (uint32_t c = 0; c < 256u; c++)
                for (uint32_t v = 0; v < 256u; v += ((m == 2u) ? 1u : 51u))
                    for (uint32_t f = 0; f < 4u; f++)
                        for (unsigned k = 0; k < 16u; k += ((m == 3u) ? 1u : 3u)) {
                            uint32_t ok = f >> 1, ped = k >> 3;                 // M34: the pedals command
                            unsigned kk = k & 7u;
                            fresh_law(&s, (uint8_t) m); s.start2 = (uint8_t) v;
                            if (f & 1u) { s.flags = 0xFFu; s.level_used = 100u; s.thr_dem = 256u; s.step = 5000; }
                            uint32_t want = !ok ? 30u : ((m == 3u) && ((c & 1u) || ped)) ? ((st3[kk] < 18u) ? st3[kk] : 18u)
                                          : (m == 2u) ? ((v < 30u) ? v : 30u) : 30u;
                            sv_n++;
                            if (tq_lim_start(&s, c, st3[kk], ok, ped) != want) sv_bad++;
                            if (s.start2 != v) sv_bad++;
                        }
        CHECK(sv_bad == 0, "start value: %ld of %ld cases wrong", sv_bad, sv_n);
        printf("  start value (M29): mode 3 with the lever's bit 0 the setting start3 (0 ... 255 read as 0 ... 18; 0 at power-on);\n"
               "  mode 2 the setting start2 (read as 0 ... 30); otherwise 30; 30 outside the riding modes 1 ... 5 / the testing mode -\n"
               "  every mode byte x every lever byte, with and without a pass's flags (%ld cases)\n", sv_n);
    }

    {   // ---- 12. M29 (S1 of the hub's rulings): the stall rule, I^2 x t (tq_stall_tick), against a re-typed reference
        // (a) random sequences: the caller as ebike_app.c (E04 set / cleared by the result; the battery rule's E04, set
        // from outside at random, never cleared by this rule)
        long bad = 0, ticks = 0, sets = 0, clears = 0;
        for (int run = 0; run < 3000; run++) {
            tq_stall_t st; memset(&st, 0, sizeof(st));
            uint32_t sum = 0, why = 0, off = 0, fired = 0, e04 = 0;
            uint32_t set = (run < 256) ? (uint32_t) run : (rnd() & 0xFFu);
            uint32_t T = (set < 2u) ? 2u : ((set > 20u) ? 20u : set);
            for (int t = 0; t < 1500; t++) {
                uint32_t slow = (rnd() % 8u) != 0u;
                uint32_t amp = (rnd() % 3u) ? 200u + rnd() % 900u : rnd() % 4100u;     // counts
                int32_t iq = (int32_t) (amp * 8u), id = (int32_t) (rnd() % 400u) - 200;
                if (iq > 32767) iq = 32767;
                if (rnd() % 2u) iq = -iq;
                uint32_t released = (rnd() % 40u) != 0u, moff = (rnd() % 40u) != 0u;     // (mostly: so that clears happen)
                if (!e04 && (rnd() % 997u) == 0u) e04 = 1;                       // the battery rule (why stays 0)
                // reference
                uint32_t a2 = ((uint32_t) (id * id) + (uint32_t) (iq * iq)) >> 6, want = 0;
                uint32_t grow = slow && (a2 > 62500u);
                if (grow) { sum += a2 - 62500u; if (sum > 149500000u) sum = 149500000u; }
                else sum = (sum > 747500u) ? sum - 747500u : 0u;
                if (e04) {
                    if (why == 1u && released && moff) { if (++off >= 30u) { why = 0; off = 0; want = 2; } }
                    else off = 0;
                } else {
                    why = 0; off = 0;
                    if (grow && sum >= T * 7475000u) { why = 1; if (fired < 255u) fired++; want = 1; }
                }
                uint32_t got = tq_stall_tick(&st, e04, slow, id, iq, set, released, moff);
                ticks++;
                if (got != want || st.sum != sum || st.why != why || st.off != off || st.fired != fired) bad++;
                if (got == 1u) { e04 = 1; sets++; }
                if (got == 2u) { e04 = 0; clears++; }
            }
        }
        CHECK(bad == 0 && sets > 100 && clears > 50, "stall rule: %ld of %ld ticks wrong (%ld set, %ld cleared)", bad, ticks, sets, clears);
        // (b) times at a held amplitude, the speed reading 0, every setting byte: 900 counts -> tick 10 x T; 400 -> tick
        // ceil(T x 7475000 / 97500); 250 and 250.x (raw 2000 = 250 counts exactly) -> never in 3000 ticks
        long b2 = 0;
        for (uint32_t set = 0; set < 256u; set++) {
            uint32_t T = (set < 2u) ? 2u : ((set > 20u) ? 20u : set);
            static const int32_t amp[3] = { 900, 400, 1000 };
            for (int k = 0; k < 3; k++) {
                uint32_t per = (uint32_t) (amp[k] * amp[k]) - 62500u;
                uint32_t want = (T * 7475000u + per - 1u) / per;
                tq_stall_t st; memset(&st, 0, sizeof(st));
                uint32_t first = 0;
                for (uint32_t t = 1; t <= 4000u && !first; t++)
                    if (tq_stall_tick(&st, 0, 1, 0, amp[k] * 8, set, 0, 0) == 1u) first = t;
                if (first != want) b2++;
            }
            tq_stall_t st; memset(&st, 0, sizeof(st));
            for (int t = 0; t < 3000; t++) if (tq_stall_tick(&st, 0, 1, 1200, -1600, set, 0, 0) || st.sum) b2++;     // 250 exactly
            for (int t = 0; t < 3000; t++) if (tq_stall_tick(&st, 0, 0, 0, 7200, set, 0, 0) || st.sum) b2++;        // not slow
        }
        CHECK(b2 == 0, "stall rule times: %ld wrong (900 / 400 / 1000 counts, the floor, the speed gate, every setting)", b2);
        // (c) the decay: 79 ticks at 900, 79 at rest -> empty; then the 80th tick at 900 is E04 (T 8)
        tq_stall_t st; memset(&st, 0, sizeof(st));
        uint32_t r = 0;
        for (int t = 0; t < 79; t++) r |= tq_stall_tick(&st, 0, 1, 0, 7200, TQ_LIM_STALL_DEFAULT, 0, 0);
        uint32_t s79 = st.sum;
        for (int t = 0; t < 79; t++) r |= tq_stall_tick(&st, 0, 0, 0, 7200, TQ_LIM_STALL_DEFAULT, 0, 0);
        CHECK(!r && s79 == 79u * 747500u && st.sum == 0u, "decay: %u then %u", s79, st.sum);
        for (int t = 0; t < 79; t++) r |= tq_stall_tick(&st, 0, 1, 0, 7200, TQ_LIM_STALL_DEFAULT, 0, 0);
        CHECK(!r && tq_stall_tick(&st, 0, 1, 0, 7200, TQ_LIM_STALL_DEFAULT, 0, 0) == 1u && st.why == 1u && st.fired == 1u, "the 80th tick");
        // (d) the clear: 29 ticks released with the motor off - nothing; the 30th clears; a held tick restarts the count;
        // the battery rule's E04 (why 0) is never cleared
        for (int t = 0; t < 29; t++) r |= tq_stall_tick(&st, 1, 0, 0, 0, 8, 1, 1);
        CHECK(!r && st.off == 29u, "29 ticks: %u", st.off);
        CHECK(tq_stall_tick(&st, 1, 0, 0, 0, 8, 0, 1) == 0u && st.off == 0u, "a held tick restarts");
        for (int t = 0; t < 29; t++) r |= tq_stall_tick(&st, 1, 0, 0, 0, 8, 1, 0);
        CHECK(!r && st.off == 0u, "the motor on: no count");
        for (int t = 0; t < 29; t++) r |= tq_stall_tick(&st, 1, 0, 0, 0, 8, 1, 1);
        CHECK(!r && tq_stall_tick(&st, 1, 0, 0, 0, 8, 1, 1) == 2u && st.why == 0u, "the 30th clears");
        memset(&st, 0, sizeof(st));
        for (int t = 0; t < 300; t++) r |= tq_stall_tick(&st, 1, 0, 0, 0, 8, 1, 1);
        CHECK(!r, "the battery rule's E04 cleared");
        // (e) held: the command held after E04 never clears; the sum stops at its top; the largest inputs; a lowered setting
        // fires only in a growing tick
        memset(&st, 0, sizeof(st));
        for (int t = 0; t < 400; t++) r |= (tq_stall_tick(&st, 0, 1, -32768, -32768, 20, 0, 0) == 1u) ? 0u : 0u;
        CHECK(st.why == 1u, "the largest inputs fire");
        for (int t = 0; t < 2000; t++) r |= tq_stall_tick(&st, 1, 1, -32768, -32768, 20, 0, 1);
        CHECK(!r && st.sum == 149500000u, "the sum's top: %u", st.sum);
        memset(&st, 0, sizeof(st)); st.sum = 100000000u;
        CHECK(tq_stall_tick(&st, 0, 0, 0, 7200, 2, 0, 0) == 0u && tq_stall_tick(&st, 0, 1, 0, 7200, 2, 0, 0) == 1u, "a lowered setting");
        CHECK(sizeof(tq_stall_t) == 8u && tq_stall_secs(TQ_LIM_STALL_DEFAULT) == 8u, "the layout, the power-on value");
        printf("  stall rule (M29, the hub's S1): I^2 x t while the speed reads 0 - nothing at or under 250 counts, E04 at T s at\n"
               "  900 counts (10 T ticks; 400 and 1000 counts as the budget says), T = 2 ... 20 s for every setting byte (8 at power-on),\n"
               "  the sum falling at the 900-count rate otherwise; cleared after 30 ticks released with the motor off, only its own\n"
               "  E04 - the reference over %ld ticks (%ld set, %ld cleared)\n", ticks, sets, clears);
    }

    {   // ---- 13. M29 item 6: the graded phase-estimate ramp-down (tq_grade_ms), DRY, against a re-typed reference
        long bad = 0, acts = 0;
        for (int run = 0; run < 3000; run++) {
            tq_grade_t g; memset(&g, 0, sizeof(g));
            uint32_t ms_over = 0, over_max = 0, step_max = 0, ms_above = 0;
            g.gain = (uint8_t) ((run < 256) ? (uint32_t) run : (rnd() & 0xFFu));
            uint32_t gn = (g.gain > 16u) ? 16u : g.gain;
            for (int t = 0; t < 200; t++) {
                uint32_t lim = 60u + rnd() % 128u;                   // 60 ... 187
                uint32_t est = (rnd() % 3u) ? lim - 20u + rnd() % 60u : rnd() % 1200u;
                uint32_t erps = (rnd() % 4u) ? 40u + rnd() % 20u : rnd() % 400u;
                static const uint32_t steps[] = { 19, 66, 100, 243, 540, 541, 700, 4864 };
                uint32_t today = (rnd() % 2u) ? steps[rnd() % 8u] : 1u + rnd() % 800u;
                uint32_t want = today;
                // M31b: the base speed - hall >= 250 and filtered >= 250 x 67, or R's zone / active (bits 0x03)
                int32_t vel = (rnd() % 2u) ? (int32_t) (rnd() % 600u) * 67 + (int32_t) (rnd() % 3u) - 1 : 16750 - 1 + (int32_t) (rnd() % 3u);
                uint32_t rf = (rnd() % 3u) ? 0u : (rnd() % 256u);
                uint32_t above = ((erps >= 250u) && (vel >= 16750)) || (rf & 3u);
                if ((est > lim) && (erps >= 50u)) {
                    uint32_t over = est - lim;
                    if (!above) {
                        want = today + gn * over;
                        uint32_t cap = (today > 540u) ? today : 540u;
                        if (want > cap) want = cap;
                        acts++;
                    } else if (ms_above < 65535u) ms_above++;
                    ms_over++; if (over > over_max) over_max = over; if (want > step_max) step_max = want;
                }
                uint32_t got = tq_grade_ms(&g, est, lim, erps, today, vel, rf);
                if (above && (got != today)) bad++;
                if ((got != want) || (got < today) || (got > ((today > 540u) ? today : 540u))) bad++;
                if ((gn == 0u) && (got != today)) bad++;
                if ((g.ms_over != ms_over) || (g.over_max != over_max) || (g.step_max != step_max) || (g.ms_above != ms_above)) bad++;
            }
        }
        CHECK(bad == 0, "graded ramp-down: %ld wrong (of %ld acting ms)", bad, acts);
        tq_grade_t g; memset(&g, 0, sizeof(g)); g.gain = 16;
        CHECK(tq_grade_ms(&g, 188, 187, 50, 66, 0, 0) == 82u && g.ms_over == 1u && g.over_max == 1u && g.step_max == 82u, "one over at 50 erps");
        CHECK(tq_grade_ms(&g, 187, 187, 400, 66, 0, 0) == 66u && tq_grade_ms(&g, 300, 187, 49, 66, 0, 0) == 66u && g.ms_over == 1u, "at the limit / 49 erps");
        CHECK(tq_grade_ms(&g, 220, 187, 100, 66, 0, 0) == 594u - 54u && g.step_max == 540u, "the cap");
        g.ms_over = 0xFFFFFFFFu; (void) tq_grade_ms(&g, 300, 187, 100, 66, 0, 0);
        CHECK(g.ms_over == 0xFFFFFFFFu, "ms_over stops");
        memset(&g, 0, sizeof(g)); g.gain = 255;
        CHECK(tq_grade_ms(&g, 197, 187, 100, 66, 0, 0) == 226u, "a gain over 16 is read as 16: %u", tq_grade_ms(&g, 197, 187, 100, 66, 0, 0));
        // M31b: above the base speed today's step at gain 16, counted in ms_over and ms_above; ms_above stops at 65535
        memset(&g, 0, sizeof(g)); g.gain = 16;
        CHECK(tq_grade_ms(&g, 300, 187, 300, 66, 300 * 67, 0) == 66u && g.ms_over == 1u && g.ms_above == 1u && g.over_max == 113u && g.step_max == 66u,
              "above the base speed: step %u, ms_over %u, ms_above %u", 66u, g.ms_over, g.ms_above);
        CHECK(tq_grade_ms(&g, 300, 187, 300, 66, 16749, 0) == 540u && tq_grade_ms(&g, 300, 187, 249, 66, 16750, 0) == 540u
              && tq_grade_ms(&g, 300, 187, 250, 66, 16750, 0) == 66u && tq_grade_ms(&g, 300, 187, 100, 66, 0, 1) == 66u
              && tq_grade_ms(&g, 300, 187, 100, 66, 0, 2) == 66u && tq_grade_ms(&g, 300, 187, 100, 66, 0, 0xFC) == 540u,
              "the base-speed edge: filtered 249.99 / hall 249 act; 250 / 250, R's zone, R's active do not; other R bits ignored");
        g.ms_above = 0xFFFFu; (void) tq_grade_ms(&g, 300, 187, 300, 66, 300 * 67, 0);
        CHECK(g.ms_above == 0xFFFFu && g.ms_over == 8u, "ms_above stops at 65535 (%u)", g.ms_over);
        CHECK(sizeof(tq_grade_t) == 12u && offsetof(tq_grade_t, gain) == 8u && offsetof(tq_grade_t, tq_latch) == 9u && offsetof(tq_grade_t, ms_above) == 10u && TQ_GRADE_RECORD_BYTES == 12u,
              "the record's layout (M30: the latch at 9; M31b: ms_above at 10; all saved)");
        printf("  graded phase-estimate ramp-down (M29 item 6, DRY): today's step + min(gain, 16) x steps over the limit in force,\n"
               "  at 50 erps and above, at most 540 and never under today's; gain 0 = today's; the record (ms, largest over, largest\n"
               "  step) as the reference (%ld acting ms)\n", acts);
    }

    {   // ---- 13. M34: the pedals' demand in the law's level (modes 1 / 3), the cap, mode 2 untouched, lever over pedals
        // (a) the pedals alone, every demand 0 ... 1023 x speeds 0 ... 120 erps x the level setting: mode 3 in force and
        //     acting (mode 1 in force, not acting) at min(demand, setting, 500 + 7 x erps); 0 = no command, no limit
        long bad = 0, n = 0;
        static const uint16_t L[] = { 300, 450, 644, 900 };
        for (uint32_t m = 1; m <= 3u; m += 2u)
            for (uint32_t li = 0; li < 4u; li++)
                for (uint32_t e = 0; e <= 120u; e += 1u)
                    for (uint32_t d = 0; d < 1024u; d += 7u) {
                        fresh_law(&s, (uint8_t) m); s.level = L[li];
                        in = base_in(); in.ped_dem = (uint16_t) d; in.erps = (uint16_t) (e + 3u * (d & 1u)); in.erps_f = (uint16_t) (e + 3u * !(d & 1u)); in.iq = 2000; in.id = 0;   // (the amplitude = Iq below 50 erps)
                        int32_t st = tq_lim_step(&s, &in);
                        uint32_t want = d < L[li] ? d : L[li];
                        if (want > 500u + 7u * e) want = 500u + 7u * e;
                        n++;
                        if (d == 0u) { if ((s.flags & TQ_LIM_F_IN_FORCE) || st != TQ_LIM_NO_LIMIT) bad++; continue; }
                        if (!(s.flags & TQ_LIM_F_IN_FORCE) || s.level_used != want || st != step_ref((int32_t) want, 2000, 21)
                                || (!!(s.flags & TQ_LIM_F_ACT) != (m == 3u))) bad++;
                    }
        CHECK(bad == 0, "M34 pedals alone: %ld of %ld wrong", bad, n);
        // (b) the cap's points: 500 at rest (the speed reads 0 under 20 erps), 640 at 20, 899 at 57, 900 from 58
        static const uint32_t ce[] = { 0, 19, 20, 57, 58, 200 }, cw[] = { 500, 633, 640, 899, 900, 900 };
        for (int i = 0; i < 6; i++) {
            fresh_law(&s, TQ_LIM_MODE_ACT_SCALED);
            in = base_in(); in.ped_dem = 900; in.erps = (uint16_t) ce[i]; in.erps_f = (uint16_t) ce[i];
            tq_lim_step(&s, &in);
            CHECK(s.level_used == cw[i], "M34 cap at %u erps: %u (want %u)", ce[i], s.level_used, cw[i]);
        }
        // (c) mode 2 reads no pedals and no cap: the level setting at any demand and speed
        bad = 0;
        for (uint32_t k = 0; k < 200000u; k++) {
            fresh_law(&s, TQ_LIM_MODE_ACT); s.level = (uint16_t) (300u + rnd() % 601u);
            in = base_in(); in.ped_dem = (uint16_t) rnd(); in.erps = (uint16_t) (rnd() % 220u); in.erps_f = in.erps;
            in.thr_cmd = rnd() & 1u; in.thr_raw = (uint16_t) (rnd() % 1024u);
            tq_lim_t c = s;
            tq_lim_step(&s, &in);
            if (s.level_used != s.level || s.thr_dem != c.thr_dem) bad++;
        }
        CHECK(bad == 0, "M34: mode 2 changed by the pedals or the cap: %ld", bad);
        // (d) the lever takes over and hands back, the pedals at 400 counts, 100 erps: never out of force, the level
        //     never under the pedals' 400 while they command; with the lever at full it rises to 900 at the lever's rate
        //     and falls back to 400 at once when the lever is let go
        fresh_law(&s, TQ_LIM_MODE_ACT_SCALED);
        in = base_in(); in.ped_dem = 400; in.iq = 3200;          // q = 400 counts
        int ok = 1;
        for (int k = 0; k < 10; k++) { tq_lim_step(&s, &in); ok &= (s.level_used == 400u) && !!(s.flags & TQ_LIM_F_ACT); }
        in.thr_cmd = 1; in.thr_raw = 736;                       // the lever at full takes command
        uint32_t prevl = 400u;
        for (int k = 0; k < 80; k++) {
            tq_lim_step(&s, &in);
            ok &= (s.level_used >= 400u) && (s.level_used >= prevl) && !!(s.flags & TQ_LIM_F_ACT);
            prevl = s.level_used;
        }
        ok &= (s.level_used == 900u);
        in.thr_cmd = 0;                                          // let go: the pedals' 400 at once, still in force
        tq_lim_step(&s, &in);
        ok &= (s.level_used == 400u) && !!(s.flags & TQ_LIM_F_ACT);
        in.ped_dem = 0; tq_lim_step(&s, &in);                    // the pedals stop: no command, no limit
        ok &= !(s.flags & TQ_LIM_F_IN_FORCE) && (s.step == TQ_LIM_NO_LIMIT);
        CHECK(ok, "M34: the lever over the pedals and back (level %u)", s.level_used);
        // (e) commit 2: the raise's gate - every mode byte x settings x latches x every flags byte x R's flags, against the
        //     rule written out (setting != 0, mode byte 3, latch 0, BELOW_EDGE, neither ZONE nor ACTIVE)
        {
            static const uint8_t st[] = { 0, 1, 2, 255 }, la[] = { 0, 1, 2, 255 };
            long gb = 0, gn = 0, gon = 0;
            for (uint32_t m = 0; m < 256u; m++)
                for (int si = 0; si < 4; si++)
                    for (int li = 0; li < 4; li++)
                        for (uint32_t fl = 0; fl < 256u; fl++)
                            for (uint32_t rf = 0; rf < 8u; rf++) {
                                fresh_law(&s, (uint8_t) m); s.flags = (uint8_t) fl;
                                uint32_t want = st[si] && m == 3u && !la[li] && (fl & 0x08u) && !(rf & 3u);
                                gn++; gon += want;
                                if (!!tq_lim_raise_ok(&s, st[si], la[li], rf) != want) gb++;
                            }
            CHECK(gb == 0, "M34 commit 2: the raise's gate wrong in %ld of %ld cases", gb, gn);
            printf("  M34 commit 2: the raise's gate by its rule in %ld cases (open in %ld): setting, mode byte 3, no latch, below\n"
                   "  the edge, R out - nothing else\n", gn, gon);
        }
        printf("  M34 (pedals): %ld cases - modes 1 / 3 on the pedals alone at min(demand, level setting, 500 + 7 x erps), in force\n"
               "  only with a demand, ACT in mode 3 only; the cap 500 / 633 / 640 / 899 / 900 at 0 / 19 / 20 / 57 / 58 erps; mode 2\n"
               "  untouched by the pedals and the cap (200000 passes); the lever taking over (rising, never under the pedals) and\n"
               "  handing back (the pedals' level at once, in force throughout)\n", n);
    }

    // ---- M37 commit 2: the pedal leg's record (tq_ped_step) against an independent model, rows and random passes
    {
        tq_lim_t s; tq_ped_t r; tq_lim_in_t in;
        // rows: modes 0 and 2 record nothing; 1 and 3 count their passes
        for (uint32_t m = 0; m < 4u; m++) {
            fresh_law(&s, (uint8_t) m); memset(&r, 0, sizeof(r)); in = base_in();
            for (int i = 0; i < 300; i++) { uint32_t md = tq_lim_mode(&s); tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, md, 1000u + i * 5u, 990u, 500u); }
            int none = (r.passes == 0) && (r.ped_in == 0) && (r.dem_still == 0) && (r.hold_max == 0) && (r.dq_max_hi == 0);
            CHECK((m == 0u || m == 2u) ? none : (r.passes == 300u && r.ped_in == 300u), "M37: mode %u passes %u ped_in %u", m, r.passes, r.ped_in);
        }
        // the start window: the overshoot only from the 200th pass after the hall speed was 0; the bound 100 is "more than"
        fresh_law(&s, 1); memset(&r, 0, sizeof(r)); in = base_in(); in.iq = 8008; in.id = 0;     // q 1001 counts: 101 over the demand 900
        in.erps = 0; in.erps_f = 0; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        in.erps = 100; in.erps_f = 100;
        for (int i = 0; i < 199; i++) { tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500); }
        CHECK(r.dq_over == 0 && r.dq_max_hi == 0 && r.from_rest == 199u, "M37: an overshoot counted inside the start window (%u, %d, %u)", r.dq_over, r.dq_max_hi, r.from_rest);
        tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_over == 1u && r.dq_max_hi == 101 && r.dq_max_lo == 0, "M37: the 200th pass after rest: over %u max %d / %d", r.dq_over, r.dq_max_hi, r.dq_max_lo);
        in.iq = 8000; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_over == 1u && r.dq_max_hi == 101, "M37: q exactly 100 over the demand counted as over");
        in.fresh = 0; in.iq = 9000; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_over == 1u && r.dq_max_hi == 101 && r.ped_in == 203u, "M37: a pass without a fresh mean took an overshoot (or was not a pedal pass)");
        // the low band (amplitude below 50 erps), the lever's passes not pedal passes, the capped demand as used
        in.fresh = 1; in.erps = 40; in.erps_f = 40; in.iq = 6400; in.id = 0;                  // q 800, cap 500 + 280 = 780: d 20
        r.from_rest = 255u; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_max_lo == 20 && s.level_used == 780u, "M37: the low band's overshoot against the capped demand (%d, used %u)", r.dq_max_lo, s.level_used);
        uint32_t before = r.ped_in; in.thr_cmd = 1; in.thr_raw = 900; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK((s.flags & TQ_LIM_F_IN_FORCE) && r.ped_in == before, "M37: a pass with the lever in command counted as a pedal pass");
        // M37 review m6: a pass without a fresh mean keeps the last q, but its demand (the level) may fall: q 1000 counts
        // (s.q holds Iq x 8) against a demand of 700 is 300 over - not taken without a fresh mean
        in.thr_cmd = 0; in.thr_raw = 0; in.erps = 100; in.erps_f = 100; in.iq = 8000; in.id = 0; in.fresh = 1; in.ped_dem = 900;
        tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        int16_t hi0 = r.dq_max_hi; uint32_t over0 = r.dq_over;
        in.fresh = 0; in.ped_dem = 700; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK((s.flags & TQ_LIM_F_IN_FORCE) && s.level_used == 700u && s.q == 8000 && r.dq_max_hi == hi0 && r.dq_over == over0,
              "M37: an overshoot taken without a fresh mean (used %u, q %d, max %d, over %u)", s.level_used, s.q, r.dq_max_hi, r.dq_over);
        // the bands by the SMALLER of the hall and the filtered speed, the high band from 50 erps on (50 itself high)
        in.fresh = 1; in.ped_dem = 900; in.iq = 7600;                                        // q 950 (above 50 erps: q = Iq); cap 500 + 7 x 50 = 850
        memset(&r, 0, sizeof(r)); r.from_rest = 255u;
        in.erps = 50; in.erps_f = 50; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_max_hi == 100 && r.dq_max_lo == 0, "M37: 50 erps not in the high band (%d / %d)", r.dq_max_lo, r.dq_max_hi);
        memset(&r, 0, sizeof(r)); r.from_rest = 255u;
        in.erps = 120; in.erps_f = 49; in.id = 0; tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, 1, 0, 0, 500);
        CHECK(r.dq_max_lo > 0 && r.dq_max_hi == 0, "M37: the band not by the smaller speed (hall 120, filtered 49: %d / %d)", r.dq_max_lo, r.dq_max_hi);
        // after the cranks: > 250 ms, the cadence reading 0, the longest; not with the brake, out of the riding modes or without a demand
        fresh_law(&s, 1); memset(&r, 0, sizeof(r)); in = base_in();
        tq_ped_step(&r, &s, &in, 1, 1250u, 1000u, 500u);
        CHECK(r.dem_still == 0 && r.hold_max == 250u, "M37: 250 ms counted as still (%u) or hold %u", r.dem_still, r.hold_max);
        tq_ped_step(&r, &s, &in, 1, 1251u, 1000u, 0u);
        CHECK(r.dem_still == 1u && r.dem_cad0 == 1u && r.hold_max == 251u, "M37: 251 ms with the reading 0: %u %u %u", r.dem_still, r.dem_cad0, r.hold_max);
        tq_ped_step(&r, &s, &in, 1, 1100u, 1000u, 500u);
        CHECK(r.hold_max == 251u && r.dem_still == 1u, "M37: hold_max not the largest");
        in.brake = 1; tq_ped_step(&r, &s, &in, 1, 9000u, 1000u, 0u); in.brake = 0;
        in.mode_ok = 0; tq_ped_step(&r, &s, &in, 1, 9000u, 1000u, 0u); in.mode_ok = 1;
        in.ped_dem = 0; tq_ped_step(&r, &s, &in, 1, 9000u, 1000u, 0u); in.ped_dem = 900;
        CHECK(r.dem_still == 1u && r.dem_cad0 == 1u && r.hold_max == 251u && r.passes == 6u, "M37: counted with the brake, out of the riding modes or without a demand");
        // M37 review M2: free_still - the chances: 251 ms and the pass without a demand count; 250 ms, 150 ms, the brake and
        // out of the riding modes do not
        CHECK(r.free_still == 2u, "M37 M2: free_still %u (want 2: the 251 ms pass and the pass without a demand)", r.free_still);
        in.ped_dem = 0; r.free_still = 65535u; tq_ped_step(&r, &s, &in, 1, 9000u, 1000u, 500u); in.ped_dem = 900;
        CHECK(r.free_still == 65535u, "M37 M2: free_still wrapped");
        r.free_still = 0u;
        tq_ped_step(&r, &s, &in, 1, 5u, 0xFFFFFF00u, 500u);                                  // the ms counter wrapped: 261 ms
        CHECK(r.hold_max == 261u, "M37: the wrap of the ms counter (%u)", r.hold_max);
        tq_ped_step(&r, &s, &in, 1, 200000u, 0u, 500u);
        CHECK(r.hold_max == 65535u, "M37: hold_max not stopped at 65535 (%u)", r.hold_max);
        r.dem_still = 65535u; r.dem_cad0 = 65535u; tq_ped_step(&r, &s, &in, 1, 200000u, 0u, 0u);
        CHECK(r.dem_still == 65535u && r.dem_cad0 == 65535u, "M37: the 16-bit counters wrapped");
        // random passes: the record against a model of the rule written out here, and against the law's own counters
        long n = 0, bad = 0;
        for (int run = 0; run < 400; run++) {
            fresh_law(&s, (uint8_t) ((rnd() & 1u) ? 1u : 3u)); memset(&r, 0, sizeof(r));
            uint32_t m_passes = 0, m_in = 0, m_down = 0, m_bind = 0, m_over = 0, m_still = 0, m_cad0 = 0, m_hold = 0, m_rest = 0, m_free = 0;
            int32_t m_lo = 0, m_hi = 0;
            uint32_t now = rnd(), edge = now;
            for (int i = 0; i < 2000; i++) {
                in = base_in();
                in.erps = (rnd() % 16u == 0u) ? 0u : rnd() % 260u; in.erps_f = in.erps + rnd() % 20u - 10u;
                if (in.erps_f > 60000u) in.erps_f = 0;
                in.iq = (int16_t) (rnd() % 9000u - 500); in.id = (int16_t) (rnd() % 2000u - 1000);
                in.fresh = (rnd() % 8u) != 0u; in.brake = (rnd() % 16u) == 0u; in.mode_ok = (rnd() % 16u) != 0u;
                in.thr_cmd = (rnd() % 8u) == 0u; in.thr_raw = rnd() % 1024u; in.duty_top = (rnd() % 8u) != 0u;
                in.ped_dem = (rnd() % 4u == 0u) ? 0u : rnd() % 1000u;
                now += 5u; if (rnd() % 8u == 0u) edge = now - rnd() % 400u; else if (rnd() % 64u == 0u) edge = now - rnd() % 70000u;
                uint32_t cad = (rnd() % 8u == 0u) ? 0u : 300u;
                uint32_t md = tq_lim_mode(&s);
                tq_lim_step(&s, &in); tq_ped_step(&r, &s, &in, md, now, edge, cad);
                // the model
                m_passes++;
                m_rest = (in.erps == 0u) ? 0u : ((m_rest < 255u) ? m_rest + 1u : 255u);
                if ((s.flags & TQ_LIM_F_IN_FORCE) && !in.thr_cmd) {
                    m_in++; if (s.step < 0) m_down++; if (s.step < (int32_t) in.up_step) m_bind++;
                    if (in.fresh && m_rest >= 200u) {
                        int32_t d = (int32_t) s.q / 8 - (int32_t) s.level_used;
                        uint32_t e = (in.erps_f < in.erps) ? in.erps_f : in.erps;
                        if (e < 50u) { if (d > m_lo) m_lo = d; } else { if (d > m_hi) m_hi = d; }
                        if (d > 100) m_over++;
                    }
                }
                if (!in.brake && in.mode_ok && (now - edge > 250u)) m_free++;          // M37 review M2
                if (in.ped_dem && !in.brake && in.mode_ok) {
                    uint32_t since = now - edge;
                    if (since > 250u) m_still++;
                    if (cad == 0u) m_cad0++;
                    if (since > m_hold) m_hold = (since > 65535u) ? 65535u : since;
                }
                n++;
            }
            if (r.passes != m_passes || r.ped_in != m_in || r.ped_down != m_down || r.ped_bind != m_bind || r.dq_over != m_over
                    || r.dq_max_lo != m_lo || r.dq_max_hi != m_hi || r.dem_still != (m_still > 65535u ? 65535u : m_still)
                    || r.dem_cad0 != (m_cad0 > 65535u ? 65535u : m_cad0) || r.hold_max != m_hold
                    || r.free_still != (m_free > 65535u ? 65535u : m_free)
                    || r.ped_in > s.in_force || r.ped_down > s.down || r.ped_bind > s.bind) bad++;
        }
        CHECK(bad == 0, "M37: the pedal record differs from the model in %ld of 400 runs", bad);
        printf("  M37 commit 2 (the pedal leg's record): modes 1 / 3 only; the overshoot from the 200th pass after rest, \"more\n"
               "  than 100\", fresh means only, two bands, the capped demand as used; the lever's passes not counted; after the\n"
               "  cranks: > 250 ms, the reading 0, the longest (the ms wrap, 65535); not with the brake, out of the riding modes or\n"
               "  without a demand; %ld random passes equal to the model and within the law's own counters\n"
               "  M37 review M2 / m6: free_still (no brake, a riding mode, > 250 ms, demand or not; 65535); no overshoot without a\n"
               "  fresh mean (the level fell, q kept); the bands by the smaller speed, 50 erps in the high band\n", n);
    }

    if (failures) { printf("tq_test: %d failures\n", failures); return 1; }
    printf("tq_test: ALL OK (0 failures)\n");
    return 0;
}
