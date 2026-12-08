// SPDX-License-Identifier: GPL-3.0-only
/*
 * M37 commit 3: the k sums (ksum.h) on the host. M37 commit 4: the freeze. Rows for each gate and the settle rule, the extremes of every input,
 * then random passes against a model written out here (not ksum_step), in 128-bit-safe arithmetic (long double is not
 * used: the model's sums are plain int64 / uint64 over passes whose bounds the header states).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "ksum.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static ksum_in_t good(void)
{
    ksum_in_t in;
    memset(&in, 0, sizeof(in));
    in.id = -80; in.iq = 4000; in.erps = 150; in.volt = 590; in.batt = 60; in.target = 0;
    in.enabled = 1; in.fresh = 1; in.rel_flags = 0; in.tq_flags = 0;
    return in;
}

// the model: the same rules, written out as the specification reads (ksum.h, the hub's second look)
typedef struct { uint64_t s_in, s_cu; int64_t s_em, s_rel; uint32_t n, batt, erps, settle; int tgt, left; } model_t;
static void model(model_t *m, const ksum_in_t *in)
{
    int t = in->target;
    if (abs(t - m->tgt) >= 3) { m->tgt = t; m->left = 100; }     // a change of more than 2 steps: this pass and 99 more
    int settling = m->left > 0;
    if (m->left > 0) m->left--;
    int ok = in->enabled && in->fresh && in->erps >= 60 && in->erps <= 219 && in->batt >= 31
             && (in->rel_flags & 1) == 0 && (in->rel_flags & 2) == 0 && (in->tq_flags & 0x80) == 0;
    if (!ok) return;
    if (settling) { m->settle++; return; }
    long cd = in->id / 8 - ((in->id < 0) && (in->id % 8) ? 1 : 0);    // floor division (= the arithmetic shift)
    long cq = in->iq / 8 - ((in->iq < 0) && (in->iq % 8) ? 1 : 0);
    long p = cd * cq;
    long pr = p / 4096 - ((p < 0) && (p % 4096) ? 1 : 0);
    m->s_in += (uint64_t) in->batt * in->volt;
    m->s_em += (int64_t) in->erps * cq;
    m->s_cu += (uint64_t) (cd * cd + cq * cq);
    m->s_rel += (int64_t) in->erps * pr;
    m->n++; m->batt += in->batt; m->erps += in->erps;
}
static int same(const ksum_t *k, const model_t *m)
{
    return k->s_in == m->s_in && k->s_em == m->s_em && k->s_cu == m->s_cu && k->s_rel == m->s_rel && k->n == m->n
        && k->batt == m->batt && k->erps == m->erps && k->settle == m->settle && k->tgt == (uint8_t) m->tgt && k->wait == (uint8_t) m->left;
}

int main(void)
{
    ksum_t k;
    ksum_in_t in;

    // ---- one good pass: every sum
    memset(&k, 0, sizeof(k));
    in = good();
    ksum_step(&k, &in);
    CHECK(k.n == 1 && k.s_in == 60u * 590u && k.s_em == 150 * 500 && k.s_cu == 100u + 250000u && k.s_rel == 150 * ((-10 * 500) >> 12)
          && k.batt == 60u && k.erps == 150u && k.settle == 0u, "one pass: n %u s_in %llu s_em %lld s_cu %llu s_rel %lld",
          k.n, (unsigned long long) k.s_in, (long long) k.s_em, (unsigned long long) k.s_cu, (long long) k.s_rel);
    CHECK(k.s_rel == -300, "s_rel: (-5000 >> 12) = -2 (arithmetic), x 150 = -300, got %lld", (long long) k.s_rel);

    // ---- each gate alone keeps a pass out (and counts nothing, not even settle)
    struct { const char *what; ksum_in_t in; } rows[16];
    int nr = 0;
#define ROW(w, field, v) do { rows[nr].what = w; rows[nr].in = good(); rows[nr].in.field = v; nr++; } while (0)
    ROW("drive off", enabled, 0);
    ROW("not fresh", fresh, 0);
    ROW("erps 59", erps, 59);
    ROW("erps 220", erps, 220);
    ROW("erps 0", erps, 0);
    ROW("battery 30", batt, 30);
    ROW("R zone", rel_flags, 0x01);
    ROW("R active", rel_flags, 0x02);
    ROW("the law acting", tq_flags, 0x80);
    for (int r = 0; r < nr; r++) {
        memset(&k, 0, sizeof(k));
        ksum_step(&k, &rows[r].in);
        CHECK(k.n == 0 && k.s_in == 0 && k.s_em == 0 && k.s_cu == 0 && k.s_rel == 0 && k.batt == 0 && k.erps == 0 && k.settle == 0,
              "gate \"%s\": a pass was counted", rows[r].what);
    }
    // ... and the edges just inside
    {
        ksum_in_t e[4] = { good(), good(), good(), good() };
        e[0].erps = 60; e[1].erps = 219; e[2].batt = 31;
        e[3].rel_flags = 0xFC; e[3].tq_flags = 0x7F;      // R's other flags (FALL, FLOOR, GAVE_UP, LEFT, SESSION_OFF) and the law's others
        for (int i = 0; i < 4; i++) {
            memset(&k, 0, sizeof(k));
            ksum_step(&k, &e[i]);
            CHECK(k.n == 1, "edge %d inside the gates not summed", i);
        }
    }

    // ---- settle: a change of 3 steps gates out this pass and 99 more; 2 steps does not; the reference is the target
    // the last settle started at (a slow drift of 1 step a pass settles every 3rd step)
    memset(&k, 0, sizeof(k));
    in = good();
    in.target = 2;
    ksum_step(&k, &in);
    CHECK(k.n == 1 && k.settle == 0 && k.tgt == 0 && k.wait == 0, "a target 2 steps from 0 does not settle");
    in.target = 3;
    for (int i = 0; i < 100; i++) ksum_step(&k, &in);
    CHECK(k.n == 1 && k.settle == 100 && k.tgt == 3 && k.wait == 0, "3 steps: 100 passes settled (n %u settle %u wait %u)", k.n, k.settle, k.wait);
    ksum_step(&k, &in);
    CHECK(k.n == 2 && k.settle == 100, "the 101st pass after the change is summed");
    in.target = 0;                  // down by 3
    ksum_step(&k, &in);
    CHECK(k.settle == 101 && k.tgt == 0 && k.wait == 99, "down 3 steps settles too");
    in.target = 255;                // a new change while settling restarts the 100
    ksum_step(&k, &in);
    CHECK(k.settle == 102 && k.tgt == 255 && k.wait == 99, "a change while settling restarts it");
    // settling runs even while every other gate is shut: it is spent at a standstill
    in.enabled = 0;
    for (int i = 0; i < 99; i++) ksum_step(&k, &in);
    in.enabled = 1;
    ksum_step(&k, &in);
    CHECK(k.settle == 102 && k.n == 3 && k.wait == 0, "settling is spent with the drive off (settle %u n %u wait %u)", k.settle, k.n, k.wait);

    // ---- extremes: the largest magnitudes a pass can bring, many passes, no overflow and exact
    memset(&k, 0, sizeof(k));
    in = good();
    in.id = -32768; in.iq = 32767; in.erps = 219; in.volt = 1023; in.batt = 255;
    for (int i = 0; i < 1000; i++) ksum_step(&k, &in);
    CHECK(k.s_cu == 1000ull * (4096ull * 4096ull + 4095ull * 4095ull), "extreme s_cu %llu", (unsigned long long) k.s_cu);
    CHECK(k.s_em == 1000ll * 219 * 4095, "extreme s_em %lld", (long long) k.s_em);
    CHECK(k.s_rel == 1000ll * 219 * ((-4096 * 4095) >> 12), "extreme s_rel %lld", (long long) k.s_rel);
    CHECK(k.s_in == 1000ull * 255 * 1023, "extreme s_in");
    in.id = -32768; in.iq = -32768;
    memset(&k, 0, sizeof(k));
    ksum_step(&k, &in);
    CHECK(k.s_cu == 2ull * 4096 * 4096 && k.s_em == -219ll * 4096 && k.s_rel == 219ll * 4096, "both at -32768: s_cu %llu s_em %lld s_rel %lld",
          (unsigned long long) k.s_cu, (long long) k.s_em, (long long) k.s_rel);

    // ---- M37 commit 4: frozen (a display Save ended the part): nothing changes any more, not the settle either
    {
        memset(&k, 0, sizeof(k));
        in = good();
        ksum_step(&k, &in);
        k.frozen = 1u;
        ksum_t before = k;
        ksum_in_t f[3] = { good(), good(), good() };
        f[1].target = 200;              // a target change: no settle while frozen
        f[2].enabled = 0;
        for (int i = 0; i < 300; i++) ksum_step(&k, &f[i % 3]);
        CHECK(!memcmp(&k, &before, sizeof(k)), "frozen: a pass changed the record (n %u settle %u tgt %u wait %u)", k.n, k.settle, k.tgt, k.wait);
        k.frozen = 0u;
        ksum_step(&k, &f[0]);
        CHECK(k.n == 2u, "unfrozen again: summed (the host's view; the firmware never clears it in a power-on)");
    }

    // ---- random passes against the model
    srand(3701);
    long long agree = 0;
    for (int run = 0; run < 400 && fails == 0; run++) {
        memset(&k, 0, sizeof(k));
        model_t m;
        memset(&m, 0, sizeof(m));
        int tgt = rand() & 255;
        for (int p = 0; p < 2000; p++) {
            ksum_in_t r;
            memset(&r, 0, sizeof(r));
            r.id = (int16_t) ((rand() & 1) ? (rand() % 65536) - 32768 : (rand() % 2001) - 1000);
            r.iq = (int16_t) ((rand() & 1) ? (rand() % 65536) - 32768 : (rand() % 8001) - 1000);
            r.erps = (uint16_t) ((rand() % 4) ? 40 + rand() % 200 : rand() % 1024);
            r.volt = (uint16_t) (rand() % 1024);
            r.batt = (uint8_t) ((rand() % 4) ? 25 + rand() % 40 : rand() % 256);
            if (rand() % 10 == 0) tgt = (tgt + (rand() % 9) - 4) & 255;      // small and large target moves
            if (rand() % 200 == 0) tgt = rand() & 255;
            r.target = (uint8_t) tgt;
            r.enabled = (uint8_t) ((rand() % 20) != 0);
            r.fresh = (uint8_t) ((rand() % 10) != 0);
            r.rel_flags = (uint8_t) ((rand() % 15) ? (rand() & 0xFC) : (rand() & 0xFF));
            r.tq_flags = (uint8_t) ((rand() % 15) ? (rand() & 0x7F) : (rand() & 0xFF));
            ksum_step(&k, &r);
            model(&m, &r);
            if (!same(&k, &m)) {
                CHECK(0, "random run %d pass %d: ksum_step and the model differ (n %u / %u, settle %u / %u)", run, p, k.n, m.n, k.settle, m.settle);
                break;
            }
            agree++;
        }
    }
    printf("ksum_test (M37 commit 3): the gates, the settle rule, the extremes, %lld random passes against the model: %s\n",
           agree, fails ? "FAILED" : "ALL OK");
    return fails ? 1 : 0;
}
