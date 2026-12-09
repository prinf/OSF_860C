// SPDX-License-Identifier: GPL-3.0-only
/*
 * M48: the torque recorder (tq_rec.h has the formats and the rules). Linked into build 473 (VARIANT=reg-rel-tqrec)
 * alone (the Makefile leaves it out of every other image); tools/diag/tqrec_test.c runs this file on the host against a
 * simulated flash.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <stddef.h>
#include <string.h>
#include "diag_store.h"     // DIAG_FLASH_PTR, diag_flash_page, diag_crc, DIAG_SAVE_PAGE_GAP_MS
#include "tq_rec.h"
#ifndef DIAG_BUILD_ID
#define DIAG_BUILD_ID 473
#endif

tqrec_t tqrec;
tqrec_area_t tqrec_a;
#define A (&tqrec_a)
#ifdef DIAG_HOST
uint8_t tqrec_ring[TQREC_RING_BYTES];
#else
uint8_t tqrec_ring[TQREC_RING_BYTES] __attribute__((section(".l2_ram"), aligned(8)));     // NOLOAD (linker.ld)
#endif
static uint8_t tqrec_buf[256] __attribute__((aligned(4)));     // the page being written
// the code pages (tq_rec.h): the cold functions in linker.ld's .tqrec_code at TQREC_CODE_BASE
#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
#endif
// the erase mailbox's poll: at the end of .text (linker.ld's .tqrec_tail), behind the identity string, because the
// code pages are full (473 only)
#ifdef DIAG_HOST
#define TQREC_TAIL
#else
#define TQREC_TAIL __attribute__((section(".tqrec_tail")))
#endif
volatile uint16_t tqrec_q[TQREC_Q];
volatile uint8_t tqrec_qb[TQREC_Q];
volatile uint8_t tqrec_qw, tqrec_qr, tqrec_qlost;

// the bytes a ring part holds at most: RAW's halves, else the kind's ring
static const uint16_t tqrec_caps[4] = { 0, TQREC_STROKES_CAP, TQREC_RAW_HALF, TQREC_EDGES_CAP };
#define tqrec_cap() ((uint32_t) tqrec_caps[tqrec.kind])

// the segment's byte at o (0 = its oldest): part 0 (RAW: half A), then part 1 (RAW: half B, at TQREC_RAW_HALF)
static uint32_t tqrec_seg(uint32_t o)
{
    tqrec_t *r = &tqrec;
    uint32_t c = tqrec_cap(), h = 0;
    if (o >= r->n[0]) { o -= r->n[0]; h = 1u; }
    o += r->w[h] + c - r->n[h];
    while (o >= c) o -= c;
    return tqrec_ring[h * TQREC_RAW_HALF + o];
}

// EDGES: the size of the record at the segment's start (a status 5, any other 4)
static uint32_t tqrec_rsz(uint32_t c) { return (c == 0u) ? 5u : 4u; }

// the segment's oldest unit dropped (STROKES a period, RAW 2 B of half A, else of half B, EDGES a whole record)
static void tqrec_drop(void)
{
    tqrec_t *r = &tqrec;
    if (r->kind == TQREC_EDGES) {
        uint32_t c = tqrec_seg(0);
        if ((c != 0u) && (c != 0xFFu)) r->held_ms -= c;
        r->n[0] = (uint16_t) (r->n[0] - tqrec_rsz(c));
    } else if (r->kind == TQREC_STROKES) {
        r->n[0] = (uint16_t) (r->n[0] - TQREC_PERIOD);
    } else {
        r->n[r->n[0] ? 0 : 1] -= 2u;
    }
}

// =====================================================================================
// the ms's formatting (the main loop, from the queue SysTick fills)
// =====================================================================================
// q / 4, erps / 2, the target (tqrec_status_vals) into p[0 ... 2]
static void tqrec_vals(uint8_t *p)
{
    uint32_t v = tqrec_status_vals();
    p[0] = (uint8_t) v;
    p[1] = (uint8_t) (v >> 8);
    p[2] = (uint8_t) (v >> 16);
}

// EDGES: one record of 4 B (+1 when b[0] = 0: the status); the oldest whole records go first when the ring is full
static void tqrec_put(uint8_t *b)
{
    tqrec_t *r = &tqrec;
    uint32_t len = tqrec_rsz(b[0]);
    while (r->n[0] + len > TQREC_EDGES_CAP) { tqrec_drop(); r->wrapped = 1u; }
    uint32_t w = r->w[0];
    for (uint32_t i = 0; i < len; i++) {
        tqrec_ring[w] = b[i];
        if (++w >= TQREC_EDGES_CAP) w = 0;
    }
    r->w[0] = (uint16_t) w;
    r->n[0] = (uint16_t) (r->n[0] + len);
}

// EDGES: a 0xFF record (a reset 1 back / 2 timeout, the brake 3 on / 4 off) while an interval is open
static void tqrec_mark(tqrec_t *r, uint32_t why, uint32_t t8)
{
    uint8_t b[4] = { 0xFFu, (uint8_t) why, (uint8_t) t8, (uint8_t) (r->dt >> 2) };
    tqrec_put(b);
}

static void tqrec_edges(tqrec_t *r, uint32_t t8, uint32_t ev)
{
    uint32_t brk = (ev & TQREC_EV_BRAKE) ? 1u : 0u;
    if (r->open) {
        if (r->dt < 254u) { r->dt++; r->sum = (uint16_t) (r->sum + t8); }
        if (t8 < r->mn) r->mn = (uint8_t) t8;
        if (brk != r->brk) { r->brk = (uint8_t) brk; tqrec_mark(r, 4u - brk, t8); }
        if (ev & TQREC_EV_RESET) { tqrec_mark(r, (ev & TQREC_EV_BACK) ? 1u : 2u, t8); r->open = 0; }
    }
    if (ev & TQREC_EV_RESET) { r->eidx = 0; r->turns = 0; return; }
    if (!(ev & TQREC_EV_EDGE)) return;
    if (r->open) {
        // the mean: 8 steps of the long division (sum <= 254 * 255, 1 <= dt <= 254: no divide unit)
        uint32_t s = r->sum, q = 0;
        for (int32_t i = 7; i >= 0; i--) {
            if (s >= ((uint32_t) r->dt << i)) { s -= (uint32_t) r->dt << i; q |= 1u << i; }
        }
        uint8_t b[5] = { r->dt, (r->smp_w != r->smp_seen) ? r->smp_val : 0xFFu, (uint8_t) q, r->mn };
        tqrec_put(b);
        r->held_ms += r->dt;
        if (++r->eidx >= 20u) {
            r->eidx = 0;
            r->turns++;
            b[0] = 0u;
            b[1] = (uint8_t) ((r->turns & 0x1Fu) | (brk << 5));
            tqrec_vals(&b[2]);
            tqrec_put(b);
        }
    }
    r->open = 1u;
    r->sum = 0;
    r->dt = 0;
    r->mn = 255u;
    r->brk = (uint8_t) brk;
    r->smp_seen = r->smp_w;
}

// STROKES: the slot of the pause window (pw + k periods, round the ring)
static uint32_t tqrec_slot(uint32_t k)
{
    uint32_t w = tqrec.pw + k * TQREC_PERIOD;
    return (w >= TQREC_STROKES_CAP) ? w - TQREC_STROKES_CAP : w;
}

// STROKES: n periods more in the segment (at most the whole ring: then it went round)
static void tqrec_grow(uint32_t k)
{
    uint32_t n = tqrec.n[0] + k * TQREC_PERIOD;
    if (n > TQREC_STROKES_CAP) { n = TQREC_STROKES_CAP; tqrec.wrapped = 1u; }
    tqrec.n[0] = (uint16_t) n;
}

static void tqrec_strokes(tqrec_t *r, uint32_t t8, uint32_t ev)
{
    uint32_t m = r->ms10, e = r->eidx;
    r->sum = (uint16_t) (r->sum + t8);
    r->wfl |= (uint8_t) ev;
    if (ev & TQREC_EV_EDGE) {
        if (r->edge_ms == 15u) r->edge_ms = (uint8_t) m;
        if (++e >= 20u) e = 0;
        r->resume = 1u;
    }
    if (ev & TQREC_EV_RESET) e = 0;
    r->eidx = (uint8_t) e;
    if (!r->still) r->resume = 1u;
    r->ms10 = (uint8_t) ++m;
    if (m < 10u) return;
    // the 10 ms word
    uint32_t po = r->po;
    uint8_t *p = &tqrec_ring[r->w[0]];
    p[po] = (uint8_t) ((r->sum * 6554u) >> 16);        // sum / 10 (sum <= 2550: exact)
    p[po + 1u] = (uint8_t) (r->edge_ms | ((e & 3u) << 4) | ((r->wfl & (TQREC_EV_RESET | TQREC_EV_BRAKE)) << 5));
    r->sum = 0;
    r->ms10 = 0;
    r->edge_ms = 15u;
    r->wfl = 0;
    po += 2u;
    r->po = (uint8_t) po;
    if (po < 20u) return;
    r->po = 0;
    // the status: the period is complete
    uint32_t lw = r->live_w, cnt = (uint8_t) (lw - r->live_r);
    if (cnt > 4u) cnt = 4u;
    r->live_r = (uint8_t) lw;
    p[20] = (uint8_t) (e | (cnt << 5));
    tqrec_vals(&p[21]);
    for (uint32_t i = 0; i < 4u; i++) p[24u + i] = (i < cnt) ? r->live[(lw - cnt + i) & 7u] : 0xFFu;
    // where the next period goes: slot s of the window from pw (not paused: the period after this one)
    uint32_t k = 0, s, was = r->paused;
    if (!was) {
        r->pw = r->w[0];
        k = s = 1u;
        r->pwin = 0;
        r->pfull = 0;
        r->still_per = r->resume ? 0u : (uint8_t) (r->still_per + 1u);
        if (r->still_per >= TQREC_PAUSE_AFTER) r->paused = 1u;
    } else if (r->resume) {
        // the window ends with this period: in time order from (pwin + 1) when it went round (the main loop turns it)
        k = r->pwin + 1u;
        if (r->pfull) { r->rot_base = r->pw; r->rot_k = (uint8_t) k; r->rot = (k < TQREC_WINDOW); k = TQREC_WINDOW; }
        s = k;
        r->paused = 0;
        r->still_per = 0;
    } else {
        if (++r->pwin >= TQREC_WINDOW) { r->pwin = 0; r->pfull = 1u; }
        s = r->pwin;
    }
    tqrec_grow(k);
    r->w[0] = (uint16_t) tqrec_slot(s);
    if (!was || !r->paused) r->pw = r->w[0];
    r->resume = 0;
}

// SysTick: the ms queued; a full queue keeps nothing and says so (the main loop marks the segment lost)
void tqrec_tick(uint16_t raw12, uint8_t ev)
{
    uint32_t w = tqrec_qw;
    if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) { tqrec_qlost = 1u; return; }
    tqrec_q[w & (TQREC_Q - 1u)] = raw12;
    tqrec_qb[w & (TQREC_Q - 1u)] = ev;
    tqrec_qw = (uint8_t) (w + 1u);
}

static void tqrec_ms(uint16_t raw12, uint8_t ev)
{
    tqrec_t *r = &tqrec;
    if (r->hold || !r->go) return;
    uint32_t k = r->kind;
    if (k == TQREC_RAW) {
        // half B while the cadence is above 0, half A at a standstill, else nothing
        uint32_t h = (ev & TQREC_EV_CAD) ? 1u : 0u;
        if (!h && !r->still) return;
        uint32_t w = r->w[h];
        uint8_t *p = &tqrec_ring[h * TQREC_RAW_HALF + w];
        p[0] = (uint8_t) raw12;
        p[1] = (uint8_t) ((raw12 >> 8) | ((ev & 7u) << 4) | (h << 7));
        w += 2u;
        r->w[h] = (uint16_t) ((w >= TQREC_RAW_HALF) ? 0u : w);
        if (r->n[h] < TQREC_RAW_HALF) r->n[h] = (uint16_t) (r->n[h] + 2u);
        else r->wrapped = 1u;
        return;
    }
    int32_t d = (int32_t) (raw12 >> 2) - (int32_t) r->base;
    uint32_t t8 = (d < 0) ? 0u : ((d > 255) ? 255u : (uint32_t) d);
    if (k == TQREC_STROKES) tqrec_strokes(r, t8, ev);
    else tqrec_edges(r, t8, ev);
}

// =====================================================================================
// the main loop
// =====================================================================================
// (the norms are clamped to ADC_TORQUE_SENSOR_RANGE_TARGET, 160, where they are computed)
void tqrec_stage_sample(uint16_t norm)
{
    tqrec.smp_val = (uint8_t) norm;
    tqrec.smp_w++;
}

void tqrec_stage_live(uint16_t norm)
{
    uint32_t w = tqrec.live_w;
    tqrec.live[w & 7u] = (uint8_t) norm;
    tqrec.live_w = (uint8_t) (w + 1u);
}

// the ring empty, in the armed kind (nothing is formatted meanwhile: frozen, or the main loop itself). STROKES
// starts paused (its window at 0)
static void tqrec_empty(void)
{
    tqrec_t *r = &tqrec;
    memset(r, 0, offsetof(tqrec_t, kind));
    memset(&r->w, 0, offsetof(tqrec_t, base) - offsetof(tqrec_t, w));
    r->held_ms = 0;
    r->edge_ms = 15u;
    r->paused = 1u;
    r->mn = 255u;
    r->smp_seen = r->smp_w;
    r->live_r = r->live_w;
}

static uint32_t tqrec_pages(uint32_t len) { return (len + TQREC_HDR + 255u) >> 8; }
#define TQREC_PAGE(p) (TQREC_AREA_BASE + (uint32_t) (p) * 256u)
#define TQREC_HPTR(p) ((const tqrec_hdr_t *) (const void *) DIAG_FLASH_PTR(TQREC_PAGE(p)))

// THE guard (hub condition (i), 2026-12-09): every page operation of the recorder comes here, and it refuses every
// address outside [TQREC_AREA_BASE, TQREC_AREA_END) = [0x1000C400, 0x10010200) - the code pages below, the ride
// summary above. diag_flash_page's own range (0x1000BC00 ... 0x10010FFF) is wider: the recorder never calls it directly
uint8_t tqrec_flash(uint32_t addr, const uint32_t *src)
{
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) return 0u;
    return diag_flash_page(addr, src) ? 1u : 0u;
}

// a crc over flash (with the double-bit error check): header bytes 0 ... n1 - 1, then n2 bytes from b
static uint32_t tqrec_crc_ok(const uint8_t *a, uint32_t n1, const uint8_t *b, uint32_t n2, uint32_t want)
{
    diag_flash_read_begin();
    uint32_t c = diag_crc(diag_crc(0xFFFF, a, (uint16_t) n1), b, (uint16_t) n2);
    return diag_flash_read_ok() && (c == want);
}

// the area page: erased = an empty area (its epoch: one above every one in the old headers); valid = the epoch; else
// not ready
static void tqrec_boot_area(void)
{
    const uint8_t *ap = DIAG_FLASH_PTR(TQREC_AREA_BASE);
    const uint16_t *a16 = (const uint16_t *) (const void *) ap;
    uint32_t i = 0, e = 0;
    while ((i < 256u) && (ap[i] == 0xFFu)) i++;
    A->area = TQREC_EMPTY;
    if (i == 256u) {
        for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {
            const tqrec_hdr_t *h = TQREC_HPTR(p);
            if ((h->magic == TQREC_BLOCK_MAGIC) && (h->epoch > e)) e = h->epoch;
        }
        e = (e + 1u) & 0xFFFFu;        // above 0xFFFF: 1, not 0 (review F9; 0 is no epoch)
    } else {
        A->area = TQREC_NOT_READY;
        if ((*(const uint32_t *) (const void *) ap != TQREC_AREA_MAGIC)
                || !tqrec_crc_ok(ap, TQREC_AREA_CRC, ap, 0, a16[TQREC_AREA_CRC / 2u])) return;
        e = a16[TQREC_A_EPOCH / 2u];
        A->area = TQREC_VALID;
    }
    A->epoch = (uint16_t) (e ? e : 1u);
}

void tqrec_boot(void)
{
    tqrec_t *r = &tqrec;
    r->kind = TQREC_STROKES;
    tqrec_empty();
    A->next = 1u;
    A->blocks = 0;
    A->last_res = TQREC_RES_NONE;
    A->last_len = 0;
    tqrec_boot_area();
    // the walk (a valid area): each block of this epoch, the next in sequence, whole in the area, its crc
    for (uint32_t p = 1u; (A->area == TQREC_VALID) && (p < TQREC_AREA_PAGES); p = A->next) {
        const tqrec_hdr_t *h = TQREC_HPTR(p);
        uint32_t np = tqrec_pages(h->len);
        if ((h->magic != TQREC_BLOCK_MAGIC) || (h->epoch != A->epoch) || (h->seq != A->blocks + 1u)
                || ((uint32_t) (h->kind - 1u) > 2u) || (p + np > TQREC_AREA_PAGES)
                || !tqrec_crc_ok((const uint8_t *) h, TQREC_H_CRC, (const uint8_t *) h + TQREC_HDR, h->len, h->crc)) return;
        A->last_len = h->dur;
        A->blocks++;
        A->next = (uint8_t) (p + np);
    }
}

// put the pause window in time order: rotated left by k periods (three reversals, round the ring)
static void tqrec_rev(uint32_t a, uint32_t b)
{
    while (a + 1u < b) {
        b--;
        uint32_t i = a + tqrec.rot_base, j = b + tqrec.rot_base;
        if (i >= TQREC_STROKES_CAP) i -= TQREC_STROKES_CAP;
        if (j >= TQREC_STROKES_CAP) j -= TQREC_STROKES_CAP;
        uint8_t t = tqrec_ring[i]; tqrec_ring[i] = tqrec_ring[j]; tqrec_ring[j] = t;
        a++;
    }
}
static void tqrec_rotate(void)
{
    uint32_t m = tqrec.rot_k * TQREC_PERIOD, all = TQREC_WINDOW * TQREC_PERIOD;
    tqrec_rev(0, m);
    tqrec_rev(m, all);
    tqrec_rev(0, all);
    tqrec.rot = 0;
}

void tqrec_main(uint8_t still)
{
    tqrec_t *r = &tqrec;
    r->still = still;
    if (!r->go) {
        tqrec_hdr_t h;
        if (tqrec_app_values(&h)) {
            r->base = (uint16_t) ((h.off_clamp > 16u) ? (h.off_clamp - 16u) : 0u);
            r->go = 1u;
        }
    }
    // the queue: a full one marks the segment (a ms of a Save's freeze, or before the boot zero, was not to be kept)
    if (tqrec_qlost) {
        tqrec_qlost = 0;
        if (r->go && !r->hold) r->lost = 1u;
    }
    while (tqrec_qr != tqrec_qw) {
        uint32_t i = tqrec_qr & (TQREC_Q - 1u);
        tqrec_ms(tqrec_q[i], tqrec_qb[i]);
        tqrec_qr = (uint8_t) (tqrec_qr + 1u);
    }
    // the ring goes on behind the window (it reaches it again only after the whole ring, 29 s)
    if (r->rot) tqrec_rotate();
}

TQREC_CODE uint8_t tqrec_unsaved(void)
{
    return (tqrec.n[0] | tqrec.n[1]) ? 1u : 0u;
}

static uint32_t tqrec_free(void)
{
    return (A->area == TQREC_VALID) ? (uint32_t) (TQREC_AREA_PAGES - A->next)
         : ((A->area == TQREC_EMPTY) ? TQREC_AREA_PAGES - 1u : 0u);
}

TQREC_CODE uint8_t tqrec_fits(void)
{
    return tqrec_free() ? 1u : 0u;
}

TQREC_CODE void tqrec_arm(uint8_t kind)
{
    if (kind == tqrec.kind) return;         // the armed kind again: nothing
    tqrec.hold = 1u;
    tqrec.kind = kind;
    tqrec_empty();
    tqrec.hold = 0;
}

TQREC_CODE void tqrec_save_start(uint32_t now_ms, uint16_t session)
{
    tqrec_t *r = &tqrec;
    uint32_t k = r->kind;
    r->hold = 1u;
    if (k == TQREC_STROKES) {
        if (r->rot) tqrec_rotate();
        // review F2: a FAILED Save gives the segment back as it was (tqrec_done): n[0] before the window and the cut;
        // a window that went round stays one, now in time order (its newest period, the one being written, in slot 9)
        A->sv_n0 = r->n[0];
        A->sv_undo = (uint8_t) (1u | ((r->paused & r->pfull) << 1));
        if (r->paused) {
            // the window's complete periods (the one being written, and when the window went round its oldest, not)
            uint32_t c = r->pwin;
            if (r->pfull) {
                c = TQREC_WINDOW - 1u;
                r->rot_base = r->pw;
                r->rot_k = (uint8_t) (r->pwin + 1u);
                tqrec_rotate();
            }
            tqrec_grow(c);
            r->w[0] = (uint16_t) tqrec_slot(c);
        }
    }
    // the newest part that fits (whole units: a period, a record, a word)
    uint32_t cut = 0, len;
    while (tqrec_pages(len = (uint32_t) r->n[0] + r->n[1]) > tqrec_free()) { tqrec_drop(); cut = 1u; }
    A->sv_cut = (uint8_t) cut;
    A->sv_np = (uint8_t) tqrec_pages(len);
    tqrec_hdr_t *h = &A->hdr;
    (void) tqrec_app_values(h);
    h->magic = TQREC_BLOCK_MAGIC;
    h->kind = (uint8_t) k;
    h->flags = (uint8_t) (r->wrapped | (cut << 1) | (r->lost << 2) | (TQREC_FORM << 4));
    h->seq = (uint16_t) (A->blocks + 1u);
    h->epoch = A->epoch;
    h->len = (uint16_t) len;
    h->session = session;
    h->end_ms[0] = (uint16_t) now_ms;
    h->end_ms[1] = (uint16_t) (now_ms >> 16);
    h->dur = (uint16_t) ((k == TQREC_STROKES) ? len / TQREC_PERIOD
                       : ((k == TQREC_RAW) ? len / 200u : (r->held_ms + 50u) / 100u));
    A->sv_step = (A->area == TQREC_EMPTY) ? 0u : 1u;      // 0: the area page first
    A->sv_last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;
}

// page k of the block into tqrec_buf (k = 0: the data after the header, from byte 32), padded with 0xFF; the number
// of data bytes in it
static uint32_t tqrec_fill(uint32_t k)
{
    uint32_t at = k ? 0u : TQREC_HDR, o = k ? (k * 256u - TQREC_HDR) : 0u, len = A->hdr.len, m = 0;
    for (uint32_t i = at; i < 256u; i++, o++) {
        uint32_t b = 0xFFu;
        if (o < len) { b = tqrec_seg(o); m++; }
        tqrec_buf[i] = (uint8_t) b;
    }
    return m;
}

TQREC_CODE static uint8_t tqrec_done(uint32_t ok)      // (473: in the code pages; with F2 GCC no longer inlines it)
{
    tqrec_t *r = &tqrec;
    A->last_res = TQREC_RES_FAILED;          // a failure: the segment stays in RAM for another Save
    uint32_t u = A->sv_undo;
    A->sv_undo = 0;
    if (!ok && u) {                         // STROKES: as before the Save (tqrec_save_start)
        r->n[0] = A->sv_n0;           // (wrapped stays: the retry grows the segment to at least this length again)
        if (u & 2u) r->pwin = TQREC_WINDOW - 1u;
    }
    if (ok) {
        A->next = (uint8_t) (A->next + A->sv_np);
        A->blocks++;
        A->last_len = A->hdr.dur;
        A->last_res = (uint8_t) (TQREC_RES_WRITTEN + A->sv_cut);
        tqrec_empty();
    }
    r->hold = 0;
    return ok ? TQREC_DONE_OK : TQREC_DONE_FAIL;
}

// one main-loop pass of a block Save. Steps: 0 the area page (only when the area was empty); 1 the checksum of the
// header and of the first page's data (no page operation); 2 ... np the data pages 1 ... np - 1; np + 1 the first page
// (the header) LAST. Each page operation waits for the gap, is refused when the bike moved, and is read back
TQREC_CODE uint8_t tqrec_save_step(uint32_t now_ms, uint8_t still)
{
    uint32_t s = A->sv_step, k = s - 1u, p = A->next + k;
    A->sv_step = (uint8_t) (s + 1u);
    if (s == 1u) {
        A->sv_crc = diag_crc(diag_crc(0xFFFF, (const uint8_t *) &A->hdr, TQREC_H_CRC), tqrec_buf + TQREC_HDR,
                             (uint16_t) tqrec_fill(0));
        return TQREC_RUNNING;
    }
    if ((uint32_t) (now_ms - A->sv_last_ms) < DIAG_SAVE_PAGE_GAP_MS) { A->sv_step = (uint8_t) s; return TQREC_RUNNING; }
    if (!still) return tqrec_done(0);
    A->sv_last_ms = now_ms;
    if (s == 0u) {
        uint16_t *b = (uint16_t *) (void *) tqrec_buf;
        memset(tqrec_buf, 0xFF, 256u);
        *(uint32_t *) (void *) b = TQREC_AREA_MAGIC;
        b[2] = A->epoch;
        b[3] = DIAG_BUILD_ID;
        tqrec_buf[8] = TQREC_FORM;
        b[TQREC_AREA_CRC / 2u] = diag_crc(0xFFFF, tqrec_buf, TQREC_AREA_CRC);
        p = 0;
    } else if (k < A->sv_np) {
        A->sv_crc = diag_crc(A->sv_crc, tqrec_buf, (uint16_t) tqrec_fill(k));
    } else {
        A->hdr.crc = A->sv_crc;
        tqrec_fill(0);
        memcpy(tqrec_buf, &A->hdr, TQREC_HDR);
        p = A->next;
    }
    // the page, and read back
    uint32_t ok = tqrec_flash(TQREC_PAGE(p), (const uint32_t *) (const void *) tqrec_buf);
    diag_flash_read_begin();
    ok = ok && !memcmp(DIAG_FLASH_PTR(TQREC_PAGE(p)), tqrec_buf, 256u) && diag_flash_read_ok();
    if (s == 0u) {
        tqrec_boot_area();          // what the area page now holds decides, as at the next boot
        if (!ok || (A->area != TQREC_VALID)) return tqrec_done(0);
    } else if (!ok || (k >= A->sv_np)) {
        return tqrec_done(ok);
    }
    return TQREC_RUNNING;
}

TQREC_CODE void tqrec_page5(int16_t v[10])
{
    tqrec_t *r = &tqrec;
    uint32_t k = r->kind, n = (uint32_t) r->n[0] + r->n[1], a = A->area, b = A->blocks;
    v[0] = 1;
    v[1] = (int16_t) k;
    v[3] = (int16_t) tqrec_free();      // the area's pages still free (0 ... 61; the hub's ruling on D4, 2026-12-09)
    v[4] = (int16_t) ((((a == TQREC_VALID) ? A->next - 1u : 0u) * 100u) / (TQREC_AREA_PAGES - 1u));
    v[7] = (int16_t) b;
    if (a == TQREC_NOT_READY) { b = (uint32_t) -1; v[4] = 100; }
    v[2] = (int16_t) b;
    // the segment, 0.1 s; the ring: 0 empty, 1 recording, 2 paused at a stop (STROKES paused, EDGES between
    // intervals), 3 wrapped
    uint32_t s = 1u, d = (n + 199u) / 200u;
    if (k == TQREC_STROKES) { d = n / TQREC_PERIOD; s += r->paused; }
    if (k == TQREC_EDGES) { d = (r->held_ms + 99u) / 100u; s += 1u - r->open; }
    if (r->wrapped) s = 3u;
    if (!n) s = d = 0;
    else if (!d) d = 1u;            // 0 means nothing to save (the contract): EDGES' first marks before an edge record
    v[5] = (int16_t) d;
    v[6] = (int16_t) s;
    v[8] = (int16_t) A->last_res;
    v[9] = (int16_t) A->last_len;
}

// the erase mailbox (tq_rec.h; the hub's ruling of 2026-12-09): .bss, zero at every boot
volatile tqrec_mbox_t tqrec_mbox __attribute__((aligned(4)));

TQREC_TAIL void tqrec_erase_poll(uint8_t still, uint8_t saving)
{
    volatile tqrec_mbox_t *m = &tqrec_mbox;
    uint32_t key = m->key;
    if (!key) return;                       // no request (the key is written last)
    uint32_t a = TQREC_ERASE_BAD;
    if (key == TQREC_ERASE_KEY) {
        a = !still ? TQREC_ERASE_NOT_STILL : (saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED);
        if (a == TQREC_ERASE_CHANGED) {
            // the page as flash holds it NOW (a request against an older state of it is refused)
            const uint8_t *ap = DIAG_FLASH_PTR(TQREC_AREA_BASE);
            diag_flash_read_begin();
            if ((diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()) {
                a = TQREC_ERASE_FAILED;
                uint32_t ok = tqrec_flash(TQREC_AREA_BASE, 0);
                diag_flash_read_begin();
                tqrec_boot_area();          // erased = EMPTY (a new epoch); what it reads decides, as at a boot
                if (ok && diag_flash_read_ok() && (A->area == TQREC_EMPTY)) {
                    A->next = 1u;
                    A->blocks = 0;
                    a = TQREC_ERASE_DONE;
                }
            }
        }
    }
    m->key = 0;
    m->crc = 0;
    m->answer = (uint16_t) (TQREC_ERASE_ANS | a);
}
