/*
 * Diagnostics flash store: summary places, capture slots, the save machine, command
 * freshness, the automatic save (diag_store.h has the rules). No hardware access;
 * tools/diag/store_test.c runs this file against a simulated flash.
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include <stddef.h>
#include <string.h>
#include "diag_store.h"

uint16_t diag_crc(uint16_t crc, const uint8_t *p, uint16_t n)
{
    while (n--) crc16(*p++, &crc);
    return crc;
}

static uint32_t rd32(uint32_t addr)
{
    uint32_t v;
    memcpy(&v, DIAG_FLASH_PTR(addr), sizeof(v));
    return v;
}

static uint16_t rd16(uint32_t addr)
{
    uint16_t v;
    memcpy(&v, DIAG_FLASH_PTR(addr), sizeof(v));
    return v;
}

// ---- command freshness ---------------------------------------------------------------
uint8_t diag_seq_check(diag_seq_t *q, uint8_t is_command, uint8_t seq, uint8_t ready)
{
    uint8_t is_new = (seq != q->stored_seq);
    if (!ready) {
        // not initialised (also: after a reset the display does not send its configuration
        // again): nothing runs. The number is taken so that the display stops repeating it.
        q->base_taken = 0;
        if (is_command && is_new) {
            q->stored_seq = seq;
            return DIAG_SEQ_REFUSE;
        }
        return DIAG_SEQ_REPEAT;
    }
    if (!q->base_taken) {
        // first DIAG frame since ready: whatever number it carries is the reference. If it
        // is a command, the display was already repeating it - left over, not run.
        q->base_taken = 1;
        if (is_new) {
            q->stored_seq = seq;
            return is_command ? DIAG_SEQ_REFUSE : DIAG_SEQ_REPEAT;
        }
        return DIAG_SEQ_REPEAT;
    }
    if (is_command && is_new) {
        q->stored_seq = seq;
        return DIAG_SEQ_EXECUTE;
    }
    return DIAG_SEQ_REPEAT;
}

// ---- capture slots -------------------------------------------------------------------
bool diag_slot_check(uint8_t s)
{
    uint32_t base = DIAG_SLOT_BASE(s);
    const uint8_t *h = DIAG_FLASH_PTR(base);
    diag_flash_read_begin();
    // a slot saved by build 1 / 2 (header version 1) stays valid: same slot layout and CRC
    uint16_t version = rd16(base + 4u);
    if ((rd32(base) != DIAG_HEADER_MAGIC) || (version < 1u) || (version > DIAG_HEADER_VERSION) || (h[10] != s)) return false;
    uint16_t crc = diag_crc(0xFFFF, h, DIAG_HEADER_CRC_OFFSET);
    crc = diag_crc(crc, DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), DIAG_DATA_PAGES * DIAG_PAGE_BYTES);
    // a double-bit ECC error while reading a half-written page is reported by the flash
    if (!diag_flash_read_ok()) return false;
    return crc == rd16(base + DIAG_HEADER_CRC_OFFSET);
}
typedef char diag_slot_field_check[(offsetof(diag_header_fields_t, slot) == 10) ? 1 : -1];

// ---- summary places ------------------------------------------------------------------
static bool diag_sum_check(uint8_t p)
{
    uint32_t base = DIAG_SUM_ADDR(p);
    diag_flash_read_begin();
    if ((rd32(base) != DIAG_RIDE_MAGIC) || (rd16(base + 4u) != DIAG_RIDE_VERSION)) return false;
    uint16_t crc = diag_crc(0xFFFF, DIAG_FLASH_PTR(base), DIAG_RIDE_CRC_OFFSET);
    if (!diag_flash_read_ok()) return false;
    return crc == rd16(base + DIAG_RIDE_CRC_OFFSET);
}

void diag_save_scan(diag_save_t *sv)
{
    memset(sv, 0, sizeof(*sv));
    sv->slot_valid[0] = diag_slot_check(0);
    sv->slot_valid[1] = diag_slot_check(1);
    uint32_t max_session = 0, max_gen = 0;
    uint8_t marked = 0, valid_mask = 0;
    for (uint8_t p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!diag_sum_check(p)) continue;
        sv->valid[p] = 1;
        valid_mask |= (uint8_t) (1u << p);
        sv->session[p] = rd32(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, session));
        sv->gen[p] = rd32(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, gen));
        if (sv->session[p] > max_session) max_session = sv->session[p];
        if (sv->gen[p] >= max_gen) {
            max_gen = sv->gen[p];
            marked = *DIAG_FLASH_PTR(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, store_failed));   // the newest record's mark
        }
    }
    // places the newest record says failed, and that hold no record now: tried late (diag_store.h)
    sv->suspect = (uint8_t) (marked & ~valid_mask & ((1u << DIAG_SUM_PLACES) - 1u));
    sv->cur_session = max_session + 1u;
    sv->next_gen = max_gen + 1u;
    sv->cur_place = -1;
}

uint8_t diag_sum_pick(const diag_save_t *sv)
{
    uint8_t p, best = DIAG_SUM_PLACES;
    uint8_t avoid = (uint8_t) (sv->failed | sv->suspect);
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] && !((avoid >> p) & 1u)) return p;    // empty or invalid, and not known to fail
    }
    // a superseded record: its session has a newer one. Oldest first.
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        uint8_t superseded = 0;
        if (!sv->valid[p]) continue;
        for (uint8_t o = 0; o < DIAG_SUM_PLACES; o++) {
            if (sv->valid[o] && (sv->session[o] == sv->session[p]) && (sv->gen[o] > sv->gen[p])) superseded = 1;
        }
        if (superseded && ((best == DIAG_SUM_PLACES) || (sv->gen[p] < sv->gen[best]))) best = p;
    }
    if (best != DIAG_SUM_PLACES) return best;
    // a place that failed in an earlier power-on, before a record of an older session is given up
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] && !((sv->failed >> p) & 1u)) return p;
    }
    // the oldest record that is not this session's newest
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] || ((int8_t) p == sv->cur_place)) continue;
        if ((best == DIAG_SUM_PLACES) || (sv->gen[p] < sv->gen[best])) best = p;
    }
    return best;                                        // DIAG_SUM_PLACES: every place but the newest record's failed
}

// ---- the save machine ----------------------------------------------------------------
void diag_save_start(diag_save_t *sv, uint8_t do_summary, uint8_t do_capture, uint8_t slot, uint8_t manual, uint32_t now_ms)
{
    sv->want_capture = do_capture;
    sv->slot = slot ? 1u : 0u;
    sv->manual = manual;
    sv->result = 0;
    sv->step = 0;
    sv->phase = do_summary ? 1u : (do_capture ? 2u : 0u);
    sv->last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;       // no page yet: no wait
}

static uint8_t diag_save_next(diag_save_t *sv)
{
    if ((sv->phase == 1u) && sv->want_capture) {
        sv->phase = 2;
        sv->step = 0;
        return 0;
    }
    sv->phase = 0;
    sv->manual = 0;
    return (uint8_t) (DIAG_SAVE_DONE | sv->result);
}

uint8_t diag_save_run(diag_save_t *sv, uint32_t now_ms, uint8_t still, diag_ride_t *ride, diag_header_t *hdr, const uint8_t *buf)
{
    if (sv->phase == 0u) return DIAG_SAVE_DONE;
    // between two page operations the main loop runs freely for a while
    if ((uint32_t) (now_ms - sv->last_ms) < DIAG_SAVE_PAGE_GAP_MS) return 0;
    uint8_t step = sv->step;

    if (sv->phase == 1u) {
        // ---- ride summary, N = DIAG_SUM_PAGES pages. Steps: 0 seal (no page), 1..N erase page 0..N-1,
        // N+1..2N write page N-1..0 (the first page, with the magic number, last), 2N+1 read back
        uint32_t base = DIAG_SUM_ADDR(sv->target);
        const uint32_t *src = (const uint32_t *) (const void *) ride;
#if DIAG_REG_VARIANT
        if ((step == 0u) && sv->regp && !sv->regp_checked) {
            // once per power-on, before anything of the record is written: an extension page that an earlier
            // build left in the regulator page's place is erased (a pass of its own: one page operation, no checksum)
            if (rd32(DIAG_EXT_ADDR(DIAG_REGP_PLACE)) == DIAG_EXT_MAGIC) {
                if (!still) {
                    // the bike moved: the save ends here, nothing is touched
                    ride->saves = sv->saves_ok;
                    sv->result |= DIAG_SAVE_R_SUM_FAIL;
                    return diag_save_next(sv);
                }
                (void) diag_flash_page(DIAG_EXT_ADDR(DIAG_REGP_PLACE), 0);
                sv->last_ms = now_ms;
                sv->regp_checked = 1;
                return 0;
            }
            sv->regp_checked = 1;
        }
#endif
        if (step == 0u) {
            sv->target = diag_sum_pick(sv);
            if (sv->target >= DIAG_SUM_PLACES) {
                // no place left that can be written: nothing in flash is touched
                ride->saves = sv->saves_ok;
                sv->result |= DIAG_SAVE_R_SUM_FAIL;
                return diag_save_next(sv);
            }
            ride->magic = DIAG_RIDE_MAGIC;
            ride->version = DIAG_RIDE_VERSION;
            ride->session = sv->cur_session;
            ride->gen = sv->next_gen;
            ride->saves = (uint8_t) ((sv->saves_ok < 255u) ? (sv->saves_ok + 1u) : 255u);  // successful saves, this one included
            ride->store_failed = (uint8_t) (sv->failed | sv->suspect);
            ride->crc = diag_crc(0xFFFF, (const uint8_t *) ride, DIAG_RIDE_CRC_OFFSET);
        } else if (step == 2u * DIAG_SUM_PAGES + 1u) {
            diag_flash_read_begin();
            if (memcmp(DIAG_FLASH_PTR(base), ride, DIAG_RIDE_BYTES) || !diag_flash_read_ok()) {
                // what was written does not read back: this place failed, the next one is tried
                sv->failed |= (uint8_t) (1u << sv->target);
                sv->step = 0;
                return 0;
            }
            sv->valid[sv->target] = 1;
            sv->session[sv->target] = ride->session;
            sv->gen[sv->target] = ride->gen;
            sv->cur_place = (int8_t) sv->target;
            sv->suspect &= (uint8_t) ~(1u << sv->target);
            sv->next_gen++;
            if (sv->saves_ok < 255u) sv->saves_ok++;
            sv->result |= DIAG_SAVE_R_SUM_OK;
            if (!sv->ext) return diag_save_next(sv);
            // the record is complete; the extension page follows in two more steps
        } else if (step == 2u * DIAG_SUM_PAGES + 2u) {
            // extension page, seal (no page): the record's session and gen, the place, the checksum
            diag_ext_t *x = sv->ext;
            uint32_t s[DIAG_EXT_PLACES];
            for (uint32_t p = 0; p < DIAG_EXT_PLACES; p++) {
                s[p] = (rd32(DIAG_EXT_ADDR(p)) == DIAG_EXT_MAGIC) ? rd32(DIAG_EXT_ADDR(p) + 4u) : 0u;  // 0: empty or not ours
            }
            sv->ext_place = (uint8_t) ((s[1] == ride->session) ? 1u : (s[0] == ride->session) ? 0u : (s[1] < s[0]) ? 1u : 0u);
#if DIAG_REG_VARIANT
            sv->ext_place = 0;          // always: place 1 is the regulator's page (diag_store.h)
#endif
            x->magic = DIAG_EXT_MAGIC;
            x->session = ride->session;
            x->gen = ride->gen;
            x->crc = diag_crc(0xFFFF, (const uint8_t *) x, DIAG_EXT_CRC_OFFSET);
        } else if (step == 2u * DIAG_SUM_PAGES + 3u) {
            // extension page, the one page operation; if the bike moved it is left for the next save
            if (still) {
                if (diag_flash_page(DIAG_EXT_ADDR(sv->ext_place), (const uint32_t *) (const void *) sv->ext) && (sv->ext_saves < 255u)) sv->ext_saves++;
                sv->last_ms = now_ms;
            }
#if DIAG_REG_VARIANT
            if (!sv->regp) return diag_save_next(sv);
            // the regulator's page follows in two more steps
        } else if (step == 2u * DIAG_SUM_PAGES + 4u) {
            // regulator's page, seal (no page): the record's session and gen, the checksum
            uint32_t *g = sv->regp;
            g[0] = DIAG_REGP_MAGIC;
            g[1] = ride->session;
            g[2] = ride->gen;
            uint16_t crc = diag_crc(0xFFFF, (const uint8_t *) g, DIAG_REGP_CRC_OFFSET);
            ((uint8_t *) g)[DIAG_REGP_CRC_OFFSET] = (uint8_t) (crc & 0xFFu);
            ((uint8_t *) g)[DIAG_REGP_CRC_OFFSET + 1u] = (uint8_t) (crc >> 8);
        } else if (step == 2u * DIAG_SUM_PAGES + 5u) {
            // regulator's page, the one page operation; if the bike moved it is left for the next save
            if (still) {
                if (diag_flash_page(DIAG_EXT_ADDR(DIAG_REGP_PLACE), sv->regp) && (sv->regp_saves < 255u)) sv->regp_saves++;
                sv->last_ms = now_ms;
            }
            return diag_save_next(sv);
#else
            return diag_save_next(sv);
#endif
        } else {
            // a page operation: only at standstill (re-checked before every page)
            uint8_t erase = (step <= DIAG_SUM_PAGES);
            uint32_t page = erase ? (step - 1u) : (2u * DIAG_SUM_PAGES - step);
            uint32_t off = page * DIAG_PAGE_BYTES;
            bool ok = false;
            if (still) {
                sv->valid[sv->target] = 0;              // from the first erase on the place holds no record
                ok = diag_flash_page(base + off, erase ? 0 : (src + off / 4u));
                sv->last_ms = now_ms;
            }
            if (!ok) {
                if (still) {
                    // the page failed: this place is not picked again in this power-on; the same
                    // save goes on with the next place (step 0 picks it)
                    sv->failed |= (uint8_t) (1u << sv->target);
                    sv->step = 0;
                    return 0;
                }
                // the bike moved: the save ends here, the place is invalid and is picked again next time
                ride->saves = sv->saves_ok;
                sv->result |= DIAG_SAVE_R_SUM_FAIL;
                return diag_save_next(sv);
            }
        }
        sv->step = (uint8_t) (step + 1u);
        return 0;
    }

    // ---- capture. Steps: 0 header checksum (no page), 1 erase the header page (the slot is
    // invalid from here), then per data page k: 2 + 2k its checksum, 3 + 2k the page;
    // 66 header with the checksum over header + data (the commit), 67 read back
    uint32_t base = DIAG_SLOT_BASE(sv->slot);
    const uint32_t step_hdr = 2u + 2u * DIAG_DATA_PAGES;
    bool ok = true;
    if (step == 0u) {
        hdr->f.slot = sv->slot;
        sv->crc = diag_crc(0xFFFF, hdr->b, DIAG_HEADER_CRC_OFFSET);
    } else if (step == step_hdr + 1u) {
        diag_flash_read_begin();
        ok = !memcmp(DIAG_FLASH_PTR(base), hdr->b, DIAG_PAGE_BYTES)
             && !memcmp(DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), buf, DIAG_DATA_PAGES * DIAG_PAGE_BYTES)
             && diag_flash_read_ok();
        if (ok) sv->slot_valid[sv->slot] = 1;
        sv->result |= ok ? DIAG_SAVE_R_CAP_OK : DIAG_SAVE_R_CAP_FAIL;
        return diag_save_next(sv);
    } else if ((step >= 2u) && (step < step_hdr) && ((step & 1u) == 0u)) {
        uint32_t k = (step - 2u) / 2u;
        sv->crc = diag_crc(sv->crc, buf + k * DIAG_PAGE_BYTES, DIAG_PAGE_BYTES);
    } else {
        ok = false;
        if (still) {
            if (step == 1u) {
                sv->slot_valid[sv->slot] = 0;
                ok = diag_flash_page(base, 0);
            } else if (step == step_hdr) {
                hdr->b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) (sv->crc & 0xFFu);
                hdr->b[DIAG_HEADER_CRC_OFFSET + 1u] = (uint8_t) (sv->crc >> 8);
                ok = diag_flash_page(base, hdr->w);
            } else {
                uint32_t k = (step - 3u) / 2u;
                ok = diag_flash_page(base + (k + 1u) * DIAG_PAGE_BYTES, (const uint32_t *) (const void *) (buf + k * DIAG_PAGE_BYTES));
            }
            sv->last_ms = now_ms;
        }
        if (!ok) {
            sv->result |= DIAG_SAVE_R_CAP_FAIL;
            return diag_save_next(sv);
        }
    }
    sv->step = (uint8_t) (step + 1u);
    return 0;
}

// ---- automatic save ------------------------------------------------------------------
uint8_t diag_auto_due(diag_auto_t *a, uint32_t now_ms, uint8_t still, uint32_t on_passes)
{
    if (!still) {
        a->still = 0;
        return 0;
    }
    if (!a->still) {
        a->still = 1;
        a->still_since_ms = now_ms;
    }
    if ((uint32_t) (now_ms - a->still_since_ms) < DIAG_AUTO_STILL_MS) return 0;
    uint32_t need = a->saved_on_passes ? (a->saved_on_passes + DIAG_AUTO_MIN_ON_PASSES) : DIAG_SUM_MIN_ON_PASSES;
    if (on_passes < need) return 0;
    a->still = 0;               // whatever comes of it: the next try needs a full standstill time again
    return 1;
}
#endif /* DIAG_HOST || DIAG_BUILD */
