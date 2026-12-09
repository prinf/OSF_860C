// SPDX-License-Identifier: GPL-3.0-only
/*
 * foc_l2h.h - M42 image 2 (the hub's split of 2026-12-09): H alone, the hall cure's would-fire counters (hall_shadow.h)
 * on a shadow of ISR0's hall block, before the block runs; the block reads nothing of it. RECORDING ONLY. Builds 425
 * (base 409) / 429 (base 373): VARIANT=reg-rel-l2h L2_BASE=409|373.
 *
 * The state lives in the NOLOAD section .l2_ram (as image 1's l2_ram: .bss keeps its size), cleared at every start by
 * diag_boot (the counts are of this start; a watchdog reset starts them again). The 5 ms pass writes sh.assist; ISR0
 * everything else. At each Save the 14 bytes of counts go into the trip page with the power-on's other records
 * (diag_store.h: form 0x37 on base 409, 0x38 on base 373): no page more than today's Save.
 */
#ifndef FOC_L2H_H_
#define FOC_L2H_H_

#include <stdint.h>
#include "hall_shadow.h"

typedef struct {
    hall_shadow_t sh;               // 0: ISR0 (hall_shadow.h); sh.assist: the 5 ms pass
    uint16_t pad;                   // 22
} l2h_t;                            // 24 bytes

#define L2H_RECORD_BYTES    14u     // the trip page's part: cnt[3][2] (rules 1, 2, 4 x assist not asked / asked), resync_diff

static inline void l2h_boot(l2h_t *H)
{
    uint8_t *p = (uint8_t *) H;
    for (uint32_t i = 0; i < sizeof(*H); i++) p[i] = 0;
}

// the 5 ms pass: "assist asked" = the battery current target above 0 (the same as image 1's l2_in_t.target)
static inline void l2h_pass(l2h_t *H, uint8_t target)
{
    H->sh.assist = (uint8_t) (target > 0u);
}

// the trip page's 14 bytes, little-endian 16-bit counts
static inline void l2h_record(const l2h_t *H, uint8_t *b)
{
    uint32_t k = 0;
    for (uint32_t r = 0; r < 3u; r++)
        for (uint32_t a = 0; a < 2u; a++, k += 2u) {
            b[k] = (uint8_t) H->sh.cnt[r][a];
            b[k + 1u] = (uint8_t) (H->sh.cnt[r][a] >> 8);
        }
    b[12] = (uint8_t) H->sh.resync_diff;
    b[13] = (uint8_t) (H->sh.resync_diff >> 8);
}

#endif /* FOC_L2H_H_ */
