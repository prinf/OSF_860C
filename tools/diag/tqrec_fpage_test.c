// SPDX-License-Identifier: GPL-3.0-only
/*
 * M48 / 473 (the review of 465, F6): diag.c's diag_flash_page, extracted verbatim (tqrec_fpage.inc), refuses every page
 * of the recorder's code pages 0x1000C000 ... 0x1000C8FF when TQ_WAVE_REC is on, and still takes every page of the
 * area and the rest of the region; with TQ_WAVE_REC off (every other image) its range is the region's, unchanged.
 * Every page of the flash from DIAG_LOW_BASE - 0x400 to the end, both edges, unaligned addresses; the flash routines
 * are stand-ins that count the operations that got through.
 */
#define DIAG_HOST 1
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#define DIAG_REG_VARIANT 1
#define DIAG_REG_REL 1
#include "diag_store.h"
#if TQ_WAVE_REC
#include "rec_ring.h"
tqrec_t tqrec;
#endif

static uint32_t passed, last_addr;
#define NVM_PASS 0
typedef struct { uint8_t after_page; } wdt_t;
static wdt_t diag_wdt;
static void diag_wdt_service(void) { }
static void XMC_FLASH_ClearStatus(void) { }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) { }
static void __set_PRIMASK(uint32_t p) { (void) p; }
static int32_t XMC_FLASH_ErasePage(uint32_t *a) { passed++; last_addr = (uint32_t) (uintptr_t) a; return NVM_PASS; }
static int32_t XMC_FLASH_ProgramVerifyPage(uint32_t *a, const uint32_t *s) { (void) s; passed++; last_addr = (uint32_t) (uintptr_t) a; return NVM_PASS; }

#include "tqrec_fpage.inc"

int main(void)
{
    static const uint32_t src[64];
    int fails = 0, checks = 0;
    uint32_t taken = 0, refused = 0;
    for (uint32_t a = DIAG_WRITE_LOW - 0x400u; a < DIAG_FLASH_END + 0x400u; a += 0x80u)
        for (uint32_t w = 0; w < 2u; w++) {
            uint32_t want = (a >= DIAG_WRITE_LOW) && (a <= DIAG_FLASH_END - DIAG_PAGE_BYTES) && !(a & 255u);
#if TQ_WAVE_REC
            if ((a >= 0x1000C000u) && (a < (uint32_t) TQREC_AREA_BASE)) want = 0;
#endif
            uint32_t p0 = passed;
            bool r = diag_flash_page(a, w ? src : 0);
            checks++;
            if ((r != (want != 0u)) || ((passed - p0) != want)) { fails++; printf("FAIL: %s 0x%08X: %s\n", w ? "program" : "erase", a, r ? "taken" : "refused"); }
            if (want) taken++; else refused++;
        }
#if TQ_WAVE_REC
    // the code pages one by one (537 / 545: 9; 549: 14), and the area's first page and the region's last
    for (uint32_t a = 0x1000C000u; a < (uint32_t) TQREC_AREA_BASE; a += 256u) { checks++; if (diag_flash_page(a, 0)) { fails++; printf("FAIL: code page 0x%08X erased\n", a); } }
    checks++; if (!diag_flash_page(TQREC_AREA_BASE, 0) || (last_addr != TQREC_AREA_BASE)) { fails++; printf("FAIL: the area page refused\n"); }
    checks++; if (!diag_flash_page(DIAG_FLASH_END - 256u, src)) { fails++; printf("FAIL: the region's last page refused\n"); }
#endif
    if (fails) { printf("tqrec_fpage_test (TQ_WAVE_REC %d): %d of %d checks FAILED\n", TQ_WAVE_REC, fails, checks); return 1; }
    printf("tqrec_fpage_test (TQ_WAVE_REC %d): ALL OK (%d checks; %u taken, %u refused)\n", TQ_WAVE_REC, checks, taken, refused);
    return 0;
}
