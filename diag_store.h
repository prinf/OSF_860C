// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics flash store (hub task M7b, 2026-12-04, after the first ride on build 34
 * lost its ride summary: ebike-docs research/foc/first-ride-build34-2026-12-04).
 *
 * Everything that decides WHAT is written to the diagnostics flash region and in which
 * order lives here, with no hardware access: tools/diag/store_test.c runs it against a
 * simulated flash with power loss and write failures at every page.
 *
 * Region (flash, behind the linker's code region which ends at 0x1000C000; from builds
 * 111 / 112 / 114, M16):
 *   0x1000C000  capture slot 0   33 pages: header + 32 data pages
 *   0x1000E100  capture slot 1   33 pages
 *   0x10010200  ride summary     4 places of 3 pages (diag_ride_t), up to 0x10010DFF
 *   0x10010E00  extension page   2 places of 1 page (diag_ext_t; M14 item 4, from build 91)
 *   0x10011000  the end of the flash (64 KB from 0x10001000)
 * UP TO BUILDS 107 / 108 / 110 the whole region was 0x2000 lower (0x1000A000 ... 0x1000EFFF,
 * code up to 0x1000A000) and the 8 KB behind it were used by nothing (0x1000F000 is the
 * address of a configuration page of the firmware's VLCD5 version; the hub read
 * 0x1000F000-0x10010FFF from controller 2 on 2026-12-04: all 0xFF).
 * THE FIRST START OF A BUILD WITH THIS LAYOUT on a controller that ran an older one
 * (tools/diag/store_test.c, part 8). Flashing the image writes the pages the image
 * covers - below 0x1000C000 - so of the old region the part 0x1000A000 ... 0x1000BFFF may
 * be overwritten or erased, and what lay at 0x1000C000 ... 0x1000EFFF stays unless the
 * flashing tool erases more than it writes: the end of the old slot 0, the old slot 1,
 * the old ride records and extension pages. The firmware then finds
 *   - slot 0 and slot 1: at their header pages (0x1000C000, 0x1000E100) the last data
 *     page of the old slot 0 and of the old slot 1 - no header (magic number, slot
 *     number, checksum over the 33 pages), so "no capture", as for a blank slot. A save
 *     to a slot programs its 33 pages (each page operation erases first) and it is valid;
 *   - the four record places and the two extension places: blank (0xFF) = no record, no
 *     page. Session and save numbers start again at 1.
 * Old records are NOT found and not carried over: read them out before flashing.
 *
 * RIDE SUMMARY. One record per save; a record carries the power-on session it belongs
 * to and a number that grows with every save ever made (gen). The rules:
 *   - A save never writes to the place that holds this session's newest record. So
 *     losing power in the middle of a save - at any page - leaves that record valid.
 *   - Target of a save: an empty or invalid place; else a superseded record (an older
 *     save of a session that has a newer one), oldest first; else the oldest session.
 *     Steady state: two places for the running session, the two sessions before it kept.
 *   - A PLACE WHOSE PAGE FAILED (M12, second independent review F3): a page operation or
 *     the read-back that fails at standstill marks the place as failed for this power-on;
 *     it is not picked again, and the same save goes on to the next place at once. Only
 *     when no place is left does the save fail (a Save from the display: state 7).
 *     Every record carries the failed places (store_failed); at power-on the mark is read
 *     from the newest record, and a marked place that is still invalid is "suspect": it is
 *     tried only after the empty places and the superseded records, before a record of an
 *     older session is given up. If it then takes a record it is an ordinary place again.
 *     A failure with no later successful save in that power-on leaves no mark: the next
 *     power-on tries the place first, fails once and goes on to the next place.
 *     A save broken off because the bike moved marks nothing.
 *   - A session is written only once it has DIAG_SUM_MIN_ON_PASSES of drive-on time.
 *   - Order within a place: erase its pages from the first (the record there is gone),
 *     write them from the last to the first (magic number), read back.
 * EXTENSION PAGE (high-speed cells, diag_ride.h). Written after every summary record that read back
 * well, with that record's session and gen: one checksum pass, then ONE page operation of the kind the
 * record's pages use (program: the ROM routine erases, programs, verifies), so no pass is longer than
 * before. Place: the one that holds this session's page; else an empty or invalid one; else the one of
 * the older session. So the pages of the running session and of the one before it are kept.
 * POWER LOSS: the record is complete and read back before the extension page is touched - the
 * guarantee for the records is unchanged. The extension page itself is rewritten IN PLACE: power lost
 * during its one page operation (about 7 ms per save) loses this session's high-speed cells, nothing
 * else; a page that does not check is shown as absent.
 * CAPTURE. Saved to the slot the display names. Its save never touches a summary place
 * and the summary's save never touches a slot; the summary is always written first.
 * A capture save that fails leaves that slot invalid (its old capture is lost), the
 * other slot and every summary record as they were.
 * COMMANDS. diag_seq_check(): nothing is executed before the firmware has left "not
 * initialised", and the first DIAG frame seen after that only sets the reference - a
 * command the display was still repeating from before a reset is refused, not run.
 * AUTOMATIC SAVE. diag_auto_due(): at standstill with the drive off for
 * DIAG_AUTO_STILL_MS, when the session has DIAG_AUTO_MIN_ON_PASSES more drive-on time
 * than at its last save.
 * WATCHDOG. Its limit is about 15 ms, not 0.5 s (500 cycles of the 32.768 kHz watchdog
 * clock). A page operation masks the interrupts for about 7 ms (erase) or about 10 ms
 * (program: the ROM routine erases, programs and verifies); the longest pass is then
 * about 11 ms of the 15.3 - a margin of 4 to 5 ms, and the watchdog clock's tolerance
 * is not checked. A reset would show in the ride record's reset reason. So every step here
 * does EITHER one page operation OR one longer computation (a checksum), never both,
 * and diag_flash_page() serves the watchdog right before the page.
 */
#ifndef DIAG_STORE_H_
#define DIAG_STORE_H_

#include <stdint.h>
#include <stdbool.h>
#include "diag_analysis.h"      // diag_header_t
#include "diag_ride.h"

#define DIAG_FLASH_START    0x1000C000u
#define DIAG_PAGE_BYTES     256u
#define DIAG_DATA_PAGES     32u             // 8192 bytes = the capture buffer
#define DIAG_SLOT_PAGES     (1u + DIAG_DATA_PAGES)
#define DIAG_SLOT_BASE(s)   (DIAG_FLASH_START + (uint32_t) (s) * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES)
#define DIAG_SUM_BASE       0x10010200u
#define DIAG_SUM_PLACES     4u
#define DIAG_SUM_PAGES      (DIAG_RIDE_BYTES / DIAG_PAGE_BYTES)     // pages per record
#define DIAG_SUM_ADDR(p)    (DIAG_SUM_BASE + (uint32_t) (p) * DIAG_RIDE_BYTES)
#define DIAG_EXT_BASE       0x10010E00u
#define DIAG_EXT_PLACES     2u
#define DIAG_EXT_ADDR(p)    (DIAG_EXT_BASE + (uint32_t) (p) * DIAG_PAGE_BYTES)
#define DIAG_FLASH_END      0x10011000u     // exclusive: the end of the flash
// THE REG IMAGE (M18 task 4; DIAG_REG_VARIANT) has one page more to save - the Id regulator's ride page
// (foc_page.h) - and the region has no free page: there the extension page ALWAYS goes to extension place 0 and
// the regulator's page to extension place 1, each with one page operation after the record, in that order.
// The two page types are told apart by their magic numbers; both carry the session and gen of the record they
// were saved with. What this costs against the two alternating places of the other images: the page of the
// power-on before is overwritten by the first save of a power-on (the ride record's four places are untouched:
// the record is complete before either page is written). An extension page that an earlier build left at place
// 1 is ERASED BY THE FIRST SAVE OF A POWER-ON BEFORE THE RECORD IS WRITTEN (one page operation of its own, at
// standstill): at no moment is there a valid record beside a page of the other type in the regulator page's place.
#ifdef DIAG_HOST
#ifndef DIAG_REG_VARIANT
#define DIAG_REG_VARIANT    0               // (the host test builds this file both ways)
#endif
#else
#include "diag_variant.h"                   // DIAG_REG_VARIANT, as every file that sees diag_save_t must have it
#endif
// M22: the release regime (reg-rel), seen here as in diag.h (the same definition: diag_store.c does not include diag.h;
// the host test sets DIAG_REG_REL itself)
#ifndef DIAG_REG_REL
#define DIAG_REG_REL            0
#endif
// M42: the L2 record (reg-rel-l2 only; the same definition in diag.h; a host test may set it itself)
#ifndef DIAG_L2_REC
#define DIAG_L2_REC             0
#endif
#ifndef DIAG_L2H
#define DIAG_L2H                0             // M42 image 2 (reg-rel-l2h; the same definition in diag.h)
#endif
#define FOC_REL_ON              (DIAG_REG_VARIANT && DIAG_REG_REL)
#define TQ_LIM_ON               FOC_REL_ON      // M26: the torque law (tq_lim.h), in reg-rel only (the same definition in diag.h)
// M37 commit 2: the pedal leg's record (tq_lim.h tq_ped_t) - reg-rel-limit-rec only (DIAG_TQ_BOOT 1); every other image
// is built without it. A host test may set TQ_PED_REC itself (the same definition in diag.h)
#ifndef TQ_PED_REC
#if TQ_LIM_ON && defined(DIAG_TQ_BOOT) && ((DIAG_TQ_BOOT == 1) || (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5)) \
    && !(defined(TQ_WAVE_REC) && TQ_WAVE_REC)   // M41: 409 / 413 too; not the recorder's 509 (the hub's room ruling of
                                                // 2026-12-10): its trip page is form 0x32, bytes 203-255 0xFF
#define TQ_PED_REC              1
#else
#define TQ_PED_REC              0
#endif
#endif
// M37 commit 3: the k sums (ksum.h ksum_t) - reg-rel-limit-k only (DIAG_KSUM_VARIANT 1); every other image is built
// without them. A host test may set TQ_KSUM itself (the same definition in diag.h)
#ifndef TQ_KSUM
#if TQ_LIM_ON && defined(DIAG_KSUM_VARIANT) && DIAG_KSUM_VARIANT
#define TQ_KSUM                 1
#else
#define TQ_KSUM                 0
#endif
#endif
#if TQ_KSUM && TQ_PED_REC
#error "the k sums and the pedal leg's record do not both fit in the trip page"
#endif
#ifndef DIAG_REG_VARIANT
#error "DIAG_REG_VARIANT is not defined here: diag_save_t would differ between the files that use it"
#endif
#define DIAG_REGP_PLACE     1u              // extension place of the regulator's page (its place 0 from M19g, below)
// ---- M19g (reg images, from builds 193 / 197): FOUR PAGES BELOW THE REGION, taken from the end of the linker's code
// region (linker.ld: the code ends below 0x1000BC00). IF the flasher erases in 4 KB sectors, they share the sector
// 0x1000B000 ... 0x1000BFFF with the end of the code, and an image that reaches past 0x1000B000 - 193 and 197 do
// (0x1000B040 / 0x1000B018) - could make it erase them. NOT VERIFIED: the hub's J-Link log of 2026-12-03 shows erase units
// of 1 KB or less. Either way: READ 0x1000BC00, 0x400 BEFORE FLASHING (pitstop.sh). Only the reg images use
// them, and diag_flash_page() refuses them in the other images.
// A page "of ours" has its magic number AND its checksum (crc16 over all its bytes but the checksum's two, diag_page_crc);
// a torn page or one with a session after the running one counts as no page in the choice of a place.
//   0x1000BC00, 0x1000BD00  trip page places 0 / 1 (trip_log.h): the trip log of a power-on, saved after its ride
//                           record ONLY WHEN THE LOG HOLDS TRIPS and its count is not already in flash; place = the one
//                           that holds this power-on's page, else one without a page (no magic number), else the older
//                           power-on's. So the pages of the last two power-ons WITH TRIPS are kept.
//   0x1000BE00, 0x1000BF00  regulator page places 1 / 2; place 0 is extension place 1 (as up to build 189). The
//                           same rule over three places: the pages of this power-on and of the two before are kept.
// Both are written in place for the running power-on, as the extension page is: power lost during that one page
// operation loses the running power-on's page, nothing else; the ride record is complete and read back before.
// The trip page is written whole from its image in RAM by the ROM's page routine (M25, below): one flash operation. A
// page left erased or torn (power lost in that operation, or a verify failure) reads as no page; the place is taken
// again by the next save.
#define DIAG_LOW_BASE       0x1000BC00u
#define DIAG_TRIP_PLACES    2u
#define DIAG_TRIP_ADDR(p)   (DIAG_LOW_BASE + (uint32_t) (p) * DIAG_PAGE_BYTES)
#define DIAG_REGP_PLACES    3u
#define DIAG_REGP_ADDR(p)   (((p) == 0u) ? DIAG_EXT_ADDR(DIAG_REGP_PLACE) \
                                         : (DIAG_LOW_BASE + (DIAG_TRIP_PLACES + (uint32_t) (p) - 1u) * DIAG_PAGE_BYTES))
#define DIAG_TRIP_MAGIC     0x50495254u     // = TRIP_LOG_MAGIC (trip_log.h; checked in diag.c)
#define DIAG_TRIP_BLOCKS    8u              // 128 bytes (TRIP_LOG_BYTES)
#define DIAG_TRIP_CRC_OFFSET 14u              // crc16 over bytes 0-13 and 16-127 (diag_page_crc)
// M22, reg-rel only: foc_rel (foc_rel.h: 12 bytes) at page byte 128, copied at the seal (M25; bytes 140-255 0xFF); its
// record bytes (page 132 ... 139) are in the trip page's checksum, which continues over them after bytes 16-127
#define DIAG_TRIP_REL_OFFSET 128u
#define DIAG_TRIP_REC_OFFSET 132u              // = DIAG_TRIP_REL_OFFSET + FOC_REL_RECORD_OFFSET
#if TQ_LIM_ON
// M26 (reg-rel from 233): the torque law's record (tq_lim.h) follows at page byte 140, copied at the seal; the checksum
// continues over the release record AND it. M27 (from 245): the record is 50 bytes (233: 36): page 132 ... 189 in the
// checksum, bytes 190-255 stay 0xFF. M28 (from 257): the same 50 bytes with some given to the throttle lever, so page byte
// 190 carries the record's FORM (DIAG_TRIP_TQ_FORM) inside the checksum (132 ... 190): decode.py tells the forms apart by
// the checksum's span, not by a build number the page does not carry; bytes 191-255 stay 0xFF. M29 (from 269): form
// 0x29 - byte +31 of the record is mode 2's start value (start2), and the graded phase-estimate ramp-down's record
// (tq_grade_t bytes 0 ... 8, DRY) follows at page byte 191 ... 199, in the checksum (132 ... 199); 200-255 stay 0xFF.
// M30 (0x30): + the latch at 200 (checksum to 200). M31 (0x31): the same, acting. M31b (0x32): + ms_above at 201 ... 202
// (checksum to 202); 203-255 stay 0xFF
#define DIAG_TRIP_TQ_OFFSET  140u              // = DIAG_TRIP_REC_OFFSET + FOC_REL_RECORD_BYTES
#define DIAG_TRIP_GRADE_OFFSET 191u            // = DIAG_TRIP_TQ_OFFSET + TQ_LIM_RECORD_BYTES + 1
#if TQ_PED_REC
// M37 commit 2 (reg-rel-limit-rec only, form 0x33): 0x32's plus the pedal leg's record (tq_ped_t bytes 0 ... 29) at
// 203 ... 232, in the checksum (132 ... 232); 233-255 stay 0xFF. M37 review M2 (build 405, form 0x36): bytes 0 ... 31 at
// 203 ... 234 (free_still at 233), in the checksum (132 ... 234); 235-255 stay 0xFF
#define DIAG_TRIP_PED_OFFSET 203u              // = DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES
#if DIAG_L2H
// M42 image 2 (build 425, form 0x37): 0x36's plus the hall cure's counters (foc_l2h.h, 14 bytes) at 235 ... 248, in the
// checksum (132 ... 248); 249-255 stay 0xFF
#define DIAG_TRIP_L2H_OFFSET 235u              // = DIAG_TRIP_PED_OFFSET + TQ_PED_RECORD_BYTES
#define DIAG_TRIP_REC_BYTES  117u              // = 0x36's 103 + L2H_RECORD_BYTES
#define DIAG_TRIP_TQ_FORM    0x37u
#else
#define DIAG_TRIP_REC_BYTES  103u              // = 0x32's 71 + TQ_PED_RECORD_BYTES (M37 review M2: 101 in 0x33)
#define DIAG_TRIP_TQ_FORM    0x36u             // M37 review M2 (build 405): 0x33 plus free_still at +233 ... +234
#endif
#elif TQ_KSUM
// M37 commit 3 (reg-rel-limit-k only): 0x32's plus the k sums (ksum.h ksum_t bytes 0 ... 47) at 203 ... 250. M37
// commit 4 (form 0x35; 0x34 was build 393's, never flashed): plus the freeze byte at 251 (1 = a display Save ended
// this part, 0 = not), all in the checksum (132 ... 251); 252-255 stay 0xFF
#define DIAG_TRIP_KSUM_OFFSET 203u             // = DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES
#define DIAG_TRIP_KFROZEN_OFFSET 251u          // = DIAG_TRIP_KSUM_OFFSET + KSUM_RECORD_BYTES
#define DIAG_TRIP_REC_BYTES  120u              // = 0x32's 71 + KSUM_RECORD_BYTES + 1 (the freeze byte)
#define DIAG_TRIP_TQ_FORM    0x35u
#elif DIAG_L2H
// M42 image 2 (build 429, form 0x38): 0x32's plus the hall cure's counters (foc_l2h.h, 14 bytes) at 203 ... 216, in the
// checksum (132 ... 216); 217-255 stay 0xFF
#define DIAG_TRIP_L2H_OFFSET 203u              // = DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES
#define DIAG_TRIP_REC_BYTES  85u               // = 0x32's 71 + L2H_RECORD_BYTES
#define DIAG_TRIP_TQ_FORM    0x38u
#else
#define DIAG_TRIP_REC_BYTES  71u               // = FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1 (the form byte) + TQ_GRADE_RECORD_BYTES
#define DIAG_TRIP_TQ_FORM    0x32u             // M31b: 0x31's plus ms_above at 201 ... 202 (the checksum to 202);
#endif
                                               // 0x31 (M31): 0x30's layout, the graded ramp-down (191 ...) ACTS at its gain;
                                               // 0x30 (M30): M29's plus the torque law's latch at 200; 0x29 / 0x30: recorded only
#else
#define DIAG_TRIP_REC_BYTES  8u                // = FOC_REL_RECORD_BYTES
#endif
#define DIAG_TRIP_COUNT_OFFSET 12u
// M25: the trip page is written whole, as every other page, with the ROM's page routine (diag_flash_page), from its image
// in RAM: the trip log (128 bytes) and the 128 bytes after it, filled at the seal (0xFF; in reg-rel the release record at
// byte 128). This controller's ROM block routine (table entry 0x114 -> 0x210, read on the bike 2026-12-06) refuses every
// destination with address bit 4 set (NVM_E_DST_ALIGNMENT): M19g's block write put only the first 16 bytes into flash.
// No code calls 0x114 any more; diag_wdt.rom_block (M19g + M21 review guard) is kept in place and reads 0.
typedef char diag_low_check[(DIAG_LOW_BASE + (DIAG_TRIP_PLACES + DIAG_REGP_PLACES - 1u) * DIAG_PAGE_BYTES == DIAG_FLASH_START) ? 1 : -1];
#if DIAG_REG_VARIANT
#define DIAG_WRITE_LOW      DIAG_LOW_BASE   // the lowest address the flash routines accept
#else
#define DIAG_WRITE_LOW      DIAG_FLASH_START
#endif
#define DIAG_REGP_MAGIC     0x4D554752u     // = FOC_PAGE_MAGIC (foc_page.h; checked in diag.c)
#define DIAG_REGP_CRC_OFFSET 254u
typedef char diag_ext_region_check[((DIAG_SUM_ADDR(DIAG_SUM_PLACES) == DIAG_EXT_BASE) && (DIAG_EXT_ADDR(DIAG_EXT_PLACES) == DIAG_FLASH_END)) ? 1 : -1];
typedef char diag_region_check[(DIAG_SLOT_BASE(2) == DIAG_SUM_BASE) ? 1 : -1];
typedef char diag_sum_region_check[(DIAG_SUM_ADDR(DIAG_SUM_PLACES) <= DIAG_FLASH_END) ? 1 : -1];
typedef char diag_sum_pages_check[(DIAG_SUM_PAGES * DIAG_PAGE_BYTES == DIAG_RIDE_BYTES) ? 1 : -1];

#define DIAG_SUM_MIN_ON_PASSES  400u        // 2 s of drive-on time before a session is written at all
#define DIAG_AUTO_MIN_ON_PASSES 2000u       // 10 s more drive-on time than at the last save ...
#define DIAG_AUTO_STILL_MS      5000u       // ... and 5 s at standstill with the drive off
#define DIAG_SAVE_PAGE_GAP_MS   52u         // between two page operations (the speed values are refreshed in between)

// ---- provided by diag.c on the controller and by the host test
bool diag_flash_page(uint32_t addr, const uint32_t *src);      // src 0 = erase. Refuses addresses outside the region
uint16_t diag_page_crc(const uint8_t *p, uint32_t crc_off, uint32_t len);     // reg images (diag_store.c)
bool diag_flash_read_ok(void);                                  // no double-bit error since diag_flash_read_begin()
void diag_flash_read_begin(void);
void crc16(uint8_t ui8_data, uint16_t *ui16_crc);               // common.c
#ifdef DIAG_HOST
extern uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START];
extern uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE];        // M19g: the four pages below the region
#define DIAG_FLASH_PTR(addr)    ((const uint8_t *) (((addr) < DIAG_FLASH_START) ? &diag_host_low[(addr) - DIAG_LOW_BASE] \
                                                                                : &diag_host_flash[(addr) - DIAG_FLASH_START]))
#else
#define DIAG_FLASH_PTR(addr)    ((const uint8_t *) (addr))
#endif

uint16_t diag_crc(uint16_t crc, const uint8_t *p, uint16_t n);

// ---- command freshness
typedef struct {
    uint8_t stored_seq;         // the last command number taken
    uint8_t base_taken;         // a DIAG frame has been seen since the firmware became ready
} diag_seq_t;
#define DIAG_SEQ_REPEAT     0u  // a query, or the command already taken: nothing to do
#define DIAG_SEQ_EXECUTE    1u
#define DIAG_SEQ_REFUSE     2u  // a new number, but not to be run (not ready, or left over): answer "busy"
uint8_t diag_seq_check(diag_seq_t *q, uint8_t is_command, uint8_t seq, uint8_t ready);

// ---- capture slots
bool diag_slot_check(uint8_t s);

// ---- the save machine: summary first, then the capture
// A3's other half (549; the hub 2026-12-12 03:36): the regulator's page is saved only where its pass runs - diag.h's
// DIAG_REGP_PASS (!DIAG_BUS_REC), the same condition written here from the variant's switches; diag.c checks the two
// agree. Without it: no regulator page is written or read, the trip page follows the extension page directly, and
// diag_sv.regp stays 0 (its fields stay, so diag_save_t keeps its layout). A host test may set it itself
#ifndef DIAG_REGP_SAVE
#if defined(DIAG_START_SAFE) && DIAG_START_SAFE && defined(TQ_WAVE_REC) && TQ_WAVE_REC && !(defined(DIAG_FV) && DIAG_FV)
#define DIAG_REGP_SAVE          0
#else
#define DIAG_REGP_SAVE          1
#endif
#endif
// C5 (the hub's rulings of 2026-12-10): no watchdog gap of the ride record's save holds more than one page (256 B) of
// checksum or compare, and a gap that holds a page operation holds nothing else (diag.c diag_flash_page serves the
// watchdog after the page). One switch, the next-base generation's: the images before it keep their bytes.
#ifndef DIAG_SAVE_SLICE
#if defined(DIAG_START_SAFE) && DIAG_START_SAFE && !(defined(DIAG_FV) && DIAG_FV)   // (the fixed-vector image has no save)
#define DIAG_SAVE_SLICE         1
#else
#define DIAG_SAVE_SLICE         0
#endif
#endif
uint16_t diag_slice(uint16_t crc, const uint8_t *p, uint32_t n);      // a save's checksum: n 1 ... 256, at most 256 B in a pass (a host
                                                                      // harness ends on more)
typedef struct {
    // summary places, from the scan at start-up and kept up to date
    uint8_t  valid[DIAG_SUM_PLACES];
    uint32_t session[DIAG_SUM_PLACES];
    uint32_t gen[DIAG_SUM_PLACES];
    uint32_t cur_session;       // this power-on
    uint32_t next_gen;
    int8_t   cur_place;         // place of this session's newest record, -1 = none yet
    uint8_t  failed;            // bit p: a page of place p failed in this power-on - not picked again
    uint8_t  suspect;           // bit p: marked failed by the newest record at power-on and still invalid
    uint8_t  saves_ok;          // summary saves that succeeded in this power-on
    // the save in progress
    uint8_t  phase;             // 0 idle, 1 summary, 2 capture
    uint8_t  step;
    uint8_t  target;            // summary place being written
#if !defined(DIAG_CAP_PHASE_OUT) || !DIAG_CAP_PHASE_OUT
    uint8_t  slot;              // capture slot being written
    uint8_t  want_capture;
#endif
    uint8_t  manual;            // started by the Save command (the drive stays locked)
    uint8_t  result;            // DIAG_SAVE_R_* collected so far
#if !defined(DIAG_CAP_PHASE_OUT) || !DIAG_CAP_PHASE_OUT
    uint8_t  slot_valid[2];     // 485 (CAP_PHASE_OUT): none - no slots, no capture phase (P0.9 bits 3 / 5 are 0)
#endif
#if DIAG_SAVE_SLICE
    uint8_t  pk_old;            // C5: the pick so far (pk_best) is a page that checks (this and the two below: in holes)
#endif
    uint16_t crc;
    uint32_t last_ms;
    // extension page (diag_ride.h): 0 = none (then the save ends with the record, as before build 91)
    diag_ext_t *ext;
    uint8_t  ext_place;         // place of the last extension page write
    uint8_t  ext_saves;         // extension pages written in this power-on (stops at 255)
#if DIAG_SAVE_SLICE
    uint8_t  sub;               // C5: where inside `step` the save is (0 = at its start): the record's page, the pick's place
    uint8_t  pk_best;           // C5: the pick so far: its place
#endif
#if DIAG_REG_VARIANT
    // the regulator's page (foc_page.h), 256 bytes: 0 = none
    uint32_t *regp;
    uint8_t  regp_saves;        // regulator pages written in this power-on (stops at 255)
    uint8_t  regp_checked;      // extension place 1 has been looked at in this power-on (below)
    uint8_t  regp_place;        // M19g: place of the last regulator page write (0 ... DIAG_REGP_PLACES - 1)
    uint8_t  trip_place;        // M19g: place of the last trip page write
    uint8_t  trip_saves;        // M19g: trip pages written in this power-on (stops at 255)
    uint8_t  trip_sealed;       // M19g: the log's trip count when it was sealed
    uint8_t  trip_done;         // M19g: the count this power-on's trip page holds in flash (0: none written, or erased since)
    uint32_t *trip;             // M19g: the trip page's image in RAM (M25: DIAG_PAGE_BYTES, the trip log first; trip_log.h): 0 = none
#endif
} diag_save_t;

#define DIAG_SAVE_R_SUM_OK      0x01u
#define DIAG_SAVE_R_SUM_FAIL    0x02u   // a page failed, or the bike moved: the place is invalid, the previous record stands
#define DIAG_SAVE_R_CAP_OK      0x04u
#define DIAG_SAVE_R_CAP_FAIL    0x08u

void diag_save_scan(diag_save_t *sv);                   // start-up: slots and summary places
uint8_t diag_sum_pick(const diag_save_t *sv);           // the place the next summary save writes to; DIAG_SUM_PLACES = none left
// start a save. do_summary: write the ride record; do_capture: then the capture to `slot`
void diag_save_start(diag_save_t *sv, uint8_t do_summary, uint8_t do_capture, uint8_t slot, uint8_t manual, uint32_t now_ms);
// one main-loop pass of a running save. still: drive off, motor and wheel speed 0.
// Returns 0 while running, else 0x80 | the DIAG_SAVE_R_* bits; the machine is idle then.
uint8_t diag_save_run(diag_save_t *sv, uint32_t now_ms, uint8_t still, diag_ride_t *ride, diag_header_t *hdr, const uint8_t *buf);
#define DIAG_SAVE_DONE          0x80u
// the 200 Hz step must not change the ride record while it is being written
static inline uint8_t diag_save_holds_ride(const diag_save_t *sv) { return sv->phase == 1u; }

// ---- automatic save
typedef struct {
    uint32_t still_since_ms;
    uint32_t saved_on_passes;   // drive-on passes of the session at its last save
    uint8_t  still;
} diag_auto_t;
// call every main-loop pass; 1 = start an automatic save now
uint8_t diag_auto_due(diag_auto_t *a, uint32_t now_ms, uint8_t still, uint32_t on_passes);

#endif /* DIAG_STORE_H_ */
