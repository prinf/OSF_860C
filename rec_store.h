// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: THE AREA AND ITS BLOCKS (rec_store.c; TQ_WAVE_REC builds alone). ebike-docs
 * specs/recording-cards-contract.md section 7 is the contract; research/g1-engine-design-2026-12-10.md the design.
 *
 * THE BORDER. This unit owns the recording area: its area page, the boot scan, the free pages, the 64 B block header,
 * the block write and its delete. It is the only one that writes the recorder's flash, and only through tqrec_flash (the guard).
 * It reads the data to save through tqrec_seg() (the ring's unit, rec_ring.c) and the checksum through diag_slice()
 * (at most 256 B a watchdog gap). It knows no state, no recipe, no command. Called by the main loop alone.
 *
 * THE AREA, form 3: TQREC_AREA_BASE ... 0x100101FF, 57 pages behind the 9 code pages (linker.ld's TQCODE). Page 0 =
 * the area page: magic u32 at 0, epoch u16 at 4, build id u16 at 6, the form u8 at 8, 0xFF to 253, crc16 at 254.
 *   form 3, its crc   VALID
 *   erased            EMPTY: the first block writes the area page (epoch = one above every epoch in the headers)
 *   anything else     EMPTY too if no page behind it begins a block of form 3 (its magic, an epoch not 0: another
 *                     image's leftovers; the bytes alone are nobody's). With one, NOT READY: a damaged area, whose
 *                     blocks may still be read: nothing is written; the probe's erase step (the mailbox) empties it
 * Nothing is written or erased at boot: an EMPTY area's first accepted Save writes its area page, at a standstill.
 * Blocks from page 1: the 64 B header, its data, padded to whole pages with 0xFF. The header's page is written LAST,
 * each page after DIAG_SAVE_PAGE_GAP_MS, at a standstill, and read back. A page operation has its watchdog gap to
 * itself (diag_flash_page serves the watchdog before and after the page).
 * THE BOOT SCAN goes over EVERY page: a block counts with its magic, form, this epoch, its length inside the area and
 * its crc, and no other such header in its pages: so a damaged header never hides a good block, and no page is read
 * for two blocks' crcs, whatever the flash holds (the scan's time).
 * THE FREE PAGES are those no block that counts covers. A block goes into the first run of them that is long enough;
 * nothing is moved. So the room for a block is the LONGEST run.
 * A DELETE erases the block's header page, at a standstill, and reads it back: its pages are free, the data still in
 * them nobody's. Not erased after REC_DEL_TRIES, or the bike moved: it stays a block that counts until the next boot's
 * crc. A block is named by its session, index AND crc: a session's number can come twice, and an index again after a
 * delete and a power-on.
 *
 * THE CODE PAGES (flash 0x1000C000 ... 0x1000C8FF, 9 pages; linker.ld's section .tqrec_code, the recorder's images
 * only): the cold code, so that the image fits (the hub's rulings of 2026-12-09 and 12-10). Nothing writes them at run
 * time: tqrec_flash refuses every address below the area.
 *
 * THE ERASE MAILBOX (the hub's ruling of 2026-12-09: the FIRMWARE erases the area page, never the probe's loader).
 * tqrec_mbox 8 B of .bss (zero at every boot; not NOLOAD). hubmon2 writes the request as two aligned words, the
 * second FIRST: +4 the check value of the area page as the hub's kept dump holds it, with +6 answer 0; then +0 the
 * key, TQREC_ERASE_KEY = the magic in its high half and the magic's complement in its low half. The main loop
 * (tqrec_erase_poll, every pass, before anything else of the recorder) acts on a non-zero key only, once: it refuses
 * unless the key is right (answer BAD: a wrong magic or a wrong complement), the bike stands with the drive off
 * (NOT_STILL), no Save of any kind runs (SAVING), and the check value recomputed FROM FLASH NOW equals the request's
 * (CHANGED); then it erases exactly the area page through tqrec_flash (its guard), reads the area as a boot does (else
 * than EMPTY: FAILED)
 * and starts an empty area (a new epoch, no block) without touching the ring. Every use, accepted or refused,
 * zeroes the key and the check value and leaves the answer word: TQREC_ERASE_ANS | the reason (below), read back by
 * hubmon2.
 * THE CHECK VALUE = diag_crc(diag_crc(0xFFFF, page + 128, 128), page, 128): the crc of the page with its halves
 * swapped. Not the crc of the 256 B in order: a valid area page ends in its own crc, and a crc over a message with its
 * crc appended is 0 for EVERY valid page (found by the host test), so it would not tell one epoch's page from another.
 */
#ifndef REC_STORE_H_
#define REC_STORE_H_

#include <stdint.h>

#define TQREC_CODE_BASE         0x1000C000u                                     // linker.ld's TQCODE (14 pages: image 3)
#define TQREC_AREA_BASE         0x1000CE00                                      // THE one place of the area's start (537 / 545: 0x1000C900; no suffix: rec_store.c hands it to the assembler)
#define TQREC_AREA_END          0x10010200u                                     // exclusive: the ride summary's page
#define TQREC_AREA_PAGES        ((TQREC_AREA_END - TQREC_AREA_BASE) / 256u)     // 52 (page 0 the area page; 537 / 545: 57)
#define TQREC_AREA_MAGIC        0x41525154u     // "TQRA"
#define TQREC_BLOCK_MAGIC       0x33525154u     // "TQR3" (forms 1 and 2: "TQRB")
#define TQREC_FORM              3u
#define TQREC_HDR               64u
#define TQREC_AREA_CRC          254u
#define TQREC_A_EPOCH           4u
#define TQREC_A_FORM            8u

// the header's flags
#define TQREC_F_CUT             1u
#define TQREC_F_LOST            2u
#define TQREC_F_RETRIED         4u

// the header's source

// the block header (64 B, little-endian; every field at its own alignment)
typedef struct {
    uint32_t magic;             //  0
    uint8_t  form;              //  4: TQREC_FORM
    uint8_t  hdr_len;           //  5: TQREC_HDR
    uint8_t  recipe;            //  6
    uint8_t  flags;             //  7: TQREC_F_*
    uint16_t session;           //  8: the ride record's power-on session (low 16 bits)
    uint8_t  index;             // 10: 1 ... 255 in this session
    uint8_t  card;              // 11
    uint16_t epoch;             // 12
    uint16_t data_len;          // 14: data bytes after the header
    uint8_t  frame;             // 16: bytes a frame (0: a formatter recipe)
    uint8_t  source;            // 17: the catalogue's REC_SRC_*
    uint8_t  period;            // 18
    uint8_t  nsig;              // 19
    uint8_t  sig[16];           // 20
    uint16_t pre_n;             // 36: frames before the trigger
    uint8_t  trig_sig;          // 38
    uint8_t  trig_mode;         // 39
    uint16_t trig_level;        // 40
    uint8_t  hold;              // 42
    uint8_t  arm_t;             // 43
    uint32_t trig_ms;           // 44
    uint16_t dur;               // 48: 0.1 s
    uint16_t minutes;           // 50
    uint16_t vbat;              // 52: 0.01 V
    uint8_t  level;             // 54: the assist level
    uint8_t  mode;              // 55: the riding mode
    uint16_t off_raw;           // 56: offset_init
    uint16_t off_clamp;         // 58: offset_init clamped to offset_set +- 60
    uint16_t build;             // 60
    uint16_t crc;               // 62: crc16 (0xFFFF start) over bytes 0-61 and the data (not the padding)
} tqrec_hdr_t;
#define TQREC_H_CRC             62u
typedef char tqrec_hdr_check[(sizeof(tqrec_hdr_t) == TQREC_HDR) ? 1 : -1];

// area states
#define TQREC_NOT_READY         0u
#define TQREC_EMPTY             1u
#define TQREC_VALID             2u

// rec_save_step
#define TQREC_RUNNING           0u
#define TQREC_DONE_OK           1u
#define TQREC_DONE_FAIL         2u      // a page failed
#define TQREC_DONE_MOVED        3u      // the bike moved before a page

typedef struct {
    uint8_t  area;              // TQREC_NOT_READY / EMPTY / VALID
    uint8_t  sv_p;              // the page the block being saved begins at
    uint8_t  blocks;            // that count
    uint8_t  index;             // the highest index saved in this session (0: none)
    uint8_t  sv_step, sv_np;
    uint16_t epoch;
    uint32_t at[2];             // a bit a page: a block that counts begins there
    uint16_t sv_crc;
    uint8_t  sv_sub, er;        // where inside the step (REC_SV_...); the mailbox's erase (REC_ER_...)
    uint8_t  del, del_n;        // the page being deleted (0: none), and its passes: even, an erase next; odd, its read-back
    uint32_t sv_last_ms;
    tqrec_hdr_t hdr;            // the block being saved: its caller fills it between rec_save_hdr and rec_save_start
} tqrec_area_t;
extern tqrec_area_t tqrec_a;

void rec_store_boot(uint16_t session);      // the boot scan
static inline uint32_t rec_ready(void) { return tqrec_a.area != TQREC_NOT_READY; }
static inline uint8_t rec_index(void) { return tqrec_a.index; }         // the last block saved in this session
static inline tqrec_hdr_t *rec_hdr(void) { return &tqrec_a.hdr; }       // the header rec_save_hdr has begun
uint32_t rec_runs(uint32_t np);             // the free pages: the longest run << 8 | the first page of the first run of np (0: none)
uint32_t rec_free(void);                    // the longest run of free pages (0: not ready)
uint8_t rec_fits(uint32_t np);              // a block of np pages can be saved: room for it, an index left in this session
uint32_t rec_pages(uint32_t len);           // the pages of a block of len data bytes
tqrec_hdr_t *rec_save_hdr(uint16_t session);            // the header of the next block, cleared, this unit's fields in it
void rec_save_start(uint32_t now_ms);       // refused (the step then answers DONE_FAIL, no page operation): the area not ready,
                                            //   no data, more pages than are free, no index left in this session
uint8_t rec_save_step(uint32_t now_ms, uint8_t still);  // one pass: TQREC_RUNNING / DONE_OK / DONE_...
const tqrec_hdr_t *rec_nth(uint32_t n);     // the header of the n-th block that counts, 0 the newest; 0: none
uint8_t rec_delete(uint32_t session, uint32_t index, uint32_t crc);     // a delete begins; 0: no such block
uint8_t rec_delete_step(uint32_t now_ms, uint8_t still);    // one pass; 0: no delete runs
static inline uint32_t rec_blocks(void) { return tqrec_a.blocks; }
static inline uint32_t rec_deleting(void) { return tqrec_a.del; }
#define REC_DEL_TRIES           3u
uint8_t tqrec_flash(uint32_t addr, const uint32_t *src);    // every page operation of the recorder: the area only
void tqrec_erase_poll(uint8_t still, uint8_t saving);       // the erase mailbox (above), every main-loop pass

// provided by the ring's unit: the saved segment's byte at o (0 = its oldest)
uint32_t tqrec_seg(uint32_t o);

// the erase mailbox
typedef struct {
    uint32_t key;           // +0 TQREC_ERASE_KEY: the trigger, written last
    uint16_t crc;           // +4 the area page's check value (above) as the hub's dump holds it
    uint16_t answer;        // +6 TQREC_ERASE_ANS | reason after a use; 0 = none since the request
} tqrec_mbox_t;
extern volatile tqrec_mbox_t tqrec_mbox;
#define TQREC_ERASE_MAGIC       0x5EA7u
#define TQREC_ERASE_KEY         ((TQREC_ERASE_MAGIC << 16) | (~TQREC_ERASE_MAGIC & 0xFFFFu))   // 0x5EA7A158
#define TQREC_ERASE_ANS         0xE500u
#define TQREC_ERASE_DONE        1u      // the area page erased, and the area reads EMPTY as at a boot
#define TQREC_ERASE_BAD         2u      // the key wrong (the magic or its complement): nothing done
#define TQREC_ERASE_NOT_STILL   3u      // the bike moves, or the drive is on
#define TQREC_ERASE_SAVING      4u      // a Save runs (the block Save or the ride record's)
#define TQREC_ERASE_CHANGED     5u      // the area page in flash is not the one the request names
#define TQREC_ERASE_FAILED      6u      // the page operation failed, or the area does not read EMPTY

#endif /* REC_STORE_H_ */
