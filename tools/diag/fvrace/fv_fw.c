// fv_race: the FIRMWARE's sequencer (foc_fv.c, build 457) on the race harness - `fv_race.py run --seq fvrace/fv_fw.c`.
// This file is the host adapter alone: it maps the sequencer's inputs to the harness's names and stubs the ring, then
// includes foc_fv.c unchanged. In the image the same names come from foc_fv.c's FIRMWARE ADAPTER block.
//   the pass's means      <- fvr_in_mean (along the vector; 15-bit = counts << 3; across: 0)
//   the hall transitions  <- fvr_in_hall_count / fvr_in_hall_dir (each increment one transition, in its direction)
//   the patterns 0 / 7    <- fvr_in_hall_bad (records seen with them, abort 14); the pattern now valid <- fvr_in_hall_valid
//   the pattern now       <- fvr_in_hall_pat (ruling (i): between arms the pass compares it; sector = pattern - 1)
//   the sector, the axis  <- the pattern's sector, A axis 43 for every sector
//   the ring              <- no freeze, no copy (the read-out has its own test: fv_read.py)
#define FV_RACE_HOST 1
#include "fvr_env.h"
#include "fv_seq.h"

static void fv_on_hall(int8_t dir);

// 497 (the delta review's D1): fv_race_test.c can make ISR0's count run out at the instruction the reviewer chose - right
// after the pass's flag test, where the arm's part of the pass first reads the current (one shot, then cleared)
void (*volatile fvr_iq_hook)(void);
static inline int32_t fva_iq(void) { if (fvr_iq_hook) fvr_iq_hook(); return (int32_t) fvr_in_mean << 3; }
static inline int32_t fva_id(void) { return 0; }

const int fvr_seq_fw = 1;                     // the harness's scenarios for the firmware alone (the kept axis)
static uint16_t fva_hall_seen;
static void fva_scan_start(void) { fva_hall_seen = fvr_in_hall_count; }     // ruling (i): from the token on
static inline uint8_t fva_hall_now(void) { return (uint8_t) (fvr_in_hall_pat & 7u); }
static void fva_hall_poll(void)
{
    uint16_t c = fvr_in_hall_count;
    while (fva_hall_seen != c) { fva_hall_seen++; fv_on_hall(fvr_in_hall_dir); }
}

static inline uint8_t fva_sector(void) { uint8_t p = fva_hall_now(); return (uint8_t) ((p >= 1u && p <= 6u) ? p - 1u : 0u); }
static inline uint8_t fva_hall_valid(void) { return fvr_in_hall_valid; }
static inline uint16_t fva_hall_bad(void) { return fvr_in_hall_bad; }
static inline uint8_t fva_axis_for(uint8_t sector) { (void) sector; return 43u; }
static inline uint8_t fva_freeze(uint16_t post) { (void) post; return 1u; }
static inline uint8_t fva_frozen(uint16_t *idx, uint8_t *ring) { *idx = 0u; *ring = 0u; return 1u; }
static inline uint16_t fva_ring_now(uint8_t *run) { *run = 0u; return 0u; }
static inline uint16_t fva_copy(fv_rec_t *dst, uint16_t from, uint8_t run, uint8_t duty)
{
    (void) dst; (void) from; (void) run; (void) duty;
    return 0xFFFFu;
}

// 493 (the hub's ruling of 2026-12-10, image review F1): the hold count is compiled with M44's motor.c (FVR_SS 1, the
// fixed-vector image's own); --ss 0 is 457, which has none. The harness models ISR0's count (fv_race_test.c isr_ms)
#define FV_HOLD FVR_SS
#include "fv_fw_body.h"
