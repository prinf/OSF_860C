/*
 * Diagnostics round 1 (branch diag_round1, 2026-11-16) — state machine, DIAG frame
 * (type 5), flash save of a capture, boot check of the saved slots, stack watermark.
 * Compiled only with DIAG_BUILD (main.h). Contract: ebike-docs
 * specs/display-motor-contract.md, "DIAG frame, type 5" (hub commit 90b3c3a).
 */
#include "diag.h"

#if DIAG_BUILD
#include "cybsp.h"
#include "xmc_flash.h"
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "common.h"
#include <string.h>

// ---- motor.c / ebike_app.c state read here (not all of it is in a header) ----
extern volatile uint16_t ADC_Bias_Iu, ADC_Bias_Iv, ADC_Bias_Iw;
extern uint8_t cordic_offset;
extern uint16_t ui16_sector_angle_q8_8[6];
extern uint8_t hall_calib_state;
extern uint16_t hall_pattern_error_counter;
extern uint16_t irq0_max, irq1_max;
extern uint16_t ui16_motor_speed_erps;
extern uint16_t ui16_battery_voltage_filtered_x1000;

// ---- capture buffer, shared with ISR1 (diag_isr.h) ----
diag_rec_t diag_buf[DIAG_SAMPLES] __attribute__((aligned(4)));
volatile uint8_t  diag_isr_mode = DIAG_ISR_OFF;
volatile uint8_t  diag_isr_decimation = 1;
volatile uint8_t  diag_isr_dec_cnt = 0;
volatile uint16_t diag_isr_idx = 0;
volatile uint16_t diag_isr_duty_start = 0;
volatile uint16_t diag_isr_duty_end = 0;

// ---- states (status low nibble) and answers (high nibble) ----
#define ST_NO_DATA      0u
#define ST_ARMED        1u
#define ST_CAPTURING    2u
#define ST_ANALYSING    3u
#define ST_RESULT       4u
#define ST_SAVING       5u
#define ST_SAVED        6u
#define ST_SAVE_FAILED  7u

#define ANS_ACCEPTED    0u
#define ANS_NOT_STILL   1u
#define ANS_BUSY        2u
#define ANS_NO_CAPTURE  3u
#define ANS_UNKNOWN     4u

#define CMD_QUERY       0u
#define CMD_REST        1u
#define CMD_CAPTURE_NOW 2u
#define CMD_ARM_START   3u
#define CMD_SAVE        4u
#define CMD_CANCEL      5u

#define DIAG_AN_SLICE   32u     // records per main-loop pass (analysis)

// ---- flash region: two slots of 33 pages (header + 32 data pages) ----
// The linker FLASH region ends at 0x1000A000 (LENGTH 0x9000), so code can never be
// placed here; 0x1000F000 (unused config page) is outside the region.
#define DIAG_FLASH_START    0x1000A000u
#define DIAG_FLASH_END      0x1000E200u     // exclusive: 66 pages
#define DIAG_PAGE_BYTES     256u
#define DIAG_DATA_PAGES     32u             // 8192 bytes = diag_buf
#define DIAG_SLOT_PAGES     (1u + DIAG_DATA_PAGES)
#define DIAG_SLOT_BASE(s)   (DIAG_FLASH_START + (uint32_t) (s) * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES)
typedef char diag_region_check[(DIAG_SLOT_BASE(2) == DIAG_FLASH_END) ? 1 : -1];
typedef char diag_buf_check[(sizeof(diag_buf) == DIAG_DATA_PAGES * DIAG_PAGE_BYTES) ? 1 : -1];

#define DIAG_STACK_PATTERN  0xA5C3A5C3u
extern uint32_t __initial_sp;   // linker: top of the 1024-byte stack
extern uint32_t stack_size;     // linker symbol whose address is the stack size

static diag_header_t diag_hdr;  // header of the capture in diag_buf (also the slot header page)
static diag_an_t diag_an;
// P0, P1, P4 of the last result; P3 of the last REST (kept apart: only a REST writes it);
// row 2 unused (P2 is live)
static int16_t diag_res[DIAG_PAGES][DIAG_PAGE_VALUES];

static uint8_t diag_state = ST_NO_DATA;
static uint8_t diag_answer = ANS_ACCEPTED;
static uint8_t diag_stored_seq = 0;
static uint8_t diag_gen = 0;
static uint8_t diag_state_before_arm = ST_NO_DATA;
static uint8_t diag_slot_valid[2] = {0, 0};
static uint8_t diag_save_slot = 0;
static uint8_t diag_save_step = 0;
static uint16_t diag_save_crc = 0;
static uint32_t diag_save_last_ms = 0;
// Between two flash pages (interrupts masked ~10 ms each) the main loop runs freely for
// this many ms counts, so ebike_app_controller (every 26 counts) refreshes erps and wheel
// speed at least once and the hall / wheel interrupts run: the standstill re-check before
// each page then reads fresh values. A save takes 34 x ~62 ms ~ 2.1 s.
#define DIAG_SAVE_PAGE_GAP_MS   52u

// HALL_SPEED_TIMER: 1 MHz (HALL_COUNTER_FREQ, main.h) — the unit of irq0_max / irq1_max too
static uint16_t diag_timer_us(void)
{
    return (uint16_t) XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
}

// =====================================================================================
// stack watermark
// =====================================================================================
static uint32_t *diag_stack_bottom(void)
{
    return (uint32_t *) ((uint32_t) &__initial_sp - (uint32_t) &stack_size);
}

void diag_stack_fill(void)
{
    // fill from the bottom of the stack up to 32 bytes below the current stack pointer
    uint32_t *p = diag_stack_bottom();
    uint32_t *sp = (uint32_t *) __get_MSP();
    while (p < (sp - 8)) *p++ = DIAG_STACK_PATTERN;
}

static uint16_t diag_stack_free(void)
{
    const uint32_t *p = diag_stack_bottom();
    const uint32_t *top = &__initial_sp;
    uint16_t n = 0;
    while ((p < top) && (*p == DIAG_STACK_PATTERN)) { p++; n += 4u; }
    return n;
}

// =====================================================================================
// flash: every write goes through diag_flash_page(), which refuses any address
// outside the region
// =====================================================================================
static bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < DIAG_FLASH_START) || (addr > (DIAG_FLASH_END - DIAG_PAGE_BYTES)) || (addr & (DIAG_PAGE_BYTES - 1u))) {
        return false;
    }
    XMC_FLASH_ClearStatus();
    // ISR0/ISR1 run from RAM but read tables in flash, SysTick runs from flash: it is
    // not confirmed that a flash read simply stalls while the NVM is busy, so the
    // interrupts are masked for the page (~10 ms; the drive is off).
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int32_t r = (src == 0) ? XMC_FLASH_ErasePage((uint32_t *) addr)
                           : XMC_FLASH_ProgramVerifyPage((uint32_t *) addr, src);
    __set_PRIMASK(primask);
    return r == (int32_t) NVM_PASS;
}

static uint16_t diag_crc(uint16_t crc, const uint8_t *p, uint16_t n)
{
    while (n--) crc16(*p++, &crc);
    return crc;
}

static bool diag_slot_check(uint8_t s)
{
    const diag_header_t *h = (const diag_header_t *) DIAG_SLOT_BASE(s);
    const uint8_t *data = (const uint8_t *) (DIAG_SLOT_BASE(s) + DIAG_PAGE_BYTES);
    XMC_FLASH_ClearStatus();
    if ((h->f.magic != DIAG_HEADER_MAGIC) || (h->f.version != DIAG_HEADER_VERSION) || (h->f.slot != s)) return false;
    uint16_t crc = diag_crc(0xFFFF, h->b, DIAG_HEADER_CRC_OFFSET);
    crc = diag_crc(crc, data, DIAG_DATA_PAGES * DIAG_PAGE_BYTES);
    uint16_t stored = (uint16_t) h->b[DIAG_HEADER_CRC_OFFSET] | ((uint16_t) h->b[DIAG_HEADER_CRC_OFFSET + 1u] << 8);
    // a double-bit ECC error while reading a half-written page is reported in NVMSTATUS
    if (XMC_FLASH_GetStatus() & NVM_NVMSTATUS_ECC2READ_Msk) return false;
    return crc == stored;
}

void diag_boot(void)
{
    diag_slot_valid[0] = diag_slot_check(0);
    diag_slot_valid[1] = diag_slot_check(1);
    XMC_FLASH_ClearStatus();
}

// =====================================================================================
// capture control
// =====================================================================================
static void diag_snapshot_start(void)
{
    diag_header_fields_t *h = &diag_hdr.f;
    h->bias_u = ADC_Bias_Iu;
    h->bias_v = ADC_Bias_Iv;
    h->bias_w = ADC_Bias_Iw;
    h->cordic_offset = cordic_offset;
    h->hall_reference_angle = hall_reference_angle;
    h->erps_start = ui16_motor_speed_erps;
    h->lead_start_q8_8 = ui16_lead_total_q8_8;
    h->battery_voltage_x1000 = ui16_battery_voltage_filtered_x1000;
    h->adc_battery_current = ui8_adc_battery_current_filtered;
    h->hall_calib_state = hall_calib_state;
    for (uint8_t i = 0; i < 6u; i++) h->sector_q8_8[i] = ui16_sector_angle_q8_8[i];
    h->hall_error_counter = hall_pattern_error_counter;
    h->start_ms = ui32_ms_counter;
}

// a new header for the capture now starting in diag_buf
static void diag_begin_header(uint8_t trigger, uint8_t decimation)
{
    memset(&diag_hdr, 0, sizeof(diag_hdr));
    diag_header_fields_t *h = &diag_hdr.f;
    h->magic = DIAG_HEADER_MAGIC;
    h->version = DIAG_HEADER_VERSION;
    h->build_id = DIAG_BUILD_ID;
    h->trigger = trigger;
    h->decimation = decimation;
    h->slot = 0xFF;
    h->pwm_hz = DIAG_PWM_HZ;
    diag_snapshot_start();
}

// trigger 1 / 3 start at once; trigger 2 only arms ISR1 — the previous capture and
// its header stay intact until the motor really starts (CANCEL can go back to them)
static void diag_start_capture(uint8_t trigger, uint8_t decimation)
{
    diag_isr_mode = DIAG_ISR_OFF;   // ISR1 stops storing before anything is reset
    diag_isr_idx = 0;
    diag_isr_dec_cnt = 0;
    diag_isr_decimation = decimation;
    if (trigger == TRIG_START) {
        diag_isr_mode = DIAG_ISR_WAIT_START;
        diag_state = ST_ARMED;
    } else {
        diag_begin_header(trigger, decimation);
        diag_isr_mode = DIAG_ISR_RECORDING;
        diag_state = ST_CAPTURING;
    }
}

// diag_buf no longer holds the capture P0/P1/P4 describe: state 0 and those pages
// cleared (P3 and the result generation stay)
static void diag_discard(void)
{
    diag_isr_mode = DIAG_ISR_OFF;
    memset(diag_res[0], 0, sizeof(diag_res[0]));
    memset(diag_res[1], 0, sizeof(diag_res[1]));
    memset(diag_res[4], 0, sizeof(diag_res[4]));
    diag_state = ST_NO_DATA;
}

static uint8_t diag_decimation(uint8_t arg)
{
    return ((arg == 2u) || (arg == 4u) || (arg == 8u) || (arg == 16u)) ? arg : 1u;
}

static bool diag_busy(uint8_t st)
{
    return (st == ST_ARMED) || (st == ST_CAPTURING) || (st == ST_ANALYSING) || (st == ST_SAVING);
}

// refusal order (contract): 4 unknown -> 2 busy -> 3 no capture -> 1 not at standstill
static uint8_t diag_execute(uint8_t cmd, uint8_t arg)
{
    switch (cmd) {
    case CMD_REST:
        if (diag_busy(diag_state)) return ANS_BUSY;
        if (!diag_standstill()) return ANS_NOT_STILL;
        diag_start_capture(TRIG_REST, 1u);
        return ANS_ACCEPTED;

    case CMD_CAPTURE_NOW:
        if (diag_busy(diag_state)) return ANS_BUSY;
        diag_start_capture(TRIG_NOW, diag_decimation(arg));
        return ANS_ACCEPTED;

    case CMD_ARM_START:
        if (diag_busy(diag_state) && (diag_state != ST_ARMED)) return ANS_BUSY;  // state 1: re-arm
        if (!diag_standstill()) return ANS_NOT_STILL;
        if (diag_state != ST_ARMED) diag_state_before_arm = diag_state; // in state 1: re-arm
        diag_start_capture(TRIG_START, diag_decimation(arg));
        return ANS_ACCEPTED;

    case CMD_SAVE:
        if (diag_busy(diag_state)) return ANS_BUSY;
        if (diag_state == ST_NO_DATA) return ANS_NO_CAPTURE;   // states 4/6/7 hold a capture
        if (!diag_standstill()) return ANS_NOT_STILL;
        diag_save_slot = (arg == 1u) ? 1u : 0u;
        diag_save_step = 0;
        diag_state = ST_SAVING;
        return ANS_ACCEPTED;

    case CMD_CANCEL:
        if (diag_state == ST_ARMED) {
            diag_isr_mode = DIAG_ISR_OFF;
            if (diag_isr_idx != 0u) diag_discard(); // the motor started in this very pass: old capture overwritten
            else diag_state = diag_state_before_arm;
        }
        return ANS_ACCEPTED;

    default:
        return ANS_UNKNOWN;
    }
}

// =====================================================================================
// pages
// =====================================================================================
static void diag_page_p2(int16_t v[DIAG_PAGE_VALUES])
{
    for (uint8_t i = 0; i < 6u; i++) v[i] = diag_angle_q8_8_to_deg_x10(ui16_sector_angle_q8_8[i]);
    v[6] = diag_sat16(hall_pattern_error_counter);
    v[7] = diag_sat16(irq0_max);
    v[8] = diag_sat16(irq1_max);
    v[9] = diag_sat16(diag_stack_free());
}

static void diag_page(uint8_t page, int16_t v[DIAG_PAGE_VALUES])
{
    uint8_t i;
    switch (page) {
    case 0:
    case 1:
    case 3:
    case 4:
        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = diag_res[page][i];
        if (page == 0u) {
            // bits 0-2 belong to the capture; bits 3-5 are live
            v[9] = (int16_t) ((v[9] & 0x07)
                | (diag_slot_valid[0] ? 0x08 : 0)
                | ((hall_calib_state == HALL_CALIBRATED) ? 0x10 : 0)
                | (diag_slot_valid[1] ? 0x20 : 0));
        }
        break;
    case 2:
        diag_page_p2(v);
        break;
    default:
        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 0;
        break;
    }
}

// =====================================================================================
// main-loop task: capture end -> analysis (sliced) -> result; flash save (one page per pass)
// =====================================================================================
static void diag_finish(void)
{
    diag_header_fields_t *h = &diag_hdr.f;
    if ((h->trigger == TRIG_REST) && diag_an.enabled_seen) {
        // the drive was enabled in the REST window: dropped, P3 keeps its values
        diag_discard();
        return;
    }
    diag_results(h, &diag_an, diag_res[0], diag_res[1], diag_res[3], diag_res[4]);

    diag_gen = (diag_gen == 255u) ? 1u : (uint8_t) (diag_gen + 1u);
    h->result_gen = diag_gen;
    for (uint8_t pg = 0; pg < DIAG_PAGES; pg++) diag_page(pg, h->page[pg]);
    diag_state = ST_RESULT;
}

// the slot's valid flag is cleared at step 0 right before its header page is erased, so
// a save stopped before that leaves a valid slot valid
static void diag_save_fail(void)
{
    diag_state = ST_SAVE_FAILED;
}

static void diag_save_run(void)
{
    uint32_t base = DIAG_SLOT_BASE(diag_save_slot);
    if ((diag_save_step != 0u) && ((uint32_t) (ui32_ms_counter - diag_save_last_ms) < DIAG_SAVE_PAGE_GAP_MS)) return;
    diag_save_last_ms = ui32_ms_counter;
    if (!diag_standstill()) {           // re-checked before every page
        diag_save_fail();
        return;
    }
    if (diag_save_step == 0u) {
        // header page erased first: a half-written slot is never valid
        diag_slot_valid[diag_save_slot] = 0;
        diag_hdr.f.slot = diag_save_slot;
        diag_save_crc = diag_crc(0xFFFF, diag_hdr.b, DIAG_HEADER_CRC_OFFSET);
        if (!diag_flash_page(base, 0)) { diag_save_fail(); return; }
    } else if (diag_save_step <= DIAG_DATA_PAGES) {
        const uint8_t *src = (const uint8_t *) diag_buf + (uint32_t) (diag_save_step - 1u) * DIAG_PAGE_BYTES;
        diag_save_crc = diag_crc(diag_save_crc, src, DIAG_PAGE_BYTES);
        if (!diag_flash_page(base + (uint32_t) diag_save_step * DIAG_PAGE_BYTES, (const uint32_t *) src)) {
            diag_save_fail();
            return;
        }
    } else if (diag_save_step == (DIAG_DATA_PAGES + 1u)) {
        // header with the CRC over header + data last: the commit marker
        diag_hdr.b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) (diag_save_crc & 0xFFu);
        diag_hdr.b[DIAG_HEADER_CRC_OFFSET + 1u] = (uint8_t) (diag_save_crc >> 8);
        if (!diag_flash_page(base, diag_hdr.w)) { diag_save_fail(); return; }
    } else {
        // read the slot back from flash and compare before reporting "saved"
        const uint32_t *fl = (const uint32_t *) base;
        const uint32_t *data = (const uint32_t *) diag_buf;
        XMC_FLASH_ClearStatus();
        for (uint16_t i = 0; i < (DIAG_PAGE_BYTES / 4u); i++) {
            if (fl[i] != diag_hdr.w[i]) { diag_save_fail(); return; }
        }
        for (uint16_t i = 0; i < (DIAG_DATA_PAGES * DIAG_PAGE_BYTES / 4u); i++) {
            if (fl[(DIAG_PAGE_BYTES / 4u) + i] != data[i]) { diag_save_fail(); return; }
        }
        if (XMC_FLASH_GetStatus() & NVM_NVMSTATUS_ECC2READ_Msk) { diag_save_fail(); return; }
        diag_slot_valid[diag_save_slot] = 1;
        diag_state = ST_SAVED;
        return;
    }
    diag_save_step++;
}

void diag_task(void)
{
    diag_header_fields_t *h = &diag_hdr.f;
    switch (diag_state) {
    case ST_ARMED:
        if (diag_isr_idx != 0u) {
            // ISR1 saw the motor start and stored a record: the old capture is gone now
            diag_begin_header(TRIG_START, diag_isr_decimation);
            diag_state = ST_CAPTURING;
        }
        break;

    case ST_CAPTURING:
        if (diag_isr_mode == DIAG_ISR_OFF) {    // ISR1 stored the last record
            h->samples = diag_isr_idx;
            h->duty_start = diag_isr_duty_start;
            h->duty_end = diag_isr_duty_end;
            h->erps_end = ui16_motor_speed_erps;
            h->lead_end_q8_8 = ui16_lead_total_q8_8;
            uint16_t bias[3] = { h->bias_u, h->bias_v, h->bias_w };
            diag_an_start(&diag_an, diag_buf, h->samples, bias, h->cordic_offset, h->trigger == TRIG_NOW);
            diag_state = ST_ANALYSING;
        }
        break;

    case ST_ANALYSING: {
        uint16_t t0 = diag_timer_us();
        uint8_t done = diag_an_step(&diag_an, DIAG_AN_SLICE);
        uint16_t dt = (uint16_t) (diag_timer_us() - t0);
        if (dt > h->an_slice_max_us) h->an_slice_max_us = dt;
        if (done) diag_finish();
        break;
    }

    case ST_SAVING:
        diag_save_run();
        break;

    default:
        break;
    }
}

// =====================================================================================
// DIAG frame (type 5): execute first, then reply (24 payload bytes, always)
// =====================================================================================
uint8_t diag_frame(const volatile uint8_t *rx, uint8_t rx_len, volatile uint8_t *tx)
{
    uint8_t cmd = CMD_QUERY, arg = 0, seq = 0, page = 0;
    if (rx_len >= 7u) {     // len 7 = 4 payload bytes; a shorter request is read as QUERY of page 0
        cmd = rx[0];
        arg = rx[1];
        seq = rx[2];
        page = rx[3];
    }
    if ((cmd != CMD_QUERY) && (seq != diag_stored_seq)) {
        diag_stored_seq = seq;
        diag_answer = diag_execute(cmd, arg);
    }
    int16_t v[DIAG_PAGE_VALUES];
    diag_page(page, v);
    tx[0] = seq;
    tx[1] = (uint8_t) ((diag_state & 0x0Fu) | (diag_answer << 4));
    tx[2] = page;
    tx[3] = diag_gen;
    for (uint8_t i = 0; i < DIAG_PAGE_VALUES; i++) {
        tx[4u + 2u * i] = (uint8_t) ((uint16_t) v[i] & 0xFFu);
        tx[5u + 2u * i] = (uint8_t) ((uint16_t) v[i] >> 8);
    }
    return DIAG_REPLY_PAYLOAD;
}

void diag_seq_reset(void)
{
    diag_stored_seq = 0;
}

bool diag_drive_locked(void)
{
    return diag_state == ST_SAVING;
}
#endif /* DIAG_BUILD */
