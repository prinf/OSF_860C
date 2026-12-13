// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics round 1 (branch diag_round1, 2026-11-16) — state machine, DIAG frame
 * (type 5), flash save of a capture, boot check of the saved slots, stack watermark.
 * Compiled only with DIAG_BUILD (main.h). Contract: ebike-docs
 * specs/display-motor-contract.md, "DIAG frame, type 5" (hub commit 90b3c3a).
 */
#include "diag.h"

#if DIAG_BUILD
#include "diag_peak.h"
#include "diag_ride.h"
#include "diag_store.h"
#include "battery_zero.h"
#include "battery_scale.h"
#include "foc_shadow.h"
#include "lead_trim.h"
#include "diag_trig.h"
#include "cybsp.h"
#include "xmc_flash.h"
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "common.h"
#include <string.h>
#if DIAG_MATH_CHECK
#include "diag_math.h"          // M35 part 3: the self-check's step and a Save's page never in one pass (review M35 M1)
#endif
#if TQ_KSUM
#include "ksum.h"               // M37 commit 4: a display Save freezes the k sums (systick.c z_zz_ksum)
extern ksum_t z_zz_ksum;
#endif
#if DIAG_L2_REC
#include "foc_l2.h"               // M42: the L2 record (l2_ram below)
#endif
#if DIAG_L2H
#include "foc_l2h.h"              // M42 image 2: the hall cure's would-fire counters (l2h_ram below)
#endif
#if TQ_WAVE_REC
#include "rec_engine.h"           // the guided recordings (cmd 7 / 8, page 6, the self-save)
#if DIAG_LOOP
#include "loop_hook.h"            // L1 (557): loop_ride, the ride record's three numbers
#endif
#include "rec_ring.h"
#endif
#if DIAG_FV
uint32_t diag_save_running(void);   // M46: foc_fv.c reads it (refusal 9, abort 11; 457 never starts a Save)
#endif

// ---- motor.c / ebike_app.c state read here (not all of it is in a header) ----
// (ADC_Bias_Iu / Iv / Iw, cordic_offset, irq1_max, ui16_angle_for_id_prev_q8_8, the battery readings and the
// fault flags: motor.h, members of motor_isr since M11)
extern uint16_t ui16_sector_angle_q8_8[6];
extern uint8_t hall_calib_state;
extern uint16_t hall_pattern_error_counter;
extern uint16_t irq0_max;
extern uint16_t ui16_motor_speed_erps;
extern uint16_t ui16_battery_voltage_filtered_x1000;

// ---- capture buffer, shared with ISR1 (diag_isr.h) ----
// (M33: one record in reg-rel, DIAG_ISR_SAMPLES in diag.h; ISR1's hook and the variables it reads stay)
diag_rec_t diag_buf[DIAG_ISR_SAMPLES] __attribute__((aligned(4)));
volatile uint8_t  diag_isr_mode = DIAG_ISR_OFF;
volatile uint8_t  diag_isr_decimation = 1;
volatile uint8_t  diag_isr_dec_cnt = 0;
volatile uint16_t diag_isr_idx = 0;
volatile uint16_t diag_isr_duty_start = 0;
volatile uint16_t diag_isr_duty_end = 0;
volatile uint8_t  diag_isr0_duty = 0;
// not volatile: ISR1 writes it only while a capture runs, the main loop reads it only
// after ISR1 has switched itself off (diag_isr_mode == DIAG_ISR_OFF)
uint16_t diag_isr_lead[DIAG_ISR_LEAD_SAMPLES];
// ring capture (trigger 4) and delayed start: written here while ISR1 is off, then ISR1's
uint32_t diag_isr_delay_cycles = 0;
uint32_t diag_isr_delay_cnt = 0;
#if !DIAG_CAPTURE_RETIRED
volatile uint8_t  diag_isr_wrapped = 0;
volatile uint16_t diag_isr_after = 0;
uint16_t diag_isr_post = DIAG_TRIG_RELEASE_POST_DEFAULT;
uint8_t  diag_isr_release_drop = DIAG_TRIG_RELEASE_DROP_DEFAULT;
uint8_t  diag_isr_release_min_duty = DIAG_TRIG_RELEASE_MIN_DUTY_DEFAULT;
diag_release_t diag_isr_release;

// what ARM_START arms (diag.h); may be written over the debug link
volatile diag_trig_cfg_t diag_trig_cfg = {
    DIAG_TRIG_ARM_MODE_DEFAULT, DIAG_TRIG_DECIMATION_DEFAULT, DIAG_TRIG_START_DELAY_MS_DEFAULT,
    DIAG_TRIG_RELEASE_DROP_DEFAULT, DIAG_TRIG_RELEASE_MIN_DUTY_DEFAULT, DIAG_TRIG_RELEASE_POST_DEFAULT
};
#endif

#if DIAG_ACT
#include "loop_act_hook.h"      // L2 (573): ACT_LEVELS, ACT_LOWER_BY for the identity
#endif
#define DIAG_STR2(x) #x
#define DIAG_STR(x) DIAG_STR2(x)
// image 1's parts, said in the identity of every ride image
#if DIAG_EFFORT
#define EFFORT_TEXT " effort"
#else
#define EFFORT_TEXT ""
#endif
#if DIAG_HALL_COUNT
#define HALL_TEXT " halls"
#else
#define HALL_TEXT ""
#endif
#if DIAG_BUS_STOP
#define BUS_TEXT " bus stop"
#elif DIAG_BUS_REC
#define BUS_TEXT " bus"
#else
#define BUS_TEXT ""
#endif
#if DIAG_CATCH_UP
#define IMAGE1_TEXT EFFORT_TEXT " ramp" HALL_TEXT BUS_TEXT
#else
#define IMAGE1_TEXT EFFORT_TEXT HALL_TEXT BUS_TEXT
#endif
#define REG_TEXT " id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; HOLD above 200erps and SPEED-EDGE 4.7erps/V; T1; latch->trim mode 1)"
#if DIAG_LOOP                   // L1 (557'): what the loop image no longer holds, named, and the shadow it holds; short (flash, the count's #5)
#if DIAG_ACT                    // L2 (573): STAND-ONLY; the demand from the stand's run table alone
#define LOOP_TEXT " peak_hold=OUT(peak_all ISR1's; rail_n ISR1's)" \
    " loop=ACT(ISR0 pass 1/4, not in a hall cycle) STAND-ONLY(demand: the run table alone, levels " DIAG_STR(ACT_LEVELS) ";" \
    " in: rx4 level, rx5 b1 b2 b4 b5, the throttle, the lever; enable at rest)" \
    " trip=28A(lower_by " DIAG_STR(ACT_LOWER_BY) " .data) PLANTED(frame +40deg step; lower_by 1325 step)" \
    " stops(sum 2A/20 passes, 60V, overrun, vcheck, speed; (b) for speed and vcheck)"
#else
#define LOOP_TEXT " peak_hold=OUT(peak_all ISR1's; rail_n ISR1's)" \
    " loop=SHADOW(acts on nothing; recipe 8 only; ride peak_count 0-2: pass min, max, CORDIC wait)"
#endif
#define CAT_TEXT "catalogue 4, level 3"
#else
#define LOOP_TEXT ""
#define CAT_TEXT "catalogue 2"
#endif
// read back by tools/diag/ident.py from a hex or elf; read once at boot through a
// volatile pointer so that neither the compiler nor the linker drops it
// L2 (573 alone; the hub's ruling of 2026-12-13): the identity in a section of its own, .act_ident, which linker.ld places
// last in .text (nothing else has it): 573's code before it is shorter than the others' and took the string below
// pitstop.sh's ident read. Every other image: the section the compiler gives (no byte changes)
#if DIAG_ACT
#define DIAG_IDENT_SECTION      __attribute__((section(".act_ident")))
#define DIAG_IDENT_SECNAME      ".act_ident"
#else
#define DIAG_IDENT_SECTION
#define DIAG_IDENT_SECNAME      ".rodata.diag_ident"
#endif
const char diag_ident[] DIAG_IDENT_SECTION = "OSF860C-DIAG build=" DIAG_STR(DIAG_BUILD_ID) " variant=" DIAG_VARIANT_NAME
#if DIAG_DERIVED_WHEEL_SPEED
    " wheel_speed=derived-from-motor STAND-ONLY"
#if DIAG_STAND_LEAN
    " no-startup-boost no-onboard-analysis RELEASE-PROBES(ramp, lead)"
#endif
#else
    " wheel_speed=sensor"
#endif
#if FOC_REL_ON
    " lead_trim=CORRECTED(mode 2)" REG_TEXT " release=R(above 250erps, -25deg)"
#if DIAG_FV                                                    // M46: 457 = 441's text plus the fixed-vector step's
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; "
#if DIAG_START_SAFE                                            // 489 / 493 / 497 = 457 plus M44 + M49 (the hub's ruling (a) of 2026-12-10):
    "latch to 373's law, start value 30"                       // M49's latch, named as 477's text names it
#else
    "latch"
#endif
    ") ped_record=RECORDING(form 0x36)"
    " l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)"
    " fixed_vector=STAND ONLY(half 1; NO ASSIST: levers and pedals give nothing; arms A D Q K by the hub's token; trip 400 while armed; cap 37)"
#if DIAG_START_SAFE                                            // 489 / 493 / 497: M44's text, as 477's
    " start_safe=M44(each try masked, the flag and the trips re-tested; 10 counted tries, then fatal; zero learning with the timers stopped; belt 2 ticks with a main-loop pass, fatal at the enable after the 3rd) temperature_limit=OUT"
#endif
#if DIAG_FV_HOLD                                               // 497: the hold's second owner (image review F1), never silent (D1)
    " fv_hold=ISR0(192 cycles = 10 ms without a pass: duty 0, sticky flag until a power-off; the arm ends by abort 15, the session ended; refusal 17)"
#endif
    ;
#elif DIAG_START_SAFE && TQ_WAVE_REC                           // 537 = 529 plus the recorder: the base NAMED
    " torque_law=AS-529(excess over demand+60, never above 373's law; latch to 373's law, start value 30; start_safe M44) ped_record=NONE torque_rec=GUIDED(area form 3; " CAT_TEXT ")"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup) temperature_limit=OUT" IMAGE1_TEXT LOOP_TEXT;
#elif DIAG_START_SAFE && (DIAG_EXCESS >= 2)                    // M44 + M49: 477 = 469's text, the latch to 373's law, the start path
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the excess over demand+60 limited, never above 373's law at the level setting, start 30, cap 500+7erps, raise off; lever: plain ceiling, level 900; latch to 373's law, start value 30) ped_record=RECORDING(form 0x36)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)"
    " start_safe=M44(each try masked, the flag and the trips re-tested; 10 counted tries, then fatal; zero learning with the timers stopped; belt 2 ticks with a main-loop pass, fatal at the enable after the 3rd) temperature_limit=OUT" IMAGE1_TEXT;
#elif DIAG_START_SAFE                                          // M44 + M49: 481 = 437's text, the latch keeping mode 2, the start path
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch keeps mode 2)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)"
    " start_safe=M44(each try masked, the flag and the trips re-tested; 10 counted tries, then fatal; zero learning with the timers stopped; belt 2 ticks with a main-loop pass, fatal at the enable after the 3rd) temperature_limit=OUT" IMAGE1_TEXT;
#elif DIAG_EXCESS >= 2
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the excess over demand+60 limited, never above 373's law at the level setting, start 30, cap 500+7erps, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_EXCESS                                              // M47: 461 = 433's text, the pedals' law limiting only the excess
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the excess over demand+60 limited, start 30, cap 500+7erps, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_FAULT_OFF && DIAG_L2_REC && (DIAG_TQ_BOOT == 4)     // M43 generation: 441 = 417's text plus M43's
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_FAULT_OFF && DIAG_L2_REC && (DIAG_TQ_BOOT == 2)     // 445 = 421's text plus M43's
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)"
    " l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_FAULT_OFF && DIAG_L2H && (DIAG_TQ_BOOT == 4)        // 449 = 425's text plus M43's
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " l2h_record=RECORDING(hall cure rules 1/2/4 would-fire counters; trip page form 0x37)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_FAULT_OFF && DIAG_L2H && (DIAG_TQ_BOOT == 2)        // 453 = 429's text plus M43's
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)"
    " l2h_record=RECORDING(hall cure rules 1/2/4 would-fire counters; trip page form 0x38)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_L2_REC && (DIAG_TQ_BOOT == 4)       // M42: 417 = 409's text plus the record
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)";
#elif DIAG_L2_REC && (DIAG_TQ_BOOT == 2)     // M42: 421 = 373's text plus the record
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)"
    " l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)";
#elif DIAG_L2H && (DIAG_TQ_BOOT == 4)        // M42 image 2: 425 = 409's text plus the hall cure's counters
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " l2h_record=RECORDING(hall cure rules 1/2/4 would-fire counters; trip page form 0x37)";
#elif DIAG_L2H && (DIAG_TQ_BOOT == 2)        // M42 image 2: 429 = 373's text plus the hall cure's counters
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)"
    " l2h_record=RECORDING(hall cure rules 1/2/4 would-fire counters; trip page form 0x38)";
#elif DIAG_FAULT_OFF && (DIAG_TQ_BOOT == 4)   // M43: 433 = 409's text plus the fault handler
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_FAULT_OFF && (DIAG_TQ_BOOT == 2)   // M43: 437 = 373's text plus the fault handler
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)"
    " fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)";
#elif DIAG_TQ_BOOT == 1
    " torque_law=mode-1-RECORDING-at-power-on(never acts)";
#elif DIAG_TQ_BOOT == 3
    " torque_law=MODE-2-AT-POWER-ON(path 2, LEVEL 650; latch)";
#elif DIAG_TQ_BOOT == 4
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 18, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)";
#elif DIAG_TQ_BOOT == 5
    " torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps, start3 0, raise off; lever: plain ceiling, level 900; latch) ped_record=RECORDING(form 0x36)";
#elif DIAG_TQ_BOOT
    " torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)";
#elif DIAG_KSUM_VARIANT
    " torque_law=mode-0-at-power-on k_sums=power-on(form 0x35; a Save freezes, kept)";      // 401: shortened to end below 0x1000B000, which is not a limit (tools/diag/flash_bounds.py, review E2)
#else
    " torque_law=mode-0-at-power-on";
#endif
#elif DIAG_REG_VARIANT && DIAG_REG_EDGE
    " lead_trim=CORRECTED(mode 2) id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; SPEED-EDGE 4.7erps/V, no hold; T1; latch->trim mode 1)";
#elif DIAG_REG_VARIANT
    " lead_trim=CORRECTED(mode 2) id_regulator=RIDE-VARIANT(ARMED AT EVERY POWER-ON RESET; +-9deg; HOLD above 200erps and SPEED-EDGE 4.7erps/V; T1; latch->trim mode 1)";
#elif DIAG_TRIM_MODE_DEFAULT
    " lead_trim=CORRECTED(mode 2)";
#else
    " lead_trim=present(mode 0)";
#endif
// M48 (the hub's ruling of 2026-12-09, link-time check (b)): diag_ident_end, a zero-length object at the identity's
// end, for linker.ld's ASSERT that the string lies inside pitstop.sh's ident read (to 0x1000AA00). It goes into the
// identity's own section, subsection 1 (the section name carries the assembler's .subsection; the rest of the line is
// an ARM comment), which the assembler places after subsection 0, the string, whichever the compiler emits first (it
// emits it first in some images). No byte and no section is added (images.sh: every image bit-identical). Were it ever
// at the string's start, the ASSERT (diag_ident_end > diag_ident) stops the link
// The comment character is the assembler's: "#" on the host's x86 (the host tests compile this file, some with
// -D__arm__, so __arm__ can not tell), "@" on the target
#if defined(__x86_64__) || defined(__i386__)
#define DIAG_ASM_COMMENT "#"
#else
#define DIAG_ASM_COMMENT "@"
#endif
extern const char diag_ident_end[0];
const char diag_ident_end[0] __attribute__((section(DIAG_IDENT_SECNAME "\n\t.subsection 1\n\t" DIAG_ASM_COMMENT))) = {};

// phase-current peak-hold and counters, read by address over the debug link. Observe
// only. ISR1 (diag_isr.h) tests each sample and rings the ones that matter; PendSV below
// updates the struct.
#if !DIAG_LOOP                          // L1: the peak-hold is out of the loop image (the hub's ruling of 2026-12-12 11:08)
diag_peak_t diag_peak;
volatile diag_peak_slot_t diag_peak_ring[DIAG_PEAK_RING];
static uint32_t diag_peak_last_tick = 0;
#endif

// Lowest exception priority, the same as SysTick: both PWM interrupts and the hall
// interrupt preempt it, so it can not delay them. Pended by ISR1 for every sample that
// is not quiet. Takes the ringed samples it has not seen yet, oldest first.
#if DIAG_FOC_REC
#include "foc_act.h"
#include "foc_rec.h"
extern foc_act_t foc_act;                   // systick.c
extern foc_rec_t foc_rec;
#endif
#if !DIAG_LOOP                          // (in the loop image nothing pends PendSV: only the peak-hold did)
void PendSV_Handler(void)
{
    uint32_t now = ui32_pwm_ticks;
    for (uint32_t age = DIAG_PEAK_RING; age-- > 0u; ) {
        uint32_t tick = now - age;
        volatile diag_peak_slot_t *s = &diag_peak_ring[tick & (DIAG_PEAK_RING - 1u)];
        if ((s->tick != tick) || ((int32_t) (tick - diag_peak_last_tick) <= 0)) continue;   // not ringed, or done
        uint32_t raw01 = (uint32_t) s->raw[0] | ((uint32_t) s->raw[1] << 16);
        uint32_t raw2 = s->raw[2];
        if (s->tick != tick) continue;          // ISR1 reused the slot meanwhile: that sample is lost
        // the sample before this one was quiet (not ringed) or lost: no pair across it
        if ((tick - diag_peak_last_tick) != 1u) diag_peak_gap(&diag_peak);
        diag_peak_last_tick = tick;
        (void) diag_peak_update(&diag_peak, raw01, raw2 | ((uint32_t) (ui8_motor_enabled ? 1u : 0u) << 16));
    }
}
#endif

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
#if TQ_WAVE_REC
// the guided recordings (rec_engine.h): cmd 7 REC_ARM, 8 REC_DROP, 9 REC_DELETE, pages 6 and 7. Retired, answered 4: cmd 6 and SAVE arg 2
#define DIAG_REC_PHASE  3u      // diag_sv.phase while a card's self-save or a delete runs (every "a Save runs" test sees it)
typedef char diag_rec_ans_check[((REC_ANS_OK == ANS_ACCEPTED) && (REC_ANS_NOT_STILL == ANS_NOT_STILL)
                                 && (REC_ANS_BUSY == ANS_BUSY) && (REC_ANS_UNKNOWN == ANS_UNKNOWN)) ? 1 : -1];
#endif

#define DIAG_AN_SLICE   32u     // records per main-loop pass (analysis)

// ---- flash region: two capture slots and the ride summary places (diag_store.h) ----
#if !DIAG_CAPTURE_RETIRED
typedef char diag_buf_check[(sizeof(diag_buf) == DIAG_DATA_PAGES * DIAG_PAGE_BYTES) ? 1 : -1];
#endif

#define DIAG_STACK_PATTERN  0xA5C3A5C3u
extern uint32_t __initial_sp;   // linker: top of the 1024-byte stack
extern uint32_t stack_size;     // linker symbol whose address is the stack size

#if !DIAG_CAPTURE_RETIRED
static diag_header_t diag_hdr;  // header of the capture in diag_buf (also the slot header page)
#if !DIAG_STAND_LEAN
static diag_an_t diag_an;
#endif
// P0, P1, P4 of the last result; P3 of the last REST (kept apart: only a REST writes it);
// row 2 unused (P2 is live)
static int16_t diag_res[DIAG_PAGES][DIAG_PAGE_VALUES];
#endif

#if DIAG_L2H
// M42 image 2: the hall cure's would-fire counters (foc_l2h.h), in the NOLOAD section .l2_ram (.bss keeps its size);
// cleared at every start (diag_boot)
l2h_t l2h_ram __attribute__((section(".l2_ram"), aligned(8)));
#endif
#if DIAG_L2_REC
// M42: the L2 record (foc_l2.h), in the NOLOAD section .l2_ram (linker.ld): neither copied nor cleared at start-up
l2_t l2_ram __attribute__((section(".l2_ram"), aligned(8)));

// the slot's header page for the capture phase: the capture header's fields that describe the angle and the currents
// (as a capture's header has them, read now: the bike stands), the event and the counts in bytes 200 ... 253
static void diag_l2_header(void)
{
    diag_header_t *hp = (diag_header_t *) (void *) l2_ram.hdr_w;
    memset(hp, 0, sizeof(*hp));
    diag_header_fields_t *h = &hp->f;
    const l2_evt_t *e = l2_cap_evt(&l2_ram);
    h->magic = DIAG_HEADER_MAGIC;
    h->version = DIAG_HEADER_VERSION;
    h->build_id = DIAG_BUILD_ID;
    h->trigger = L2_TRIG;
    h->decimation = 1u;
    h->slot = 0xFF;
    h->samples = L2_RING_N;
    h->pwm_hz = DIAG_PWM_HZ;
    h->bias_u = ADC_Bias_Iu;
    h->bias_v = ADC_Bias_Iv;
    h->bias_w = ADC_Bias_Iw;
    h->cordic_offset = motor_isr.m_cordic_offset;
    h->hall_reference_angle = hall_reference_angle;
    h->duty_start = (uint16_t) (e->duty << 8);
    h->erps_start = e->erps;
    h->battery_voltage_x1000 = ui16_battery_voltage_filtered_x1000;
    h->hall_calib_state = hall_calib_state;
    for (uint8_t i = 0; i < 6u; i++) h->sector_q8_8[i] = ui16_sector_angle_q8_8[i];
    h->hall_error_counter = hall_pattern_error_counter;
    h->start_ms = e->ms;
    h->trig_aux = L2_PRE;                   // records up to the trigger pass, chronological from evt.frz_idx
    l2_slot_tail_t *t = (l2_slot_tail_t *) (void *) &hp->b[200];    // written in place (packed): no copy on the stack
    memcpy(&t->evt, e, sizeof(*e));
    t->cnt_duty = l2_ram.cnt_duty;
    t->cnt_target = l2_ram.cnt_target;
    t->missed = l2_ram.missed;
    t->kept_rej = l2_ram.kept_rej;
    for (uint32_t k = 0; k < 6u; k++) t->reserved[k] = 0u;     // the hall cure's counters before the split
    t->form = L2_SLOT_FORM;
}
typedef char diag_l2_tail_check[((sizeof(l2_slot_tail_t) == 54u) && (200u + 54u == DIAG_HEADER_CRC_OFFSET)) ? 1 : -1];

// a Save's capture phase for the record: which slot, if any (CMD_SAVE and the automatic save)
static uint8_t diag_l2_cap_begin(uint8_t *slot)
{
    if (!l2_cap_begin(&l2_ram)) return 0u;  // from here no freeze (a trigger is counted as missed)
#if DIAG_FAULT_OFF
    *slot = (uint8_t) (l2_ram.cap_slot & 1u);   // image review M42, K06 (the M43 generation: 441 / 445): masked at the use
#else
    *slot = l2_ram.cap_slot;
#endif
    return 1u;
}
#endif

static uint8_t diag_state = ST_NO_DATA;
static uint8_t diag_answer = ANS_ACCEPTED;
#if DIAG_CAPTURE_RETIRED
// (diag_gen: the save number's byte, after diag_sv below)
#else
static uint8_t diag_gen = 0;
static uint8_t diag_state_before_arm = ST_NO_DATA;
static uint8_t diag_arm_release = 0;    // the armed capture is a ring capture (trigger 4)
static uint8_t diag_rotating = 0;       // a finished ring capture is being put in chronological order
static uint16_t diag_start_delay_ms = 0;
static diag_rot_t diag_rot;
#define DIAG_ROT_SLICE  64u     // record swaps per main-loop pass
// diag_buf holds a finished capture (meaningful in the states 4, 6, 7; a Save without
// one writes the ride summary only and also ends in state 6)
static uint8_t diag_capture_held = 0;
#endif
// Saving (diag_store.h): the ride summary first, then the capture. Between two flash
// pages (interrupts masked for about 7 ms to erase, about 10 ms to program) the main loop runs freely for
// DIAG_SAVE_PAGE_GAP_MS, so ebike_app_controller (every 26 counts) refreshes erps and
// wheel speed at least once and the hall / wheel interrupts run: the standstill re-check
// before each page then reads fresh values. A save of the summary takes about 0.2 s, a
// capture about 2.1 s more.
static diag_save_t diag_sv;
#if DIAG_MATH_CHECK || DIAG_FV
uint32_t diag_save_running(void) { return diag_sv.phase != 0u; }     // review M35 M1 (diag_math.h); M46: refusal 9 / abort 11
#endif
#if DIAG_CAPTURE_RETIRED
// M33: no result is ever made. Since the gen commit (2026-12-07, specs/display-motor-contract.md) byte 3 of the type-5
// reply carries instead the SAVE NUMBER of the latest ride record written in this power-on - by a pressed or an
// automatic Save - in one byte cycling 1 ... 255: byte = ((n - 1) mod 255) + 1, so 255 -> 255, 256 -> 1, 292 -> 37;
// 0 = no record written yet in this power-on. The place of this session's newest record is never the target of a
// save (diag_store.h), so its gen is that record's. (mod 255 by folding: 2^8 = 1 mod 255; no division)
static uint8_t diag_gen_byte(void)
{
    if (diag_sv.cur_place < 0) return 0u;
    uint32_t x = diag_sv.gen[(uint8_t) diag_sv.cur_place] - 1u;
    x = (x & 0xFFFFu) + (x >> 16);      // <= 0x1FFFE
    x = (x & 0xFFu) + (x >> 8);         // <= 766
    x = (x & 0xFFu) + (x >> 8);         // <= 257
    if (x >= 255u) x -= 255u;
    return (uint8_t) (x + 1u);
}
#define diag_gen    diag_gen_byte()
#endif
static diag_seq_t diag_seq;
static diag_auto_t diag_auto;
static uint8_t diag_auto_fails = 0;     // automatic saves that failed on a page; 3 in a row: no more until power-off
uint16_t diag_reset_reason = 0;         // SCU reset status found at start-up (diag.h; the reg images' start rule reads it)

#if !DIAG_CAPTURE_RETIRED
// Called by ISR1's capture hook (diag_isr.h) in every PWM cycle while a transient trigger
// is armed or its window is being recorded - never in normal running, never during an
// ordinary capture. Flash code on purpose.
extern bool motor_just_starting;
extern uint8_t ui8_curr_hall_pattern;
void diag_isr_transient(uint8_t mode, uint16_t I1, uint16_t I2, uint16_t I3)
{
    if (mode == DIAG_ISR_START_DELAY) {
        // trigger 2 with a delay: count PWM cycles from the start; a drive that stops
        // meanwhile sends the trigger back to waiting for the next start
        if (!ui8_motor_enabled || motor_just_starting) {
            diag_isr_mode = DIAG_ISR_WAIT_START;
            return;
        }
        uint32_t left = diag_isr_delay_cnt - 1u;
        diag_isr_delay_cnt = left;
        if (left == 0u) {
            diag_isr_dec_cnt = 0;
            diag_isr_mode = DIAG_ISR_RECORDING;     // record 0 in the next cycle
        }
        return;
    }
    // trigger 4: the ring records all the time; when the duty begins to fall the rest of
    // the window is counted off
    if ((mode == DIAG_ISR_RING)
            && diag_release_step(&diag_isr_release, diag_isr0_duty, ui8_motor_enabled,
                                 diag_isr_release_drop, diag_isr_release_min_duty)) {
        mode = DIAG_ISR_RING_POST;
        diag_isr_mode = mode;
    }
    uint8_t cnt = diag_isr_dec_cnt;
    if (cnt) {
        diag_isr_dec_cnt = cnt - 1u;
        return;
    }
    diag_isr_dec_cnt = diag_isr_decimation - 1u;
    uint16_t idx = diag_isr_idx;
    if ((idx & (DIAG_LEAD_EVERY - 1u)) == 0u) diag_isr_lead[idx / DIAG_LEAD_EVERY] = ui16_lead_total_q8_8;
    diag_rec_t *r = &diag_buf[idx];
    uint16_t duty = diag_isr0_duty;                 // same packing as diag_isr_store()
    r->i1_hall = (uint16_t) (I1 | ((uint16_t) ui8_curr_hall_pattern << 12) | ((duty & 0x80u) << 8));
    r->i2_en = (uint16_t) (I2 | ((uint16_t) (ui8_motor_enabled & 1u) << 12) | ((duty & 0x70u) << 9));
    r->i3 = (uint16_t) (I3 | ((duty & 0x0Fu) << 12));
    r->angle = ui16_angle_for_id_prev_q8_8;
    idx = (uint16_t) ((idx + 1u) & (DIAG_SAMPLES - 1u));
    diag_isr_idx = idx;
    if (idx == 0u) diag_isr_wrapped = 1;
    if (mode == DIAG_ISR_RING_POST) {
        // stop at a multiple of 64 records, so that the lead samples turn with the buffer
        uint16_t after = diag_isr_after + 1u;
        diag_isr_after = after;
        if ((after >= diag_isr_post) && ((idx & (DIAG_LEAD_EVERY - 1u)) == 0u)) {
            diag_isr_duty_end = ui16_g_duty_cycle;
            diag_isr_mode = DIAG_ISR_OFF;
        }
    }
}
#else
// M33: no transient trigger is ever armed (no capture command): the hook calls this only if the mode byte was written
// with a transient mode from outside (the debug link). One store: the hook is off from the next cycle.
void diag_isr_transient(uint8_t mode, uint16_t I1, uint16_t I2, uint16_t I3)
{
    (void) mode; (void) I1; (void) I2; (void) I3;
    diag_isr_mode = DIAG_ISR_OFF;
}

// M33: the hook's index back to 0 whenever the hook is off (every main-loop pass, diag_task). After a stray write of the
// mode byte the hook stores one record at index 0 and switches itself off with the index at 1; without this a second
// stray write would store its record at index 1, past the one-record buffer. While the mode is off ISR1 does not touch
// the index, so this store can not race with it.
static void diag_isr_rearm(void)
{
    if (diag_isr_mode == DIAG_ISR_OFF) diag_isr_idx = 0;
}
#endif

// =====================================================================================
// ride summary (diag_ride.h): observe only. RAM address from the map file.
// =====================================================================================
diag_ride_t diag_ride;
diag_wdt_t diag_wdt;                // watchdog margin (diag.h)
#if !DIAG_ACT                       // L2 (573): out (the hub's cut 2); start_safe_n moves to 573's own record
diag_ext_t diag_ext;                // extension page: high-speed cells (diag_ride.h); saved after the record
#endif
#if DIAG_REG_VARIANT
#include "foc_act.h"
#include "foc_page.h"
extern foc_act_t foc_act;           // systick.c
#if DIAG_REGP_PASS != DIAG_REGP_SAVE
#error "the regulator's page is saved (diag_store.h DIAG_REGP_SAVE) exactly where its pass runs (diag.h DIAG_REGP_PASS)"
#endif
#if DIAG_REGP_SAVE
foc_page_t diag_regp;               // the Id regulator's ride page (foc_page.h); saved after the extension page
#endif
#if DIAG_REGP_PASS
static foc_page_prev_t diag_regp_prev;
#endif
typedef char diag_regp_magic_check[(DIAG_REGP_MAGIC == FOC_PAGE_MAGIC) && (DIAG_REGP_CRC_OFFSET == FOC_PAGE_CRC_OFFSET) ? 1 : -1];
#include "trip_log.h"               // M19g: the trip log (trip_log_t trip_log: systick.c), saved after the regulator's page
#include <stddef.h>
typedef char diag_trip_check[(DIAG_TRIP_MAGIC == TRIP_LOG_MAGIC) && (DIAG_TRIP_CRC_OFFSET == TRIP_LOG_CRC_OFFSET)
                             && (DIAG_TRIP_CRC_OFFSET == offsetof(trip_log_t, crc)) && (DIAG_TRIP_COUNT_OFFSET == offsetof(trip_log_t, count))
                             && (DIAG_TRIP_BLOCKS * 16u == TRIP_LOG_BYTES) ? 1 : -1];
#endif
extern int32_t fw_lead_offset_q8_8; // systick.c: the field-weakening offset of the lead
extern volatile uint16_t ui16_adc_voltage;
extern batt_zero_t batt_zero;

// one 200 Hz pass, called at the end of the lead-trim part of update_lead_angle()
// (systick.c; the 1 kHz tick's context). While the summary is being written it stands
// still, so that what is written is what the checksum was taken over.
void diag_ride_tick(uint8_t fresh, uint8_t flags)
{
    if (diag_save_holds_ride(&diag_sv)) return;
    diag_ride_in_t in;
    in.adc_voltage = ui16_adc_voltage;
    in.erps = ui16_motor_speed_erps;
    in.id_corr = lead_trim_obs.id_corr;
    in.iq_corr = lead_trim_obs.iq_corr;
    in.corr_q8_8 = lead_trim_obs.corr_q8_8;
    in.battery = ui8_adc_battery_current_filtered;
    in.battery_raw = ui8_adc_battery_current_raw;
    in.duty = (uint8_t) (ui16_g_duty_cycle >> 8);
    in.enabled = ui8_motor_enabled;
    in.standstill = diag_standstill();
    in.fresh = fresh;
    in.flags = flags;
    in.why = lead_trim_obs.why;
    in.acting = lead_trim_obs.acting;
    in.mode = lead_trim_obs.mode;
    in.system_state = ui8_m_system_state;
    in.faults = (uint8_t) ((fault_phase_current_peak ? 1u : 0u) | (fault_idc_fast ? 2u : 0u) | (phase_trip.count ? 4u : 0u));
    diag_ride_step(&diag_ride, &in);
#if DIAG_REG_VARIANT && DIAG_REGP_PASS
    {   // the regulator's page: the pass update_lead_angle() has just made (foc_page.h)
        foc_page_in_t pi;
        pi.erps = in.erps;
        pi.id = in.id_corr;
        pi.iq = in.iq_corr;
        pi.duty = in.duty;
        pi.reading = in.battery;
        pi.speed_band = diag_ride_speed_band(in.erps);
        pi.batt_band = diag_ride_batt_band(in.battery);
        pi.target = ui8_controller_adc_battery_current_target;
        pi.batt_max = ui8_adc_battery_current_max;
        pi.trim_corr = in.corr_q8_8;
        pi.trips_counted = foc_act.trips_counted;
        pi.trips_release = foc_act.trips_release;
        pi.trip_cut_last = foc_act.trip_cut_last;
        pi.trip_cut_or = foc_act.trip_cut_or;
        pi.enabled = in.enabled;
        pi.fresh = in.fresh;
        foc_page_pass(&diag_regp, &diag_regp_prev, &foc_act, &pi);
    }
#endif
}

#if DIAG_HALL_COUNT
#include "hall_count_ms.h"
hall_count_t hall_count;
uint32_t pll_hall_cure_velocity(void);              // motor.c
// 1 ms (SysTick). It stands still as the record does
void __attribute__((optimize("Os"))) hall_count_tick(void)
{
    if (diag_save_holds_ride(&diag_sv)) return;
    uint32_t on = !ui8_controller_adc_battery_current_target ? HALL_NO_ASSIST : ((foc_act.state == FOC_ACT_STATE_ACT) ? HALL_REGULATOR : HALL_ASSIST);
    hall_count_ms(&hall_count, &diag_ride.hall, on, XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW), pll_hall_cure_velocity());
}
#endif

// the largest phase-current deviations survive the clears of the peak-hold table
#if DIAG_LOOP
// motor_isr.m_peak2: ISR1's largest squares (12-bit counts, the mean of three off)
static void diag_ride_keep_peaks(void)
{
    for (uint8_t c = 0; c < 3u; c++) diag_ride.peak_all[c] = (uint16_t) diag_isqrt32(motor_isr.m_peak2[c]);
}
#else
static void diag_ride_keep_peaks(void)
{
    for (uint8_t c = 0; c < 3u; c++) {
        if (diag_peak.peak[c] > diag_ride.peak_all[c]) diag_ride.peak_all[c] = diag_peak.peak[c];
    }
}
#endif

// =====================================================================================
// FOC shadow (foc_shadow.h): observe only. Once per millisecond, in the 1 kHz tick, the
// sample ISR1 latched is turned into the rotor frame with the daily vector and the forced
// integrator value. foc_shadow (RAM, address from the map) is what the debug link reads;
// foc_shadow.enable is THE SWITCH: 0 = off, and ISR1 then no longer fills the latch.
// =====================================================================================
volatile diag_latch_t diag_latch;
#if !DIAG_SHADOW_OUT
foc_shadow_t foc_shadow;
extern const int16_t * const diag_svm_table;        // motor.c: the table ISR0 builds the compare values from
uint32_t pll_get_velocity(void);

void foc_shadow_tick(void)
{
    foc_shadow_t *s = &foc_shadow;
    uint8_t on = s->enable;
    if (diag_latch.state != DIAG_LATCH_FULL) {
        // nothing latched: off, just switched on, or ISR1 has not run since the last tick
        if (on) {
            if (diag_latch.state == DIAG_LATCH_OFF) diag_latch.state = DIAG_LATCH_WANTED;
            s->skipped++;
        }
        s->state = on;
        return;
    }
    // While a save is running the main loop has flash pages with the interrupts masked:
    // the shadow waits (the latch stays full, ISR1 does not touch it).
    static uint8_t latch_stale = 0;
    if (diag_sv.phase != 0u) {
        s->skipped++;
        latch_stale = 1;
        return;
    }
    if (latch_stale) {
        // the sample that waited through the save is as old as the save took, the speed and the
        // pack voltage it would be computed with are today's: dropped (M12, review N7)
        latch_stale = 0;
        s->skipped++;
        s->state = on;
        diag_latch.state = on ? DIAG_LATCH_WANTED : DIAG_LATCH_OFF;
        return;
    }
    foc_shadow_in_t in;
    foc_shadow_out_t out;
    in.raw[0] = diag_latch.raw[0];
    in.raw[1] = diag_latch.raw[1];
    in.raw[2] = diag_latch.raw[2];
    in.angle = diag_latch.angle;
    in.lead = diag_latch.lead;
    in.duty = diag_latch.duty;
    in.cordic_offset = motor_isr.m_cordic_offset;
    in.bias[0] = ADC_Bias_Iu;
    in.bias[1] = ADC_Bias_Iv;
    in.bias[2] = ADC_Bias_Iw;
    in.vbat_mv = ui16_battery_voltage_filtered_x1000;
    in.velocity = (int32_t) pll_get_velocity();
    in.iq_mean = lead_trim_obs.iq_corr;
    in.reserved = 0;
    foc_shadow_sample(&in, diag_svm_table, &out);
#if FOC_SHADOW_FULL
    foc_shadow_window_add(s, &in, &out);
#else
    s->samples++;                       // M29 item 1: no window in reg-rel (diag.h); the count as before
#endif
    uint32_t erps = ui16_motor_speed_erps;
    if (ui8_motor_enabled && (erps >= DIAG_RIDE_ERPS_0)) {
#if FOC_SHADOW_FULL
        uint8_t sb = diag_ride_speed_band(erps), bb = diag_ride_batt_band(ui8_adc_battery_current_filtered);
        if (foc_shadow_cell_add(&diag_ride.shadow[sb][bb], &out)) {
            diag_ride.shadow_full |= (uint16_t) (1u << (3u * sb + bb));     // the cell is at its end (foc_shadow.h)
        }
#endif
#if !DIAG_ACT
        diag_ext_add(&diag_ext, erps, ui8_adc_battery_current_filtered, in.duty, &out, (uint32_t) fw_lead_offset_q8_8);
#endif
#if DIAG_FOC_REC
        {   // the regulator's record (foc_rec.h; stand variant only): the same sample into its cell
            foc_rec_in_t ri;
            ri.erps = (uint16_t) erps;
            ri.iq_mean = in.iq_mean;
            ri.id = out.id;
            ri.iq = out.iq;
            ri.vd = out.vd;
            ri.vq = out.vq;
            ri.applied = foc_act.delta_q8_8;
            ri.wanted = foc_act.delta_wanted;
            ri.battery = ui8_adc_battery_current_filtered;
            ri.duty = in.duty;
            ri.at_bound = ((foc_act.flags & FOC_ACT_F_AT_BOUND) != 0u);
            ri.acting = (foc_act.state == FOC_ACT_STATE_ACT);
            foc_rec_sample(&foc_rec, &ri);
        }
#endif
    }
    // the next sample: wanted only while the switch is on
    s->state = on;
    diag_latch.state = on ? DIAG_LATCH_WANTED : DIAG_LATCH_OFF;
}
#endif /* !DIAG_SHADOW_OUT */

#if !DIAG_CAPTURE_RETIRED && !DIAG_STAND_LEAN
// HALL_SPEED_TIMER: 1 MHz (HALL_COUNTER_FREQ, main.h) — the unit of irq0_max / irq1_max too
static uint16_t diag_timer_us(void)
{
    return (uint16_t) XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
}
#endif

// =====================================================================================
// stack watermark
// =====================================================================================
static uint32_t *diag_stack_bottom(void)
{
    return (uint32_t *) ((uint32_t) &__initial_sp - (uint32_t) &stack_size);
}

void diag_stack_fill(void)
{
    // PendSV (peak-hold update) must never preempt anything: lowest priority, before any
    // interrupt is enabled (reset value is 0 = highest)
    NVIC_SetPriority(PendSV_IRQn, 3U);
#if !DIAG_SHADOW_OUT
    foc_shadow.enable = 1;              // the FOC shadow starts switched on (foc_shadow.h)
#endif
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
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < DIAG_WRITE_LOW) || (addr > (DIAG_FLASH_END - DIAG_PAGE_BYTES)) || (addr & (DIAG_PAGE_BYTES - 1u))) {
        return false;
    }
#if TQ_WAVE_REC
    if ((addr >= TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE)) return false;  // the recorder's code pages (review F6)
#endif
    XMC_FLASH_ClearStatus();
    // The watchdog's limit is about 15 ms (diag_store.h) and the page takes 7 to 10 with
    // nothing serving it: served here, so that the page starts with the full time.
    diag_wdt_service();
    diag_wdt.after_page = 1;        // the next service closes a gap that holds this page
#if TQ_WAVE_REC
    rec_ring_hole();                // SysTick is masked for the page: a recording loses its ms
#endif
    // ISR0/ISR1 run from RAM but read tables in flash, SysTick runs from flash: it is
    // not confirmed that a flash read simply stalls while the NVM is busy, so the
    // interrupts are masked for the page (the drive is off).
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int32_t r = (src == 0) ? XMC_FLASH_ErasePage((uint32_t *) addr)
                           : XMC_FLASH_ProgramVerifyPage((uint32_t *) addr, src);
    __set_PRIMASK(primask);
#if DIAG_START_SAFE
    diag_wdt_service();             // C5: the gap that holds the page holds nothing else (the window's lower bound is 0)
#endif
    return r == (int32_t) NVM_PASS;
}


void diag_flash_read_begin(void)
{
    XMC_FLASH_ClearStatus();
}

bool diag_flash_read_ok(void)
{
    return (XMC_FLASH_GetStatus() & NVM_NVMSTATUS_ECC2READ_Msk) == 0u;
}

void diag_boot(void)
{
    const volatile char *ident = diag_ident;
    if (*ident == 0) return;            // never true: keeps the identity string in the image
    // why this start-up happened; cleared, so that the next reset shows its own cause
    diag_reset_reason = (uint16_t) SCU_RESET->RSTSTAT;
    SCU_RESET->RSTCLR = SCU_RESET_RSTCLR_RSCLR_Msk;
    diag_ride.reset_reason = diag_reset_reason;
    diag_save_scan(&diag_sv);           // capture slots and ride summary places (before the watchdog runs)
#if !DIAG_ACT
    diag_sv.ext = &diag_ext;
#endif
#if TQ_WAVE_REC
    rec_boot((uint16_t) diag_sv.cur_session);   // the recording area's scan (before the watchdog runs)
#endif
#if DIAG_REG_VARIANT
#if DIAG_REGP_SAVE
    diag_regp.type = FOC_PAGE_TYPE;
    diag_regp.build_id = DIAG_BUILD_ID;
    diag_sv.regp = (uint32_t *) (void *) &diag_regp;
#endif
    // M19g's trip page, written whole with the ROM's page routine since M25 (diag_store.h): the page image in RAM is the
    // trip log and the 128 bytes after it (systick.c trip_page_ram). diag_wdt.rom_block is no longer set (reads 0)
    diag_sv.trip = trip_page_ram.w;
#endif
#if TQ_LIM_ON
    tq_lim_boot();                      // M26: the torque law's start values (systick.c; off, level 900, gain 21)
#endif
#if DIAG_L2H
    l2h_boot(&l2h_ram);                 // M42 image 2: the hall cure's counters count from this start
#endif
#if DIAG_L2_REC
    {   // M42: the L2 record - cleared at a power-on (no marker), kept at a watchdog reset; slot 1's score from flash
        uint8_t cleared;
        l2_boot(&l2_ram, &cleared);
        l2_ram.slot1_ok = 0u;
        if (diag_sv.slot_valid[1] && (*(const volatile uint16_t *) (DIAG_SLOT_BASE(1) + L2_SLOT_FORM_OFFSET) == L2_SLOT_FORM)) {
            l2_ram.slot1_ok = 1u;
            l2_ram.slot1_score = *(const volatile int16_t *) (DIAG_SLOT_BASE(1) + 200u + offsetof(l2_evt_t, score));
        }
    }
#endif
    XMC_FLASH_ClearStatus();
}

// =====================================================================================
// capture control
// =====================================================================================
#if !DIAG_CAPTURE_RETIRED
static void diag_snapshot_start(void)
{
    diag_header_fields_t *h = &diag_hdr.f;
    h->bias_u = ADC_Bias_Iu;
    h->bias_v = ADC_Bias_Iv;
    h->bias_w = ADC_Bias_Iw;
    h->cordic_offset = motor_isr.m_cordic_offset;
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

static uint8_t diag_decimation(uint8_t arg)
{
    return ((arg == 2u) || (arg == 4u) || (arg == 8u) || (arg == 16u)) ? arg : 1u;
}
#endif

// the peak-hold table starts again with every accepted REST / CAPTURE_NOW / ARM_START (M33: not in reg-rel, which
// has no such command), and once at the start (diag_task). No interrupt is masked for it (diag_peak.h says why that is safe).
static void diag_peak_restart(void)
{
    diag_ride_keep_peaks();
#if !DIAG_LOOP
    diag_peak_clear(&diag_peak, ui32_ms_counter);
#endif
}

// the values of the ride record that are taken at a save (session, number and checksum
// follow in the save machine's first step)
static void diag_ride_seal(void)
{
    diag_ride_t *r = &diag_ride;
    r->build_id = DIAG_BUILD_ID;
    r->powered_ms = ui32_ms_counter;
    r->hall_errors = hall_pattern_error_counter;
    r->irq0_max = irq0_max;
    r->irq1_max = motor_isr.m_irq1_max;
    r->stack_free = diag_stack_free();
    r->reset_reason = diag_reset_reason;
    r->hall_latches = lead_trim_obs.hall_latches;
#if DIAG_START_SAFE
    r->irq0_unseen = (uint8_t) diag_wdt.blocks_max;             // C5: 734-735 = the longest gap without a page, u16 LE
    r->irq1_unseen = (uint8_t) (diag_wdt.blocks_max >> 8);      // (the two constants are known from the build: isr_path.py)
#else
    r->irq0_unseen = ISR0_UNSEEN_CYCLES;
    r->irq1_unseen = ISR1_UNSEEN_CYCLES;
#endif
    r->batt_scale_num = BATTERY_SCALE_NUM;
    r->batt_scale_den = BATTERY_SCALE_DEN;
    r->batt_zero_15b = batt_zero.zero_15b;
    r->batt_zero_mean_15b = batt_zero.mean_15b;
    r->batt_zero_status = batt_zero.status;
    diag_ride_keep_peaks();
    // phase-current counters, summed over the three channels (the per-channel table stays in RAM).
    // The update exception can cut in: the sums are taken again until the struct's sequence
    // number is the same before and after (M12, review N7; diag_peak.h). At most 2 updates run
    // per millisecond, so this ends.
#if DIAG_LOOP
    // L1: the peak-hold is out. Its counters read 0 (the decoder knows by the build); the rail count is ISR1's rail latch
    r->peak_ringed = 0; r->peak_updated = 0; r->peak_rail_pair = 0; r->peak_count_split = 0; r->peak_pair_split = 0;
    for (uint8_t b = 0; b < DIAG_PEAK_LEVELS; b++) { r->peak_count[b] = 0; r->peak_pair[b] = 0; }
    r->peak_zero[0] = ADC_Bias_Iu; r->peak_zero[1] = ADC_Bias_Iv; r->peak_zero[2] = ADC_Bias_Iw;
    r->peak_rail_count = rail_n;
    // the shadow's three numbers (contract 10.2), cycles since the power-on: the pass's shortest (0xFFFFFFFF: no pass yet)
    // and longest, the CORDIC's longest wait. decode.py names them by the build (557 on), never as counts
#if DIAG_ACT
    act_ride_words(r->peak_count);      // L2 (573): an acting power-on's summary (loop_act_hook.c; decode.py by the build)
#else
    r->peak_count[0] = loop_ride.pass_min; r->peak_count[1] = loop_ride.pass_max; r->peak_count[2] = loop_ride.cordic_max;
#endif
#else
    const volatile uint32_t *peak_seq = &diag_peak.seq;
    uint32_t seq0;
    do {
        seq0 = *peak_seq;
        r->peak_ringed = diag_peak.ringed;
        r->peak_updated = diag_peak.updated;
        r->peak_rail_count = 0;
        r->peak_rail_pair = 0;
        for (uint8_t b = 0; b < DIAG_PEAK_LEVELS; b++) {
            r->peak_count[b] = 0;
            r->peak_pair[b] = 0;
        }
        for (uint8_t c = 0; c < 3u; c++) {
            for (uint8_t b = 0; b < DIAG_PEAK_LEVELS; b++) {
                r->peak_count[b] += diag_peak.count[c][b + 1u];
                r->peak_pair[b] += diag_peak.pair[c][b + 1u];
            }
            r->peak_rail_count += diag_peak.rail_count[c];
            r->peak_rail_pair += diag_peak.rail_pair[c];
            r->peak_zero[c] = diag_peak.zero[c];
        }
        r->peak_count_split = diag_peak.count_split;
        r->peak_pair_split = diag_peak.pair_split;
    } while ((seq0 & 1u) || (seq0 != *peak_seq));
#endif
#if !DIAG_SHADOW_OUT
    r->shadow_samples = foc_shadow.samples;
    r->shadow_skipped = foc_shadow.skipped;
    r->shadow_enable = foc_shadow.enable;
#endif
#if FOC_SHADOW_FULL
    r->shadow_format = FOC_SH_CELL_FORMAT;
#else
    r->shadow_format = FOC_SH_FORMAT_NONE;  // M29 item 1: the cells are not in this build (diag.h)
#if DIAG_RAIL_LATCH
    r->shadow_full = (uint16_t) ((rail_n > 0xFFFFu) ? 0xFFFFu : rail_n);    // the rail latch's count (diag_ride.h)
#endif
#endif
    r->wdt_gap_max = diag_wdt.gap_max;
    r->wdt_gap_page_max = diag_wdt.gap_page_max;
    // phase-current trips (phase_trip.h). The 1 kHz tick can cut in between the words of one
    // event: a save needs 5 s of standstill, a trip needs the drive on
    r->trip_count = phase_trip.count;
    memcpy(r->trip_first, phase_trip.first, 16u);
}
typedef char diag_ride_peak_check[(DIAG_PEAK_LEVELS == (sizeof(((diag_ride_t *) 0)->peak_count) / 4u)) ? 1 : -1];

#if !DIAG_CAPTURE_RETIRED
// trigger 1 / 3 start at once; trigger 2 only arms ISR1 — the previous capture and
// its header stay intact until the motor really starts (CANCEL can go back to them)
static void diag_start_capture(uint8_t trigger, uint8_t decimation)
{
    diag_isr_mode = DIAG_ISR_OFF;   // ISR1 stops storing before anything is reset
    diag_isr_idx = 0;
    diag_isr_dec_cnt = 0;
    diag_isr_decimation = decimation;
    diag_isr_delay_cycles = 0;
    diag_arm_release = 0;
    diag_rotating = 0;
    if (trigger == TRIG_START) {
        // what "armed" means comes from diag_trig_cfg (diag.h); with its defaults: the contract
        uint8_t dec = diag_trig_cfg.decimation;
        if (dec) diag_isr_decimation = diag_decimation(dec);
        if (diag_trig_cfg.arm_mode == 1u) {
            // throttle release: the ring starts now and overwrites the capture in RAM
            uint16_t post = diag_trig_cfg.release_post;
            diag_isr_post = (post < DIAG_LEAD_EVERY) ? DIAG_LEAD_EVERY : ((post > 960u) ? 960u : post);
            uint8_t drop = diag_trig_cfg.release_drop;
            diag_isr_release_drop = drop ? drop : 1u;
            diag_isr_release_min_duty = diag_trig_cfg.release_min_duty;
            diag_isr_release.ref_old = 0;
            diag_isr_release.ref_new = 0;
            diag_isr_release.cnt = 0;
            diag_isr_after = 0;
            diag_isr_wrapped = 0;
            diag_arm_release = 1;
            diag_isr_mode = DIAG_ISR_RING;
        } else {
            diag_start_delay_ms = diag_trig_cfg.start_delay_ms;
            diag_isr_delay_cycles = ((uint32_t) diag_start_delay_ms * DIAG_PWM_HZ) / 1000u;
            diag_isr_mode = DIAG_ISR_WAIT_START;
        }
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
    diag_capture_held = 0;
    diag_state = ST_NO_DATA;
}
#endif

static bool diag_busy(uint8_t st)
{
    // an automatic save of the summary (0.2 s) is busy too: no capture while pages are written
#if DIAG_CAPTURE_RETIRED
    return (st == ST_SAVING) || (diag_sv.phase != 0u);     // M33: the states 1 - 3 do not occur
#else
    return (st == ST_ARMED) || (st == ST_CAPTURING) || (st == ST_ANALYSING) || (st == ST_SAVING) || (diag_sv.phase != 0u);
#endif
}

#if TQ_WAVE_REC
// the recording cards, one pass (rec_engine.h): 1 while a card's self-save runs - diag_sv.phase says so to every test of
// "a Save runs". It does not lock the drive: like an automatic save it ends before its next page when the bike moves
static uint8_t diag_rec_poll(void)
{
    uint8_t own = (diag_sv.phase == DIAG_REC_PHASE);
    if (rec_poll(ui32_ms_counter, diag_standstill(), diag_sv.phase != 0u)) {
        diag_sv.phase = DIAG_REC_PHASE;
        return 1u;
    }
    if (own) diag_sv.phase = 0u;
    return 0u;
}
#endif

// refusal order (contract): 4 unknown -> 2 busy -> 3 no capture -> 1 not at standstill
static uint8_t diag_execute(uint8_t cmd, uint8_t arg)
{
    switch (cmd) {
#if !DIAG_CAPTURE_RETIRED
    case CMD_REST:
        if (diag_busy(diag_state)) return ANS_BUSY;
        if (!diag_standstill()) return ANS_NOT_STILL;
        diag_peak_restart();
        diag_start_capture(TRIG_REST, 1u);
        return ANS_ACCEPTED;

    case CMD_CAPTURE_NOW:
        if (diag_busy(diag_state)) return ANS_BUSY;
        diag_peak_restart();
        diag_start_capture(TRIG_NOW, diag_decimation(arg));
        return ANS_ACCEPTED;

    case CMD_ARM_START:
        if (diag_busy(diag_state) && (diag_state != ST_ARMED)) return ANS_BUSY;  // state 1: re-arm
        if (!diag_standstill()) return ANS_NOT_STILL;
        if (diag_state != ST_ARMED) diag_state_before_arm = diag_state; // in state 1: re-arm
        diag_peak_restart();
        diag_start_capture(TRIG_START, diag_decimation(arg));
        if (diag_arm_release) {
            // the ring is already writing over the capture in RAM: nothing to go back to
            memset(diag_res[0], 0, sizeof(diag_res[0]));
            memset(diag_res[1], 0, sizeof(diag_res[1]));
            memset(diag_res[4], 0, sizeof(diag_res[4]));
            diag_state_before_arm = ST_NO_DATA;
        }
        return ANS_ACCEPTED;
#endif

    case CMD_SAVE: {
#if TQ_WAVE_REC
        if (arg == 2u) return ANS_UNKNOWN;          // M48's block Save, retired: a card saves itself
#endif
        if (diag_busy(diag_state)) return ANS_BUSY;
#if DIAG_FV
        return ANS_BUSY;        // M46 (hub ruling): 457 writes NO flash - the display's Save is answered busy, always
#endif
        // The ride summary is written first, when this power-on has drive-on time worth a
        // record; then the capture to slot `arg`, when diag_buf holds one. Neither: refused.
        uint8_t do_sum = (diag_ride.passes_on >= DIAG_SUM_MIN_ON_PASSES);
#if DIAG_CAPTURE_RETIRED
        // M33: no capture is ever held. A constant, so that the Save's capture phase (diag_store.c) - which would
        // program 8 KB read from where the capture buffer was - can not be entered
#if DIAG_L2_REC
        // M42: the capture phase writes the L2 record's slot (foc_l2.h l2_save_pick), not the display's slot argument
        uint8_t do_cap = (l2_save_pick(&l2_ram) != 0u);
#else
        const uint8_t do_cap = 0u;
#endif
#else
        uint8_t do_cap = ((diag_state != ST_NO_DATA) && diag_capture_held);
#endif
        if (!do_sum && !do_cap) return ANS_NO_CAPTURE;
        if (!diag_standstill()) return ANS_NOT_STILL;
#if TQ_KSUM
        z_zz_ksum.frozen = 1u;          // M37 commit 4 (ksum.h FREEZE): the part ends here - an accepted display Save only
#endif
        diag_ride_seal();
        diag_save_start(&diag_sv, do_sum, do_cap, arg, 1u, ui32_ms_counter);
#if DIAG_L2_REC
        // accepted: the record's slot (not the display's argument), the Save phase marked (l2_save_pick stays non-zero
        // from the test above: only l2_save_done, here in the main loop, makes it 0)
        if (do_cap && !diag_l2_cap_begin(&diag_sv.slot)) diag_sv.want_capture = 0u;
#endif
        diag_state = ST_SAVING;
        return ANS_ACCEPTED;
    }

#if !DIAG_CAPTURE_RETIRED
    case CMD_CANCEL:
        if (diag_state == ST_ARMED) {
            diag_isr_mode = DIAG_ISR_OFF;
            // the motor started in this very pass, or a ring was recording: old capture overwritten
            if ((diag_isr_idx != 0u) || diag_arm_release) diag_discard();
            else diag_state = diag_state_before_arm;
        }
        return ANS_ACCEPTED;
#endif

    default:                // M33: in reg-rel also REST, CAPTURE_NOW, ARM_START and CANCEL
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
    v[8] = diag_sat16(motor_isr.m_irq1_max);
    v[9] = diag_sat16(diag_stack_free());
}

static void diag_page(uint8_t page, int16_t v[DIAG_PAGE_VALUES])
{
    uint8_t i;
    switch (page) {
#if DIAG_CAPTURE_RETIRED
    case 0:
        // M33: no result: P0 is 0 but for its live bits 3-5, as before after a power-on without a capture
        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 0;
#if DIAG_CAP_PHASE_OUT
        v[9] = (int16_t) ((hall_calib_state == HALL_CALIBRATED) ? 0x10 : 0);    // 485: bits 3 / 5 are 0 (contract, hub cbe1472)
#else
        v[9] = (int16_t) ((diag_sv.slot_valid[0] ? 0x08 : 0)
            | ((hall_calib_state == HALL_CALIBRATED) ? 0x10 : 0)
            | (diag_sv.slot_valid[1] ? 0x20 : 0));
#endif
        break;
#else
    case 0:
    case 1:
    case 3:
    case 4:
        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = diag_res[page][i];
        if (page == 0u) {
            // bits 0-2 belong to the capture; bits 3-5 are live
            v[9] = (int16_t) ((v[9] & 0x07)
                | (diag_sv.slot_valid[0] ? 0x08 : 0)
                | ((hall_calib_state == HALL_CALIBRATED) ? 0x10 : 0)
                | (diag_sv.slot_valid[1] ? 0x20 : 0));
        }
        break;
#endif
    case 2:
        diag_page_p2(v);
        break;
#if TQ_WAVE_REC
    case REC_PAGE:
        rec_page6(v, ui32_ms_counter, diag_busy(diag_state));
        break;
#endif
    // page 5 (G1-0, the contract's rule for a card image): ten zeros, as every unknown page - P5.0 = 0 tells an old
    // display "no recorder" (its click then sends SAVE arg 0, the ride record's Save)
    default:
        for (i = 0; i < DIAG_PAGE_VALUES; i++) v[i] = 0;
        break;
    }
}

// =====================================================================================
// main-loop task: capture end -> analysis (sliced) -> result; flash save (one page per pass)
// =====================================================================================
#if !DIAG_CAPTURE_RETIRED
static void diag_finish(void)
{
    diag_header_fields_t *h = &diag_hdr.f;
#if DIAG_STAND_LEAN
    // THE STAND IMAGE HAS NO ON-BOARD ANALYSIS (diag.h, M17): P0 and the header's part of P3 as always;
    // every value the analysis would compute - all of P1 and P4, and P3.0 - P3.6 after a REST - is
    // DIAG_PAGE_NA (-32768). tools/diag/decode.py computes them from the saved capture. A REST during
    // which the drive came on is not dropped here: decode.py sees the "drive enabled" bit of each record.
    // (diag_results() with an analysis of no records: P0 and P3.7 - P3.9 from the header, zeros elsewhere)
    static const diag_an_t no_analysis;
    diag_results(h, &no_analysis, diag_res[0], diag_res[1], diag_res[3], diag_res[4]);
    for (uint8_t i = 0; i < DIAG_PAGE_VALUES; i++) {
        diag_res[1][i] = DIAG_PAGE_NA;
        diag_res[4][i] = DIAG_PAGE_NA;
        if ((h->trigger == TRIG_REST) && (i < 7u)) diag_res[3][i] = DIAG_PAGE_NA;
    }
#else
    if ((h->trigger == TRIG_REST) && diag_an.enabled_seen) {
        // the drive was enabled in the REST window: dropped, P3 keeps its values
        diag_discard();
        return;
    }
    diag_results(h, &diag_an, diag_res[0], diag_res[1], diag_res[3], diag_res[4]);
#endif

    diag_gen = (diag_gen == 255u) ? 1u : (uint8_t) (diag_gen + 1u);
    h->result_gen = diag_gen;
    for (uint8_t pg = 0; pg < DIAG_PAGES; pg++) diag_page(pg, h->page[pg]);
    diag_capture_held = 1;
    diag_state = ST_RESULT;
}
#endif

// one main-loop pass of a running save (diag_store.h). A Save from the display ends in
// state 6 when everything it set out to write is written, else in 7. An automatic save
// of the summary leaves the display's state alone.
static void diag_save_poll(void)
{
    uint8_t manual = diag_sv.manual;
#if DIAG_CAPTURE_RETIRED && !DIAG_L2_REC
    // M33: no header, no buffer: the capture phase that reads them is not entered (do_cap 0, diag_execute)
    uint8_t r = diag_save_run(&diag_sv, ui32_ms_counter, diag_standstill(), &diag_ride, 0, 0);
#elif DIAG_L2_REC
    // M42: the capture phase writes the L2 record. Its header page is made before its first step, once no freeze is
    // under way (one that ISR0 is completing ends within 10 ms; none starts now: save_busy)
    if ((diag_sv.phase == 2u) && !l2_ram.cap_prep) {
        if (l2_ram.pending || l2_ram.frz_done) return;
        l2_ram.cap_ring = l2_ram.best;
        diag_l2_header();
        l2_ram.cap_prep = 1u;
    }
    uint8_t r = diag_save_run(&diag_sv, ui32_ms_counter, diag_standstill(), &diag_ride, (diag_header_t *) (void *) l2_ram.hdr_w,
                              l2_cap_ring(&l2_ram));
    if (r & DIAG_SAVE_DONE) {
        if (l2_ram.save_busy && (r & DIAG_SAVE_R_CAP_OK)) l2_save_done(&l2_ram);
        if (!diag_sv.slot_valid[1]) l2_ram.slot1_ok = 0u;  // a slot 1 write cut short: it holds no score any more
        l2_ram.save_busy = 0u;
        l2_ram.cap_prep = 0u;
    }
#else
    uint8_t r = diag_save_run(&diag_sv, ui32_ms_counter, diag_standstill(), &diag_ride, &diag_hdr, (const uint8_t *) diag_buf);
#endif
    if (!(r & DIAG_SAVE_DONE)) return;
    if (r & DIAG_SAVE_R_SUM_OK) {
        diag_auto.saved_on_passes = diag_ride.passes_on;
        diag_auto_fails = 0;
    }
#if TQ_KSUM
    // M37 delta review D2: a display Save says "Saved" only when this power-on's part is in its trip page, frozen and
    // verified (ksum.h KEPT); else "Save failed", and the rider presses Save again
    if (manual && !z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;
#endif
    if (manual) {
        diag_state = (r & (DIAG_SAVE_R_SUM_FAIL | DIAG_SAVE_R_CAP_FAIL)) ? ST_SAVE_FAILED : ST_SAVED;
    } else if ((r & DIAG_SAVE_R_SUM_FAIL) && diag_standstill()) {
        if (diag_auto_fails < 3u) diag_auto_fails++;    // a page failed (not: the rider started)
    }
}

#if DIAG_BUS_STOP
// S (bus_rec.h): its line (0: not taken) and its count. Written by the enable branch (the line, once) and SysTick (the count)
uint16_t diag_bus_stop_line BSS_TAIL(06);
uint8_t diag_bus_stops BSS_TAIL(07);
// armed: the target was over 0 since the last enable (the review of 767fabb, B2: the enabling pass leaves the target 0 for
// 25 ms, the duty 0; a stop there protects nothing, and with the rest over the line it would stop every enable)
uint8_t diag_bus_stop_armed BSS_TAIL(08);
// the main loop's enable branch, just before motor_enable_pwm: the first enable of the power-on takes the line; every
// enable disarms
void diag_bus_stop_take(uint16_t filtered)
{
    if (!diag_bus_stop_line) diag_bus_stop_line = bus_stop_line(filtered);
    diag_bus_stop_armed = 0;
}
// SysTick (update_lead_angle), each ms but a recorder's frame ms, after this ms's ui16_adc_voltage and brake are read: the
// stop, as the phase trip's cut (motor.c phase_trip_cut).
// motor_enable_pwm reads ui8_motor_enabled again under the mask, so a stop between the enable branch's tests and its start holds
void diag_bus_stop_ms(void)
{
    uint32_t en = ui8_motor_enabled, target = ui8_controller_adc_battery_current_target;
    if (en && target) diag_bus_stop_armed = 1;
    if (diag_bus_stop_armed && bus_stop_fires(diag_bus_stop_line, en, target, ui8_brake_state, ui16_adc_voltage)) {
        motor_disable_pwm();
        ui8_motor_enabled = 0;
        diag_bus_stop_armed = 0;
        if (diag_bus_stops != 255u) diag_bus_stops++;
    }
}
#endif

#if DIAG_BUS_REC
// the bus record (bus_rec.h): the main loop, once in each ms it sees (not in SysTick: the recorder's ms have no room,
// tqrec_cost.py). Only the main loop writes it; it stands still while a save holds the record, as diag_ride_tick does
uint32_t diag_bus_last_ms BSS_TAIL(05);    // the last ms taken: at the END of .bss, so no RAM address of 537 moves
void diag_bus_main(void)    // not static: bus_test.py calls it by name
{
    uint32_t ms = ui32_ms_counter;
    if ((ms == diag_bus_last_ms) || diag_save_holds_ride(&diag_sv)) return;
    diag_bus_last_ms = ms;
    bus_rec_in_t bi;
    bi.ms = ms;
    bi.volt = ui16_adc_voltage;
    bi.erps = ui16_motor_speed_erps;
    bi.zero_15b = ui16_adc_battery_current_zero_15b;
    bi.batt_raw = ui8_adc_battery_current_raw;
    bi.duty = (uint8_t) (ui16_g_duty_cycle >> 8);
    bi.state = (uint8_t) ((ui8_motor_enabled ? BUS_REC_S_ENABLED : 0u) | (ui8_brake_state ? BUS_REC_S_BRAKE : 0u)
                          | (ui8_controller_adc_battery_current_target ? BUS_REC_S_TARGET : 0u) | (diag_standstill() ? BUS_REC_S_STILL : 0u));
#if DIAG_BUS_STOP
    bi.stops = diag_bus_stops;
    bi.line = diag_bus_stop_line;
#else
    bi.stops = 0;
    bi.line = 0;
#endif
    bus_rec_step(&diag_ride.bus, &bi);
}
#endif

void diag_task(void)
{
#if DIAG_BUS_REC
    diag_bus_main();
#endif
#if !DIAG_CAPTURE_RETIRED
    diag_header_fields_t *h = &diag_hdr.f;
#endif
    // peak-hold: follow the firmware's zero levels (they move only while the drive is off)
#if !DIAG_LOOP
    uint16_t zu = ADC_Bias_Iu, zv = ADC_Bias_Iv, zw = ADC_Bias_Iw;
    if ((zu != diag_peak.zero[0]) || (zv != diag_peak.zero[1]) || (zw != diag_peak.zero[2])) {
        diag_peak_set_zero(&diag_peak, zu, zv, zw);
    }
    // The statistics stay off (no ring, no PendSV) until the firmware has left "not
    // initialised": the zero levels have then been filtered for a second at least and the
    // drive could not run before. Until then ISR1 only counts in `ringed`; the clear
    // removes that. (M1c: from reset the zero levels are 0 and every sample is "not quiet".)
    if (!diag_peak.refill && !(ui8_m_system_state & ERROR_NOT_INIT)) {
        diag_peak_restart();
        diag_peak.refill = DIAG_PEAK_BUDGET;
    }
#else
    // L1: the largest currents count from the first second ("not initialised" left: the zero levels are filtered), as
    // the peak-hold's statistics did; before it they are cleared
    if (ui8_m_system_state & ERROR_NOT_INIT) { motor_isr.m_peak2[0] = 0; motor_isr.m_peak2[1] = 0; motor_isr.m_peak2[2] = 0; }
#endif
#if DIAG_CAPTURE_RETIRED
    diag_isr_rearm();
#else
    switch (diag_state) {
    case ST_ARMED:
        if (diag_arm_release) {
            // ring capture: the header's "start" values are taken when the trigger is seen
            // (up to one main-loop pass after it)
            if (diag_isr_mode != DIAG_ISR_RING) {
                diag_begin_header(TRIG_RELEASE, diag_isr_decimation);
                diag_state = ST_CAPTURING;
            }
        } else if (diag_isr_idx != 0u) {
            // ISR1 saw the motor start and stored a record: the old capture is gone now
            diag_begin_header(TRIG_START, diag_isr_decimation);
            h->trig_aux = diag_start_delay_ms;
            diag_state = ST_CAPTURING;
        }
        break;

    case ST_CAPTURING:
        if (diag_rotating) {
            // a finished ring capture: oldest record to index 0, a slice per pass
            if (!diag_rot_step(&diag_rot, diag_buf, DIAG_ROT_SLICE)) break;
            diag_rotating = 0;
        } else if ((diag_isr_mode == DIAG_ISR_OFF) && diag_arm_release && diag_isr_wrapped && (diag_isr_idx != 0u)) {
            // ISR1 stopped at a multiple of 64 records: the lead samples turn by whole entries
            uint16_t first = diag_isr_idx;
            uint16_t lead[DIAG_LEAD_SAMPLES];
            for (uint8_t i = 0; i < DIAG_LEAD_SAMPLES; i++) {
                lead[i] = diag_isr_lead[(i + first / DIAG_LEAD_EVERY) & (DIAG_LEAD_SAMPLES - 1u)];
            }
            memcpy(diag_isr_lead, lead, sizeof(lead));
            diag_rot_start(&diag_rot, first, DIAG_SAMPLES);
            diag_rotating = 1;
            break;
        }
        if (diag_isr_mode == DIAG_ISR_OFF) {    // ISR1 stored the last record
            h->samples = diag_isr_idx;
            h->duty_start = diag_isr_duty_start;
            if (diag_arm_release) {
                // ring: all 1024 once it went round, else what was stored; record 0 is the oldest
                h->samples = diag_isr_wrapped ? DIAG_SAMPLES : diag_isr_idx;
                h->duty_start = (uint16_t) ((uint16_t) DIAG_REC_DUTY(&diag_buf[0]) << 8);
                h->trig_aux = h->samples - diag_isr_after;
                diag_arm_release = 0;
            }
            h->duty_end = diag_isr_duty_end;
            h->erps_end = ui16_motor_speed_erps;
            h->lead_end_q8_8 = ui16_lead_total_q8_8;
            // header version 2: lead along the window, and the slow values again at its end
            memcpy(h->lead_q8_8, diag_isr_lead, sizeof(h->lead_q8_8));
            h->battery_voltage_end_x1000 = ui16_battery_voltage_filtered_x1000;
            h->lead_corr_end_q8_8 = ui16_lead_corr_q8_8;
            h->adc_battery_current_end = ui8_adc_battery_current_filtered;
#if !DIAG_STAND_LEAN
            uint16_t bias[3] = { h->bias_u, h->bias_v, h->bias_w };
            diag_an_start(&diag_an, diag_buf, h->samples, bias, h->cordic_offset, h->trigger == TRIG_NOW);
#endif
            diag_state = ST_ANALYSING;
        }
        break;

    case ST_ANALYSING: {
#if DIAG_STAND_LEAN
        diag_finish();      // nothing to analyse on board (diag.h): one pass in this state, then the result
#else
        uint16_t t0 = diag_timer_us();
        uint8_t done = diag_an_step(&diag_an, DIAG_AN_SLICE);
        uint16_t dt = (uint16_t) (diag_timer_us() - t0);
        if (dt > h->an_slice_max_us) h->an_slice_max_us = dt;
        if (done) diag_finish();
#endif
        break;
    }

    default:
        break;
    }
#endif
#if DIAG_MATH_CHECK
    if (!diag_math_page_ok()) return;   // review M35 M1: no Save page (nor a start) in the pass that ran a check step
#endif
#if TQ_WAVE_REC
    tqrec_erase_poll(diag_standstill(), diag_sv.phase != 0u);  // M48: the probe's erase request (the hub's ruling of 2026-12-09)
#endif
#if TQ_WAVE_REC
    if (diag_rec_poll()) return;                // a card's self-save runs: the record's Save and the automatic one wait
#endif
    // saving: a running save goes on; else the summary saves itself at a stop
    if (!DIAG_FV && (diag_sv.phase != 0u)) {   // M46: in 457 no Save runs (none starts: the phase stays 0), and the
        diag_save_poll();                       // Save machine and every flash writer are not linked (fv_noflash.py)
    } else if (!DIAG_FV         // M46 (hub ruling): 457 writes no flash - the automatic save is never due
               && (diag_auto_fails < 3u) && !(ui8_m_system_state & ERROR_NOT_INIT)
               // not while a capture is being recorded or analysed. While one is only ARMED
               // the save does run (M8b, review N1: an armed capture that never triggers
               // must not cost the ride its record); a ring capture then has a gap of one
               // page time per page in what it recorded at standstill.
               && (diag_state != ST_CAPTURING) && (diag_state != ST_ANALYSING) && (diag_state != ST_SAVING)
               && diag_auto_due(&diag_auto, ui32_ms_counter, diag_standstill(), diag_ride.passes_on)) {
        diag_ride_seal();
#if DIAG_L2_REC
        uint8_t l2_slot = 0u;
        uint8_t l2_cap = diag_l2_cap_begin(&l2_slot);   // M42: the automatic save also writes the record's slot
        diag_save_start(&diag_sv, 1u, l2_cap, l2_slot, 0u, ui32_ms_counter);
#else
        diag_save_start(&diag_sv, 1u, 0u, 0u, 0u, ui32_ms_counter);
#endif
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
    // diag_store.h: nothing runs before the firmware is initialised, and a command the
    // display was already repeating when it became ready (left over from before a reset)
    // is answered "busy", not run
    uint8_t fresh = diag_seq_check(&diag_seq, cmd != CMD_QUERY, seq, !(ui8_m_system_state & ERROR_NOT_INIT));
#if TQ_WAVE_REC
    if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {      // the long request: its length is the command's
        diag_answer = rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));
    } else
#endif
    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);
    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;
    int16_t v[DIAG_PAGE_VALUES];
#if TQ_WAVE_REC
    if (page == REC_LIST_PAGE) rec_page7(v, arg);
    else
#endif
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
    diag_seq.stored_seq = 0;
}

bool diag_drive_locked(void)
{
    // a Save from the display. An automatic save does not lock the drive: it gives up
    // before its next page when the rider starts (the page in progress, 7 to 10 ms, ends first)
    return diag_state == ST_SAVING;
}
#endif /* DIAG_BUILD */
