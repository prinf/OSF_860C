/* fault_off.S - M43a: the fault handler that takes the bridge off (FAULT_OFF=1 images only; the Makefile leaves this
 * file out of every other image, so their link is unchanged).
 *
 * Design: ebike-docs research/foc/hardfault-pwm-off-design-2026-12-09.md, critique round 10, the hub's rulings
 * (active/motor/tasks.md, M43). Every fault-like entry of the start-up file's 27 weak names (HardFault, SVC and every
 * interrupt the firmware has no handler for) lands here instead of the start-up's `b .`:
 *
 *   1. interrupts off (PRIMASK), so nothing else runs from here on;
 *   2. PORT0.IN read (the six gate pins as the bridge was at the fault);
 *   3. the six gate pins released: PORT0.IOCR0 = 0 (P0.0 U high, P0.1 U low, P0.2 V high, P0.3 V low: input, no
 *      pull) and PORT0.IOCR8's low half = 0 (P0.8 W high, P0.9 W low; P0.10 / P0.11 kept). Both pins of a leg sit in
 *      one register, so one write releases both: no leg is ever left with one pin driven and the other released.
 *      Then HWSEL's fields of those six pins cleared (0 after every reset; never written by the firmware).
 *      This is the state every reset produces (the control registers reset to 0), only sooner;
 *   4. about 20 us (at least 640 MCLK cycles at 32 MHz) for the released inputs to settle, then PORT0.IN again;
 *   5. the mark (fault_mark, 32 B, NOLOAD at 0x20003FDC, fixed in every M43 image): see below;
 *   6. `b .` until the watchdog (at most 15.3 ms after its last service, main.c:362).
 *
 * No stack: the handler never returns, so it uses r0 - r7 freely and pushes nothing. A fault in the entry's own
 * stacking never reaches it (the processor locks up): that is M43b's lockup reset (main.c).
 *
 * The mark (little-endian words):
 *   [0] magic 0x48464D4B ("KMFH")   [1] ~magic                     - both must match before any field is believed
 *   [2] count (1 at the first fault since the mark was last invalid, then +1 per fault; a watchdog or lockup reset
 *       keeps it, a power-on leaves random RAM)
 *   [3] IPSR (the exception number: 3 HardFault, 11 SVC, 16 + n interrupt n)
 *   [4] stacked PC   [5] stacked xPSR   (both 0 when the stack pointer was outside SRAM)
 *   [6] PORT0.IN before the release      [7] PORT0.IN about 20 us after it
 * The magic is cleared first and written last, so a mark is never half-written with a valid magic.
 */
#include "diag_variant.h"
#if !DIAG_FAULT_OFF
#error "fault_off.S belongs to FAULT_OFF=1 images only (the Makefile leaves it out of every other image)"
#endif

    .syntax unified
    .cpu cortex-m0
    .thumb

    .equ PORT0_BASE,     0x40040000
    .equ P0_IOCR0,       0x10
    .equ P0_IOCR8,       0x18
    .equ P0_IN,          0x24
    .equ P0_HWSEL,       0x74
    .equ HWSEL_KEEP,     0xFFF0FF00     /* clears the fields of P0.0 - P0.3 (bits 0 - 7) and P0.8 / P0.9 (16 - 19) */
    .equ SRAM_LO,        0x20000000
    .equ SRAM_FRAME_HI,  0x20003FE0     /* the last address a whole 8-word frame fits under 0x20004000 */
    .equ MARK_MAGIC,     0x48464D4B
    .equ SETTLE_LOOPS,   160            /* 160 x (subs 1 + bne 3) = 640 cycles = 20 us at 32 MHz, more with waits */

/* the mark: its own NOLOAD section, placed by the linker script at a fixed address */
    .section .fault_mark, "aw", %nobits
    .align 2
    .global fault_mark
    .type fault_mark, %object
fault_mark:
    .space 32
    .size fault_mark, 32

    .section .fault_off_text, "ax", %progbits     /* placed last in .text by the linker script */
    .align 2
    .global Fault_Off_Handler
    .thumb_func
    .type Fault_Off_Handler, %function
Fault_Off_Handler:
    cpsid i
    ldr   r0, =PORT0_BASE
    ldr   r4, [r0, #P0_IN]              /* [6]: the pins at the fault */
    movs  r1, #0
    str   r1, [r0, #P0_IOCR0]           /* U and V: both pins of each leg in this one write */
    ldr   r1, [r0, #P0_IOCR8]
    lsrs  r1, r1, #16
    lsls  r1, r1, #16
    str   r1, [r0, #P0_IOCR8]           /* W: both pins in this one write; P0.10 / P0.11 kept */
    ldr   r1, [r0, #P0_HWSEL]
    ldr   r2, =HWSEL_KEEP
    ands  r1, r1, r2
    str   r1, [r0, #P0_HWSEL]
    movs  r1, #SETTLE_LOOPS
1:  subs  r1, r1, #1
    bne   1b
    ldr   r5, [r0, #P0_IN]              /* [7]: what the released pins settled to */

    /* the stacked frame: MSP or PSP by EXC_RETURN bit 2; read only if a whole frame lies in SRAM */
    movs  r6, #0                        /* stacked PC */
    movs  r7, #0                        /* stacked xPSR */
    mov   r1, lr
    movs  r2, #4
    tst   r1, r2
    bne   2f
    mrs   r1, msp
    b     3f
2:  mrs   r1, psp
3:  ldr   r2, =SRAM_LO
    cmp   r1, r2
    blo   4f
    ldr   r2, =SRAM_FRAME_HI
    cmp   r1, r2
    bhi   4f
    ldr   r6, [r1, #24]
    ldr   r7, [r1, #28]
4:
    /* the count: +1 on a valid mark, else 1 */
    ldr   r0, =fault_mark
    ldr   r1, =MARK_MAGIC
    movs  r2, #1
    ldr   r3, [r0, #0]
    cmp   r3, r1
    bne   5f
    ldr   r3, [r0, #4]
    mvns  r3, r3
    cmp   r3, r1
    bne   5f
    ldr   r2, [r0, #8]
    adds  r2, r2, #1
5:  movs  r3, #0
    str   r3, [r0, #0]                  /* invalid while it is written */
    str   r2, [r0, #8]
    mrs   r3, ipsr
    str   r3, [r0, #12]
    str   r6, [r0, #16]
    str   r7, [r0, #20]
    str   r4, [r0, #24]
    str   r5, [r0, #28]
    mvns  r3, r1
    str   r3, [r0, #4]
    str   r1, [r0, #0]                  /* valid */
6:  b     6b
    .ltorg
    .size Fault_Off_Handler, . - Fault_Off_Handler

/* every weak name of startup_XMC1300.S that the firmware does not define: a strong alias here replaces the start-up's
   weak alias of Default_handler at link time (tools/diag fault_off_test.py --elf, in make test's m43_check, reads every
   RAM veneer's literal in the built image: none may name Default_handler) */
    .macro FAULT_OFF_NAME name
    .global \name
    .thumb_set \name, Fault_Off_Handler
    .endm
    FAULT_OFF_NAME HardFault_Handler
    FAULT_OFF_NAME SVC_Handler
    FAULT_OFF_NAME SCU_0_IRQHandler
    FAULT_OFF_NAME SCU_1_IRQHandler
    FAULT_OFF_NAME SCU_2_IRQHandler
    FAULT_OFF_NAME ERU0_0_IRQHandler
    FAULT_OFF_NAME ERU0_1_IRQHandler
    FAULT_OFF_NAME ERU0_2_IRQHandler
    FAULT_OFF_NAME ERU0_3_IRQHandler
    FAULT_OFF_NAME MATH0_0_IRQHandler
    FAULT_OFF_NAME VADC0_C0_0_IRQHandler
    FAULT_OFF_NAME VADC0_C0_1_IRQHandler
    FAULT_OFF_NAME VADC0_G0_1_IRQHandler
    FAULT_OFF_NAME VADC0_G1_0_IRQHandler
    FAULT_OFF_NAME VADC0_G1_1_IRQHandler
    FAULT_OFF_NAME CCU40_0_IRQHandler
    FAULT_OFF_NAME CCU40_1_IRQHandler
    FAULT_OFF_NAME CCU40_2_IRQHandler
    FAULT_OFF_NAME CCU40_3_IRQHandler
    FAULT_OFF_NAME POSIF0_1_IRQHandler
    FAULT_OFF_NAME USIC0_0_IRQHandler
    FAULT_OFF_NAME USIC0_1_IRQHandler
    FAULT_OFF_NAME USIC0_2_IRQHandler
    FAULT_OFF_NAME USIC0_3_IRQHandler
    FAULT_OFF_NAME USIC0_4_IRQHandler
    FAULT_OFF_NAME USIC0_5_IRQHandler
    FAULT_OFF_NAME BCCU0_0_IRQHandler
