/*
 * Diagnostics round 1 (branch diag_round1, 2026-11-16) — firmware side.
 * Everything is compiled only with DIAG_BUILD (main.h). Measurement only: nothing
 * here changes how the motor is driven; the one hook into the drive is that the
 * motor cannot be enabled while a flash SAVE is running (ebike_app.c enable site).
 * Contract: ebike-docs specs/display-motor-contract.md, "DIAG frame, type 5".
 */
#ifndef DIAG_H_
#define DIAG_H_

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#if DIAG_BUILD
#include "diag_analysis.h"

#define DIAG_BUILD_ID           1       // P0.0: diagnostics round 1, build 1
#define COMM_FRAME_TYPE_DIAG    5
#define DIAG_REPLY_PAYLOAD      24u

// ISR modes (written by main, read and ended by ISR1)
#define DIAG_ISR_OFF            0u
#define DIAG_ISR_WAIT_START     1u      // trigger 2: wait for the first cycle with the drive running
#define DIAG_ISR_RECORDING      2u
#define DIAG_ISR_START_SEEN     3u      // trigger 2: one cycle with the drive running seen

void diag_stack_fill(void);         // first thing in main()
void diag_boot(void);               // before XMC_WDT_Start(): slot check
void diag_task(void);               // every main-loop pass
uint8_t diag_frame(const volatile uint8_t *rx, uint8_t rx_len, volatile uint8_t *tx); // returns payload length
void diag_seq_reset(void);          // on a firmware-version request (type 4)
bool diag_drive_locked(void);       // a SAVE is running: the drive must not be enabled
uint8_t diag_standstill(void);      // ebike_app.c: drive off, erps 0, wheel speed 0

#endif /* DIAG_BUILD */
#endif /* DIAG_H_ */
