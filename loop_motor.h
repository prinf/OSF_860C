// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_motor.h - THE motor's constants for the loop (L1, ebike-docs active/motor/tasks.md; research/foc/
 * l1-loop-image-decisions-2026-12-12.md). One header: the firmware takes them from here, the desk model (tools/foc_host)
 * fills the same loop_par_t from its own motor and measurement error.
 *
 * NOMINAL until the Currents replay measures this motor (3-real-foc.md section 6, step 1): the acting image must carry
 * the measured values, the shadow may carry these.
 */
#ifndef LOOP_MOTOR_H_
#define LOOP_MOTOR_H_

#define LOOP_R_MOHM         68          // phase resistance, mOhm
#define LOOP_L_UH           210         // inductance, uH
#define LOOP_PSI_UWB        15000       // flux linkage, uWb
#define LOOP_VDT_MV         1760        // the dead time's voltage (the refit's); its fundamental is 4 / pi of it
#define LOOP_ID_BUDGET_MA   15000       // the weakening's budget (row 6: -15 A; the top cadence is Ivan's choice)

// the modulator: volts of fundamental per duty step per volt of bus, x 2^24 (the SVM table of motor.c, measured by
// the desk model's frames_init: 0.0021477)
#define LOOP_VPD_Q24        36032
// the SVM table's voltage vector leads its index by a third of a turn (motor.c's i16_LUT_SINUS, measured by frames_init)
#define LOOP_IDX_TO_V_Q16   21845

// the loop's frame: the rotor's d axis against ISR0's angle (the S2 fit's 33 deg; NOMINAL until the Currents replay)
#define LOOP_FRAME_Q16      6007
// the currents' sample after ISR0's event: the PWM_IRQ timer's compare-up at the cycle's middle starts the queue; Iu and
// Iv are sampled together there (research/foc/l1-loop-image-decisions-2026-12-12.md, D3: the Park's angle, settled)
#define LOOP_SAMPLE_NS      26250
// over this duty the two-phase Clarke (the phase with the shortest low-side time left out: motor.c's ui8_LUT_SECTOR_CASE)
#define LOOP_CLARKE2_DUTY   218

#endif
