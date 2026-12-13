// SPDX-License-Identifier: GPL-3.0-only
/*
 * cordic_st: the CORDIC's boot self-test (569 = 565 + this; the hub's ruling of 2026-12-13 on L2's plan, H3). The
 * acting image will carry it as it is: at every power-on, before anything can enable the drive.
 *
 * Why: the acting pass takes the voltage's angle from the CORDIC's circular vectoring (CORRZ). 565 reads the length
 * only, with X made positive; M35's self-check (diag_math.c) reads the rotation and the vectoring's length with x >= 0.
 * The angle, X <= 0 and X = 0 had been read nowhere, on the chip or off it. The emulator had no vectoring at all
 * (isr_cycles.py: a rotation on every start, until 569).
 *
 * What: 16 fixed (x, y) vectors (cordic_st.c; tools/diag/cordic_st_gen.py makes the table and its exact expected
 * results), each through circular vectoring with CON 0x62 (the acting pass's: X_USIGN, MPS 2), Z = 0. A vector whose
 * expected length is 600 counts or more is JUDGED: the length, and the angle unless X = 0, each within CST_TOL = 4
 * counts of the exact value. ND 3 is "no more than 2^-19 + 2^-18 + 2^-19" of S4.19 data, 4 counts with the manual's
 * truncation LSB (rm.txt 7.3.5, Table 7-6, for (K / 2) |v| >= 600). The angle at X = 0 is outside the manual's useful
 * domain ("Full range of X and Y, except X = 0", Table 7-4; "may yield incoherent CORDIC result data"): recorded only,
 * and X = 1, which the acting pass writes in its place, is judged. Under the bound, and the zero vector, recorded only.
 * The raw CORRX and CORRZ of every vector stay in RAM for the hub's read tool, so that a model can be fitted to the
 * real chip. The configuration tested is the ACTING pass's (CON 0x62); 569's own shadow pass (loop_hook.c) runs 0x02
 * (MPS 1, X signed), which this read-out does not cover.
 *
 * When: main, right after the MATH unit's set-up and before the first interrupt is enabled. So no handler runs during
 * it (SysTick's loop_pass is the only other CORDIC user) and nothing can enable the drive (ebike_app.c's enable branch,
 * the one caller of motor_enable_pwm, runs in the main loop only). Its time is counted in busy-wait turns: SysTick is
 * not running yet.
 *
 * In 569, a shadow image: a failure is recorded, the drive is untouched. In the acting image later: a failure means no
 * enable (the plan's section 10a, H3).
 */
#ifndef CORDIC_ST_H_
#define CORDIC_ST_H_

#include <stdint.h>

#define CST_N           16u             // (at most 16: the status's bits 0-15)
#define CST_JUDGED      600u            // expected length at least this: judged
#define CST_ND          3               // the manual's normalized deviation bound (Table 7-6)
#define CST_TOL         (CST_ND + 1)    // in counts of the data: ND 3 = 2^-19 + 2^-18 + 2^-19 = 4 LSB (rm.txt 7.3.5)
#define CST_TURNS       64u             // the bounded wait a vector (loop_hook.c's LOOP_CORDIC_TURNS: 31 MCLK need under 10)
#define CST_CON         0x62u           // circular, vectoring, X_USIGN, MPS 2 (the acting pass's)
#define CST_RAN         0x80000000u     // status: the test ran to its end
#define CST_TIMEOUT     0x40000000u     // status: a vector was still busy after CST_TURNS (that vector's bit set too)

typedef struct {
    int16_t x, y;           // the inputs, in the data bits (<< 8)
    uint16_t len;           // the exact (K / 2) sqrt(x^2 + y^2), rounded
    uint16_t angle;         // 1: the angle is judged too; 0: X = 0, outside the angle's useful domain (in the padding)
    int32_t z;              // the exact atan2(y, x), pi = 2^23, rounded (S23)
} cst_vec_t;

typedef struct {
    uint32_t status;        // 0: not run (or not ended); CST_RAN: passed; CST_RAN | the failed judged vectors' bits (| CST_TIMEOUT)
    uint32_t turns;         // the busy-wait turns: the whole test's in bits 0-15, the largest one vector's in 16-31
    uint32_t r[CST_N][2];   // each vector's raw CORRX, CORRZ (0, 0 if it timed out)
} cordic_st_t;

extern volatile cordic_st_t cordic_st;
void cordic_selftest(void);

#endif /* CORDIC_ST_H_ */
