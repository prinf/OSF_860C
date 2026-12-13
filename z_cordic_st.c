// SPDX-License-Identifier: GPL-3.0-only
// cordic_st: the CORDIC's boot self-test (cordic_st.h). Linked into the loop image alone (Makefile, as loop_hook.c).
// Its code and table are in the recorder's code pages (.tqrec_code: 440 B free in 565); main's call takes the place of
// main's CON write; its RAM is after the recorder's ring (.cst_ram). So no address of 565 moves.
#include "main.h"
#include "diag.h"
#include <xmc_math.h>
#include "cordic_st.h"

#define CST_CODE __attribute__((section(".tqrec_code_cst")))   // after the recorder's code (linker.ld)

// after the recorder's ring (linker.ld's .cst_ram, NOLOAD): in .bss's tail it moved the ring, whose address ISR1 holds.
// Not cleared at start-up: the test writes every field, its status first
volatile cordic_st_t cordic_st __attribute__((section(".cst_ram")));

// tools/diag/cordic_st_gen.py's table, as printed (cordic_st_test.py holds the two equal)
static const cst_vec_t cst_vec[CST_N] __attribute__((section(".tqrec_rodata"))) = {    // in the code pages too (linker.ld)
    {  20000,      0, 16468, 1,         0 },     // Y = 0, angle 0
    {      0,  20000, 16468, 0,   4194304 },     // X = 0: the length judged; the angle recorded (Table 7-4: except X = 0)
    { -20000,      0, 16468, 1,  -8388608 },     // angle pi: the result may read -pi (the same angle in S23)
    {      0, -20000, 16468, 0,  -4194304 },     // X = 0, Y < 0: the length judged; the angle recorded
    {  14142,  14142, 16467, 1,   2097152 },     // quadrant 1
    { -14142,  14142, 16467, 1,   6291456 },     // quadrant 2
    { -14142, -14142, 16467, 1,  -6291456 },     // quadrant 3
    {  14142, -14142, 16467, 1,  -2097152 },     // quadrant 4
    {  32767,  32767, 38155, 1,   2097152 },     // the largest both
    { -32768,      1, 26981, 1,   8388527 },     // just under pi
    { -32768,     -1, 26981, 1,  -8388527 },     // just over -pi
    {      1, -20000, 16468, 1,  -4194170 },     // X = 1, what the acting pass writes for X = 0 (the plan, 9b): judged
    {    700,    300,   627, 1,   1081133 },     // near the bound: (K / 2) |v| = 627
    {    500,    200,   443, 1,   1016019 },     // under the bound: 443, recorded (a current near zero) [not judged]
    {     40,    -25,    39, 1,  -1491559 },     // far under: 39, recorded [not judged]
    {      0,      0,     0, 0,         0 },     // the zero vector: no angle, recorded (the lost-angle class) [not judged]
};

CST_CODE void cordic_selftest(void)
{
    uint32_t bad = 0u, total = 0u, most = 0u;
    cordic_st.status = 0u;              // "not run" until the end
    MATH->STATC = 0u;                   // no keep (main's setting, written after this)
    MATH->CON = CST_CON;
    for (uint32_t i = 0u; i < CST_N; i++) {
        const cst_vec_t *v = &cst_vec[i];
        MATH->CORDZ = 0u;
        MATH->CORDY = (uint32_t) ((int32_t) v->y << 8);
        MATH->CORDX = (uint32_t) ((int32_t) v->x << 8);     // starts the calculation
        uint32_t n = 0u;
        while ((MATH->STATC & MATH_STATC_BSY_Msk) && (n < CST_TURNS)) n++;
        total += n;
        if (n > most) most = n;
        if (MATH->STATC & MATH_STATC_BSY_Msk) {             // (a read while busy would wait on the unit)
            bad |= CST_TIMEOUT | (1u << i);
            cordic_st.r[i][0] = 0u;
            cordic_st.r[i][1] = 0u;
            continue;
        }
        uint32_t rx = MATH->CORRX, rz = MATH->CORRZ;
        cordic_st.r[i][0] = rx;
        cordic_st.r[i][1] = rz;
        if (v->len >= CST_JUDGED) {
            int32_t dl = (int32_t) (rx >> 8) - (int32_t) v->len;            // X_USIGN: the length unsigned
            int32_t dz = v->angle ? (int32_t) (rz - ((uint32_t) v->z << 8)) >> 8 : 0;   // the angle's difference, wrapped in S23
            if ((dl < -CST_TOL) || (dl > CST_TOL) || (dz < -CST_TOL) || (dz > CST_TOL)) bad |= 1u << i;
        }
    }
    MATH->CON = 0x6Au;                  // main's setting (CORDIC_ROTATION_MODE_IN_MAIN: circular rotation, MPS 2): loop_pass sets its own
    cordic_st.turns = (most << 16) | (total & 0xFFFFu);
    cordic_st.status = CST_RAN | bad;
}
