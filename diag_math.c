// SPDX-License-Identifier: GPL-3.0-only
// M35 part 3: the MATH unit's self-check (diag_math.h). Reg-rel images only; on the host (DIAG_HOST) the hardware
// operations and the cycle counter come from the test (tools/diag/math_test.c), which models the unit.
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#if defined(DIAG_HOST) || DIAG_MATH_CHECK
#ifndef DIAG_HOST
#pragma GCC optimize ("Os")     // run on request only: size before speed (the timed operations are register accesses)
#endif
#include "diag_math.h"
#include "diag_analysis.h"      // diag_park (the firmware's table Park)
uint32_t diag_isqrt32(uint32_t v);      // diag_analysis.c (reg-rel: non-static)

typedef char diag_math_size_check[(sizeof(diag_math_t) == 68u) ? 1 : -1];

// z_zmath is defined in systick.c after z_tq_up_target: the linker keeps the objects' order (linker.ld: *(.bss*),
// unsorted) and systick.o's z_ objects come last, so it takes the end of .bss and no RAM address moves

#define DM_INV_K_Q15    19899   // 1 / 1.646760 (the circular CORDIC gain) x 32768: 0.607269, 2.6e-5 high

#ifdef DIAG_HOST
uint32_t dm_now(void);
uint32_t dm_elapsed(uint32_t t0, uint32_t t1);
uint32_t dm_hw_udiv(uint32_t a, uint32_t b);
int32_t  dm_hw_sdiv(int32_t a, int32_t b);
void     dm_hw_rot(int32_t al, int32_t be, uint16_t angle, int32_t *x, int32_t *y);
int32_t  dm_hw_vec(int32_t x, int32_t y);
uint32_t dm_irq_off(void);
void     dm_irq_restore(uint32_t s);
#else
#include "xmc_math.h"
// SysTick counts MCLK down from LOAD to 0 (1 ms at 32 MHz)
static inline uint32_t dm_now(void) { return SysTick->VAL; }
static inline uint32_t dm_elapsed(uint32_t t0, uint32_t t1)
{
    return (t0 >= t1) ? (t0 - t1) : (t0 + SysTick->LOAD + 1u - t1);
}
static inline uint32_t dm_irq_off(void) { uint32_t s = __get_PRIMASK(); __disable_irq(); return s; }
static inline void dm_irq_restore(uint32_t s) { __set_PRIMASK(s); }
// the divider: DIVCON with ST_MODE 0 starts at the write of DVS; QUOT read after BSY clears
static inline uint32_t dm_hw_udiv(uint32_t a, uint32_t b)
{
    MATH->DIVCON = MATH_DIVCON_USIGN_Msk;
    MATH->DVD = a;
    MATH->DVS = b;
    while (MATH->DIVST & MATH_DIVST_BSY_Msk) { }
    return MATH->QUOT;
}
static inline int32_t dm_hw_sdiv(int32_t a, int32_t b)
{
    MATH->DIVCON = 0u;
    MATH->DVD = (uint32_t) a;
    MATH->DVS = (uint32_t) b;
    while (MATH->DIVST & MATH_DIVST_BSY_Msk) { }
    return (int32_t) MATH->QUOT;
}
// circular rotation, X signed, MPS 1, autostart at the write of CORDX; data in bits 31 ... 8, Z: 2^32 = one turn.
// X = be, Y = al, Z = angle: X' = K (be cos - al sin) = K Iq, Y' = K (al cos + be sin) = K Id (as motor.c's
// commented-out CORDIC Park, motor.c:1248)
static inline void dm_hw_rot(int32_t al, int32_t be, uint16_t angle, int32_t *x, int32_t *y)
{
    MATH->STATC = 0u;
    MATH->CON = (uint32_t) XMC_MATH_CORDIC_OPERATING_MODE_CIRCULAR + (uint32_t) XMC_MATH_CORDIC_ROTVEC_MODE_ROTATION;
    MATH->CORDZ = (uint32_t) angle << 16;
    MATH->CORDY = (uint32_t) al << 8;
    MATH->CORDX = (uint32_t) be << 8;
    while (MATH->STATC & MATH_STATC_BSY_Msk) { }
    *x = (int32_t) MATH->CORRX >> 8;
    *y = (int32_t) MATH->CORRY >> 8;
}
// circular vectoring, MPS 1: X' = K sqrt(x^2 + y^2) (x >= 0)
static inline int32_t dm_hw_vec(int32_t x, int32_t y)
{
    MATH->STATC = 0u;
    MATH->CON = (uint32_t) XMC_MATH_CORDIC_OPERATING_MODE_CIRCULAR;
    MATH->CORDZ = 0u;
    MATH->CORDY = (uint32_t) y << 8;
    MATH->CORDX = (uint32_t) x << 8;
    while (MATH->STATC & MATH_STATC_BSY_Msk) { }
    return (int32_t) MATH->CORRX >> 8;
}
#endif

// the reference division, without '/': restoring shift-subtract
static uint32_t dm_sw_udiv(uint32_t a, uint32_t b)
{
    uint32_t q = 0, r = 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((a >> i) & 1u);
        if (r >= b) { r -= b; q |= (uint32_t) 1 << i; }
    }
    return q;
}
static int32_t dm_sw_sdiv(int32_t a, int32_t b)
{
    uint32_t ua = (a < 0) ? (0u - (uint32_t) a) : (uint32_t) a;
    uint32_t ub = (b < 0) ? (0u - (uint32_t) b) : (uint32_t) b;
    uint32_t q = dm_sw_udiv(ua, ub);
    return ((a < 0) != (b < 0)) ? (int32_t) (0u - q) : (int32_t) q;      // truncation toward 0, as C
}

static uint32_t dm_rnd(void) { z_zmath.seed = z_zmath.seed * 1664525u + 1013904223u; return z_zmath.seed; }
static int32_t dm_i14(void) { return (int32_t) ((dm_rnd() >> 8) % 32767u) - 16383; }     // -16383 ... 16383

static void dm_time(uint32_t kind, uint32_t c)
{
    diag_math_t *m = &z_zmath;
    uint16_t v = (c > 65535u) ? 65535u : (uint16_t) c;
    if (v < m->t_min[kind]) m->t_min[kind] = v;
    if (v > m->t_max[kind]) m->t_max[kind] = v;
}
static void dm_bad(uint32_t g, uint32_t a, uint32_t b)
{
    diag_math_t *m = &z_zmath;
    if (m->bad[g] != 65535u) m->bad[g]++;
    if (m->bad_g == 255u) { m->bad_g = (uint8_t) g; m->bad_a = a; m->bad_b = b; }
}
static uint32_t dm_abs(int32_t v) { return (v < 0) ? (0u - (uint32_t) v) : (uint32_t) v; }
static int32_t dm_unscale(int32_t v) { return (v * DM_INV_K_Q15 + 16384) >> 15; }         // |v| <= 38,200: no overflow

static const uint32_t dm_ud[8][2] = { { 0u, 1u }, { 1u, 1u }, { 0xFFFFFFFFu, 1u }, { 0xFFFFFFFFu, 0xFFFFFFFFu },
    { 0x80000000u, 3u }, { 1u, 0xFFFFFFFFu }, { 0xFFFFFFFEu, 2u }, { 1000000u, 7u } };
static const int32_t dm_sd[8][2] = { { 0, 1 }, { -1, 1 }, { INT32_MIN, 1 }, { INT32_MAX, -1 }, { INT32_MIN, 2 },
    { -7, 2 }, { 7, -2 }, { -7, -2 } };
static const int16_t dm_rv[8][3] = { { 16383, 0, 0 }, { 0, 16383, 16384 }, { -16383, -16383, 32768 }, { 1000, -2000, 49152 },
    { 16383, 16383, -1 }, { -500, 300, 128 }, { 0, 0, 12345 }, { 12000, -12000, 8191 } };   // al, be, angle (vec: id, iq)

static void dm_case(uint32_t g, uint32_t i)
{
    diag_math_t *m = &z_zmath;
    uint32_t s, t0, t1;
    if (g == DM_G_UDIV) {
        uint32_t a, b;
        if (i < 8u) { a = dm_ud[i][0]; b = dm_ud[i][1]; }
        else { a = dm_rnd(); b = dm_rnd() >> (dm_rnd() >> 27); if (b == 0u) b = 1u; }
        s = dm_irq_off(); t0 = dm_now(); uint32_t q = dm_hw_udiv(a, b); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_HW_UDIV, dm_elapsed(t0, t1));
        s = dm_irq_off(); t0 = dm_now(); uint32_t r = dm_sw_udiv(a, b); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_SW_UDIV, dm_elapsed(t0, t1));
        volatile uint32_t va = a, vb = b;
        s = dm_irq_off(); t0 = dm_now(); uint32_t c = va / vb; t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_ABI_UDIV, dm_elapsed(t0, t1));
        if (q != r || c != r) dm_bad(g, a, b);
    } else if (g == DM_G_SDIV) {
        int32_t a, b;
        if (i < 8u) { a = dm_sd[i][0]; b = dm_sd[i][1]; }
        else {
            a = (int32_t) dm_rnd(); b = (int32_t) dm_rnd() >> (dm_rnd() >> 27);
            if (b == 0) b = 1;
            if (a == INT32_MIN && b == -1) b = 1;
        }
        s = dm_irq_off(); int32_t q = dm_hw_sdiv(a, b); dm_irq_restore(s);
        if (q != dm_sw_sdiv(a, b)) dm_bad(g, (uint32_t) a, (uint32_t) b);
    } else if (g == DM_G_ROT) {
        int32_t al, be; uint16_t ang;
        if (i < 8u) { al = dm_rv[i][0]; be = dm_rv[i][1]; ang = (uint16_t) dm_rv[i][2]; }
        else { al = dm_i14(); be = dm_i14(); ang = (uint16_t) (dm_rnd() >> 16); }
        int32_t x, y; int16_t d, q;
        s = dm_irq_off(); t0 = dm_now(); dm_hw_rot(al, be, ang, &x, &y); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_ROT, dm_elapsed(t0, t1));
        s = dm_irq_off(); t0 = dm_now(); diag_park((int16_t) al, (int16_t) be, ang, &d, &q); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_PARK_TAB, dm_elapsed(t0, t1));
        int32_t ux = dm_unscale(x), uy = dm_unscale(y);
        uint32_t dd = dm_abs(uy - d), dq = dm_abs(ux - q);
        uint32_t dmax = (dd > dq) ? dd : dq;
        if (dmax > m->rot_dmax) m->rot_dmax = (uint16_t) ((dmax > 65535u) ? 65535u : dmax);
        // the direction against the table (within its 1.41 deg step), and the gain exactly: a rotation keeps the magnitude
        uint32_t m_in = diag_isqrt32((uint32_t) (al * al) + (uint32_t) (be * be));
        uint32_t m_out = diag_isqrt32((uint32_t) (ux * ux) + (uint32_t) (uy * uy));
        uint32_t dm = (m_out > m_in) ? m_out - m_in : m_in - m_out;
        if (dmax > ((dm_abs(al) + dm_abs(be)) * 25u >> 10) + 4u || dm > 2u + (m_in >> 12))
            dm_bad(g, (uint32_t) (uint16_t) al | ((uint32_t) (uint16_t) be << 16), ang);
    } else {
        int32_t id, iq;
        if (i < 8u) { id = dm_rv[i][0]; iq = dm_rv[i][1]; }
        else { id = dm_i14(); iq = dm_i14(); }
        int32_t x = (int32_t) dm_abs(id);
        s = dm_irq_off(); t0 = dm_now(); int32_t v = dm_hw_vec(x, iq); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_VEC, dm_elapsed(t0, t1));
        uint32_t sq = (uint32_t) (id * id) + (uint32_t) (iq * iq);
        s = dm_irq_off(); t0 = dm_now(); uint32_t r = diag_isqrt32(sq); t1 = dm_now(); dm_irq_restore(s);
        dm_time(DM_T_ISQRT, dm_elapsed(t0, t1));
        uint32_t dv = dm_abs(dm_unscale(v) - (int32_t) r);
        if (dv > m->vec_dmax) m->vec_dmax = (uint16_t) ((dv > 65535u) ? 65535u : dv);
        if (dv > 2u + (r >> 12)) dm_bad(g, (uint32_t) (uint16_t) id | ((uint32_t) (uint16_t) iq << 16), 0u);
    }
    if (m->n[g] != 65535u) m->n[g]++;
}

uint32_t diag_math_page_ok(void)
{
    if (z_zmath.ran) { z_zmath.ran = 0; return 0u; }
    return 1u;
}

// diag_math_poll (diag_math.h) when a run is under way or requested
void diag_math_run(uint32_t standstill)
{
    diag_math_t *m = &z_zmath;
    if (m->state == DM_RUNNING) {
        if (!standstill) { m->state = DM_REFUSED; return; }
        if (diag_save_running()) return;                    // review M35 M1: the run waits for the Save
        if (m->step >= DM_GROUPS * DM_STEPS_PER_G) { m->state = DM_REFUSED; return; }   // review M35 r3: a stray step byte
        uint32_t g = m->step / DM_STEPS_PER_G;
        uint32_t base = (m->step % DM_STEPS_PER_G) * DM_STEP_CASES;
        for (uint32_t i = 0; i < DM_STEP_CASES; i++) dm_case(g, base + i);
        m->ran = 1;                                         // review M35 M1: no Save page in this pass (diag_task)
        if (++m->step >= DM_GROUPS * DM_STEPS_PER_G) {
#ifndef DIAG_HOST
            MATH->CON = 0x6Au;          // main.c's setting back (circular rotation, MPS 2): nothing reads it today
#endif
            m->state = DM_DONE;
            m->runs++;
        }
        return;
    }
    if (!m->req) return;
    m->req = 0;
    if (!standstill) { m->state = DM_REFUSED; return; }
    for (uint32_t g = 0; g < DM_GROUPS; g++) { m->n[g] = 0; m->bad[g] = 0; }
    for (uint32_t k = 0; k < DM_T_KINDS; k++) { m->t_min[k] = 65535u; m->t_max[k] = 0; }
    m->bad_g = 255u; m->bad_a = 0; m->bad_b = 0; m->rot_dmax = 0; m->vec_dmax = 0; m->step = 0;
    m->seed = 0x4D333521u;              // the same cases every run
    m->state = DM_RUNNING;
}
#endif
