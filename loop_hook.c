// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_hook.c - the loop image's shadow (L1, image 557; loop_hook.h: who writes what). Linked into the loop image
 * alone (Makefile). The loop's own arithmetic is loop_fast.c / loop_rules.c, the same files the desk compiles.
 * Nothing here writes a peripheral of the drive: the CORDIC (MATH) is used by nothing else in this image.
 */
#include "main.h"
#include "diag.h"
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "hall_count.h"
#include "xmc_math.h"
#include "loop_hook.h"

extern volatile uint8_t ui8_motor_enabled;
extern volatile uint16_t ui16_adc_voltage;
extern uint8_t ui8_pedal_cadence_RPM;  // ebike_app.c (not static with TQ_WAVE_REC)
extern hall_count_t hall_count;

loop_isr_t loop_isr;
loop_acc_t loop_acc;
loop_obs_t loop_obs;
loop_ride_t loop_ride = { 0xFFFFFFFFu, 0u, 0u };

static loop_par_t loop_par;
static loop_t loop_s;
static loop_turn_t loop_turn;
static int32_t loop_vbus_mv, loop_vbus0_mv, loop_iq_now, loop_iq_last;
int32_t loop_vlen;
static struct { uint16_t six, gref, gfac_min, cap, bus, floor_max; uint8_t stop, enabled, hall_in, ms25; uint16_t fast_frac; } lr;

// the PLL's speed as erps x 256: 67 velocity units an erps (lead_trim.h LEAD_TRIM_VEL_PER_ERPS); 256 / 67 = 3913 / 1024
static inline int32_t loop_e_q8(void) { return (int32_t) ((pll_get_velocity() * 3913u) >> 10); }

#define LOOP_CORDIC_TURNS 64u   // the bound on the CORDIC's busy wait, turns of the wait loop (loop_pass)

// SysTick->VAL counts MCLK down from LOAD (1 ms); a pass is far shorter than a ms
static inline uint32_t loop_cycles(uint32_t t0, uint32_t t1) { return (t0 >= t1) ? (t0 - t1) : (t0 + SysTick->LOAD + 1u - t1); }

void loop_boot(void)
{
    loop_par_nominal(&loop_par);
    lr.gfac_min = 4096u;
}

// SysTick, when ISR1 has filled diag_latch (state FULL; 565, M4: before, loop_isr's own set, due): the shadow's pass. Flash code: the shortest pass shows the wait
// states' cost, the longest a preemption by the PWM handlers too
void loop_pass(void)
{
    uint32_t t0 = SysTick->VAL;
    loop_isr_t *L = &loop_isr;
    loop_fast_in_t in;
    in.iu = (int16_t) (((int32_t) diag_latch.raw[0] - (int32_t) ADC_Bias_Iu) << 3);
    in.iv = (int16_t) (((int32_t) diag_latch.raw[1] - (int32_t) ADC_Bias_Iv) << 3);
    in.iw = (int16_t) (((int32_t) diag_latch.raw[2] - (int32_t) ADC_Bias_Iw) << 3);
    in.ang_q16 = diag_latch.angle; in.lead_q16 = diag_latch.lead; in.duty = diag_latch.duty;
    // (raw - bias) << 3 is exactly ISR1's i32_Iu + i_avg of that cycle: the bias moves only with the drive off (motor.c,
    // the bias filter under ui8_motor_enabled == 0), and the sums below are taken with the drive on
    __asm volatile ("" ::: "memory");  // the copy stays above (the latch is volatile; the barrier keeps the rest too)
    diag_latch.state = DIAG_LATCH_WANTED;   // the release, after the copy: ISR1 fills the latch only while it is WANTED
    // the sum check on the set (the hub's ruling of 14:27): the readings' sum, the mean not off
    int32_t ls = (int32_t) in.iu + in.iv + in.iw;
    uint32_t la = (uint32_t) ((ls < 0) ? -ls : ls);
    if (la > L->sum_max) { L->sum_max = la; L->sum_duty = in.duty; }
    in.e_q8 = loop_e_q8();
    in.vbus_mv = loop_vbus_mv;
    loop_fast_out_t o;
    loop_fast_shadow(&loop_par, &in, &o);
    // the vectoring the acting loop needs (its voltage's length, the limiter's input); here of the voltage applied. Its
    // wait is the CORDIC's own time on this chip (circular vectoring, MPS 1; X >= 0: the length does not change).
    // Not masked: in this image nothing else uses the CORDIC [objdump: MATH's literals are in ISR0 (the PLL's divider),
    // XMCLib's divides, main and here; motor.c's CORDIC Park is commented out]; loop_race.py holds that no handler
    // writes a CORDIC register, and that a handler cutting in anywhere leaves both results right. So the PWM handlers
    // are not delayed by it (a mask here held them off up to 64 cycles once a ms)
    MATH->STATC = 0u;
    MATH->CON = (uint32_t) XMC_MATH_CORDIC_OPERATING_MODE_CIRCULAR;
    MATH->CORDZ = 0u;
    MATH->CORDY = (uint32_t) o.vq_mv << 8;
    uint32_t w0 = SysTick->VAL;
    MATH->CORDX = (uint32_t) (o.vd_mv < 0 ? -o.vd_mv : o.vd_mv) << 8;
    // a bounded wait (the review of 557, L4): the manual's 31 MCLK are under 10 of these turns; 64 is the bound. Still
    // busy then: no result is read (a read while busy waits on the unit), the length stays, and the ride record shows it
    // (cordic_max all ones)
    for (uint32_t n = LOOP_CORDIC_TURNS; (MATH->STATC & MATH_STATC_BSY_Msk) && n; n--) { }
    uint32_t w1 = SysTick->VAL;
    if (MATH->STATC & MATH_STATC_BSY_Msk) { loop_ride.cordic_max = 0xFFFFFFFFu; return; }
    loop_vlen = (int32_t) MATH->CORRX >> 8;
    loop_iq_last = o.iq_ma;
    if (ui8_motor_enabled) {
        loop_acc_t *A = &loop_acc;
        A->s[0] += o.id_ma; A->s[1] += o.iq_ma; A->s[2] += o.rd_mv; A->s[3] += o.rq_mv;
        A->s[4] += o.vd_mv; A->s[5] += o.vq_mv; A->s[6] += in.e_q8 >> 4;
        A->n++;
    }
    uint32_t w = loop_cycles(w0, w1), d = loop_cycles(t0, SysTick->VAL);
    loop_ride_t *R = &loop_ride;
    if (w > R->cordic_max) R->cordic_max = w;
    if (d < R->pass_min) R->pass_min = d;
    if (d > R->pass_max) R->pass_max = d;
}

// SysTick, every ms: the 1 kHz rules on today's ride (they act on nothing)
void loop_tick_ms(void)
{
    int32_t vbus = (int32_t) ui16_adc_voltage * BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;     // mV (87 mV a step)
    int32_t e = loop_e_q8();
    loop_vbus_mv = vbus;
    // the hall readings: each edge since the last ms (ISR0 counts them into hall_count's queue) pushes the speed now
    uint8_t in = hall_count.in, k = (uint8_t) (in - lr.hall_in);
    lr.hall_in = in;
    for (k = (k > 6u) ? 6u : k; k; k--) loop_turn_push(&loop_turn, e);
    // the start: at each enable; the pack's reading before the first one
    uint8_t on = ui8_motor_enabled;
    if (on && !lr.enabled) loop_start(&loop_s, &loop_par, e, vbus);
    if (!loop_vbus0_mv && !on) loop_vbus0_mv = vbus;
    if (on) loop_vbus0_mv = loop_vbus0_mv ? loop_vbus0_mv : vbus;
    lr.enabled = on;
    // the demand (the shadow's; the acting image's mapping is open, D4): today's own Iq in the loop's frame while help is
    // asked, else 0 (a stop)
    loop_in_t li;
    li.demand_ma = (ui8_controller_adc_battery_current_target && on && loop_iq_last > 0) ? loop_iq_last : 0;
    li.e_q8 = e;
    li.crank_q8 = (int32_t) ui8_pedal_cadence_RPM * 645;     // 2.52 erps an rpm, x 256
    li.crank_new = (++lr.ms25 >= 25u);                       // (ebike_app.c's 25 ms pass reads the cadence)
    if (li.crank_new) lr.ms25 = 0u;
    li.vbus_mv = vbus; li.vbus0_mv = loop_vbus0_mv; li.iq_now_ma = loop_iq_now;
    int32_t turn = loop_turn_mean(&loop_turn, e);
    loop_ms(&loop_s, &loop_par, &li, turn);
    // the fast part's Iq command, a cycle at a time: 9.524 cycles a ms
    for (lr.fast_frac += 9524u; lr.fast_frac >= 1000u; lr.fast_frac -= 1000u) loop_iq_step(&loop_s, &loop_iq_now);
    // the rules' records for loop_obs (the last, the smallest, the largest)
    lr.six = (uint16_t) (turn >> 4); lr.gref = (uint16_t) (loop_s.ref_q8 >> 4); lr.cap = (uint16_t) (loop_s.cap_q8 >> 4);
    int32_t bus = loop_s.vbf_mv8 >> 3;      // signal 33, mV: saturated, not wrapped, over 65.5 V (the review of 557, L8)
    lr.bus = (uint16_t) ((bus > 65535) ? 65535 : (bus < 0) ? 0 : bus); lr.stop = loop_s.state;
    if ((uint32_t) loop_s.k_q12 < lr.gfac_min) lr.gfac_min = (uint16_t) loop_s.k_q12;
    if ((uint32_t) loop_s.floor_ma > lr.floor_max) lr.floor_max = (uint16_t) loop_s.floor_ma;
}

static inline int16_t loop_mean(int32_t s, uint32_t n)
{
    if (!n) return 0;
    int32_t m = s / (int32_t) n;
    return (int16_t) ((m > 32767) ? 32767 : (m < -32768) ? -32768 : m);    // a voltage's mean in mV passes 32,767 over about 59.7 V
}

// the 200 Hz pass (loop_hook.h: when): the pass's sums (loop_acc, loop_isr.sum_max / sum_duty) taken and cleared, then
// the means and the rules' records into loop_obs, which a frame copies the next ms. No mask: SysTick (loop_pass, here)
// is the one writer of all of them, and no handler reads them
void loop_publish(void)
{
    int32_t s[7];
    uint32_t n, sm, du;
    for (uint32_t i = 0; i < 7u; i++) { s[i] = loop_acc.s[i]; loop_acc.s[i] = 0; }
    n = loop_acc.n; loop_acc.n = 0u;
    sm = loop_isr.sum_max; loop_isr.sum_max = 0u; du = loop_isr.sum_duty;
    loop_obs_t *O = &loop_obs;
    O->id = loop_mean(s[0], n); O->iq = loop_mean(s[1], n); O->rd = loop_mean(s[2], n); O->rq = loop_mean(s[3], n);
    O->vd = loop_mean(s[4], n); O->vq = loop_mean(s[5], n); O->pll = loop_mean(s[6], n);
    O->six = lr.six; O->gref = lr.gref; O->gfac = lr.gfac_min; O->cap = lr.cap; O->bus = lr.bus;
    O->floor = lr.floor_max; O->sum = (uint16_t) ((sm > 65535u) ? 65535u : sm); O->duty = (uint8_t) du; O->stop = lr.stop;
    lr.gfac_min = 4096u; lr.floor_max = 0u;
}
