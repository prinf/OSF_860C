// today's drive (build 409, reg-rel-limit-ped) for l1_loop.c. The glue map: research/foc/l1-loop-on-host-2026-12-09.md
// ("today's drive in the model"), every rule with its systick.c / motor.c line.
//
// REAL (compiled from the firmware's headers): foc_rel_gate() (armed, enabled, no brake, no fault), tq_lim_step() (the torque law, 409's configuration: DIAG_TQ_BOOT 4,
//   mode 3, path FF, gain 21, ff_k 220, ff_max 16, the lever commanding), foc_rel_step() and foc_rel_floor() (R).
// RE-TYPED (marked): the 1 kHz duty controller's order (systick.c:1614-1805: the feed-forward taken, the ramp-down
//   reasons, the law's down step, R's floor cap, the ramp-up with the law's step and the start value), the 200 Hz
//   pass's Id / Iq boxcar of 64 PWM periods (motor.c ISR1, systick.c:1049-1066), the PLL velocity filter (1/16 at
//   200 Hz), the base lead table plus the battery term, the Id regulator's core (foc_act.c: integral 1/32 of
//   id limited to 480 a pass, slew 15 a pass, the corridor by speed, the window 60-200 erps, the |I| and generating
//   holds), field weakening (the allowance 0-10 deg over 180-280 erps, 9 a pass), the battery current's 64-period
//   boxcar.
// LEFT OUT (stated in the page): the trim integrator (409's regulator holds it), the frame corrections (delta 33 deg,
//   eps: they calibrate the real motor's frame; the model's frame is exact), the overshoot cut and the RMS / Idc
//   slow warnings (not reached at the operating points), the 25 ms hall-speed sample (the law and R get the speed
//   of the last 25 ms tick: kept), the trips' own action (the peak phase current is reported against the trip).

#define DIAG_HOST 1
#define DIAG_TQ_BOOT 4
#define TQ_LIM_ISQRT(v) ((uint32_t) sqrt((double) (v)))
#include "tq_lim.h"
#include "foc_rel.h"

#define DUTY_UP_STEP    202     // inverse 24 (the minimum, at >= 20 km/h): 4864 / 24, duty / 65536 a ms
#define DUTY_DOWN_STEP  540     // inverse 9
#define PHASE_EST_MAX   187     // ui16_adc_motor_phase_current_max (default)
#define BATT_A_PER_STEP 0.16

typedef struct {
    uint32_t duty;                // ui16_g_duty_cycle (duty steps << 8)
    tq_lim_t tq;
    foc_rel_t rel;
    int32_t foc_integ, foc_delta; // the Id regulator (q8_8 of a turn)
    int32_t fw;                   // field weakening offset
    int32_t lead_total;           // q8_8 (65536 = 360 deg)
    int32_t vel_f;                // filtered velocity (67 a erps)
    uint32_t batt_target;         // ADC steps
    double batt_win[64]; int bw_i; double batt_sum;    // the 64-period boxcar of the battery current
    double id_sum, iq_sum; int idq_cnt;                // the 64-period Id / Iq sums after each pass
    int16_t id_m, iq_m; int fresh;
    double ms_acc; int ms_count;
    uint16_t erps_hall;           // the 25 ms sample
    uint8_t spd_prev;
    cplx v_applied;
    double batt_ema;              // the lead's battery term (EMA 1/64 at 200 Hz)
    int fixed;                    // the fixed-vector case: an open-loop vector
    double fixed_mag;
} today_t;

static const int lead_rpm[8] = { 0, 500, 1000, 2000, 3000, 4000, 4700, 5500 };
static const int lead_deg[8] = { 0, 4, 8, 14, 19, 23, 25, 27 };
static double lead_base_deg(double erps)
{
    double rpm = erps * 15.0;       // 4 pole pairs: rpm = erps x 60 / 4
    if (rpm <= 0) return 0;
    for (int k = 1; k < 8; k++)
        if (rpm < lead_rpm[k])
            return lead_deg[k - 1] + (lead_deg[k] - lead_deg[k - 1]) * (rpm - lead_rpm[k - 1]) / (lead_rpm[k] - lead_rpm[k - 1]);
    return 27;
}

static int32_t corridor(double erps, int upper)
{
    static const double e[5] = { 60, 100, 150, 200, 250 }, up[5] = { 9, 9, 7, 3, 1 }, lo[5] = { -4, -4, -8, -9, -9 };
    const double *t = upper ? up : lo;
    double d = t[4];
    if (erps <= e[0]) d = t[0];
    else for (int k = 1; k < 5; k++) if (erps < e[k]) { d = t[k - 1] + (t[k] - t[k - 1]) * (erps - e[k - 1]) / (e[k] - e[k - 1]); break; }
    return (int32_t) (d * 65536.0 / 360.0);
}

static double volts_per_duty(void) { return FUND_SCALE * VDC / CNT_MAX / 256.0; }

static void today_init(today_t *t, const plant_t *p, const scen_t *sc)
{
    memset(t, 0, sizeof(*t));
    t->tq.mode = TQ_LIM_MODE_ACT_SCALED; t->tq.path = TQ_LIM_PATH_FF; t->tq.gain = 21; t->tq.ff_k = 220;
    t->tq.ff_max = 16; t->tq.start2 = 30; t->tq.level = (uint16_t) lround(fabs(sc->iq0) * COUNTS_PER_A);
    t->tq.since_bind = 255;
    double w = TWO_PI * sc->erps0;
    // the steady duty estimate, so that the 0.15 s before the disturbance settle it (the law alone takes ~0.1 s)
    cplx i = (sc->dist == D_HELD_STEP || sc->dist == D_FIXED_VECTOR) ? 0 : I * sc->iq0;
    cplx v = p->R * i + I * w * p->L * i + I * w * p->psi1;
    double vm = cabs(v) + (cabs(i) > 0 ? 2.0 : 0);
    t->duty = (uint32_t) lround(sat(vm / volts_per_duty(), 0, 254)) << 8;
    t->vel_f = (int32_t) lround(sc->erps0 * 67);
    t->erps_hall = (uint16_t) lround(sc->erps0);
    t->spd_prev = (uint8_t) (sc->erps0 > 255 ? 255 : sc->erps0);
    // battery target: in mode 3 with the lever the battery target is the configured maximum (18 A here) and the law
    // sets the current; above the law's edge (220 erps: the release case) the battery target alone sets it
    t->batt_target = (uint32_t) (18.0 / BATT_A_PER_STEP);
    if (sc->dist == D_RELEASE) {
        double pw = 1.5 * w * p->psi1 * sc->iq0 + 1.5 * p->R * sc->iq0 * sc->iq0;
        t->batt_target = (uint32_t) lround(1.15 * pw / VDC / BATT_A_PER_STEP);   // 15 % over: R not acting before
    }
    t->fixed = (sc->dist == D_FIXED_VECTOR);
    t->fixed_mag = 0;
    t->lead_total = (int32_t) (lead_base_deg(sc->erps0) * 65536 / 360);
}

// the 200 Hz pass (systick.c update_lead_angle: the order as there)
static void today_pass(today_t *t, const plant_t *p, const scen_t *sc, double erps_true)
{
    (void) p;
    // PLL velocity filter (filter_i32 N=4: an EMA of 1/16 with a minimum step of 1)
    int32_t vel = (int32_t) lround(erps_true * 67);
    int32_t d = (vel - t->vel_f) / 16; if (d == 0 && vel != t->vel_f) d = (vel > t->vel_f) ? 1 : -1;
    t->vel_f += d;
    double erps_f = t->vel_f / 67.0;
    // the means of the last 64 periods (the boxcar opened at the last pass)
    t->fresh = (t->idq_cnt >= 64);
    if (t->fresh) {
        t->id_m = (int16_t) sat(t->id_sum / 64, -32767, 32767);
        t->iq_m = (int16_t) sat(t->iq_sum / 64, -32767, 32767);
    }
    t->id_sum = t->iq_sum = 0; t->idq_cnt = 0;
    double batt_f = t->batt_sum / 64 / BATT_A_PER_STEP;
    // base lead + the battery term (EMA 1/64 of the reading x 17), capped at 35 deg
    t->batt_ema += (batt_f - t->batt_ema) / 64;
    int32_t base = (int32_t) (lead_base_deg(erps_f) * 65536 / 360 + t->batt_ema * 17);
    if (base > 6400) base = 6400;
    // the Id regulator's core (re-typed)
    double imag = hypot(t->id_m, t->iq_m);
    int window = erps_f >= 60 && erps_f <= 450;
    int hold = (imag < 160) || (t->iq_m <= -240) || (erps_f > 200);
    if (window && !hold && t->fresh) {
        int32_t e = t->id_m; if (e > 480) e = 480; if (e < -480) e = -480;
        t->foc_integ += e;
        int32_t lo = corridor(t->erps_hall, 0), hi = corridor(t->erps_hall, 1);
        if (t->foc_integ > hi * 32) t->foc_integ = hi * 32;
        if (t->foc_integ < lo * 32) t->foc_integ = lo * 32;
    }
    int32_t wanted = t->foc_integ >> 5;
    if (!window) wanted = 0;
    int32_t dd = wanted - t->foc_delta; if (dd > 15) dd = 15; if (dd < -15) dd = -15;
    t->foc_delta += dd;
    // field weakening (the display toggle on): the allowance 0 -> 1820 over 180 -> 280 erps
    int32_t allow = (int32_t) (1820 * sat((t->erps_hall - 180) / 100.0, 0, 1));
    uint32_t duty8 = t->duty >> 8;
    if (duty8 >= 250 && batt_f + 4 <= t->batt_target && t->rel.r_q8_8 >= 0 && t->fw + 9 <= allow) t->fw += 9;
    else if (t->fw > allow || duty8 < 244 || batt_f > t->batt_target) { t->fw -= 9; if (t->fw < 0) t->fw = 0; }
    // R (real)
    foc_rel_in_t rin = { t->erps_hall, (uint16_t) sat(erps_f, 0, 65535), t->id_m, t->iq_m,
                         (uint8_t) sat(t->batt_target, 0, 255), (uint8_t) sat(batt_f, 0, 255),
                         (uint8_t) foc_rel_gate(&t->rel, FOC_REL_START_ARMED, 1, 0, t->batt_target, 1, 0, 0, 0), 0 };
    foc_rel_step(&t->rel, &rin);
    // the law (real)
    tq_lim_in_t in; memset(&in, 0, sizeof(in));
    in.id = t->id_m; in.iq = t->iq_m; in.erps = t->erps_hall; in.erps_f = (uint16_t) sat(erps_f, 0, 65535);
    in.up_step = DUTY_UP_STEP; in.fresh = (uint8_t) t->fresh; in.enabled = 1; in.brake = 0; in.duty_top = 1;
    in.mode_ok = 1; in.rel_flags = t->rel.flags; in.trips = 0; in.spd_prev = t->spd_prev; in.thr_cmd = 1;
    tq_lim_step(&t->tq, &in);
    t->spd_prev = (uint8_t) sat(erps_f, 0, 255);
    // the lead total, clamped to [0, 45 deg]
    int32_t tot = base + t->foc_delta + t->fw + t->rel.r_q8_8;
    t->lead_total = tot < 0 ? 0 : tot > 8192 ? 8192 : tot;
    (void) sc;
}

// the 1 kHz duty controller (systick.c update_duty_cycle, re-typed in its order)
static void today_ms(today_t *t, const scen_t *sc)
{
    (void) sc;
    double batt_f = t->batt_sum / 64 / BATT_A_PER_STEP;
    int32_t tq_step = tq_lim_act_step(&t->tq);
    if (t->tq.ff_due) { uint32_t ff = t->tq.ff_due; t->duty = (t->duty > ff) ? t->duty - ff : 0; t->tq.ff_due = 0; }
    uint32_t duty8 = t->duty >> 8;
    double phase_est = duty8 ? (batt_f * 256.0 / duty8) : 0;
    int r_batt = t->batt_target < batt_f;
    int r_phase = phase_est > PHASE_EST_MAX;
    int r_law = tq_step < 0;
    if (r_batt || r_phase || r_law) {
        uint32_t step = DUTY_DOWN_STEP;
        if (r_law && !r_batt && !r_phase) step = tq_lim_down(DUTY_DOWN_STEP, tq_step, 0);
        if (r_batt && !r_phase && !(r_law && !r_batt)) {      // R's floor: a ramp-down for the target alone
            uint32_t at = 0;
            uint32_t fl = foc_rel_floor(&t->rel, t->erps_hall, t->vel_f, (uint32_t) (VDC * 1000));
            if (fl) step = foc_rel_cap_step(t->duty, step, fl, &at);
            t->rel.flags |= FOC_REL_F_FALL | (at ? FOC_REL_F_FLOOR : 0);
        }
        t->duty = (t->duty > step) ? t->duty - step : 0;
    } else if (!(t->rel.flags & FOC_REL_F_ACTIVE) && t->batt_target > batt_f) {
        int32_t up = DUTY_UP_STEP;
        if (tq_step < up) up = tq_step;
        if (up > 0) {
            uint32_t start = tq_lim_start(&t->tq, 1, 18, 1, 0) << 8;
            uint32_t tmp = t->duty + (uint32_t) up;
            if (tmp < start) tmp = start;
            if (tmp > (254u << 8)) tmp = 254u << 8;
            t->duty = tmp;
        }
    }
}

static void today_period(today_t *t, const plant_t *p, const scen_t *sc, cplx im, double th_ctrl, double w,
                         double iq_ref, double id_ref, double time, int off[3])
{
    (void) iq_ref;
    // the case's command: the release sets the battery target to 0 (the rider stops: ebike_app.c's targets); the
    // held-wheel step enables the drive at the step (duty 0, ISR0's motor_just_starting; before it the PWM is off)
    if (sc->dist == D_RELEASE && time > T_DIST) t->batt_target = 0;
    if (sc->dist == D_HELD_STEP && time <= T_DIST) {
        t->duty = 0;
        off[0] = off[1] = off[2] = 0;
        t->v_applied = 0;
        return;
    }
    // ISR1: the Id / Iq of this period into the boxcar (15b: counts x 8, driving positive in the model's frame)
    cplx idq = im * cexp(-I * th_ctrl);
    if (t->idq_cnt < 64) { t->id_sum += creal(idq) * COUNTS_PER_A * 8; t->iq_sum += cimag(idq) * COUNTS_PER_A * 8; t->idq_cnt++; }
    double ib = 1.5 * creal(t->v_applied * conj(im)) / VDC;     // battery current, amps
    t->batt_sum += ib - t->batt_win[t->bw_i]; t->batt_win[t->bw_i] = ib; t->bw_i = (t->bw_i + 1) & 63;
    // the 1 kHz tick; the 200 Hz pass first in every fifth; the hall speed sampled every 25 ms
    t->ms_acc += PWM_T;
    if (t->ms_acc >= 1e-3) {
        t->ms_acc -= 1e-3;
        t->ms_count++;
        if (t->ms_count % 25 == 0) t->erps_hall = (uint16_t) lround(fabs(w) / TWO_PI);
        if (t->ms_count % 5 == 0) today_pass(t, p, sc, w / TWO_PI);
        today_ms(t, sc);
        if (getenv("L1_TRACE") && time > T_DIST - 0.01 && t->ms_count % 2 == 0) {
            cplx q = im * cexp(-I * th_ctrl);
            printf("    t %6.1f ms duty %6.2f lead %5.1f (fw %4.1f foc %4.1f r %5.1f) id %6.1f iq %6.1f batt %5.1f A tgt %u law %d rel %02x\n",
                   (time - T_DIST) * 1000, t->duty / 256.0, t->lead_total * 360.0 / 65536, t->fw * 360.0 / 65536,
                   t->foc_delta * 360.0 / 65536, t->rel.r_q8_8 * 360.0 / 65536, creal(q), cimag(q),
                   t->batt_sum / 64, t->batt_target, tq_lim_act_step(&t->tq), t->rel.flags);
        }
    }
    cplx v;
    if (t->fixed) {
        // the fixed-vector step: an open-loop vector on the d axis at a duty for the target current (Vdt + R I)
        double mag = (id_ref > 0) ? (p->R * id_ref + 1.75) : 0;
        v = mag * cexp(I * th_ctrl);
        modulate(v, 0, off, NULL);
    } else {
        // ISR0: the 8-bit table at the angle + lead, the duty rounded (motor.c:927); advanced as the fast loop's
        double vmag = ((t->duty + 0x80) >> 8) * volts_per_duty();
        double adv = w * PWM_T * (1.0 - SAMPLE_FRAC + 0.5);
        v = vmag * I * cexp(I * (th_ctrl + t->lead_total * TWO_PI / 65536.0 + adv));
        modulate(v, 0, off, NULL);
    }
    t->v_applied = v;
    (void) time;
}
