// SPDX-License-Identifier: GPL-3.0-only
// stand_desk - Stand A on the desk with the FIRMWARE'S OWN C (L2-BUILD step 4; plan step 4): the acting pass
// (loop_act.c) every 4th PWM cycle, never in a cycle after a hall edge, through ISR0's own compares (isr0_compares, motor.c
// re-typed in l1w.c); Stand A's run engine (loop_stand.c) as the only demand, once a ms; l1w.c's plant (the S2 model, the
// real PLL and hall block, the mechanics with a free wheel). The drive off is the high-side short (motor_disable_pwm).
//   usage: stand_desk TABLE(5|3) LEVEL [frame_err_deg [L_scale [R_scale [psi_scale]]]]
//   env: DESK_TRACE=ms (a line every that many ms), DESK_TRIP_A (the phase trip, default 28: Stand A's)
// Output: one line "key=value" per run. Every number is [calc] on an assumed plant.
#define main l1w_main
#include "l1w.c"
#undef main
#include "loop.h"
#include "loop_act.h"
#include "loop_stand.h"
#include "loop_guard.h"
#include "loop_motor.h"
#include "out/motor_tables.inc"

uint32_t loop_act_vec(int32_t x, int32_t y, uint32_t *len, uint32_t *ang_q16)   // the host's CORDIC (isr_cycles' model)
{
    *len = (uint32_t) lround(1.6467602581 / 2 * hypot(x, y));
    long z = lround(atan2(y, x) / M_PI * 8388608.0);
    *ang_q16 = ((uint32_t) (z << 8)) >> 16;
    return 0u;
}

#define KP_Q12      1638        // 0.40 V/A (the plan's table: L x 2 pi 300 Hz at 210 uH)
#define KI_Q12      111         // 0.027 V/A a pass (R x 2 pi 300 Hz x 210 us at 68 mOhm)
#define XLIM_MV     30000
#define REST_MS     50          // the PLL's timeout: no edge for this long is "at rest"

static uint32_t len_for_duty(int32_t steps, int32_t k_duty_q12) { return (uint32_t) (((int64_t) steps * 256 * 4096) / k_duty_q12); }

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: stand_desk 5|3 LEVEL [frame_err_deg [L_scale [R_scale [psi_scale]]]]\n"); return 2; }
    const stand_table_t *tab = atoi(argv[1]) == 3 ? &stand_table3 : &stand_table5;
    int level = atoi(argv[2]);
    double ferr = argc > 3 ? atof(argv[3]) : 0, kL = argc > 4 ? atof(argv[4]) : 1, kR = argc > 5 ? atof(argv[5]) : 1, kpsi = argc > 6 ? atof(argv[6]) : 1;
    const int trace = getenv("DESK_TRACE") ? atoi(getenv("DESK_TRACE")) : 0;
    const double trip_a = getenv("DESK_TRIP_A") ? atof(getenv("DESK_TRIP_A")) : 28.0;
    frames_init();
    if (getenv("DESK_FRAMES")) printf("FRAMES IDX_TO_V %.3f deg (firmware %.3f) V_PER_DUTY %.5f V delta_p %.2f deg\n", IDX_TO_V * 360, LOOP_IDX_TO_V_Q16 * 360.0 / 65536, V_PER_DUTY, 0.0);
    g_Jr = 3e-4; g_Jb = 4e-4;                   // a free rear wheel (about 0.15 kg m2 through a ratio near 20), not the bike
    add_plant(LOOP_L_UH * 1e-6 * kL, 1.76, 0, 0, 84.8);
    plant_t p = plants[0];
    p.R = LOOP_R_MOHM * 1e-3 * kR; p.psi1 = 15.6e-3 * kpsi;
    p.delta_p += ferr * DEG;                    // the true frame off the firmware's by ferr
    loop_par_t lp; loop_par_nominal(&lp);

    pstate_t s; memset(&s, 0, sizeof s); s.phi = 0.37;
    mech_in_t m; memset(&m, 0, sizeof m); m.Tload = 0;        // a free wheel (a constant load here would drive the bike side backward: no friction model)
    g_t = 0; g_cure = 1; oos_pending = false; fix_a_next = false;
    g_sector = sector_of(s.phi);
    ui8_curr_hall_pattern = sector_to_pattern[g_sector]; ui8_prev_hall_pattern = ui8_curr_hall_pattern;
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[g_sector];
    valid_prev_hall_ticks = false; hall_event_pending = false; hall_pattern_error_counter = 0;
    hall_calib_state = HALL_TO_CALIBRATE;
    memset(&pll, 0, sizeof pll); pll_init();
    pll.ui16_last_hall_phase_q8_8 = ui16_base_sector_q8_8[g_sector];
    pll.ui32_phase_acc_q8_24 = ((uint32_t) (uint16_t) (ui16_base_sector_q8_8[g_sector] + HALL_OFFSET_Q8_8)) << SPEED_FRAC_BITS;
    pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
    g_off = 0; g_short = 1;                     // the drive off: the high-side short

    stand_t st; stand_init(&st, tab);
    loop_act_state_t as; loop_act_start(&as);
    loop_act_set_t k; memset(&k, 0, sizeof k);
    k.kp_q12 = KP_Q12; k.ki_q12 = KI_Q12; k.xlim_q12 = XLIM_MV << 12;
    k.k_lag = lp.k_lag; k.k_ts = lp.k_ts; k.k_wl = lp.k_wl; k.k_wpsi = lp.k_wpsi; k.clarke2_on = 180; k.clarke2_off = 176;
    loop_act_in_t latch; memset(&latch, 0, sizeof latch);
    loop_act_out_t ao; memset(&ao, 0, sizeof ao);
    uint16_t duty = 0, lead = 0, prev_ang = 0, prev_lead = 0; uint8_t prev_duty = 0;
    int off_now[3] = { 0 }, off_next[3] = { 0 }, motor_on = 0, over = 0, trips = 0, edges_last = 0, guard = 0;
    long edges_run = 0, edges_en = 0; double last_edge_t = -1;
    double ipk = 0, ipk_on = 0, emax = 0, iderr = 0, iqerr = 0, ms_acc = 0, sd = 0, sq = 0; long ms_n = 0, passes = 0, skipped = 0, held = 0;
    const long n_end = (long) (32.0 / PWM_T);
    // section 14 (b): the stage, the voltage check, the planted faults (DESK_FAULT=stuck|scale|speed|broken from DESK_FAULT_MS
    // of the run, default 1000; the frame by the argument, from the start)
    stage_t sg; memset(&sg, 0, sizeof sg); vcheck_t vc; vcheck_start(&vc);
    long s1_ms = 0, stage2_ms = -1; int guard_kind = 0, fault_on = 0; double amax_ms = 0, ipk_s1 = 0, ipk_off = 0;
    const char *s2_by = "-"; double rmax_ms = 0; int sum_n = 0;
    const int32_t sum_floor = (int32_t) lround((getenv("DESK_SUM_FLOOR_A") ? atof(getenv("DESK_SUM_FLOOR_A")) : 5.0) * 200);
    const char *fault = getenv("DESK_FAULT") ? getenv("DESK_FAULT") : "";
    const uint32_t fault_ms = getenv("DESK_FAULT_MS") ? (uint32_t) atoi(getenv("DESK_FAULT_MS")) : 1000u;
    int phase = 0;                              // 0 the hold before the press, 1 the press held, 2 after the end
    for (long n = 0; n < n_end; n++) {
        double t = n * PWM_T;
        g_t = t;
        // ---- ISR0
        isr0_hall();
        uint16_t ang = pll_get_angle_q8_8();
        // PLANTED faults in stage 1 (DESK_S1=frozen: the pass stops, ISR0 keeps turning its last duty and lead;
        // DESK_S1=deadtime: the plant's dead time reversed): the 20 ms fallback's own rows (section 14d)
        const char *s1f = getenv("DESK_S1") ? getenv("DESK_S1") : "";
        if (sg.on && !strcmp(s1f, "deadtime") && p.Vdt > 0) p.Vdt = -p.Vdt;
        if (motor_on && (n % 4) == 0 && !(sg.on && !strcmp(s1f, "frozen"))) {
            if (edges_last) skipped++;          // never in a cycle with a hall event (here: an edge in the last period)
            else {
                if (getenv("DESK_OPEN")) { k.kp_q12 = 0; k.ki_q12 = 0; as.xd = atoi(getenv("DESK_OPEN")) << 12; as.xq = 0; as.ff_on = 1; }
                loop_act_pass(&as, &k, &latch, &ao);
                passes++;
                // the sum check (12c): |u + v + w| over the floor + 8 % of the largest, three-phase form only (under duty
                // 180), in SUM_PASSES passes running; its answer at once (it condemns a reading). DESK_SUM_FLOOR_A (5: 12c's)
                if (ao.sum_cnt >= 0 && st.running && ao.sum_cnt > sum_floor + ao.big_cnt * 8 / 100) { if (++sum_n >= 20 && !guard_kind) { guard = 1; guard_kind = 3; } }
                else sum_n = 0;
                if (!ao.vec_err) { duty = ao.duty_q8_8; lead = ao.lead_q16; }
            }
        }
        if (motor_on) isr0_compares((uint16_t) (ang + lead), duty, off_next);
        else off_next[0] = off_next[1] = off_next[2] = CNT_MAX;     // the drive off: the high-side short (as l1w.c:601)
        // ---- the period
        int ne; double et[4]; int es[4]; double pk = 0;
        cplx im = plant_period(&p, &s, off_now, &m, &pk, &ne, et, es, t);
        edges_last = ne;
        for (int q = 0; q < ne; q++) {
            g_t = et[q]; g_sector = es[q]; posif_irq(now_us(), sector_to_pattern[g_sector]);
            edges_run++; edges_en++; last_edge_t = et[q];
        }
        memcpy(off_now, off_next, sizeof off_now);
        // ---- ISR1: the readings as the latch has them (-5 mA a 15-bit count), the trip
        // the firmware's U V W as l1w's PWM-RAW record (l1w.c:668-680, the replay's input): -25 x im is the firmware's
        // alpha / beta in 12-bit counts, the three by the inverse Clarke (the S2 fit's polarity); leg[] holds amps
        double leg[3] = { creal(im), (-creal(im) + sqrt(3.0) * cimag(im)) / 2, (-creal(im) - sqrt(3.0) * cimag(im)) / 2 };
        latch.iu = (int32_t) lround(-200 * leg[0]); latch.iv = (int32_t) lround(-200 * leg[1]); latch.iw = (int32_t) lround(-200 * leg[2]);
        latch.ang_q16 = prev_ang; latch.lead_q16 = prev_lead; latch.duty = prev_duty;
        latch.e_q8 = (int32_t) lround(pll_w_el() / TWO_PI * 256); latch.e_valid = (uint8_t) (edges_en >= 10);
        prev_ang = ang; prev_lead = lead; prev_duty = (uint8_t) ((duty + 0x80) >> 8);
        double amax = fmax(fabs(leg[0]), fmax(fabs(leg[1]), fabs(leg[2])));
        if (amax > ipk) ipk = amax;
        if (motor_on && amax > ipk_on) ipk_on = amax;
        if (amax > amax_ms) amax_ms = amax;
        if (fault_on) {                         // the PLANTED faults, from fault_ms of the run on, through stage 1
            if (!strcmp(fault, "stuck")) latch.iu = 0;                                  // U reads its bias
            if (!strcmp(fault, "scale")) latch.iv = latch.iv * 6 / 10;                  // V reads 60 %
            if (!strcmp(fault, "speed")) latch.e_q8 = latch.e_q8 * 3 / 2;               // the speed reads 150 %
            if (!strcmp(fault, "broken")) { latch.iu = -latch.iu; latch.iv = -latch.iv; latch.iw = -latch.iw; }   // the sign
        }
        // what the FIRMWARE sees: the readings (the latch), planted faults included: stage 2 and the sum check use these
        double rmax = fmax(abs(latch.iu), fmax(abs(latch.iv), abs(latch.iw))) / 200.0;
        if (rmax > rmax_ms) rmax_ms = rmax;
        if (sg.on && motor_on && amax > ipk_s1) ipk_s1 = amax;
        if (!motor_on && (sg.on || st.end_cause) && amax > ipk_off) ipk_off = amax;
        double trip_now = st.lower_by ? (1400 - st.lower_by) / COUNTS_PER_A : trip_a;   // the step's lower_by, as phase_trip.c
        over = (motor_on && amax > trip_now) ? over + 1 : 0;
        if (over >= 2) { motor_on = 0; g_short = 1; duty = 0; trips++; guard = 1; guard_kind = 1; if (sg.on && !sg.off) s2_by = "trip"; }
        double er = fabs(s.wr) * POLE_PAIRS / TWO_PI;
        if (er > emax) emax = er;
        // ---- the ms: the run engine, the 1 kHz numbers
        ms_acc += PWM_T;
        if (ms_acc >= 1e-3) {
            ms_acc -= 1e-3; ms_n++;
            stand_in_t in; memset(&in, 0, sizeof in);
            in.level = (uint8_t) level; in.assist_on = 1; in.throttle_on = 1; in.frame_new = (ms_n % 50) == 0;
            if (phase == 0 && ms_n >= 1500) phase = 1;
            in.throttle = phase == 1;
            if (getenv("DESK_RELEASE_MS") && st.running && st.run_ms >= (uint32_t) atoi(getenv("DESK_RELEASE_MS"))) in.throttle = 0;
            in.at_rest = last_edge_t < 0 || (t - last_edge_t) * 1e3 >= REST_MS;
            in.motor_on = (uint8_t) motor_on; in.guard = (uint8_t) guard; guard = 0;
            in.edges = (uint16_t) (edges_run > 65535 ? 65535 : edges_run);
            in.e_q8 = (int32_t) lround(fabs(pll_w_el()) / TWO_PI * 256);
            if (st.running && st.run_ms >= fault_ms && *fault) fault_on = 1;
            if (fault_on && !strcmp(fault, "speed")) in.e_q8 = in.e_q8 * 3 / 2;
            if (motor_on && st.running && vcheck_ms(&vc, &lp, in.e_q8, &ao, as.hold) && !guard_kind) { in.guard = 1; guard_kind = 2; }
            uint8_t was = st.running;
            stand_ms(&st, &in);
            if (!was && st.running) edges_run = 0;
            if (was && !st.running) phase = 2;
            // the 1 kHz numbers for the pass
            int32_t vbus = (int32_t) lround(VDC * 1e3);
            k.k_duty_q12 = (int32_t) lround(4096.0 * 256.0 / ((LOOP_VPD_Q24 / 16777216.0) * vbus * 1.6467602581 / 2));
            k.vmax_cnt = len_for_duty(st.at_rest_step ? 32 : 255, k.k_duty_q12);
            k.frame_q16 = (uint32_t) lp.frame_q16 + st.frame_off_q16;
            k.dth_q16 = k.frame_q16 - LOOP_IDX_TO_V_Q16;
            int32_t e_q8 = in.e_q8, cap_q8 = st.cap_erps * 256;
            int32_t kc = cap_q8 - e_q8;                       // the stand's cap: 1 at cap - 10 erps, 0 at the cap (the rules' fade under theirs)
            kc = kc < 0 ? 0 : kc > 10 * 256 ? 10 * 256 : kc;
            if (getenv("DESK_NOCAP")) kc = 10 * 256;          // a PLANTED fault: the cap ignored (the speed stop must act)
            k.iq_ref_ma = (int32_t) ((int64_t) st.iq_ma * kc / (10 * 256));
            k.id_ref_ma = st.id_ma;
            // the enable: asked, at rest (the PLL's timeout); the disable: not asked
            if (st.drive && !motor_on && in.at_rest && !trips) {
                motor_on = 1; g_short = 0; duty = 0; lead = 0; loop_act_start(&as); edges_en = 0; vcheck_start(&vc);
            }
            // the disable (553's rule, ebike_app.c:848-861): a FAULT ANSWER at once (the lever = the brake, a trip / guard, the
            // drive lost, the plan's stops: the 4th edge, the speed stop); a normal end keeps the drive on at Id = Iq = 0 until
            // the rotor is at rest (553: erps 0, target 0, duty 0). DESK_END_OFF=1: every end disables at once (the control)
            {
                uint8_t c = st.end_cause;
                // section 14 (b), the hub's ruling: the plan's at-speed stops (the speed stop, the voltage check) in two stages;
                // the lever, a trip, the drive lost, the 4th edge (at rest) at once
                int two = c == STAND_END_SPEED || (c == STAND_END_GUARD && guard_kind == 2);
                int at_once = c == STAND_END_LEVER || (c == STAND_END_GUARD && (guard_kind == 1 || guard_kind == 3)) || c == STAND_END_DRIVE_LOST || c == STAND_END_EDGE4;
                if (getenv("DESK_END_OFF") && c) at_once = 1, two = 0;          // (a), the control: every end at once
                if (two && !st.drive && motor_on) {
                    if (!sg.on) { stage_start(&sg, in.e_q8); s1_ms = ms_n; }
                    if (stage_ms(&sg, (int32_t) lround(rmax_ms * 1e3), in.e_q8, in.at_rest)) {
                        stage2_ms = ms_n - s1_ms; s2_by = in.at_rest ? "rest" : "fallback";
                        motor_on = 0; g_short = 1; duty = 0;
                    }
                } else if (!st.drive && motor_on && (at_once || in.at_rest)) { motor_on = 0; g_short = 1; duty = 0; }
                amax_ms = 0; rmax_ms = 0;
            }
            // the tracking in the holds (from 100 ms into a step)
            if (motor_on && st.step_ms > 100) {
                held++;
                double ed = ao.id_ma - k.id_ref_ma, eq = ao.iq_ma - k.iq_ref_ma;
                sd += ed * ed; sq += eq * eq;
                if (fabs(ed) > iderr) iderr = fabs(ed);
                if (kc == 10 * 256 && fabs(eq) > iqerr) iqerr = fabs(eq);
            }
            if (trace && ms_n % trace == 0)
                printf("T %6ld run %u step %u id %6d/%6d iq %6d/%6d duty %5.1f erps %6.1f edges %ld vq %6d hold %u ipk %.1f\n", ms_n, st.running, st.step,
                       ao.id_ma, k.id_ref_ma, ao.iq_ma, k.iq_ref_ma, duty / 256.0, er, edges_run, ao.vq_mv, as.hold, ipk);
            if (phase == 2 && ms_n > (long) st.end_ms + 3000) break;
        }
    }
    printf("table=%d level=%d frame_err=%.0f L=%.2f R=%.2f psi=%.2f end_cause=%u end_step=%u end_ms=%u runs=%u refusal=%u trips=%d "
           "guard=%d stage2=%s/%ld ipk_stage1=%.1f ipk_off=%.1f ipeak=%.1f ipeak_on=%.1f erps_max=%.1f id_rms=%.0f iq_rms=%.0f id_err_max=%.0f iq_err_max=%.0f passes=%ld skipped=%ld\n",
           tab->levels, level, ferr, kL, kR, kpsi, st.end_cause, st.end_step, st.end_ms, st.runs, st.refusal, trips, guard_kind, s2_by, stage2_ms, ipk_s1, ipk_off, ipk, ipk_on, emax, held ? sqrt(sd / held) : 0, held ? sqrt(sq / held) : 0, iderr, iqerr, passes, skipped);
    return 0;
}
