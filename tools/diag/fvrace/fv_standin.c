// fv_race: a STAND-IN sequencer, host only, written from the page (hub research/foc/fixed-vector-step-design-
// 2026-12-09.md at 077c321): the token, the refusals 1-14, ARMING and the trip's read-back, the arms' steps, the aborts
// 1-13, fv_exit, the rest, the forced-off in every pass (X2), the app's duty 0 every ms (X1). It is not firmware: the
// firmware's sequencer replaces this file and must pass fv_race unchanged.
//
// One reading the page needs (told to the hub): in 457 the APP enables the bridge (its clause takes fv_drive in place of
// the target) at its next 25 ms pass, so for up to 25 ms after fv_drive is set the drive is off with fv_drive set.
// Abort 10's "drive found off with fv_drive set" is therefore applied only once the drive has been seen on in the arm,
// and the ramp starts only then; an arm the app has not enabled within 200 ms ends by abort 6 (R3, the hub 2026-12-09).
#include "fvr_env.h"
#include "fv_seq.h"

#ifndef FV_K_HOLD_MS
#define FV_K_HOLD_MS 2000u                    // fv_race builds one copy with 5000 to reach refusal 12 (the plan's sum)
#endif
#define FV_ARM_MAX_MS     5000u
#ifndef FV_PLAN_MAX_MS
#define FV_PLAN_MAX_MS    4500u            // fv_race builds one copy with the plan check off, to reach abort 6 at 5 s
#endif
#define FV_ENABLE_MAX_MS  200u             // R3: the app enables at its next 25 ms pass; eight of them
#define FV_REST_MS        30000u
#define FV_PULSE_CYCLES   23u
#define FV_STEP_CYCLES    57u

volatile uint8_t fv_drive;
fv_pub_t fv;

static struct {
    uint32_t arm_ms, step_ms, rest_ms, target_quiet_ms;
    uint16_t duty, db, mean_db, mean_align;
    uint8_t  seen_on, phase, sub, first_align_done, in_first_align, hall0, level_k;
    uint16_t bad0;          // M46 (safety review C3): fvr_in_hall_bad at the arm's start
} s;
static inline uint16_t fva_hall_bad(void) { return fvr_in_hall_bad; }
static inline uint8_t fva_hall_valid(void) { return fvr_in_hall_valid; }   // M46: refusal 16

static uint16_t cap_steps(void)               // 3.75 V of fundamental in steps: 31 at 54.6 V, 36 at 48 V; never above 37
{
    uint32_t mv = ui16_battery_voltage_filtered_x1000;
    uint32_t c = (mv >= 54600u) ? 31u : 31u + (54600u - mv) * 5u / 6600u;
    return (uint16_t) ((c > FV_CAP_COMPILED) ? FV_CAP_COMPILED : c);
}

static uint32_t planned_ms(uint8_t run)       // X7: the ramp at its maximum, from 8 to the cap
{
    uint32_t ramp = (uint32_t) (cap_steps() - 8u) * 20u;
    switch (run) {
    case FV_RUN_A: return ramp + 500u + 800u + 400u;
    case FV_RUN_D: return ramp + 80u + 500u + 400u;
    case FV_RUN_Q: return ramp + 1000u + 120u;
    default:       return ramp + 500u + FV_K_HOLD_MS;
    }
}

static uint8_t ends_session(uint8_t code)
{
    return code == 3u || code == 5u || code == 8u || code == 9u || code == 10u || code == 12u || code == 13u || code == 14u;
}

static void fv_exit(uint8_t code)
{
    fv_drive = 0u;                            // 1. the switch first
    fv.pulse_n = 0u;                          // 2.
    motor_disable_pwm();                      // 3.
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;
    fv.hold_duty = 0u;
    fv.abort = code;                          // 4.
    if (ends_session(code)) fv.ended = 1u;
    fv.state = FV_REST;                       // 5. the rest; the trip stays lowered through it
    s.rest_ms = 0u;
}

static void set_hold(uint16_t d)
{
    fv.hold_duty = d;
}

static void pulse(uint16_t d, uint8_t cycles)  // X6: the duty first, the count last; ISR0 ends it
{
    fv.pulse_duty = d;
    fv.pulse_n = cycles;
}

static uint8_t refuse(uint8_t code)
{
    fv.refused = code;
    return 0u;
}

static uint8_t gate(uint16_t t)
{
    uint8_t run = (uint8_t) (t & 0xFFu);
    if ((t >> 8) != FV_KEY || run < FV_RUN_A || run > FV_RUN_KC) return refuse(8u);
    if (fv.ended) return refuse(13u);
    if ((diag_reset_reason & 0x3FFu) != 0x001u) return refuse(14u);
    if (ui16_adc_battery_current_zero_15b == 0u) return refuse(15u);
    if (!fva_hall_valid()) return refuse(16u);
    if (fv.state == FV_REST) return refuse(7u);
    if (fv.state != FV_IDLE) return refuse(7u);
    if (ui16_motor_speed_erps != 0u) return refuse(1u);
    if (ui8_motor_enabled || fv_drive) return refuse(2u);
    if (ui8_brake_state) return refuse(3u);
    if (ui8_throttle_adc_in != 0u) return refuse(4u);
    if (ui8_pedal_cadence_RPM != 0u) return refuse(5u);
    if (s.target_quiet_ms < 1000u) return refuse(6u);
    if (diag_save_running()) return refuse(9u);
    if (ui16_battery_voltage_filtered_x1000 < 48000u || ui16_battery_voltage_filtered_x1000 > 54800u) return refuse(11u);
    if (planned_ms(run) > FV_PLAN_MAX_MS) return refuse(12u);
    fv.refused = 0u;
    return run;
}

uint8_t fv_app_duty_held(void)
{
    return 1u;                                // 457: the app's duty is 0 always, at every instant
}

void fv_tick(void)
{
    ui16_g_duty_cycle = 0u;                   // X1: the app's duty never grows in 457
}

uint8_t fv_trip_low(void)
{
    return fv.trip_low;
}

static void arm_step(void)                    // the arm's steps, every pass while fv_drive and the drive seen on
{
    uint16_t m = fvr_in_mean;
    s.step_ms += 5u;
    switch (fv.state) {
    case FV_RAMP:
        if (s.phase == 0u) { s.duty = 8u; set_hold(s.duty); s.phase = 1u; s.step_ms = 0u; break; }
        if (s.step_ms < 20u) break;
        s.step_ms = 0u;
        if (m > 20u) {
            s.db = s.duty; s.mean_db = m;
            if (fv.run == FV_RUN_D || fv.run == FV_RUN_Q) { s.duty = (uint16_t) (s.db + 4u); }
            else { s.duty = (uint16_t) (s.db + 2u); }
            set_hold(s.duty);
            fv.state = FV_ALIGN; s.phase = 0u;
            s.hall0 = (uint8_t) fvr_in_hall_count;
            s.in_first_align = (uint8_t) !s.first_align_done;
            break;
        }
        if (s.duty >= fv.ceiling) { fv_exit(8u); return; }
        s.duty++; set_hold(s.duty);
        break;
    case FV_ALIGN:
        if (s.step_ms < 500u) break;
        s.mean_align = m;
        s.first_align_done = 1u; s.in_first_align = 0u;
        s.hall0 = (uint8_t) fvr_in_hall_count;
        s.step_ms = 0u; s.phase = 0u; s.sub = 0u; s.level_k = 1u;
        if (fv.run == FV_RUN_A) { fv.state = FV_LEVELS; set_hold((uint16_t) (s.db + 1u)); }
        else if (fv.run == FV_RUN_D) { fv.state = FV_PULSES; set_hold(0u); }
        else if (fv.run == FV_RUN_Q) { fv.state = FV_PULSES; set_hold(0u); }
        else { fv.state = FV_LEVELS; set_hold((uint16_t) (s.db + 2u)); }
        break;
    case FV_LEVELS:
        if (fv.run >= FV_RUN_KA) {            // K: one level held
            if (s.step_ms >= FV_K_HOLD_MS) { fv_exit(0u); return; }
            break;
        }
        if (s.step_ms < 100u) break;
        s.step_ms = 0u;
        if (s.sub == 0u) { set_hold(s.db); s.sub = 1u; break; }       // back to db between levels
        s.sub = 0u;
        while (++s.level_k <= 4u) {           // the predictive skip: a level predicted above 270 counts
            uint32_t slope = (s.mean_align > s.mean_db) ? (uint32_t) (s.mean_align - s.mean_db) / 2u : 0u;
            if ((uint32_t) s.mean_db + slope * s.level_k <= 270u) break;
        }
        if (s.level_k > 4u) { fv.state = FV_PULSES; set_hold(0u); s.phase = 0u; break; }
        set_hold((uint16_t) (s.db + s.level_k));
        break;
    case FV_PULSES: {                         // P: 0 for 100 ms, then three pulses with 100 ms of 0 after each (Q: two steps)
        uint8_t n = (fv.run == FV_RUN_Q) ? 2u : 3u;
        uint32_t gap = (fv.run == FV_RUN_Q) ? 50u : 100u;
        if (s.step_ms < gap) break;
        s.step_ms = 0u;
        if (s.phase >= n) { fv_exit(0u); return; }
        pulse((uint16_t) (s.db + 5u), (fv.run == FV_RUN_Q) ? FV_STEP_CYCLES : FV_PULSE_CYCLES);
        s.phase++;
        break;
    }
    default:
        break;
    }
}

void fv_pass(void)
{
    s.target_quiet_ms = (ui8_adc_battery_current_target != 0u) ? 0u
                        : ((s.target_quiet_ms < 60000u) ? s.target_quiet_ms + 5u : s.target_quiet_ms);

    if (fv.state == FV_REST) {
        s.rest_ms += 5u;
        if (s.rest_ms >= FV_REST_MS) { fv.state = FV_IDLE; fv.trip_low = 0u; }
    }

    // the token first: the gate reads the drive as the pass found it (refusal 2), before X2 forces it off
    uint16_t t = fv.token;
    uint8_t armed = 0u;
    if (t != 0u) {
        fv.token = 0u;
        uint8_t run = gate(t);
        if (run) {
            fv.run = run; fv.abort = 0u; fv.stop = 0u;
            fv.ceiling = cap_steps();
            fv.trip_low = 1u;                 // X4: lowered before the drive is asked for
            fv.state = FV_ARMING;
            armed = 1u;
        }
    }

    if (!fv_drive) {                          // X2: every pass that does not ask for the drive forces it off
        motor_disable_pwm();
        ui8_motor_enabled = 0u;
        ui16_g_duty_cycle = 0u;
    }
    if (armed) return;


    if (fv.state == FV_ARMING) {
        if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) {     // X4: read back, or refused
            fv.trip_low = 0u; fv.state = FV_IDLE;
            fv.refused = 10u;
            return;
        }
        s.arm_ms = 0u; s.step_ms = 0u; s.phase = 0u; s.seen_on = 0u; s.sub = 0u;
        s.bad0 = fva_hall_bad();
        set_hold(0u);
        fv.state = FV_RAMP;
        fv_drive = 1u;
        return;
    }

    if (!fv_drive) {
        if (fv.stop) fv.stop = 0u;
        return;
    }

    // an arm runs
    s.arm_ms += 5u;
    if (ui8_motor_enabled) s.seen_on = 1u;
    uint16_t m = fvr_in_mean;
    if (fv.stop) { fv.stop = 0u; fv_exit(7u); return; }
    if (ui8_brake_state) { fv_exit(1u); return; }
    if (ui8_throttle_adc_in != 0u || ui8_pedal_cadence_RPM != 0u || ui8_adc_battery_current_target != 0u) { fv_exit(2u); return; }
    if (phase_trip_hold || fault_phase_current_peak) { fv_exit(9u); return; }
    if (ui8_m_system_state != 0u || (s.seen_on && !ui8_motor_enabled)) { fv_exit(10u); return; }
    if (diag_save_running()) { fv_exit(11u); return; }
    if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) { fv_exit(12u); return; }
    if (m > 300u) { fv_exit(5u); return; }
    if (fv.state == FV_LEVELS && fv.run == FV_RUN_A && s.sub == 0u && s.level_k > 0u) {     // M46: above 1.5 x its prediction
        uint32_t slope = (s.mean_align > s.mean_db) ? (uint32_t) (s.mean_align - s.mean_db) / 2u : 0u;
        uint32_t pred = (uint32_t) s.mean_db + slope * s.level_k;
        if (2u * m > 3u * pred) { fv_exit(5u); return; }
    }
    if (s.seen_on && ui8_adc_battery_current_filtered >= 4u && m < 50u) { fv_exit(13u); return; }
    if (fva_hall_bad() != s.bad0) { fv_exit(14u); return; }     // abort 14: a hall pattern 0 / 7 in an arm (C3)
    uint8_t halls = (uint8_t) (fvr_in_hall_count - s.hall0);
    if (fv.state == FV_ALIGN && s.in_first_align && halls >= 1u && (fvr_in_hall_dir > 0 || halls > 2u)) { fv_exit(3u); return; }
    if (fv.state > FV_ALIGN && halls > 2u) { fv_exit(4u); return; }
    if (s.arm_ms > FV_ARM_MAX_MS) { fv_exit(6u); return; }
    if (!s.seen_on && s.arm_ms > FV_ENABLE_MAX_MS) { fv_exit(6u); return; }
    if (s.seen_on) arm_step();
}
