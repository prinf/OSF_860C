// SPDX-License-Identifier: GPL-3.0-only
// l1w_today — "today's drive" for the L1 world (l1w.c): systick.c COMPILED WHOLE in build 409's variant
// (l1w_variant409.h, force-included), with foc_act.c (the ride variant, as the firmware links it). Nothing of the
// 1 kHz / 200 Hz glue is re-typed: SysTick_Handler() runs as the firmware's (critique round 6, host step 2).
//
// What the world supplies (motor.c's and ebike_app.c's side, which are not compiled here):
//   - ISR1's Id / Iq sums and their counter (i32_id_sum, i32_iq_sum, ui8_id_iq_counter: motor.c:1208-1219, the same
//     three lines in l1w.c);
//   - ISR1's battery-current reading (ui8_adc_battery_current_raw / _filtered: motor.c:1107-1121's moving average of
//     64, in l1w.c);
//   - the PLL: pll_get_velocity / pll_get_erps / pll_get_rpm are the REAL extract's (l1w.c includes pll_extract.inc);
//   - ebike_app.c's outputs: the battery current target, the duty target, the ramp steps, the riding mode, the lever's
//     flag (tq_lim_thr_cmd) and the pedals' demand (tq_ped_dem), ui16_motor_speed_erps (= pll_get_erps(),
//     ebike_app.c:404, every 25 ms cycle), the brake.
// The stub globals are glue_rel_test's (tools/diag/glue_rel_test.c), which compiles the same file the same way.

#define SCU_RESET_RSTSTAT_RSTSTAT_Msk   0x03FFu
#define foc_act_start_rule  foc_act_start_rule_ride
#define foc_act_step        foc_act_step_ride
#define foc_act_hunt        foc_act_hunt_ride
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "diag_peak.h"
diag_peak_t diag_peak;
uint16_t diag_reset_reason;
#include "systick.c"

volatile uint8_t ui8_adc_battery_current_filtered = 0;
uint8_t ui8_adc_battery_current_max = 143;
uint32_t ui32_adc_battery_current_15b = 0;
volatile int32_t i32_id_sum = 0, i32_iq_sum = 0;
volatile uint8_t ui8_id_iq_counter = 0;
volatile int32_t debug_id = 0, debug_iq = 0;
volatile uint32_t ui32_Iu_rms_2_filt = 0, ui32_Iv_rms_2_filt = 0, ui32_Iw_rms_2_filt = 0, ui32_Imotor_rms_2_filt = 0;
volatile bool fault_phase_current_peak = false, fault_idc_fast = false;
uint8_t lead_trim_host_rail = 0;
volatile uint8_t ui8_motor_enabled = 1;
volatile uint16_t ui16_adc_motor_phase_current_max = 187;
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
uint16_t ui16_cadence_ticks_count_min_speed_adj = 0;
uint16_t ui16_motor_speed_erps = 0;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
uint8_t ui8_pedal_cadence_RPM_previous = 0;
uint16_t ui16_adc_throttle = 0;
uint8_t ui8_throttle_min = 46, ui8_throttle_max = 184;
uint8_t ui8_m_system_state = 0;
uint8_t ui8_test_mode_flag = 0;
static uint8_t g_riding_mode = 1;
uint8_t ebike_app_riding_mode(void) { return g_riding_mode; }
uint32_t diag_isqrt32(uint32_t v)
{
    uint32_t r = 0, b = 1u << 15;
    for (; b; b >>= 1) if ((uint64_t) (r | b) * (r | b) <= v) r |= b;
    return r;
}
phase_trip_t phase_trip;

#include "l1w_today.h"

// the power-on: diag_boot()'s parts that the drive reads (diag.c:567-590): a power-on reset, then the torque law's
// start values (tq_lim_boot: 409's mode 3, path FF, level 900, start3 18); the regulator arms itself one second later
// (foc_act_start_rule, from the same reset reason)
void l1w_power_on(void)
{
    diag_reset_reason = FOC_ACT_START_POR;
    tq_lim_boot();
}

void l1w_today_ms(const l1w_app_t *a)
{
    ui8_controller_adc_battery_current_target = a->batt_target;
    ui8_controller_duty_cycle_target = a->duty_target;
    ui8_controller_duty_cycle_ramp_up_inverse_step = a->ramp_up_inv;
    ui8_controller_duty_cycle_ramp_down_inverse_step = a->ramp_down_inv;
    tq_lim_thr_cmd = a->lever ? 1u : 0u;
    tq_ped_dem = a->ped_dem;
    g_riding_mode = a->riding_mode;
    ui8_motor_enabled = a->enabled;
    ui16_battery_voltage_filtered_x1000 = a->vbat_x1000;
    l1w_brake = a->brake;
    l1w_adc_voltage = a->adc_voltage;
    SysTick_Handler();
}
uint16_t l1w_duty(void) { return ui16_g_duty_cycle; }
void l1w_set_duty(uint16_t d) { ui16_g_duty_cycle = d; }
uint16_t l1w_lead(void) { return ui16_lead_total_q8_8; }
uint16_t l1w_lead_rpm(void) { return ui16_lead_base_rpm_q8_8; }      // the lead's speed part (systick.c:1147)
void l1w_set_lead(uint16_t l) { ui16_lead_total_q8_8 = l; }
void l1w_ebike_speed_tick(void) { ui16_motor_speed_erps = pll_get_erps(); }    // ebike_app.c:404, every 25 ms
uint8_t l1w_batt_reading(void) { return ui8_adc_battery_current_filtered; }
int16_t l1w_r(void) { return foc_rel.r_q8_8; }
int16_t l1w_reg(void) { return foc_act.delta_q8_8; }
unsigned l1w_reg_state(void) { return (unsigned) foc_act.mode | ((unsigned) foc_act.state << 8) | ((unsigned) foc_act.why << 16) | ((unsigned) foc_act.start << 24); }
int32_t l1w_fw(void) { return fw_lead_offset_q8_8; }
void l1w_set_fw(int32_t v) { fw_lead_offset_q8_8 = v; }    // f2v: the weakening off (the ruled limiter's rule)
uint8_t l1w_tq_mode(void) { return tq_lim.mode; }
uint8_t l1w_tq_flags(void) { return tq_lim.flags; }
void l1w_set_battery_15b(uint32_t reading) { ui32_adc_battery_current_15b = reading; }        // the last cycle's own
void l1w_set_battery(uint8_t filtered) { ui8_adc_battery_current_filtered = filtered; }   // (raw = filtered on the host: motor.h:97)
