// M34: ebike_app.c's Power mode (apply_power_assist) compiled on the host, twice: TAG=ref from the commit before M34
// (ped_ref.inc, from git), TAG=new from the working tree (ped_new.inc). Each copy has its own stand-ins for what the
// function reads and writes; ped_test.c drives both through ped_world_t and compares.
#include <stdint.h>
#include <string.h>
#include "ped_world.h"

#define TQ_LIM_ON 1
#define DIAG_STAND_LEAN 0
#define BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100 16
#define TQ_LIM_DECL_ONLY
#include "tq_lim.h"             // (the working tree's: the constants, tq_lim_t, tq_lim_raise_ok)
#define CAT_(a, b) a##_##b
#define CAT(a, b) CAT_(a, b)

static uint8_t ui8_riding_mode_parameter, ui8_assist_without_pedal_rotation_enabled, ui8_pedal_cadence_RPM;
static uint8_t ui8_assist_without_pedal_rotation_threshold, ui8_startup_boost_enabled, ui8_pedal_torque_per_10_bit_ADC_step_x100;
static uint16_t ui16_adc_pedal_torque_delta, ui16_battery_voltage_filtered_x1000;
static uint8_t ui8_adc_battery_current_max, ui8_startup_assist_flag, ui8_startup_assist_adc_battery_current_target;
static uint8_t ui8_adc_battery_current_target, ui8_duty_cycle_target, ui8_pwm_duty_cycle_max;
static uint16_t tq_ped_dem;
static uint8_t z_tq_up, z_tq_up_target;     // M34 commit 2 (the reference has neither: its raise is a no-op)
static tq_lim_t tq_lim;
static tq_grade_t z_tq_grade;
static struct { uint8_t flags; } foc_rel;
static int ramp_calls, boost_calls;
// the same deterministic stand-ins in both copies: the linearization a fixed curve, the boost adds a fixed amount
static uint16_t torque_assist_linearize(uint16_t v) { return (uint16_t) ((v * 3u) / 2u); }
static void set_motor_ramp(void) { ramp_calls++; }
static void apply_startup_boost(void) { boost_calls++; ui16_adc_pedal_torque_delta = (uint16_t) (ui16_adc_pedal_torque_delta + 9u); }

#define apply_power_assist CAT(TAG, apply_power_assist)
#define apply_ped_raise CAT(TAG, apply_ped_raise)
#include PED_SRC
#ifdef PED_REF
static void apply_ped_raise(void) { }      // today: no raise
#endif

void CAT(TAG, run)(ped_world_t *w)
{
    ui8_riding_mode_parameter = w->param; ui8_assist_without_pedal_rotation_enabled = w->awpr;
    ui8_assist_without_pedal_rotation_threshold = w->awpr_thr; ui8_pedal_cadence_RPM = w->cadence;
    ui8_startup_boost_enabled = w->boost; ui8_pedal_torque_per_10_bit_ADC_step_x100 = w->per_step;
    ui16_adc_pedal_torque_delta = w->delta; ui16_battery_voltage_filtered_x1000 = w->v_x1000;
    ui8_adc_battery_current_max = w->batt_max; ui8_startup_assist_flag = w->sa_flag;
    ui8_startup_assist_adc_battery_current_target = w->sa_target;
    ui8_adc_battery_current_target = 0; ui8_duty_cycle_target = 0; ui8_pwm_duty_cycle_max = w->duty_max;
    tq_ped_dem = 0xBEEFu; ramp_calls = 0; boost_calls = 0;
    z_tq_up = w->setting; tq_lim.mode = w->mode; tq_lim.flags = w->flags; z_tq_grade.tq_latch = w->latch; foc_rel.flags = w->rel;
    apply_power_assist();
    w->o_target_pa = ui8_adc_battery_current_target;           // what the lever is judged against (2b)
    w->o_raised = z_tq_up_target; w->o_duty_pa = ui8_duty_cycle_target;
    apply_ped_raise();
    w->o_target = ui8_adc_battery_current_target; w->o_duty = ui8_duty_cycle_target;
    w->o_sa_target = ui8_startup_assist_adc_battery_current_target; w->o_cadence = ui8_pedal_cadence_RPM;
    w->o_delta = ui16_adc_pedal_torque_delta; w->o_ped = tq_ped_dem; w->o_ramp = ramp_calls; w->o_boost = boost_calls;
}
#ifndef PED_REF
uint8_t new_other(ped_world_t *w, uint8_t t)
{
    (void) w;
    z_tq_up = 1; tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; tq_lim.flags = TQ_LIM_F_BELOW_EDGE; z_tq_grade.tq_latch = 0; foc_rel.flags = 0;
    tq_ped_dem = 0;                         // (ebike_control_motor, outside Power mode / in the testing mode)
    ui8_adc_battery_current_target = t;     // (z_tq_up_target: the last Power-mode cycle's, untouched)
    apply_ped_raise();
    return ui8_adc_battery_current_target;
}
#endif
