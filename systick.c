#include "main.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "motor.h"
#include "ebike_app.h"
#include "common.h"
#include "adc.h"
#include <math.h>
#include "systick.h"

#include "cy_retarget_io.h"
//#include "cy_utils.h"
#if(uCPROBE_GUI_OSCILLOSCOPE == MY_ENABLED)
#include "ProbeScope/probe_scope.h"
#endif

volatile uint32_t ui32_ms_counter = 0;

// cadence sensor
//#define NO_PAS_REF 5
volatile uint16_t ui16_cadence_sensor_ticks = 0;

// wheel speed sensor
volatile uint16_t ui16_wheel_speed_sensor_ticks = 0;
volatile uint32_t ui32_wheel_speed_sensor_ticks_total = 0;


// new wheel and cadence variables
// =============== VARIABLES PARTAGÉES =============== 
volatile uint32_t ui32_pwm_ticks = 0;          // compteur soft 19kHz
volatile uint32_t ui32_cadence_last_ticks[6] = {0};   // timestamps pédalage (codes 0..5)
volatile uint32_t ui32_wheel_last_pwm_ticks = 0; // dernier front roue (ui32_pwm_ticks)

uint8_t lead_angle_multiplicator = 64;

// battery current variables
volatile uint16_t ui16_adc_motor_phase_current = 0; // mstrens: it was uint8 in original code
volatile uint16_t ui16_adc_motor_current_iq10 = 0; // |Iq| measured in FOC IRQ, 10-bit-equivalent ADC steps (0.16 A/step)

// ADC Values
volatile uint16_t ui16_adc_voltage = 0;

//Torque added by mstrens
volatile uint16_t ui16_adc_torque_filtered = 0 ; // filtered adc torque

// brakes
volatile uint8_t ui8_brake_state = 0;


// battery soc
volatile uint8_t ui8_battery_SOC_saved_flag = 0;
volatile uint8_t ui8_battery_SOC_reset_flag = 0;

// to manage torque sensor using the logic of mspider in https://github.com/TSDZ2-ESP32/TSDZ2-Smart-EBike
// 1 = one of 1/20 of a rotation occured (= 4 state transitions )
// 0x80  = reverse rotation  or timeout detected (stop)-> reset
volatile uint8_t ui8_pas_new_transition = 0; // use also in ebike_app.c and main.c

volatile uint8_t ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT; // 194
volatile uint8_t ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT; // 73

// voltage check
volatile uint16_t ui16_adc_voltage_cut_off = 300*100/BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000; // 30Volt default value =  300*100/87 in TSDZ2

volatile uint8_t ui8_controller_adc_battery_current_target = 0;
volatile uint16_t ui16_g_duty_cycle = 0;
volatile uint8_t ui8_controller_duty_cycle_target = 0;

// Field Weakening Hall offset (added during interpolation)
volatile uint8_t ui8_fw_hall_counter_offset = 0;
volatile uint8_t ui8_fw_hall_counter_offset_max = 0;
volatile uint8_t ui8_field_weakening_enabled = 0;


//uint16_t ui16_debug_fw_cnt= 0;
//int8_t i8_debug_idx_ref = -2;
//uint32_t ui32_debug_delta_ticks = 0;

volatile uint32_t debug_rpm = 0;
volatile uint32_t debug_erps = 0;


static inline uint32_t calc_wheel_timeout_ms(uint32_t ticks) {
    uint32_t ms = WHEEL_TICKS_TO_TIMEOUT_MS(ticks);
    if (ms < WHEEL_SPEED_TIMEOUT_MIN_MS) ms = WHEEL_SPEED_TIMEOUT_MIN_MS;
    if (ms > WHEEL_SPEED_TIMEOUT_MAX_MS) ms = WHEEL_SPEED_TIMEOUT_MAX_MS;
    return ms;
}

void SysTick_Handler(void) {
    
    // --- Wheel --- 
    static uint32_t ui32_prev_wheel_pwm_tick = 0;
    static uint32_t ui32_last_wheel_ms = 0;
    // --- cadence ---
    #define CADENCE_REVERSE_DEBOUNCE 3   // consecutive reverse codes before believing a real backward rotation
    static int8_t i8_prev_cadence_index = -1;      // -1 = pas encore de référence
    static int8_t i8_last_fwd_cadence_index = -1;  // last forward code processed (-1 = none since stop)
    static uint8_t ui8_cadence_reverse_cnt = 0;    // consecutive reverse quadrature codes (dither rejection)
    static uint32_t ui32_prev_cadence_tick = 0;    // timestamp of the reference transition the period is measured from
    static uint32_t ui32_ref_cadence_tick_seen = 0; // last value seen in the reference slot (may be a rejected re-fire)
    static uint32_t ui32_last_cadence_ms = 0;
    static uint32_t ui32_prev_cadence_tick_max = 0;          // pour détecter un vrai nouveau front
    static uint8_t ui8_pas_counter = 0; // counter to detect a full pedal rotation (after 20 valid transitions)

//  ========= only for documentation if we have to use pwm ticks
//static inline uint32_t read_ui32_pwm_ticks_atomic(void) {
//    uint32_t a,b;
//    do { a = ui32_pwm_ticks; b = ui32_pwm_ticks; } while (a != b);
//    return a;
//}
    ui32_ms_counter++;  // used to detect timeout
    // --------- 1) cadence ---------
    // Cherche l'index (0..4) ayant le timestamp le plus grand
    uint8_t ui8_cadence_idx_max = 0;
    uint32_t ui32_cadence_tick_snapshot[5];

    // Atomically capture all cadence values
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0; i < 5; ++i) {
        ui32_cadence_tick_snapshot[i] = ui32_cadence_last_ticks[i];
    }
    __set_PRIMASK(primask);

    // Process snapshot (no longer needs protection)
    uint32_t ui32_cadence_tick_max = ui32_cadence_tick_snapshot[0];
    for (uint8_t i = 1; i <= 4; ++i) {
        uint32_t t = ui32_cadence_tick_snapshot[i];
        if(t > ui32_cadence_tick_max) { ui32_cadence_tick_max = t; ui8_cadence_idx_max = i; }
    }

    // Check if a new cadence event occured
    if (ui32_cadence_tick_max != ui32_prev_cadence_tick_max) {
        ui32_prev_cadence_tick_max = ui32_cadence_tick_max;
        if (ui8_cadence_idx_max == 4) { // --- reverse transition seen ---
            // DEBOUNCE spurious reverses: a single reverse quadrature code is almost always detent-edge
            // dither, not real backward pedalling. Zeroing cadence AND wiping the rotation-average torque
            // buffer (pas_new_transition=0x80) on ONE reverse made cadence glitch to 0 for ~300 ms while
            // pedalling FORWARD at speed (the quadrature dithers at a detent edge), which fed the
            // per-stroke dead-spot torque zeros and forced long debounces everywhere downstream. Require
            // several consecutive reverses; any interleaved forward transition resets the count. Genuine
            // backward rotation produces a run of reverse codes and still trips it (a few transitions later,
            // which is harmless).
            if (ui8_cadence_reverse_cnt < 255) ui8_cadence_reverse_cnt++;
            if (ui8_cadence_reverse_cnt >= CADENCE_REVERSE_DEBOUNCE) { // believed real backward rotation
                ui16_cadence_sensor_ticks = 0; // reset value used in ebike_app.c
                i8_prev_cadence_index = -1;
                i8_last_fwd_cadence_index = -1;
                ui8_pas_new_transition = 0x80; // used in mspider logic for torque sensor // to do
            }
            // else: ignore this isolated reverse - keep cadence and the torque buffer intact
            // (and do not refresh the stop timeout: the crank did not advance)
        } else if ((int8_t)ui8_cadence_idx_max == i8_last_fwd_cadence_index) { // --- same forward code again ---
            // No other forward code in between: one edge crossed forward-back-forward (detent dither while
            // pedalling, or cranks rocking at rest) - the crank did not advance. Timing it as a 1/20-rev period
            // gave a cadence spike, or a phantom cadence at the rocking rate. Ignore it: no period, no torque
            // sample, no stop-timeout refresh. The reference period stays measured from the first crossing.
            ui8_cadence_reverse_cnt = 0;
            ui32_ref_cadence_tick_seen = ui32_cadence_tick_snapshot[i8_prev_cadence_index]; // >= 0 here: set and reset with the last forward index
        } else { // --- forward cadence (codes 0..3) ---
            ui8_cadence_reverse_cnt = 0; // a forward transition clears the reverse debounce
            int8_t i8_prev_fwd_cadence_index = i8_last_fwd_cadence_index;
            i8_last_fwd_cadence_index = (int8_t)ui8_cadence_idx_max;
            //ui16_debug_fw_cnt++;
            if (i8_prev_cadence_index < 0) {   // Premier front après arrêt → initialise seulement
                i8_prev_cadence_index = (int8_t)ui8_cadence_idx_max;
                //i8_debug_idx_ref = i8_prev_cadence_index;
                ui32_prev_cadence_tick = ui32_cadence_tick_max;
                ui32_ref_cadence_tick_seen = ui32_cadence_tick_max;
                ui8_pas_counter = 0; // mstrens :  reset the counter for full rotation used to detect a full rotation for torque (spider)
            } else { // On a déjà une référence
                uint32_t ui32_curr_cadence_tick = ui32_cadence_tick_snapshot[i8_prev_cadence_index]; 
                // if tick for same index is different, then calculate elapsed ticks
                if ((ui32_curr_cadence_tick != ui32_ref_cadence_tick_seen) && (i8_prev_fwd_cadence_index == i8_prev_cadence_index)) {
                    // the reference slot changed although the reference was the last forward code processed: it
                    // re-fired within the same ms as this code (same edge crossed again) - consume it, no period
                    ui32_ref_cadence_tick_seen = ui32_curr_cadence_tick;
                } else if (ui32_curr_cadence_tick != ui32_ref_cadence_tick_seen) {
                    uint32_t ui32_cadence_delta_ticks = ui32_curr_cadence_tick  - ui32_prev_cadence_tick;
                    //ui32_debug_delta_ticks = ui32_cadence_delta_ticks ; 
                    // clamp before narrowing: a period over 65535 ticks would wrap to a short one (a cadence spike)
                    ui16_cadence_sensor_ticks = (ui32_cadence_delta_ticks > 0xFFFFU) ? 0xFFFFU : (uint16_t) ui32_cadence_delta_ticks;
                    ui32_prev_cadence_tick =  ui32_curr_cadence_tick;
                    ui32_ref_cadence_tick_seen = ui32_curr_cadence_tick;
                    
                    ui8_pas_new_transition = 1; // mspider logic for torque sensor;mark for one of the 20 transitions per rotation
                    ui8_pas_counter++; // mstrens : increment the counter when the transition is valid           
                } else {
                    // when max timestamp changed (but not yet the timestamp of reference transition)
                    //  set the cadence to 7 RPM for immediate start if it was 0
                    if (ui16_cadence_sensor_ticks == 0) ui16_cadence_sensor_ticks = CADENCE_TICKS_STARTUP; // 7619
                }
            }
            ui32_last_cadence_ms = ui32_ms_counter;
        }
    }

    // cadence TIMEOUTS ---------
    if ((ui32_ms_counter - ui32_last_cadence_ms) > (ui16_cadence_ticks_count_min_speed_adj)) { // adj =4270 at 4km/h ... 341 at 40 km/h
        ui16_cadence_sensor_ticks = 0; // reset cadence
        i8_prev_cadence_index = -1;
        i8_last_fwd_cadence_index = -1;
        ui32_prev_cadence_tick = 0;
        ui8_pas_new_transition = 0x80; // for mspider logic for torque sensor
        ui8_pas_counter = 0; // mstrens :  reset the counter for full rotation
    }
     
    // --------- 2) Wheel ---------
    static uint32_t ui32_wheel_timeout_ms = WHEEL_SPEED_TIMEOUT_INITIAL_MS;
    static uint32_t ui32_last_real_wheel_ticks = 0;
    static uint8_t  ui8_wheel_reject_count = 0;
    static uint8_t  ui8_wheel_overspeed_count = 0;

    uint32_t ui32_wheel_pwm_tick = ui32_wheel_last_pwm_ticks; // aligned 32-bit read is atomic on Cortex-M0
    if (ui32_wheel_pwm_tick != ui32_prev_wheel_pwm_tick) {
        uint32_t ui32_wheel_delta_ticks;
        if (ui32_prev_wheel_pwm_tick == 0) {
            ui32_wheel_delta_ticks = 0; // first ticks after a stop
        } else {
            ui32_wheel_delta_ticks = (ui32_wheel_pwm_tick - ui32_prev_wheel_pwm_tick);
        }
        ui32_prev_wheel_pwm_tick = ui32_wheel_pwm_tick;
        // NOTE: the timeout timestamp is refreshed only on ACCEPTED pulses (and the
        // first pulse after a stop, to keep the 2nd-pulse window open). Refreshing it
        // on every pulse froze the speed forever while pulses kept being rejected
        // (bench 2026-08-23: lifted wheel spun past the MIN_DELTA ceiling, reading stuck).
        if (ui32_wheel_delta_ticks == 0) {
            ui32_last_wheel_ms = ui32_ms_counter; // baseline pulse, no speed yet
        } else if (ui32_wheel_delta_ticks > WHEEL_SPEED_MIN_DELTA_TICKS) {
            ui8_wheel_overspeed_count = 0;
            // plausibility: reject jumps >10x in speed (spike from noise that slipped past ISR blanking);
            // compare against unclamped delta so the baseline isn't falsified by the uint16_t clamp.
            if (ui32_last_real_wheel_ticks == 0
                || ui32_wheel_delta_ticks * 10 >= ui32_last_real_wheel_ticks) {
                ui16_wheel_speed_sensor_ticks = (ui32_wheel_delta_ticks > 65535U) ? 65535U : (uint16_t)ui32_wheel_delta_ticks;
                ui32_last_real_wheel_ticks = ui32_wheel_delta_ticks;
                ui8_wheel_reject_count = 0;
                ++ui32_wheel_speed_sensor_ticks_total;
                ui32_wheel_timeout_ms = calc_wheel_timeout_ms(ui32_wheel_delta_ticks);
                ui32_last_wheel_ms = ui32_ms_counter;
            } else if (++ui8_wheel_reject_count >= 3) {
                // consecutive rejections: assume baseline is stale, re-sync on next pulse
                ui32_last_real_wheel_ticks = 0;
                ui8_wheel_reject_count = 0;
            }
        } else {
            // Delta shorter than the noise ceiling. An isolated short delta is a spike
            // that slipped past the 50ms ISR blanking — drop it. But a CONSECUTIVE train
            // of short deltas is periodic, i.e. the wheel really is that fast (lifted
            // wheel + assist): accept the real delta so the reading keeps tracking
            // instead of freezing, and the speed limiter acts on the true speed.
            // ISR blanking (950 ticks) bounds the accepted range from below.
            if (ui8_wheel_overspeed_count < 3) {
                ui8_wheel_overspeed_count++;
            }
            if (ui8_wheel_overspeed_count >= 3) {
                ui16_wheel_speed_sensor_ticks = (uint16_t)ui32_wheel_delta_ticks;
                ui32_last_real_wheel_ticks = ui32_wheel_delta_ticks;
                ui8_wheel_reject_count = 0;
                ++ui32_wheel_speed_sensor_ticks_total;
                ui32_wheel_timeout_ms = calc_wheel_timeout_ms(ui32_wheel_delta_ticks);
                ui32_last_wheel_ms = ui32_ms_counter;
            }
        }
    }

    // Wheel timeout: gradual decay (halve speed each timeout) instead of hard zero
    if ((ui32_ms_counter - ui32_last_wheel_ms) > ui32_wheel_timeout_ms) {
        if (ui16_wheel_speed_sensor_ticks == 0) {
            ui32_prev_wheel_pwm_tick = 0;
            ui32_last_real_wheel_ticks = 0;
            ui8_wheel_overspeed_count = 0;
        } else {
            uint32_t doubled = (uint32_t)ui16_wheel_speed_sensor_ticks * 2;
            if (doubled > WHEEL_SPEED_DECAY_TICK_THRESHOLD) {
                ui16_wheel_speed_sensor_ticks = 0;
                ui32_last_real_wheel_ticks = 0;
                ui32_prev_wheel_pwm_tick = 0;
                ui8_wheel_overspeed_count = 0;
                ui32_wheel_timeout_ms = WHEEL_SPEED_TIMEOUT_INITIAL_MS;
            } else {
                ui16_wheel_speed_sensor_ticks = (uint16_t)doubled;
                ui32_wheel_timeout_ms = calc_wheel_timeout_ms(doubled);
                ui32_last_wheel_ms = ui32_ms_counter;
            }
        }
    }

    //      3)  get raw adc torque sensor (in 10 bits) and filter
    uint16_t ui16_adc_torque_raw   = (XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_TORQUE_RESULT_REG ) & 0xFFF) >> 2; // torque gr0 ch7 result 7 in bg p2.2
    //filter it (3 X previous + 1 X new)
    uint16_t ui16_adc_torque_new_filtered = ( ui16_adc_torque_raw + (ui16_adc_torque_filtered<<1) + ui16_adc_torque_filtered) >> 2;
    if (ui16_adc_torque_new_filtered == ui16_adc_torque_filtered){ // code to ensure it reaches the limits
        if ( ui16_adc_torque_new_filtered < ui16_adc_torque_raw) 
            ui16_adc_torque_new_filtered++; 
        else if (ui16_adc_torque_new_filtered > ui16_adc_torque_raw) 
            ui16_adc_torque_new_filtered--;
    }
    ui16_adc_torque_filtered = ui16_adc_torque_new_filtered;
    
    //      4) get the voltage 
     //ui16_adc_voltage  = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , 4 ) & 0x0FFF) >> 2; // battery gr1 ch6 result 4
    // changed to take care of infineon VADC init (result in reg 6)
    ui16_adc_voltage = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_VDC_RESULT_REG ) & 0x0FFF) >> 2; // battery gr1 ch6 result 6

    //      5) get ui16_g_motor_phase_current (used to reduced duty cycle in systick and to get an error in ebike_app.c)
    if (ui16_g_duty_cycle > 0) {
        // calculate phase current.
        if (ui16_g_duty_cycle > (2<<8)) {
            ui16_adc_motor_phase_current = (uint16_t)((uint16_t)(((uint16_t)ui8_adc_battery_current_filtered) << 8)) / (ui16_g_duty_cycle >> 8);
        } else {
            ui16_adc_motor_phase_current = (uint16_t)ui8_adc_battery_current_filtered;
        }
    } else {
        ui16_adc_motor_phase_current = 0;
    }

    //     6) get brake state-
    ui8_brake_state = XMC_GPIO_GetInput(IN_BRAKE_PORT, IN_BRAKE_PIN) == 0; // Low level means that brake is on
        
    /*  Has been commented for testing PLL; to be activated later on !!!!!!!!!!!!!!!!!!!!!!
    //     5) get lead angle 
    static uint32_t ui32_foc_angle_accum = 0; // use more bits for better accuracy in IIR
    // update foc_angle and adc_motor_phase_current
        // foc_angle is added to the position given by hall sensor + interpolation )
        
//            if (ui8_foc_flag) { // is set on 1 when rotor is at 150° so once per electric rotation
				//uint16_t ui16_adc_foc_angle_current = ((uint16_t)(ui8_adc_battery_current_filtered ) + (ui16_adc_motor_phase_current )) >> 1;
                // mstrens : added 128 for better rounding
                //ui8_foc_flag = ((ui16_adc_foc_angle_current * ui8_foc_angle_multiplicator) + 128) >> 8 ; // multiplier = 39 for 48V tsdz2, 
                // foc based on current
                //uint16_t ui8_foc = ((uint16_t) ui8_adc_battery_current_filtered * (uint16_t) ui8_foc_angle_multiplicator)  ; // multiplier = 39 for 48V tsdz2, 
                // foc based on velocity
                // ratio RPM to velocity is 4,474; so for 1000 rpm => velocity = 4474
                // with multiplicator = 64  ,  foc = 4474 * 64 / 256 => foc = about 1120 = about 4 ° in Q8_8
            uint32_t ui32_foc = ((ui32_hall_velocity_q8_8X1024 * (uint32_t) lead_angle_multiplicator )>>8) ; 
            // * 64 >> 8 = 64/256 
            
            // max = 23 *100 / 16 * 40 = 22
            if (ui32_foc > (25 * 256)) // limit in Q8_8
                ui32_foc = (25 * 256);
            // filtre iir convergent
            ui32_foc_angle_accum = ui32_foc_angle_accum - (ui32_foc_angle_accum >> 4) + (ui32_foc);
            ui16_g_foc_angle_q8_8 = (uint16_t)(ui32_foc_angle_accum >> 4);
        } else { // duty cycle = 0
            ui16_adc_motor_phase_current = 0;
            ui32_foc_angle_accum = 0; // reset accumulator (used for accuracy)
            ui16_g_foc_angle_q8_8 = 0;             
        }
    */
    update_lead_angle();
    systick_security_checks(); // this must be before update_duty_cycle() because it can change the way duty cycle is calculated
    update_duty_cycle();    // apply ramp up/down on duty cycle   
    debug_rpm = pll_get_rpm();
    debug_erps = pll_get_erps();
         
} // end systick_handler


// ---------------------------------------------------
// constant and formats for lead angle 
// ---------------------------------------------------
#define Q30_SCALE           (1UL << 30)
#define DEG_TO_Q8_8(x)      ((uint16_t)((x) * (65536.0f / 360.0f) + 0.5f))
#define HALL_VELOCITY_RATIO          (4.474f)      // ratio between RPM and hall velocity_q8_8x1024

#define LEAD_STEP_MIN_DEGREE  (0.01)       // finer steps near optimum (was 0.02)
#define LEAD_STEP_MAX_DEGREE  (0.08)       // reduced slew rate: 16°/s vs 70°/s (was 0.35)
#define MAX_LEAD_CORR_DEGREE  (7)          // correction range ±7° (was ±4°, originally ±10°)

#define LOW_SPEED_RPM        (200)       // below this speed, lead angle is set on 0
#define SPEED_FILTER_A_Q15   (30000)  // coeff IIR vitesse (α≈0.9)
#define SPEED_FILTER_B_Q15   (32768 - SPEED_FILTER_A_Q15)

#define IDABS_DEFAULT        (40)        // reduced from 100 to allow correction to converge closer to true optimum (~2° offset vs ~5°)
#define K_REL_Q15            (983)       // 0.03 * 32768 (3%) — reduced from 5% to allow tighter convergence under load
#define HYST_FACTOR_Q15      (29491)     // 0.9 en Q15

#define LEAD_ANGLE_Q8_8_PER_ADC_STEP (17) // = 750 / 45 = 17 : Test showed that for a speed of about 2500 RPM,
                 // lead angle should varies by about 3° = 750 q8_8 units for a delta of 45 ADC steps
                 //                           45 = between 10 and 55 ADC current 10 bits

// Field weakening via lead angle extension (controlled by display FW toggle)
#define FW_DUTY_TARGET          250    // ~98% duty: at/above this the FW offset ramps up
#define FW_DUTY_LOW             244    // below this the FW offset ramps down; 244..249 holds
                                       // (2026-08-23 smoothness fix: the single-threshold
                                       // bang-bang had no equilibrium and hunted at ±10°/s)
#define FW_LEAD_MAX_DEGREE      10     // max FW offset in degrees
#define FW_LEAD_STEP_DEGREE     0.05   // ramp rate per 200Hz tick
#define FW_LEAD_DECAY_FACTOR    2      // disable decay = 2x ramp step (20°/s: full 10°
                                       // offset gone in 0.5 s — was an instant hard-zero,
                                       // the dominant jerk; 2026-08-23 smoothness fix)
#define LEAD_TOTAL_MAX_DEGREE   45     // absolute max total lead angle

#define FW_LEAD_MAX_Q8_8    ((int32_t)((FW_LEAD_MAX_DEGREE * 65536L) / 360))
#define FW_LEAD_STEP_Q8_8   ((int32_t)(FW_LEAD_STEP_DEGREE * (65536.0f / 360.0f) + 0.5f))
// erps taper thresholds (FW_ERPS_TAPER_* in main.h, option C 2026-08-26) converted
// to the PLL velocity units used in update_lead_angle(): 67 velocity units per erps
// (ratio table in motor.c). The FW allowance ramps 0 -> FW_LEAD_MAX_Q8_8 linearly
// between these two speeds.
#define FW_TAPER_VEL_LOW    ((int32_t)FW_ERPS_TAPER_LOW * 67)
#define FW_TAPER_VEL_HIGH   ((int32_t)FW_ERPS_TAPER_HIGH * 67)
#define LEAD_TOTAL_MAX_Q8_8 ((uint16_t)((LEAD_TOTAL_MAX_DEGREE * 65536L) / 360))
// below this (~1.25°) the FW offset is noise from a brush with FW_DUTY_TARGET: it
// decays in the hold band instead of holding, and does not freeze the Id-correction
// integrator (2026-08-23 review fix — a 0.05° leftover used to freeze it indefinitely)
#define FW_LEAD_FREEZE_MIN_Q8_8 (FW_LEAD_MAX_Q8_8 / 8)

#define MAX_LEAD_CORR_Q8_8  ((uint16_t)((MAX_LEAD_CORR_DEGREE << 16)/360))  // apply on corection
#define LEAD_STEP_MIN_Q8_8  ((uint16_t)(LEAD_STEP_MIN_DEGREE * (65536.0f / 360.0f) + 0.5f)) // apply on total   
#define LEAD_STEP_MAX_Q8_8  ((uint16_t)(LEAD_STEP_MAX_DEGREE * (65536.0f / 360.0f) + 0.5f)) // apply on total

// ---------------------------------------------------
// Tables de base (utilisateur)
// ---------------------------------------------------
// Derived from: angle(RPM) = 0.464 × arctan(0.000297 × RPM)
// See lead_angle_curve.md for curve fitting details
const uint16_t speed_tab[] = {0,     500,  1000, 2000, 3000, 4000, 4700, 5500};
#define SPEED_TAB_SIZE (sizeof(speed_tab) / sizeof(speed_tab[0]))
                              // RPM:  0     500   1000  2000   3000   4000   4700   5500
const float lead_base_deg[] = {0.0f, 4.0f, 8.0f, 14.0f, 19.0f, 23.0f, 25.0f, 27.0f};

// ---------------------------------------------------
// Tables internes générées au premier passage
// ---------------------------------------------------
static uint16_t velocity_tab[SPEED_TAB_SIZE];
static uint16_t lead_base_q8_8[SPEED_TAB_SIZE];
static uint32_t inv_delta_velocity_q30[SPEED_TAB_SIZE - 1];
static uint32_t hall_low_speed_threshold = 0;
static uint8_t tables_initialized = 0;

// ---------------------------------------------------
// Variables dynamiques
// ---------------------------------------------------
static uint16_t tick_5ms = 0;
static int32_t  i32_pll_velocity_filt_q8_8X1024 = 0;
static int16_t i16_adc_battery_current_for_lead_base = 0;
// Deadband adaptatif
static int32_t last_deadband = 0;
uint16_t ui16_lead_base_rpm_q8_8 = 0;
uint16_t ui16_lead_base_current_q8_8 = 0;
uint16_t ui16_lead_base_total_q8_8 = 0; 
uint16_t ui16_lead_corr_q8_8 = 0;
static int32_t  lead_corr_q8_8 = 0;
int32_t  fw_lead_offset_q8_8 = 0; // field weakening lead angle offset; non-static
                                  // since 2026-08-26: exported for debug mode 15
                                  // (read as one aligned LDR in ebike_app.c — atomic on M0)
// volatile: read by the PWM ISR (motor.c) every cycle; written once per 200 Hz
// update with an already-clamped value (aligned 16-bit store is atomic on M0)
volatile uint16_t ui16_lead_total_q8_8 = 0;

// ---------------------------------------------------
// Fonctions utilitaires
// ---------------------------------------------------
uint8_t debug_tab_index = 0; 
uint16_t debug_velocity_tab = 0;
uint16_t debug_lead_base_q8_8 = 0;

static void init_lead_tables(void)
{
    for (uint8_t i = 0; i < SPEED_TAB_SIZE; i++) {
        velocity_tab[i] = (uint16_t)(speed_tab[i] * HALL_VELOCITY_RATIO + 0.5f);
        lead_base_q8_8[i] = DEG_TO_Q8_8(lead_base_deg[i]);
    }

    for (uint8_t i = 0; i < SPEED_TAB_SIZE - 1; i++) {
        uint32_t delta = (uint32_t)(velocity_tab[i + 1] - velocity_tab[i]);
        if (delta == 0) delta = 1;
        inv_delta_velocity_q30[i] = Q30_SCALE / delta;
    }
    hall_low_speed_threshold = (uint32_t)(LOW_SPEED_RPM * HALL_VELOCITY_RATIO + 0.5f);

    tables_initialized = 1;
}

static uint16_t interpolate_lead_base_from_hall_velocity(uint16_t hall_vel)
{
    if (hall_vel <= velocity_tab[0])
        return lead_base_q8_8[0];
    if (hall_vel >= velocity_tab[SPEED_TAB_SIZE - 1])
        return lead_base_q8_8[SPEED_TAB_SIZE - 1];

    uint8_t idx = 0;
    while (hall_vel > velocity_tab[idx + 1])
        idx++;

    uint32_t delta_hall_vel = hall_vel - velocity_tab[idx];
    uint32_t t_q15 = (delta_hall_vel * inv_delta_velocity_q30[idx])>>15; // >>15 because number can be to big
    uint32_t delta_angle = (uint32_t)(lead_base_q8_8[idx + 1] - lead_base_q8_8[idx]);
    uint32_t interp = (uint32_t)lead_base_q8_8[idx] + ((t_q15 * delta_angle) >> 15); // >>15 is the remaining part of inv_...q30

    return (uint16_t)interp;
}


static inline int32_t clamp32(int32_t val, int32_t min, int32_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}


// ---------------------------------------------------
// Boucle systick 1kHz
// ---------------------------------------------------
void update_lead_angle(void)
{
    if (!tables_initialized)
        init_lead_tables();

    tick_5ms++;
    if (tick_5ms < 5)
        return; // update à 200 Hz
    tick_5ms = 0;

    // to debug filling the tab
    //debug_velocity_tab = velocity_tab[debug_tab_index];
    //debug_lead_base_q8_8 = lead_base_q8_8[debug_tab_index];
    
    // get PLL velocity
    uint32_t ui32_pll_velocity_q8_8X1024 = pll_get_velocity();

    // Filtrage Hall velocity (évite le jitter)
    i32_pll_velocity_filt_q8_8X1024 = filter_i32((int32_t) ui32_pll_velocity_q8_8X1024, i32_pll_velocity_filt_q8_8X1024 , 4);
    int32_t pll_velocity_used = i32_pll_velocity_filt_q8_8X1024;

    // ----------------------
    // Lead base interpolation based on pll velocity
    // ----------------------
    ui16_lead_base_rpm_q8_8 = interpolate_lead_base_from_hall_velocity((uint16_t)pll_velocity_used);
    // add more lead angle when current incease
    i16_adc_battery_current_for_lead_base = filter_i16((int16_t)ui8_adc_battery_current_filtered,i16_adc_battery_current_for_lead_base, 6);
    ui16_lead_base_current_q8_8 = (i16_adc_battery_current_for_lead_base * LEAD_ANGLE_Q8_8_PER_ADC_STEP); 
    ui16_lead_base_total_q8_8 = ui16_lead_base_rpm_q8_8 + ui16_lead_base_current_q8_8;
    if (ui16_lead_base_total_q8_8 > (25<<8))ui16_lead_base_total_q8_8 = (25<<8); // do not exceed 25*360 /256 = 35°

    // lead correction based on Id (taking care of Iq and speed)
    int32_t Id_filt = 0;
    int32_t Iq_filt = 0;
    
    // Here we calculate Id and Iq filtered (based on process in ISR0 or ISR 1) that are used for optimisation of lead angle based on Id
    if ( ui8_id_iq_counter == 0 ){
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        Id_filt = i32_id_sum >> 6;
        Iq_filt = i32_iq_sum >> 6;
        // only for debug
        debug_id = Id_filt;
        debug_iq = Iq_filt;
        // export |Iq| for UART telemetry (UI v2 tx[25]/tx[26]): Iq is in 15-bit phase-ADC
        // units (12-bit << 3); >> 5 gives 10-bit-equivalent steps on the same 0.16 A/step
        // scale as battery current (2026-08-23 — assumes phase shunt+gain equals the battery
        // shunt+gain, the same assumption behind PHASE_PEAK_ADC_NOMINAL in main.h; scale not
        // yet bench-calibrated)
        ui16_adc_motor_current_iq10 = (uint16_t)(((Iq_filt < 0) ? -Iq_filt : Iq_filt) >> 5);
        i32_id_sum = 0;
        i32_iq_sum = 0;
        ui8_id_iq_counter = ID_IQ_COUNTER; // 64 Reset counter
        __set_PRIMASK(primask);
    }

    // ----------------------
    // Deadband adaptatif
    // ----------------------
    int32_t abs_Id = (Id_filt < 0) ? -Id_filt : Id_filt;
    int32_t abs_Iq = (Iq_filt < 0) ? -Iq_filt : Iq_filt;
    if (abs_Iq < 1) abs_Iq = 1; // protection

    int32_t Trel = (abs_Iq * K_REL_Q15) >> 15; // = 5% of Iq
    int32_t T = (Trel > IDABS_DEFAULT) ? Trel : IDABS_DEFAULT; // Use 5% of Iq when this is bigger than default (100) 

    // apply hysteresis
    int32_t T_low = (last_deadband == 0) ? T : ((last_deadband * HYST_FACTOR_Q15) >> 15);
    if (T > last_deadband)
        last_deadband = T;
    else if (abs_Id < T_low)
        last_deadband = T;

    int32_t Id_effective = (abs_Id < last_deadband) ? 0 : Id_filt; // use Id_filter (or 0 when within deadband and hysteresis)

    // Reset du correctif si vitesse trop basse
    if (pll_velocity_used < hall_low_speed_threshold) {
        lead_corr_q8_8 = 0;
        // FW never applies at low speed; also clears a stale offset across a
        // fault-disable/re-enable — motor_enable_pwm() does not touch it and
        // motor.c consumes the total unconditionally (2026-08-23 review fix)
        fw_lead_offset_q8_8 = 0;
    } else if (fw_lead_offset_q8_8 >= FW_LEAD_FREEZE_MIN_Q8_8) {
        // freeze the integrator while field weakening holds the angle past the
        // Id null (2026-08-23 smoothness fix): "correcting" toward Id=0 during
        // FW just winds the correction to -7° against the FW offset (F3); hold
        // the pre-FW optimum instead — it resumes once the offset decays below
        // FW_LEAD_FREEZE_MIN_Q8_8 (a sub-threshold residual is absorbed by the
        // integrator like any other disturbance)
    } else if (Id_effective != 0) {
        // Step adaptatif proportionnel à |Id/Iq|
        int32_t step_q15 = ( (abs(Id_effective) << 15) / abs_Iq ); // Q15 ratio
        int32_t step = (step_q15 * LEAD_STEP_MAX_Q8_8) >> 15;
        step = clamp32(step, LEAD_STEP_MIN_Q8_8, LEAD_STEP_MAX_Q8_8); // limit step per iteration between 0,02° and 0,35°
        if (Id_effective > 0)
            lead_corr_q8_8 += step;
        else
            lead_corr_q8_8 -= step;
        // clamp correction 
        lead_corr_q8_8 = clamp32(lead_corr_q8_8, -MAX_LEAD_CORR_Q8_8, MAX_LEAD_CORR_Q8_8); // max = -10° + 10°
    }
    
    ui16_lead_corr_q8_8 = (uint16_t) lead_corr_q8_8; // two's-complement wrap intended:
    // the mode-14 export in ebike_app.c sign-decodes the high byte (>=128 branch)

    // Field weakening: target PWM at ~98% by adjusting lead angle beyond efficiency optimum
    // Arm flag (ebike_app.c, 25 ms) = the feature toggle alone since 2026-08-26
    // (throttle does not gate FW — Ivan's field decision, see the gate comment);
    // BOTH the current condition and the speed condition live HERE now.
    // Speed: an erps-tapered ALLOWANCE (0 -> 10° linearly over erps 180..280,
    // FW_TAPER_VEL_* above) replaces the old hard arm cliff at erps 245 — that
    // inherited threshold sat above the loaded full-duty speed (~200-260 erps at
    // 48 V), locking FW out of the region it exists for (regime-map report §7,
    // Ivan's pick 2026-08-26). The allowance is a MOVING cap computed from the same
    // filtered PLL velocity as the base table: when erps drops, an offset above the
    // shrunken allowance ramps down at the normal 10°/s — never a hard clip (that
    // was the original F1 jerk). Otherwise one rule, unchanged from 58af718: ramp
    // DOWN when anything says too much (over allowance, current over target, duty
    // below FW_DUTY_LOW), ramp UP only when duty is at the target band AND current
    // is a full margin under its target AND the allowance has room, HOLD in
    // between — the offset settles where current touches target or at the taper
    // cap, whichever is lower. Braking/errors/level-0 zero the current target in
    // ebike_control_motor(), routing to the fast-decay branch like a real disable.
    // Throttle is neither an arm blocker nor a disable trigger (Ivan 2026-08-26
    // field decision): under throttle the taper + current headroom + duty band
    // bound FW exactly as when pedaling.
    if (ui8_field_weakening_enabled && (ui8_controller_adc_battery_current_target > 0)) {
        int32_t fw_allowance_q8_8;
        if (pll_velocity_used <= FW_TAPER_VEL_LOW) {
            fw_allowance_q8_8 = 0;
        } else if (pll_velocity_used >= FW_TAPER_VEL_HIGH) {
            fw_allowance_q8_8 = FW_LEAD_MAX_Q8_8;
        } else {
            fw_allowance_q8_8 = ((pll_velocity_used - FW_TAPER_VEL_LOW) * FW_LEAD_MAX_Q8_8)
                                / (FW_TAPER_VEL_HIGH - FW_TAPER_VEL_LOW);
        }
        uint8_t duty = (uint8_t)(ui16_g_duty_cycle >> 8);
        if (fw_lead_offset_q8_8 > fw_allowance_q8_8) {
            // over the (possibly shrunken) speed allowance: back out gently
            fw_lead_offset_q8_8 -= FW_LEAD_STEP_Q8_8;
            if (fw_lead_offset_q8_8 < 0) fw_lead_offset_q8_8 = 0;
        } else if (ui8_adc_battery_current_filtered > ui8_controller_adc_battery_current_target) {
            // battery current over its target: back the offset out gently
            if (fw_lead_offset_q8_8 > 0) {
                fw_lead_offset_q8_8 -= FW_LEAD_STEP_Q8_8;
                if (fw_lead_offset_q8_8 < 0) fw_lead_offset_q8_8 = 0;
            }
        } else if (duty >= FW_DUTY_TARGET
                && (((uint16_t)ui8_adc_battery_current_filtered + FW_ENABLE_CURRENT_MARGIN_ADC)
                    <= (uint16_t)ui8_controller_adc_battery_current_target)
                && fw_lead_offset_q8_8 < fw_allowance_q8_8) {
            fw_lead_offset_q8_8 += FW_LEAD_STEP_Q8_8;
            // no overshoot past the allowance (2026-08-26 review fix): the step (9)
            // does not divide the cap (1820) or a mid-taper allowance, so an
            // unclamped increment landed above the allowance and the over-allowance
            // branch pulled it back — a permanent +-1-step limit cycle at ANY
            // binding allowance (mode 15 toggling 159/160 at full cap), and around
            // erps ~192 the pair straddled FW_LEAD_FREEZE_MIN_Q8_8, unfreezing the
            // Id-correction integrator on alternate ticks (partial F3 re-opening)
            if (fw_lead_offset_q8_8 > fw_allowance_q8_8)
                fw_lead_offset_q8_8 = fw_allowance_q8_8;
        } else if ((duty < FW_DUTY_LOW || fw_lead_offset_q8_8 < FW_LEAD_FREEZE_MIN_Q8_8)
                && fw_lead_offset_q8_8 > 0) {
            fw_lead_offset_q8_8 -= FW_LEAD_STEP_Q8_8;
            if (fw_lead_offset_q8_8 < 0) fw_lead_offset_q8_8 = 0;
        }
        // otherwise hold (equilibrium): duty in [FW_DUTY_LOW, FW_DUTY_TARGET) and/or
        // current within the margin band just under target, or sitting exactly at
        // the taper allowance; a sub-FREEZE_MIN residual decays to 0 instead so a
        // one-tick brush with FW_DUTY_TARGET can't leave a permanent crumb
        // (2026-08-23 review fix). Note: at the very bottom of the taper (erps
        // ~180-192, allowance < FREEZE_MIN) the offset dithers +-one step around
        // the allowance by design — bounded at ~1 mode-15 count, invisible.
    } else if (fw_lead_offset_q8_8 > 0) {
        // real disable (FW toggle off, or zeroed current target =
        // brake/error/level-0 — throttle is NOT a disable, Ivan 2026-08-26):
        // ramp down fast but not hard-zero (2026-08-23 smoothness fix — a hard
        // zero wiped up to 10° of lead in one 5 ms tick, jerk F1). Low speed no
        // longer disarms; it shrinks the taper allowance above instead.
        fw_lead_offset_q8_8 -= (FW_LEAD_DECAY_FACTOR * FW_LEAD_STEP_Q8_8);
        if (fw_lead_offset_q8_8 < 0) fw_lead_offset_q8_8 = 0;
    }

    // Total: build in int32 and publish with ONE store (2026-08-23 review fix).
    // The old uint16 sum wrapped when lead_corr_q8_8 was more negative than the
    // base angle (low speed, low current) and the cap then latched 45° of lead;
    // it also published in three steps while the PWM ISR (motor.c) reads the
    // value every cycle, so intermediate sums could be commutated with.
    int32_t i32_lead_total_q8_8 = (int32_t)ui16_lead_base_total_q8_8
        + lead_corr_q8_8 + fw_lead_offset_q8_8;
    if (i32_lead_total_q8_8 < 0)
        i32_lead_total_q8_8 = 0;
    if (i32_lead_total_q8_8 > (int32_t)LEAD_TOTAL_MAX_Q8_8)
        i32_lead_total_q8_8 = LEAD_TOTAL_MAX_Q8_8;
    ui16_lead_total_q8_8 = (uint16_t)i32_lead_total_q8_8;

}


// security checks in systick
// Timer / persistance 
static uint16_t t_phase_rms_persist = 0;
static uint16_t t_motor_rms_persist = 0;
static uint16_t t_idc_slow_persist = 0;
// Timer anti ramp up (avoid ramp up when soft error occured for some ms)
static uint16_t t_ramp_up_delay = 0; // compteur en ticks de SysTick (1 tick = 1 ms par exemple)
static bool duty_limit_active = false; // the battery-current overshoot cutback is a separate layer in update_duty_cycle()
static bool fault_phase_rms = false;
static bool fault_motor_rms = false;
static bool fault_Idc_slow = false;

void systick_security_checks(void){
    duty_limit_active = false; // reset the general flag
 
    // --- Phase RMS protection (sans sqrt) ---
    // find max of filtered values
    uint32_t ui32_Iphase_max2 = ui32_Iu_rms_2_filt;
    if(ui32_Iv_rms_2_filt > ui32_Iphase_max2) ui32_Iphase_max2 = ui32_Iv_rms_2_filt;
    if(ui32_Iw_rms_2_filt > ui32_Iphase_max2) ui32_Iphase_max2 = ui32_Iw_rms_2_filt;

    // Check on max of each phase rms
    if(ui32_Iphase_max2 > PHASE_RMS_WARN2) {
        t_phase_rms_persist++;
        if(t_phase_rms_persist > 20){
            t_phase_rms_persist--;
            fault_phase_rms = true;
            duty_limit_active = true;
            t_ramp_up_delay = RAMP_UP_DELAY_TICKS; // bloque le ramp-up
        } 
    } else t_phase_rms_persist = 0;

    // --- Motor RMS protection --- motor rms = sum of the 3 phase rms
    if(ui32_Imotor_rms_2_filt > IMOTOR_RMS_WARN2) {
        t_motor_rms_persist++;
        if(t_motor_rms_persist > 100) {
            t_motor_rms_persist--;
            fault_motor_rms = true;
            duty_limit_active = true;
            t_ramp_up_delay = RAMP_UP_DELAY_TICKS; // bloque le ramp-up
        }
    } else t_motor_rms_persist = 0;

    // Idc slow — the reading is ADC10 but IDC_SLOW_WARN is in 15-bit IDC units (like its
    // fast-trip sibling in motor.c, which compares the real 15-bit accumulator): scale the
    // reading up << 5 so both IDC_* thresholds keep one unit. Unscaled, uint8 <= 255 could
    // never exceed 5184 and this soft-derate branch had never executed (upstream bug,
    // found 2026-08-23). Now trips at 162 ADC10 counts = ~25.9 A sustained > 100 ticks.
    if( (((uint16_t) ui8_adc_battery_current_filtered) << 5) > IDC_SLOW_WARN) {
        t_idc_slow_persist++;
        if(t_idc_slow_persist > 100){
            t_idc_slow_persist--;
            fault_Idc_slow = true;
            duty_limit_active = true;
            t_ramp_up_delay = RAMP_UP_DELAY_TICKS; // bloque le ramp-up
        }
    } else t_idc_slow_persist = 0;

    // --- décrémente le timer anti-ramp-up si actif ---
    if(t_ramp_up_delay > 0) {
        t_ramp_up_delay--;
        if (t_ramp_up_delay == 0){ //reset the reasons
            fault_phase_rms = false;
            fault_motor_rms = false;
            fault_Idc_slow = false;
            duty_limit_active = false;         
        }
    }    
}


        /****************************************************************************/
// PWM duty_cycle controller:
// - limit battery undervolt
// - limit battery max current
// - limit motor max phase current
// - limit motor max ERPS
// - ramp up/down PWM duty_cycle and/or field weakening angle value

// check if to decrease, increase or maintain duty cycle
//note:
// ui8_adc_battery_current_filtered is calculated just here above
// ui16_adc_motor_phase_current_max = 135 per default for TSDZ2 (13A *100/16) *187/112 = battery_current convert to ADC10bits *and ratio between adc max for phase and for battery
//        is initiaded in void ebike_app_init(void) in ebyke_app.c


// every 25ms ebike_app_controller fills
//  - ui8_controller_adc_battery_current_target
//  - ui8_controller_duty_cycle_target // is usually filled with 255 (= 100%)
//  - ui8_controller_duty_cycle_ramp_up_inverse_step
//  - ui8_controller_duty_cycle_ramp_down_inverse_step
// Furthermore,  when ebyke_app_controller start pwm, g_duty_cycle is first set on 30 *256 (= 12%)

uint8_t ui8_controller_duty_cycle_ramp_down_inverse_step_prev= 0;
uint8_t ui8_controller_duty_cycle_ramp_up_inverse_step_prev= 0;
uint16_t ui16_controller_duty_cycle_ramp_up_step= 0;
uint16_t ui16_controller_duty_cycle_ramp_down_step= 0;
uint16_t ui16_fw_hall_counter_offset = 0;

uint32_t debug_duty_limit_active_cnt = 0;
uint32_t debug_overshoot_cut_cnt = 0;   // ms the overshoot cutback acted (debugger / host sim only)
// Cap the overshoot cutback measures against: follows a cap rise at once, a cap drop by one ADC10 step
// (0.16 A) per ms, slower than the normal ramp-down brings the current down. So a deliberate cap drop
// under load (street toggle, watt-limit change) keeps today's ramp onto the new cap instead of a 1/8
// cut that overshoots far below it (code review 2026-11-12); on a regrip the cap is steady and this is
// the cap itself. The E07 check in ebike_app.c reads it too, so the E07 threshold comes down with it
// on a cap drop (2026-11-14). Updated every ms after the hard-trip / soft-limit returns below, as for the
// cutback: while those hold, the duty is being forced down and the E07 line stays at its value (never
// above the pre-drop line). Keep this update running every ms - the E07 line depends on it.
volatile uint8_t ui8_overshoot_ref_cap = 0;

void update_duty_cycle(void){
    // update ramp steps when they change
    if (ui8_controller_duty_cycle_ramp_up_inverse_step_prev != ui8_controller_duty_cycle_ramp_up_inverse_step) {
        if (ui8_controller_duty_cycle_ramp_up_inverse_step == 0) ui8_controller_duty_cycle_ramp_up_inverse_step = 10;  // éviter division par zéro
        ui16_controller_duty_cycle_ramp_up_step = ((((uint32_t)PWM_CYCLES_SECOND)/1000) << 8) / ui8_controller_duty_cycle_ramp_up_inverse_step;
        ui8_controller_duty_cycle_ramp_up_inverse_step_prev = ui8_controller_duty_cycle_ramp_up_inverse_step;
    }
    
    if (ui8_controller_duty_cycle_ramp_down_inverse_step_prev != ui8_controller_duty_cycle_ramp_down_inverse_step) {
        if (ui8_controller_duty_cycle_ramp_down_inverse_step == 0) ui8_controller_duty_cycle_ramp_down_inverse_step = 10;  // éviter division par zéro
        ui16_controller_duty_cycle_ramp_down_step = ((((uint32_t)PWM_CYCLES_SECOND)/1000) << 8) / ui8_controller_duty_cycle_ramp_down_inverse_step;
        ui8_controller_duty_cycle_ramp_down_inverse_step_prev = ui8_controller_duty_cycle_ramp_down_inverse_step;
    }

    // --- Application duty en fonction protection ---
    if(fault_phase_current_peak || fault_idc_fast) {
        ui16_g_duty_cycle = 0;
        return;
    }
    if(duty_limit_active) {
        ui16_g_duty_cycle -= ui16_g_duty_cycle >> 3 ; // reduce duty_cycle by 1/8
        debug_duty_limit_active_cnt++;
        return;
    }

    // Overshoot cutback (2026-11-12, E07 on wheel slip -> regrip; sizing at BATTERY_CURRENT_OVERSHOOT_*
    // in main.h): on a regrip the rotor is dragged back to ground speed while the duty is still high and
    // the current rises faster than the fixed-step ramp-down below can follow, past the recoverable layer
    // above, to an E07 latch. While the raw sample AND the 64-sample average are over their lines above
    // the battery CAP, take 1/8 of the duty off each ms; the normal ramp-down then runs too (the current
    // is above every target, which never exceeds the cap). The raw sample makes it fast enough, the
    // average keeps a lone noisy sample from cutting. Reference = the cap, not the target, so a throttle
    // release or pedal stop keeps today's ramp-down. No ramp-up block, no latch, no error.
    uint8_t ui8_ref_cap = ui8_overshoot_ref_cap;   // one load of the volatile, one store
    if (ui8_adc_battery_current_max >= ui8_ref_cap) ui8_ref_cap = ui8_adc_battery_current_max;
    else ui8_ref_cap--;
    ui8_overshoot_ref_cap = ui8_ref_cap;
    if (((uint16_t)(ui32_adc_battery_current_15b >> 5)
                > ((uint16_t) ui8_ref_cap + BATTERY_CURRENT_OVERSHOOT_CUT_ADC))
            && ((uint16_t) ui8_adc_battery_current_filtered
                > ((uint16_t) ui8_ref_cap + BATTERY_CURRENT_OVERSHOOT_CONFIRM_ADC))) {
        ui16_g_duty_cycle -= ui16_g_duty_cycle >> 3;
        debug_overshoot_cut_cnt++;
    }

    if ((ui8_controller_duty_cycle_target < (ui16_g_duty_cycle >> 8))                     // requested duty cycle is lower than actual
            || (ui8_controller_adc_battery_current_target < ui8_adc_battery_current_filtered)  // requested current is lower than actual
            || (ui16_adc_motor_phase_current >  ui16_adc_motor_phase_current_max)               // motor phase is to high
    //      || (ui16_hall_counter_total < (HALL_COUNTER_FREQ / MOTOR_OVER_SPEED_ERPS))        // Erps is to high
            || (ui16_adc_voltage < ui16_adc_voltage_cut_off)                                  // voltage is to low
            || (ui8_brake_state)
            ) {                                                           // brake is ON
        // Old FW hall counter ramp-down — no longer used, FW is handled in update_lead_angle()
        // if (ui16_fw_hall_counter_offset > 0) {
        //     if(ui16_fw_hall_counter_offset > ui16_controller_duty_cycle_ramp_down_step){
        //         ui16_fw_hall_counter_offset -= ui16_controller_duty_cycle_ramp_down_step;
        //     } else {
        //         ui16_fw_hall_counter_offset = 0;
        //     }
        // } else {
            if (ui16_g_duty_cycle > ui16_controller_duty_cycle_ramp_down_step) {
                    ui16_g_duty_cycle  -= ui16_controller_duty_cycle_ramp_down_step;
            } else {
                ui16_g_duty_cycle = 0;
            }
        // }
    } else if(t_ramp_up_delay == 0) { // ramp up but only if not delayed due to a security check
        if ((ui8_controller_duty_cycle_target > (ui16_g_duty_cycle >> 8))                     // requested duty cycle is higher than actual
                && (ui8_controller_adc_battery_current_target > ui8_adc_battery_current_filtered)) { //Requested current is higher than actual
            uint32_t temp_duty = ui16_g_duty_cycle + ui16_controller_duty_cycle_ramp_up_step;
            // increment duty cycle
            if (temp_duty < (PWM_DUTY_CYCLE_STARTUP << 8)) {
                temp_duty = PWM_DUTY_CYCLE_STARTUP << 8;
            }	
            else if (temp_duty > ((uint32_t)ui8_pwm_duty_cycle_max << 8)) {
                temp_duty = ((uint32_t)ui8_pwm_duty_cycle_max << 8);
            }
            ui16_g_duty_cycle = temp_duty;
        }
        // Old FW hall counter offset — replaced by lead angle FW in update_lead_angle()
        // else if ((ui8_field_weakening_enabled) && (ui16_g_duty_cycle == (ui8_pwm_duty_cycle_max << 8))) {
        //     uint32_t temp_fw = ui16_fw_hall_counter_offset + ui16_controller_duty_cycle_ramp_up_step;
        //     if (temp_fw > (ui8_fw_hall_counter_offset_max << 8)) {
        //         temp_fw = (ui8_fw_hall_counter_offset_max << 8);
        //     }
        //     ui16_fw_hall_counter_offset = temp_fw;
        // }
    }    
}

