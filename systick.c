#include "main.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "motor.h"
#include "ebike_app.h"
#include "common.h"
#include "adc.h"
#include <math.h>
#include "systick.h"
#if DIAG_BUILD
#include "lead_trim.h"
#if DIAG_BUILD && defined(__arm__)     // not in the host harnesses (tools/), which compile this file whole
#include "diag.h"
#include "diag_ride.h"
#include "diag_peak.h"
extern diag_peak_t diag_peak;
#if DIAG_BUILD && DIAG_FV
#include "foc_fv.h"                         // M46: fv_tick / fv_pass / fv (the sequencer: foc_fv.c)
#endif
#if DIAG_BUILD && TQ_WAVE_REC
#include "rec_ring.h"                         // M48: the recordings' ring (rec_ring.c), fed below every ms
#include "rec_sample.h"                       // E4: a waiting card's trigger, in the 200 Hz pass
#if DIAG_REC_PWM
#include "rec_pwm.h"                          // image 3: recipe 6, PWM-RAW
#endif
#if DIAG_LOOP
#include "loop_hook.h"                        // L1 (557): the loop's shadow - its 1 kHz rules and loop_obs's publish
#endif
static uint8_t tqrec_ev;                    // M48: this ms's PAS events (TQREC_EV_*)
#endif
#endif
#endif
#ifndef DIAG_FOC_ACTOR                 // (diag.h; the host harnesses in tools/ compile this file whole without it: the actor as
#define DIAG_FOC_ACTOR  DIAG_FOC_ACT   //  DIAG_FOC_ACT says, as before L1 item 3)
#endif
#if DIAG_FOC_ACT
static void foc_rec_tick(void);         // what takes the duty down, and (stand variant) the regulator's record: further down
static void foc_rec_cut(uint8_t flags);
#endif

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
#if TQ_PED_REC
// M37 commit 2 (reg-rel-limit-rec only): the ms of the last FORWARD crank edge, for the pedal leg's record (tq_lim.h
// tq_ped_t). Its name sorts after every other object: at the end of .bss, no RAM address of 377's moves
uint32_t z_zz_ped_edge;
#endif

#if DIAG_EFFORT
volatile uint32_t ui32_last_cadence_ms;     // the ms of the last forward crank edge (ebike_app.c's power_effort reads it)
#endif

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

static int32_t i32_pll_velocity_filt_q8_8X1024;     // (defined below with the lead angle: the trip service reads it)
#if DIAG_BUILD
typedef char phase_trip_vel_check[(PHASE_TRIP_VEL_PER_ERPS == LEAD_TRIM_VEL_PER_ERPS) ? 1 : -1];
#endif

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
#if !DIAG_EFFORT
    static uint32_t ui32_last_cadence_ms = 0;
#endif
    static uint32_t ui32_prev_cadence_tick_max = 0;          // pour détecter un vrai nouveau front
    static uint8_t ui8_pas_counter = 0; // counter to detect a full pedal rotation (after 20 valid transitions)

//  ========= only for documentation if we have to use pwm ticks
//static inline uint32_t read_ui32_pwm_ticks_atomic(void) {
//    uint32_t a,b;
//    do { a = ui32_pwm_ticks; b = ui32_pwm_ticks; } while (a != b);
//    return a;
//}
    ui32_ms_counter++;  // used to detect timeout
    #if defined(__arm__)
    phase_trip_service(i32_pll_velocity_filt_q8_8X1024);  // phase-current trip: count, block, latch, class (phase_trip.h)
    #if DIAG_BUILD && DIAG_START_SAFE
    extern void start_safe_belt(void);      // (motor.c; declared here: motor.h is included before diag.h in this file)
    start_safe_belt();                      // M44: slice U running with the flag 0 on two consecutive ticks -> stopped, counted
    #endif
    #endif
    #if DIAG_FOC_ACT
    foc_rec_tick();                         // the duty's "why down" flags; stand variant: a trip just counted goes into the regulator's record. Observe only
    #endif
    #if DIAG_BUILD && defined(__arm__) && DIAG_HALL_COUNT
    extern void hall_count_tick(void);      // (diag.c)
    hall_count_tick();                      // the hall events of this ms counted, observe only (hall_count.h)
    #endif
    #if DIAG_BUILD && defined(__arm__) && !DIAG_FV && !DIAG_SHADOW_OUT  // (M46: not in 457 - a recorder; its latch is then filled once by ISR1 and left)
    foc_shadow_tick();                      // FOC shadow: one sample per millisecond, observe only (foc_shadow.h)
    #endif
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
#if DIAG_BUILD && TQ_WAVE_REC
                tqrec_ev |= TQREC_EV_RESET;                     // M48: a back-pedal reset
#endif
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
#if DIAG_BUILD && TQ_WAVE_REC
                    tqrec_ev |= TQREC_EV_EDGE;              // M48: a reference edge
#endif
                    ui8_pas_counter++; // mstrens : increment the counter when the transition is valid           
                } else {
                    // when max timestamp changed (but not yet the timestamp of reference transition)
                    //  set the cadence to 7 RPM for immediate start if it was 0
                    if (ui16_cadence_sensor_ticks == 0) ui16_cadence_sensor_ticks = CADENCE_TICKS_STARTUP; // 7619
                }
            }
            ui32_last_cadence_ms = ui32_ms_counter;
#if TQ_PED_REC
            z_zz_ped_edge = ui32_ms_counter;       // M37 commit 2: a forward edge (the same moment the stop timeout restarts)
#endif
        }
    }

    // cadence TIMEOUTS ---------
    if ((ui32_ms_counter - ui32_last_cadence_ms) > (ui16_cadence_ticks_count_min_speed_adj)) { // adj =4270 at 4km/h ... 341 at 40 km/h
        ui16_cadence_sensor_ticks = 0; // reset cadence
        i8_prev_cadence_index = -1;
        i8_last_fwd_cadence_index = -1;
        ui32_prev_cadence_tick = 0;
        ui8_pas_new_transition = 0x80; // for mspider logic for torque sensor
#if DIAG_BUILD && TQ_WAVE_REC
        tqrec_ev |= TQREC_EV_RESET;                 // M48: the stop timeout's reset
#endif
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
#if DIAG_BUILD && TQ_WAVE_REC
    uint16_t ui16_tqrec_raw12 = XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_TORQUE_RESULT_REG ) & 0xFFF;    // M48: the 12 bits, read once
    uint16_t ui16_adc_torque_raw   = ui16_tqrec_raw12 >> 2;
#else
    uint16_t ui16_adc_torque_raw   = (XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_TORQUE_RESULT_REG ) & 0xFFF) >> 2; // torque gr0 ch7 result 7 in bg p2.2
#endif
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
        // M8b (2026-12-04, independent review F1): this estimate keeps the battery reading
        // WITHOUT the zero subtracted (battery_zero.h). It is the reading times 256 / duty;
        // 3 steps taken off the reading would be 26 steps at the start-up duty of 30 -
        // about 4 A of phase current that the start-up limiter (below: "motor phase is too
        // high") would no longer see. With the raw reading that limiter acts exactly as
        // before the zero was introduced.
        if (ui16_g_duty_cycle > (2<<8)) {
            ui16_adc_motor_phase_current = (uint16_t)((uint16_t)(((uint16_t)ui8_adc_battery_current_raw) << 8)) / (ui16_g_duty_cycle >> 8);
        } else {
            ui16_adc_motor_phase_current = (uint16_t)ui8_adc_battery_current_raw;
        }
    } else {
        ui16_adc_motor_phase_current = 0;
    }

    //     6) get brake state-
    ui8_brake_state = XMC_GPIO_GetInput(IN_BRAKE_PORT, IN_BRAKE_PIN) == 0; // Low level means that brake is on
#if DIAG_BUILD && TQ_WAVE_REC
    // M48: the recorder's ms (recording only: it reads, and writes its own ring)
    tqrec_tick(ui16_tqrec_raw12, tqrec_ev | ((uint32_t) ui8_brake_state << 2));
                                            // TQREC_EV_BRAKE 0x04 (ui8_brake_state is 0 / 1)
    tqrec_ev = 0;
#endif
        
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
    #if DIAG_BUILD && DIAG_FV
    fv_tick();              // M46 (X1): the app's duty 0 after it as well (a belt: update_duty_cycle holds it at 0 itself)
    #endif
    debug_rpm = pll_get_rpm();
    debug_erps = pll_get_erps();
    #if DIAG_BUILD && defined(__arm__)
    // peak-hold: updates allowed until the next tick (diag_peak.h). LAST in the tick (M12, second
    // independent review F4): the update exception has this tick's priority and waits for its
    // end, and it looks back only DIAG_PEAK_RING PWM cycles. Refilled at the start, the budget
    // was spent on the first samples of the tick, and a tick longer than that look-back (the FOC
    // shadow made it longer) lost them. Refilled here, the samples it admits are the ones right
    // before the update can run.
    #if !DIAG_LOOP                      // (L1: the peak-hold is out of the loop image)
    diag_peak.budget = diag_peak.refill;
    #endif
    #endif
         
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
// The table: motor speed in RPM and the base lead angle in degrees at that speed.
//          RPM:  0     500   1000  2000   3000   4000   4700   5500
//          deg:  0.0   4.0   8.0   14.0   19.0   23.0   25.0   27.0
// M6 (2026-12-04): the three tables below were filled at the first pass by
// init_lead_tables() with float arithmetic, which linked the single-precision library
// (about 3.1 KB). They are now constants; the expressions are the ones init_lead_tables()
// used, folded by the compiler in the same single precision. Values (checked against the
// old code run on the host, tools/diag/lead_tables_check.c):
//   velocity 0 2237 4474 8948 13422 17896 21028 24607 - lead 0 728 1456 2549 3459 4187 4551 4915
#define LEAD_TAB_VEL(rpm)   ((uint16_t)((rpm) * HALL_VELOCITY_RATIO + 0.5f))
#define LEAD_TAB_INV(rpm_a, rpm_b)  (Q30_SCALE / (uint32_t)(LEAD_TAB_VEL(rpm_b) - LEAD_TAB_VEL(rpm_a)))
#define SPEED_TAB_SIZE 8
static const uint16_t velocity_tab[SPEED_TAB_SIZE] = {
    LEAD_TAB_VEL(0), LEAD_TAB_VEL(500), LEAD_TAB_VEL(1000), LEAD_TAB_VEL(2000),
    LEAD_TAB_VEL(3000), LEAD_TAB_VEL(4000), LEAD_TAB_VEL(4700), LEAD_TAB_VEL(5500) };
static const uint16_t lead_base_q8_8[SPEED_TAB_SIZE] = {
    DEG_TO_Q8_8(0.0f), DEG_TO_Q8_8(4.0f), DEG_TO_Q8_8(8.0f), DEG_TO_Q8_8(14.0f),
    DEG_TO_Q8_8(19.0f), DEG_TO_Q8_8(23.0f), DEG_TO_Q8_8(25.0f), DEG_TO_Q8_8(27.0f) };
static const uint32_t inv_delta_velocity_q30[SPEED_TAB_SIZE - 1] = {
    LEAD_TAB_INV(0, 500), LEAD_TAB_INV(500, 1000), LEAD_TAB_INV(1000, 2000), LEAD_TAB_INV(2000, 3000),
    LEAD_TAB_INV(3000, 4000), LEAD_TAB_INV(4000, 4700), LEAD_TAB_INV(4700, 5500) };
#define hall_low_speed_threshold    ((uint32_t)(LOW_SPEED_RPM * HALL_VELOCITY_RATIO + 0.5f))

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


#if DIAG_BUILD
// ---------------------------------------------------
#if DIAG_FOC_ACT
#include "foc_act.h"
#if DIAG_FOC_ACTOR
foc_act_t foc_act;                      // RAM, address from the map: what the hub reads and writes
#else
// L1 (557): the regulator is out; its start rule's code is kept for R (foc_rel_gate) and the reply's R_ON, its frame is
// the constant the regulator set at its first pass (foc_act.c), its state IDLE and its angle 0 for the trip log
static uint8_t foc_start_code;          // FOC_ACT_START_*: NONE in the first second, then ARMED or RESTART
#endif
extern uint16_t ui16_motor_speed_erps;  // ebike_app.c
extern uint16_t ui16_battery_voltage_filtered_x1000;
extern uint8_t ui8_pedal_cadence_RPM_previous;  // ebike_app.c (M19g trip log: read only)
extern uint16_t ui16_adc_throttle;              // ebike_app.c (M19g trip log: read only)
typedef char foc_act_slew_check[(FOC_ACT_SLEW_START == LEAD_STEP_MAX_Q8_8) ? 1 : -1];
typedef char foc_act_give_check[(FOC_ACT_GIVE_Q8_8 == FW_LEAD_STEP_Q8_8) ? 1 : -1];     // give-back at field weakening's step
#if FOC_ACT_RIDE
// the reg images' bounds are +-9 deg (M18e): what lead_trim_corridor() gives for 9 deg, and inside the total's own limit
typedef char foc_act_ride_check[((FOC_ACT_HARD_HI_Q8_8 == 1638) && (FOC_ACT_HARD_LO_Q8_8 == -1638)
                                 && (FOC_ACT_HARD_HI_DEG == 9) && (FOC_ACT_HARD_LO_DEG == -9)) ? 1 : -1];
// M19f: the start rule (foc_act.c) compares the status bits of RSTSTAT only
typedef char foc_act_rststat_check[(FOC_ACT_START_RSTSTAT_MASK == SCU_RESET_RSTSTAT_RSTSTAT_Msk) ? 1 : -1];
// the regulator page's "at the ceiling" (M19c) is field weakening's own condition for "more"
#include "foc_page.h"
typedef char foc_page_ceil_check[((FOC_PAGE_CEIL_DUTY == FW_DUTY_TARGET) && (FOC_PAGE_CEIL_MARGIN == FW_ENABLE_CURRENT_MARGIN_ADC)) ? 1 : -1];
#endif
#if DIAG_FOC_ACTOR
foc_poll_t foc_poll;                    // RAM, address from the map: one row per 200 Hz pass for the hub's fast poll (foc_act.h)
#endif
// ---- the regulator's record (foc_rec.h, M17 item 1; the cells and counters: stand variant only): observe only
#include "foc_rec.h"
#if DIAG_L2_REC
#include "foc_l2.h"                         // M42: the L2 record (recording only)
extern l2_t l2_ram;                         // diag.c, in the NOLOAD section .l2_ram
#if DIAG_FV
#include "foc_fv.h"                         // M46 (457, STAND ONLY): the fixed-vector step's sequencer (foc_fv.c)
extern volatile int32_t fv_in_iq, fv_in_id; // foc_fv.c: the pass's raw means, written below just before fv_pass
#endif
#endif
#if DIAG_L2H
#include "foc_l2h.h"                        // M42 image 2: the hall cure's counters (recording only)
extern l2h_t l2h_ram;                       // diag.c, in the NOLOAD section .l2_ram
#endif
#include "phase_trip.h"
// the record's cause tables cover the cause numbers exactly (M19f, review B3: a cause beyond is lost or counted as 13)
typedef char foc_rec_causes_check[((FOC_REC_EXITS == FOC_ACT_WHY_COUNT) && (FOC_REC_HOLDS == FOC_ACT_HOLD_COUNT)
                                   && (FOC_ACT_WHY_COUNT == FOC_ACT_WHY_LATCHED + 1u) && (FOC_ACT_HOLD_COUNT == FOC_ACT_HOLD_SPEED + 1u)) ? 1 : -1];
#if FOC_ACT_RIDE
typedef char foc_page_causes_check[((FOC_PAGE_EXITS == FOC_ACT_WHY_COUNT) && (FOC_PAGE_HOLDS == FOC_ACT_HOLD_COUNT)) ? 1 : -1];
typedef char foc_act_cut_fast_check[(FOC_ACT_TRIP_CUT_FAST == (FOC_REC_CUT_PHASE_RMS | FOC_REC_CUT_MOTOR_RMS | FOC_REC_CUT_BATT_SLOW
                                                              | FOC_REC_CUT_OVERSHOOT)) ? 1 : -1];
#endif
#if DIAG_FOC_REC
foc_rec_t foc_rec;                      // RAM, address from the map: the hub reads it and writes its cmd byte
// the stand probes of M19d (foc_rec.h). ACT ON THE DRIVE. (Its name places it: the linker lays the stand image's bytes out
// by section name, and "probe_rel" falls into the 3-byte hole behind lead_trim_pinned - the image has no other RAM.)
rel_probe_t probe_rel;
typedef char rel_probe_check[((REL_PROBE_RAMP_MIN == PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN) && (REL_PROBE_RAMP_MAX == PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT)
                              && (REL_PROBE_DUTY_MIN == FW_DUTY_LOW)) ? 1 : -1];
#endif
// what took the duty down lately (FOC_REC_CUT_*): noted by update_duty_cycle() every millisecond (one byte, ORed);
// taken out of that byte once per millisecond below and kept (a) since the last 200 Hz pass, for the poll row,
// (b) for 128 ... 256 ms in two halves, so that a trip finds what came before it
static uint8_t foc_cut_acc, foc_cut_pass, foc_cut_half, foc_cut_prev;
#if FOC_ACT_RIDE
static uint8_t foc_cut_trip, foc_cut_trips_seen;    // reg images (M19b): the flags at the last trip, for the regulator's record
#include "trip_log.h"
// reg images (M19g): the last 8 trips, saved with the ride record. Observe only. M25: the trip page's whole image in RAM -
// the log is its first 128 bytes (`trip_log`, an alias of the start: the code that adds trips is as before), the save
// fills the other 128 at the seal (diag_store.c) and writes the page with the ROM's page routine
trip_page_t trip_page_ram;
extern trip_log_t trip_log __attribute__((alias("trip_page_ram")));
static uint8_t trip_target_last, trip_target_before;    // the target at the last two 128 ms boundaries (trip_log.h)
#endif
#if FOC_REL_ON
// M22: the release regime R (foc_rel.h). One object; its address from the map (hub tools).
#include "foc_rel.h"
foc_rel_t foc_rel __attribute__((aligned(4)));     // (copied into the trip page at the seal: diag_store.c, M25)
typedef char foc_rel_const_check[((FOC_REL_FRAME_ERPS == FOC_ACT_FRAME_ERPS) && (FOC_REL_FRAME_MUL == FOC_ACT_FRAME_MUL)
    && (FOC_REL_START_ARMED == FOC_ACT_START_ARMED)
    && (FOC_REL_START_HUB == FOC_ACT_START_HUB) && (FOC_REL_START_RESTART == FOC_ACT_START_RESTART)
    && (FOC_REL_VEL_PER_ERPS == LEAD_TRIM_VEL_PER_ERPS)) ? 1 : -1];
#endif
#if FOC_ACT_RIDE
// M30 (M24 trimmed): the status bits of the periodic reply (diag.h; the contract's table is the text). Read only, from the
// main loop: single bytes the 200 Hz pass writes.
//   REG (bits 0-1): 3 = off by itself (a session latch, or a start after a reset that was not a power-on); 1 = armed
//     (mode byte 2, start ARMED or HUB; a temporary abort included); 0 otherwise (the first second, the hub wrote 0 or 1).
//     2 is reserved and never sent (up to 269: the brake-held start).
//   R_ON (bit 2): R compiled in, its session bit clear, start ARMED or HUB, the error state 0.
//   TRIPS (bits 3-5): phase-current trips since power-on, stopping at 7.
uint32_t foc_tx_status(void)
{
#if DIAG_FOC_ACTOR
    uint32_t start = foc_act.start;
    uint32_t armed = (start == FOC_ACT_START_ARMED) || (start == FOC_ACT_START_HUB);
    uint32_t b;
    if (foc_act.latch || (start == FOC_ACT_START_RESTART)) b = 3u;
    else b = (armed && (foc_act.mode == FOC_ACT_MODE_ACT)) ? 1u : 0u;
#else
    // L1 (557): REG is 0, the contract's value for an image without the regulator; R_ON and TRIPS as before
    uint32_t start = foc_start_code;
    uint32_t armed = (start == FOC_ACT_START_ARMED);
    uint32_t b = 0u;
#endif
#if FOC_REL_ON
    if (armed && !(foc_rel.flags & FOC_REL_F_SESSION_OFF) && (ui8_m_system_state == 0u)) b |= 4u;
#endif
    uint32_t t = phase_trip.count;
    return b | (((t < 7u) ? t : 7u) << 3);
}
#endif
#if TQ_LIM_ON
// M26 / M27: the torque axis's limit law (tq_lim.h): computed and counted in the 200 Hz pass after the release regime's;
// in mode 2 (M27) update_duty_cycle takes its step and field weakening's growth and the regulator's give-back wait while
// it acts at or over its level (M32; the hooks are marked "M27"). One object; its address from the map (hub tools). Off at power-on. In .bss (zero at power-on; not .data, which would move every .bss object - diag_sv,
// diag_wdt, ... - that the hub's tools read): the settings' start values are set by tq_lim_boot() from diag_boot()
#include "tq_lim.h"
tq_lim_t tq_lim __attribute__((aligned(4)));
uint8_t tq_lim_stall;                       // M29: the stall rule's time at 900 counts, s (tq_lim.h; read by ebike_app.c)
// M29 (S1, S2 of the hub's rulings): the stall rule's state (read and written by ebike_app.c's check_system) and mode 3's
// start value (a setting, 0 at power-on). Their names sort last: at the end of .bss, no RAM address moves
tq_stall_t z_tq_stall __attribute__((aligned(4)));
uint8_t z_tq_start3;
// M34 commit 2: the raised battery target at low cadence (tq_lim.h). z_tq_up = the setting, 0 at power-on (.bss) = off,
// any other byte = on, a byte over the link; z_tq_up_target = Power mode's raised target of this cycle (ebike_app.c only).
// Their names sort after z_tq_start3: they take the end of .bss's padding, no RAM address moves
#if !DIAG_PAIR_ONLY
uint8_t z_tq_up;
uint8_t z_tq_up_target;
#endif
#if DIAG_MATH_CHECK
#include "diag_math.h"
diag_math_t z_zmath __attribute__((aligned(4)));    // M35 part 3 (diag_math.c): last in .bss, after the z_tq_ objects
#endif
// M29 item 6: the graded phase-estimate ramp-down's record, DRY (tq_lim.h). Its name sorts after every other object, so
// the linker puts it at the end of .bss: no RAM address moves (the heap's spare bytes shrink by 16)
tq_grade_t z_tq_grade __attribute__((aligned(4)));
typedef char tq_grade_check[((TQ_GRADE_STEP_MAX == ((((uint32_t) PWM_CYCLES_SECOND) / 1000u) << 8) / PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN)
    && (sizeof(tq_grade_t) == 12u)) ? 1 : -1];
#if TQ_PED_REC
// M37 commit 2 (reg-rel-limit-rec only): the pedal leg's record (tq_lim.h tq_ped_t), saved in the trip page (form 0x33; M37 review M2: form 0x36, build 405).
// Its name sorts last (after z_zmath and z_tq_*): at the end of .bss, no RAM address of 377's moves
tq_ped_t z_zz_ped __attribute__((aligned(4)));
#endif
#if TQ_KSUM
#include "ksum.h"
// M37 commit 3 (reg-rel-limit-k only): the k sums (ksum.h), saved in the trip page (form 0x35; M37 commit 4: frozen by a display Save, diag.c). Its name sorts last
// (after z_zmath and z_tq_*): at the end of .bss, no RAM address of 369's moves
ksum_t z_zz_ksum __attribute__((aligned(8)));
typedef char ksum_const_check[((KSUM_REL_OUT == (FOC_REL_F_ZONE | FOC_REL_F_ACTIVE)) && (KSUM_TQ_ACT == TQ_LIM_F_ACT)) ? 1 : -1];
#endif
#define TQ_LIM_LEVEL_BOOT_650   650u    // M37: reg-rel-limit-650's power-on level, counts
#define TQ_LIM_START3_BOOT_PED  18u     // M41: reg-rel-limit-ped's mode-3 start value at power-on, duty steps
typedef char tq_lim_start3_boot_check[(TQ_LIM_START3_BOOT_PED <= TQ_LIM_START3_MAX) ? 1 : -1];
typedef char tq_lim_thr_fixed_check[(TQ_LIM_THR_FIXED == ((DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))) ? 1 : -1];   // M41: the lever's rule follows the variant
typedef char tq_lim_level_650_check[((TQ_LIM_LEVEL_BOOT_650 >= TQ_LIM_LEVEL_MIN) && (TQ_LIM_LEVEL_BOOT_650 <= TQ_LIM_LEVEL_MAX)) ? 1 : -1];
void tq_lim_boot(void)
{
    tq_lim.gain = TQ_LIM_GAIN_DEFAULT;
#if DIAG_TQ_BOOT == 3
    tq_lim.level = TQ_LIM_LEVEL_BOOT_650;   // M37, reg-rel-limit-650: the ceiling at 650 counts (inside 300 ... 900: checked
                                            // below), so that it binds in ordinary 514 ... 702-count pulls; the link may still
                                            // write any level 300 ... 900 (the bounds at the read are unchanged)
#else
    tq_lim.level = TQ_LIM_LEVEL_MAX;        // 900 counts (M27 hub ruling: start 900, setting 1; M30: reg-rel-limit-on's too, a
                                            // placeholder until the stand rules)
#endif
#if DIAG_TQ_BOOT == 1
    // M36, reg-rel-limit-rec: mode 1 (recording, never acting) from a POWER-ON reset only, by the same rule as limit-on's
    // mode 2; after any other reset mode 0. The path as limit-off's: nothing else differs from limit-off
    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_DRY;
    tq_lim.path = TQ_LIM_PATH_RAMP;
#elif (DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5)
    // M41, reg-rel-limit-ped (4) and its fallback reg-rel-limit-ped0 (5: start3 left at 0, .bss - no start value for a
    // pedalled start; review m1 of 409): MODE 3 from a POWER-ON reset only (after any other reset mode 0, as limit-on's mode 2):
    // Power mode's pedals act through the law (the level = min(demand, 900, 500 + 7 x erps)); the lever is mode 2's
    // ceiling (tq_lim.h TQ_LIM_THR_FIXED); the raise z_tq_up, where an image has it, stays 0; the pedals' start value start3 18
    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT_SCALED;
    tq_lim.path = TQ_LIM_PATH_FF;           //   path 2, as limit-on's
#if DIAG_TQ_BOOT == 4
    z_tq_start3 = TQ_LIM_START3_BOOT_PED;   //   the hub's ruling of 2026-12-08 (M41 point 6): the most the rule allows
#endif
#elif DIAG_TQ_BOOT
    // M30 (T3), reg-rel-limit-on (M37: and reg-rel-limit-650): acting from a POWER-ON reset only (review m30a m8); after any other reset (watchdog,
    // lockup, ...) mode 0 for that power-on, like the regulator (start RESTART). diag_boot read the reset reason first
    if ((diag_reset_reason & FOC_ACT_START_RSTSTAT_MASK) == FOC_ACT_START_POR) tq_lim.mode = TQ_LIM_MODE_ACT;
    tq_lim.path = TQ_LIM_PATH_FF;           //   path 2 (placeholder until the stand rules)
#else
    tq_lim.path = TQ_LIM_PATH_RAMP;         // M27: the agreed hook (reg-rel-limit-off: mode 0 at power-on, as before)
#endif
    tq_lim.ff_k = TQ_LIM_FF_K_DEFAULT;      // M27: the feed-forward's settings (used on path 2)
    tq_lim.ff_max = TQ_LIM_FF_MAX_DEFAULT;
    tq_lim.thr_half = TQ_LIM_THR_HALF_DEFAULT;  // M28: the lever's curve and rise (used in mode 3)
    tq_lim.thr_rise = TQ_LIM_THR_RISE_DEFAULT;
    tq_lim.start2 = TQ_LIM_START_TODAY;     // M29: mode 2's start value, today's at power-on
    tq_lim_stall = TQ_LIM_STALL_DEFAULT;    // M29: the stall rule's budget, 8 s at 900 counts (ebike_app.c)
    tq_lim.step = TQ_LIM_NO_LIMIT;
    tq_lim.since_bind = 255u;
}
typedef char tq_grade_base_check[((TQ_GRADE_BASE_ERPS == FOC_REL_ERPS_MIN) && (TQ_GRADE_BASE_VEL == FOC_REL_ERPS_MIN * LEAD_TRIM_VEL_PER_ERPS)
                                  && (TQ_GRADE_REL_FLAGS == (FOC_REL_F_ZONE | FOC_REL_F_ACTIVE))) ? 1 : -1];   // M31b: one edge with R
typedef char tq_lim_const_check[(TQ_LIM_REL_OUT == (FOC_REL_F_ZONE | FOC_REL_F_ACTIVE)) ? 1 : -1];
typedef char tq_lim_start_check[(TQ_LIM_START_TODAY == PWM_DUTY_CYCLE_STARTUP) ? 1 : -1];     // M29
uint8_t ebike_app_riding_mode(void);        // ebike_app.c (reg-rel)
// riding modes 1 ... 5 only (not cruise, walk, calibration, chain lube; the testing mode excluded): calibration and
// testing can hand over a duty target equal to the maximum (agreement, correction 3). The pass's gate, and (M29, the hub's
// ruling m6) where the start values of modes 2 and 3 apply
static inline uint32_t tq_lim_mode_ok(void)
{
    uint32_t rm = ebike_app_riding_mode();
    return (ui8_test_mode_flag == NORMAL_RUNNING_MODE) && (rm >= POWER_ASSIST_MODE) && (rm <= HYBRID_ASSIST_MODE);
}
extern uint8_t ui8_throttle_min, ui8_throttle_max;     // ebike_app.c (reg-rel, M28): the lever's settings, read only
extern uint16_t ui16_controller_duty_cycle_ramp_up_step;      // (defined further down, with the duty controller)
static uint8_t tq_lim_fresh;                // the pass's fresh flag (lead_trim_fresh), noted by update_lead_angle
#if DIAG_CATCH_UP
// image 1: the catch-up's ramp. ebike_app.c says each 25 ms up to what speed it may act (0: not); the 200 Hz pass looks at
// the motor: under it, not slowing, and within an eighth of the fastest it has been since the cranks allowed it: a motor a
// kerb stops reads under that, then 0 for good (pll_get_erps: 0 under 20 erps), and 0 after 0 is not slowing
uint16_t ui16_controller_catch_up_erps;
static uint8_t catch_up_on;
static void catch_up_pass(void)
{
    static uint16_t last, top;
    uint16_t erps = pll_get_erps(), up_to = ui16_controller_catch_up_erps;
    if (!up_to || (erps > top)) top = up_to ? erps : 0u;
    catch_up_on = (erps < up_to) && (erps >= last) && (erps >= (top - (top >> 3)));
    last = erps;
}
#define DUTY_UP_STEP_MAX        ((((uint32_t) PWM_CYCLES_SECOND / 1000u) << 8) / PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN)
// the ramp-up in force, 1/256 of duty a ms: for the duty and for the law that judges it
static inline uint16_t duty_up_step(void) { return catch_up_on ? DUTY_UP_STEP_MAX : ui16_controller_duty_cycle_ramp_up_step; }
#else
#define duty_up_step()          ui16_controller_duty_cycle_ramp_up_step
#endif
static uint8_t tq_lim_spd_prev;             // M27: the filtered speed of the last pass, clamped to 255 (the record's fall)
uint8_t tq_lim_thr_cmd;                     // M28: bit 0: the ADC lever set the battery target in the last cycle (written
                                            // by ebike_app.c only; bit 1 its working copy)
uint16_t tq_ped_dem;                        // M34: the pedals' demand, counts (tq_lim.h): ebike_app.c's Power mode writes it
                                            // once per 25 ms cycle, 0 in every other mode; read by the pass and the start
// one pass, out of line: update_lead_angle gains only the note above and this call, both without changing its registers
// much (no local kept alive to the end of the function). The filtered speed is R's (rin.erps_f): the same global, the
// same division
static void __attribute__((noinline)) tq_lim_pass(void)
{
    uint32_t fresh = tq_lim_fresh;
    uint32_t erps_f = (uint32_t) clamp32(i32_pll_velocity_filt_q8_8X1024 / LEAD_TRIM_VEL_PER_ERPS, 0, 65535);
    tq_lim_in_t in;
#if DIAG_CATCH_UP
    catch_up_pass();
#endif
    in.id = lead_trim_obs.id_corr;
    in.iq = lead_trim_obs.iq_corr;
    in.erps = ui16_motor_speed_erps;
    in.erps_f = (uint16_t) erps_f;
    in.up_step = duty_up_step();
    in.fresh = (uint8_t) fresh;
    in.enabled = ui8_motor_enabled;
    in.brake = ui8_brake_state;
    in.duty_top = (ui8_controller_duty_cycle_target == ui8_pwm_duty_cycle_max);
    in.mode_ok = (uint8_t) tq_lim_mode_ok();    // (tq_lim_mode_ok, above)
    in.rel_flags = foc_rel.flags;
    in.trips = phase_trip.count;
    in.spd_prev = tq_lim_spd_prev;
    in.thr_cmd = tq_lim_thr_cmd & 1u;           // M28: the lever (mode 3)
    in.thr_raw = ui16_adc_throttle;
    in.thr_lo = ui8_throttle_min;
    in.thr_hi = ui8_throttle_max;
    in.ped_dem = tq_ped_dem;                    // M34
    tq_lim_spd_prev = (uint8_t) ((erps_f > 255u) ? 255u : erps_f);
    // M30 (T3): the latch (tq_lim.h) - once set, mode 0 for the power-on whatever the link writes
    if (z_tq_grade.tq_latch) tq_lim.mode = TQ_LIM_MODE_LATCHED;   // (M49: 373's law with LATCH373, else mode 0)
    uint32_t mode = tq_lim_mode(&tq_lim);
    uint8_t bind_trips = tq_lim.trips_bind;
    tq_lim_step(&tq_lim, &in);
#if TQ_PED_REC
    tq_ped_step(&z_zz_ped, &tq_lim, &in, mode, ui32_ms_counter, z_zz_ped_edge, ui16_cadence_sensor_ticks);  // M37 commit 2
#endif
#if TQ_KSUM
    {   // M37 commit 3: the k sums (ksum.h), after the law's pass (its ACT flag); observe only
        ksum_in_t ki;
        ki.id = in.id;
        ki.iq = in.iq;
        ki.erps = in.erps;
        ki.volt = ui16_adc_voltage;
        ki.batt = ui8_adc_battery_current_filtered;
        ki.target = ui8_controller_adc_battery_current_target;
        ki.enabled = in.enabled;
        ki.fresh = in.fresh;
        ki.rel_flags = in.rel_flags;
        ki.tq_flags = tq_lim.flags;
        ksum_step(&z_zz_ksum, &ki);
    }
#endif
#if DIAG_L2_REC
    {   // M42 R / A: the L2 record's pass (foc_l2.h), after the law's (its level in force); observe only
        l2_in_t li;
        li.iq = in.iq;
        li.id = in.id;
        li.fresh = in.fresh;
        li.erps = in.erps;
        li.enabled = in.enabled;
        li.brake = in.brake;
        li.target = ui8_controller_adc_battery_current_target;
        li.duty = (uint8_t) (ui16_g_duty_cycle >> 8);
        li.level = tq_lim.level_used;
        li.ms = ui32_ms_counter;
#if DIAG_FV
        if (fv.state == FV_IDLE)                // M46: the L2 pass does nothing while the fixed-vector test is not idle
#endif
        l2_pass(&l2_ram, &li);
    }
#endif
#if DIAG_L2H
    l2h_pass(&l2h_ram, ui8_controller_adc_battery_current_target);    // M42 image 2: "assist asked", for the counters
#endif
    uint32_t latch = tq_lim_latch(z_tq_grade.tq_latch, mode, tq_lim.trips_bind != bind_trips, tq_lim.trips_bind);
    if (latch) {
        z_tq_grade.tq_latch = (uint8_t) latch;
        tq_lim.mode = TQ_LIM_MODE_LATCHED;
    }
}
#endif
static void foc_rec_cut(uint8_t flags)
{
    foc_cut_acc |= flags;
}
static void foc_rec_tick(void)
{
#if FOC_ACT_RIDE
    uint8_t cut_before = (uint8_t) (foc_cut_half | foc_cut_prev);  // M19g: the window without this millisecond (trip_log.h)
#endif
    uint8_t now = foc_cut_acc;
    foc_cut_acc = 0;
#if DIAG_FOC_ACTOR
    foc_cut_pass |= now;                    // (the poll row's; L1: out with it)
#endif
    foc_cut_half |= now;
#if DIAG_FOC_REC
    static uint8_t trips_seen = 0;
    uint8_t trips = phase_trip.count;
    if (trips != trips_seen) {
        trips_seen = trips;
        foc_rec_trip(&foc_rec, (uint32_t) foc_cut_half | foc_cut_prev, foc_act.state);
    }
#endif
#if FOC_ACT_RIDE
    if (phase_trip.count != foc_cut_trips_seen) {   // (the same moment and the same flags as the stand image's record)
        foc_cut_trips_seen = phase_trip.count;
        foc_cut_trip = foc_cut_half | foc_cut_prev;
        // M19g: one entry of the trip log (trip_log.h); record only
        int32_t v = i32_pll_velocity_filt_q8_8X1024;
        trip_log_pack(trip_log_next(&trip_log), ui32_ms_counter, phase_trip.last[0], phase_trip.last[1],
                      (v > 0) ? ((uint32_t) v / LEAD_TRIM_VEL_PER_ERPS) : 0u,
                      ui8_controller_adc_battery_current_target, trip_target_before, ui16_adc_throttle, cut_before,
#if DIAG_FOC_ACTOR
                      ui8_pedal_cadence_RPM_previous != 0u, foc_act.state, foc_act.delta_q8_8);
#else
                      ui8_pedal_cadence_RPM_previous != 0u, FOC_ACT_STATE_IDLE, 0);     // (L1: no regulator)
#endif
    }
#endif
    if ((ui32_ms_counter & 127u) == 0u) {
#if FOC_ACT_RIDE
        trip_target_before = trip_target_last;      // M19g: the target where the window foc_cut_prev covers began
        trip_target_last = ui8_controller_adc_battery_current_target;
#endif
        foc_cut_prev = foc_cut_half;
        foc_cut_half = 0;
    }
}
#endif
#if DIAG_BUILD && defined(__arm__)   // (the host harnesses have a stub of diag_ride.h)
typedef char diag_ride_duty_stop_check[(DIAG_RIDE_DUTY_STOP == LEAD_TRIM_DUTY_PIN_DEFAULT) ? 1 : -1];   // one value, two headers
#endif
// Corrected lead trim (lead_trim.h): mode, envelope, rotation of the means.
// Runs once per 200 Hz pass, in SysTick context only.
// ---------------------------------------------------
// in .data in every variant (a start value of 0 would otherwise go to .bss), so that the
// byte and everything else in RAM have the same addresses in the ride, stand and trim builds
#if defined(__arm__)
__attribute__((section(".data.lead_trim_mode")))
#endif
volatile uint8_t lead_trim_mode = LEAD_TRIM_MODE_DEFAULT;
// the battery limit of mode 2 (lead_trim.h); pinned right behind the mode byte
#if defined(__arm__)
__attribute__((section(".data.lead_trim_mode_b")))
#endif
volatile uint8_t lead_trim_battery_max = LEAD_TRIM_BATTERY_DEFAULT;
// modes 3 and 4 (lead_trim.h); pinned right behind the two bytes above
#if defined(__arm__)
__attribute__((section(".data.lead_trim_mode_c")))
#endif
volatile lead_trim_cfg_t lead_trim_cfg = LEAD_TRIM_CFG_DEFAULT;
// (LEAD_TRIM_STEP_DEFAULT must equal LEAD_STEP_MAX_Q8_8: tools/lead_sim/trim_proof checks it - mode 3 set
// as mode 2 is bit-identical to mode 2)
lead_trim_obs_t lead_trim_obs;
extern uint16_t hall_pattern_error_counter;

// a limit of the corridor at this speed, 65536 = 360 deg: linear between the five points
static int32_t lead_trim_corridor(const volatile int8_t *deg, int32_t velocity, int32_t deg_min, int32_t deg_max)
{
    static const uint16_t erps[LEAD_TRIM_CORRIDOR_POINTS] = LEAD_TRIM_CORRIDOR_ERPS;
    int32_t d[LEAD_TRIM_CORRIDOR_POINTS];
    for (uint32_t i = 0; i < LEAD_TRIM_CORRIDOR_POINTS; i++) d[i] = clamp32(deg[i], deg_min, deg_max);
    uint32_t i = 0;
    while ((i < (LEAD_TRIM_CORRIDOR_POINTS - 2u)) && (velocity >= ((int32_t) erps[i + 1u] * LEAD_TRIM_VEL_PER_ERPS))) i++;
    int32_t v0 = (int32_t) erps[i] * LEAD_TRIM_VEL_PER_ERPS, v1 = (int32_t) erps[i + 1u] * LEAD_TRIM_VEL_PER_ERPS;
    velocity = clamp32(velocity, v0, v1);
    // degrees x (v1 - v0), then x 65536 / 360 (182.04) / (v1 - v0); 7 deg gives 1274 as MAX_LEAD_CORR_Q8_8
    return ((d[i] * (v1 - velocity) + d[i + 1u] * (velocity - v0)) * 18204) / (100 * (v1 - v0));
}

// the samples with a phase channel at a rail, for the two regulators: each compares it with the count it saw last
#if DIAG_RAIL_LATCH
#define DRIVE_RAILS()   rail_n      // ISR1's rail latch (diag.h): NOT the peak-hold, which loses samples
#else
#define DRIVE_RAILS()   (diag_peak.rail_count[0] + diag_peak.rail_count[1] + diag_peak.rail_count[2])
#endif
// a phase channel was at a rail since the last pass
#if defined(__arm__)
static uint8_t lead_trim_rail_seen(void)
{
    static uint32_t seen = 0;
    uint32_t n = DRIVE_RAILS();
    uint8_t r = (n != seen);
    seen = n;
    return r;
}
#else
extern uint8_t lead_trim_host_rail;     // set by the host harness
static uint8_t lead_trim_rail_seen(void) { return lead_trim_host_rail; }
#endif

// *id / *iq: the fresh 64-cycle means in the firmware frame (fresh = 0: no new mean this
// pass, both are 0). In mode 2 inside the envelope they are replaced by the means in the
// corrected frame. Returns non-zero when the correction has to ramp to zero this pass
// instead of following Id: 1 = mode 1 (always), 2 = modes 2, 3, 4 with a "why not" code
// (not while field weakening holds the correction).
static uint8_t lead_trim_prepare(int32_t *id, int32_t *iq, uint8_t fresh, int32_t velocity)
{
    static uint16_t hall_errors_seen = 0;
    static uint8_t engaged = 0;         // speed hysteresis
    static uint8_t latched = 0;         // LEAD_TRIM_WHY_HALL until the drive has been off
    static uint8_t holdoff = LEAD_TRIM_HOLDOFF_PASSES;
    static uint8_t battery_over = 0;    // above the battery limit, until LEAD_TRIM_BATTERY_HYST below it
    lead_trim_obs_t *o = &lead_trim_obs;

    uint8_t mode = lead_trim_mode;
    if (mode > LEAD_TRIM_MODE_MANUAL) mode = LEAD_TRIM_MODE_OFF;
#if DIAG_FOC_ACTOR
    // the Id regulator (foc_act.h; stand and reg variants): while its angle is applied or on its way back to 0
    // the trim is treated as mode 1 - its correction goes to 0 at the slew and stays there. After a session latch
    // (reg images; M19a) it stays in mode 1 for the rest of the power-on: table + field weakening, no trim and so
    // no trim correction frozen by field weakening at the voltage ceiling. (In the stand image latch is always 0.)
    if (foc_act.hold_trim || foc_act.latch) mode = LEAD_TRIM_MODE_OFF;
#endif

    o->seq++;                           // odd: being written
    if (fresh) {
        // turn by delta, then by the small speed term eps: (Id + j Iq) * exp(-j (delta + eps))
        int32_t d1 = ((*id * LEAD_TRIM_COS_DELTA_Q15) >> 15) + ((*iq * LEAD_TRIM_SIN_DELTA_Q15) >> 15);
        int32_t q1 = ((*iq * LEAD_TRIM_COS_DELTA_Q15) >> 15) - ((*id * LEAD_TRIM_SIN_DELTA_Q15) >> 15);
        int32_t eps = (velocity * LEAD_TRIM_EPS_MUL) >> LEAD_TRIM_EPS_SHIFT;
        o->eps_q15 = (int16_t) eps;
        o->id_corr = (int16_t) clamp32(d1 + ((q1 * eps) >> 15), -32767, 32767);
        o->iq_corr = (int16_t) clamp32(q1 - ((d1 * eps) >> 15), -32767, 32767);
    }
    int32_t idc = o->id_corr, iqc = o->iq_corr;
    int32_t abs_d = (idc < 0) ? -idc : idc, abs_q = (iqc < 0) ? -iqc : iqc;

    // may the corrected trim act? First reason that says no.
    uint8_t why = LEAD_TRIM_WHY_OK;
    uint16_t hall_errors = hall_pattern_error_counter;
    if (!ui8_motor_enabled) {
        why = LEAD_TRIM_WHY_DRIVE_OFF;
        latched = 0;                    // the run is over
        engaged = 0;
    } else if (fault_phase_current_peak || fault_idc_fast) {
        why = LEAD_TRIM_WHY_FAULT;
    } else if (ui8_brake_state) {
        why = LEAD_TRIM_WHY_BRAKE;
    } else if (ui8_controller_adc_battery_current_target == 0) {
        why = LEAD_TRIM_WHY_NO_TARGET;
    } else if (ui16_adc_voltage < ui16_adc_voltage_cut_off) {
        why = LEAD_TRIM_WHY_VOLTAGE_LOW;
    } else {
        if (velocity >= (LEAD_TRIM_ERPS_ENGAGE * LEAD_TRIM_VEL_PER_ERPS)) engaged = 1;
        else if (velocity < (LEAD_TRIM_ERPS_RELEASE * LEAD_TRIM_VEL_PER_ERPS)) engaged = 0;
        if (hall_errors != hall_errors_seen) {
            if (!latched) o->hall_latches++;
            latched = LEAD_TRIM_WHY_HALL;
        }
        uint8_t battery = ui8_adc_battery_current_filtered, battery_max = lead_trim_battery_max;
        if (battery > battery_max) battery_over = 1;
        else if (((uint16_t) battery + LEAD_TRIM_BATTERY_HYST) <= battery_max) battery_over = 0;
        // M5c (2026-12-04, stand results of build 17): no upper speed edge, no duty edge,
        // no exit for a field-weakening offset, no "implausible" latch - lead_trim.h says why.
        // Above 180 erps the corrected trim acts like the present one: same integrator,
        // same stop, and the same freeze while field weakening holds the angle (below).
        if (!engaged) why = LEAD_TRIM_WHY_SPEED_LOW;
        else if (battery_over) why = LEAD_TRIM_WHY_BATTERY;
        else if (latched) why = latched;
        else if ((abs_d < LEAD_TRIM_I_MIN_15B) && (abs_q < LEAD_TRIM_I_MIN_15B)
                 && ((uint32_t) (idc * idc + iqc * iqc) < (uint32_t) (LEAD_TRIM_I_MIN_15B * LEAD_TRIM_I_MIN_15B))) {
            why = LEAD_TRIM_WHY_CURRENT_LOW;
        } else if (iqc <= 0) {
            why = LEAD_TRIM_WHY_GENERATING;
        }
    }
    hall_errors_seen = hall_errors;
#if DIAG_FOC_ACTOR
    // the Id regulator (foc_act.h) has the trim in mode 1: the trim's hold-off starts when it is released
    if ((why != LEAD_TRIM_WHY_OK) || foc_act.hold_trim) {
#else
    if (why != LEAD_TRIM_WHY_OK) {
#endif
        holdoff = LEAD_TRIM_HOLDOFF_PASSES;
    } else if (holdoff) {
        holdoff--;
        why = LEAD_TRIM_WHY_HOLDOFF;
    }

    uint8_t ramp = 0, acting = 0;
    if (mode >= LEAD_TRIM_MODE_CORRECTED) {     // 2, 3 and 4: the same envelope and exits
        if (why != LEAD_TRIM_WHY_OK) {
            ramp = 2;                   // unless field weakening holds the correction (update_lead_angle)
        } else if (mode == LEAD_TRIM_MODE_MANUAL) {
            acting = 1;                 // the correction goes to the value set over the link (update_lead_angle)
        } else if (fresh) {
            *id = idc;
            *iq = iqc;
            acting = 1;
        }
    } else if (mode == LEAD_TRIM_MODE_OFF) {
        ramp = 1;
    }
    o->mode = mode;
    o->why = why;
    o->acting = ramp ? 2u : acting;
    return ramp;
}
#endif /* DIAG_BUILD */

// ---------------------------------------------------
// Boucle systick 1kHz
// ---------------------------------------------------
void update_lead_angle(void)
{
    tick_5ms++;
#if DIAG_LOOP && LOOP_CALLS
    loop_tick_ms();         // L1: the loop's rules every ms, a frame's ms included (they act on nothing; loop_hook.c)
    if (loop_isr.due) loop_pass();      // L1: the shadow's pass on ISR1's last stored set (the hub's ruling (A), 14:06)
#endif
#if DIAG_BUILD && TQ_WAVE_REC
#if DIAG_BUS_STOP
    // image 2, S (bus_rec.h): this ms's bus reading over the line stops the drive. Not in a frame's ms: the recorder's
    // dearest ms has no room (tqrec_cost.py, bound 200); a sampled card's recording leaves S one ms in five, the next sees.
    // A frame's ms (tick_5ms 1) is never the 200 Hz pass's: it returns at once, as it did below
    if ((tick_5ms == 1) && (tqrec.on == REC_RING_FRAMES)) {
        rec_frame();
        return;
    }
    diag_bus_stop_ms();
#else
    if ((tick_5ms == 1) && (tqrec.on == REC_RING_FRAMES)) rec_frame();     // the recordings: a frame, never in the trigger's ms (below)
#endif
#endif
    if (tick_5ms < 5)
        return; // update à 200 Hz
    tick_5ms = 0;
#if DIAG_BUILD && TQ_WAVE_REC
    if (rec_trig.on == REC_TRIG_WAITS) rec_pass();    // the recordings: a waiting card's trigger (it reads; nothing here uses it)
#if DIAG_REC_PWM
    if (tqrec.on == REC_RING_PWM) pw_pass();          // image 3: a PWM-RAW card's fire, after the trigger's pass (rec_pwm.h)
#endif
#if DIAG_LOOP && LOOP_CALLS
    if (!rec_frame_loop_skip()) loop_publish();       // L1: loop_obs for the next ms's frame (loop_hook.h: when)
#endif
#endif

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
#if DIAG_BUILD
    uint8_t lead_trim_fresh = (ui8_id_iq_counter == 0);
#if TQ_LIM_ON
    tq_lim_fresh = lead_trim_fresh;     // M26: for the torque law's pass (below, after R's)
#endif
#endif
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
#if DIAG_BUILD && DIAG_FV
        fv_in_id = Id_filt;     // M46: the raw means (the vector's frame: ISR1's Park uses the test's angle), before the
        fv_in_iq = Iq_filt;     // corrected trim's frame below; kept until the next fresh pair
#endif
    }
#if DIAG_BUILD && DIAG_FV
    fv_pass();                  // M46: the fixed-vector test's 5 ms pass (foc_fv.c): the token, the gate, the forced-off, the arm
#endif

#if DIAG_BUILD
    // corrected trim (lead_trim.h): in mode 2 the means below are the corrected-frame ones;
    // mode 0 passes through untouched
    uint8_t lead_trim_ramp = lead_trim_prepare(&Id_filt, &Iq_filt, lead_trim_fresh, pll_velocity_used);
    // the limits of the correction in force this pass, and the pinned-duty state (modes 3, 4: lead_trim.h, M9)
    int32_t lead_trim_lo = -(int32_t) MAX_LEAD_CORR_Q8_8, lead_trim_hi = (int32_t) MAX_LEAD_CORR_Q8_8;
    static uint8_t lead_trim_pinned = 0;
    if (lead_trim_obs.mode >= LEAD_TRIM_MODE_CORRIDOR) {
        lead_trim_hi = lead_trim_corridor(lead_trim_cfg.upper, pll_velocity_used, 0, LEAD_TRIM_UPPER_MAX_DEG);
        lead_trim_lo = lead_trim_corridor(lead_trim_cfg.lower, pll_velocity_used, LEAD_TRIM_LOWER_MIN_DEG, 0);
        uint8_t duty_now = (uint8_t) (ui16_g_duty_cycle >> 8), duty_pin = lead_trim_cfg.duty_pin;
        if (!(lead_trim_cfg.opts & LEAD_TRIM_OPT_PINNED) || (lead_trim_obs.mode != LEAD_TRIM_MODE_CORRIDOR)) lead_trim_pinned = 0;
        else if (duty_now >= duty_pin) lead_trim_pinned = 1;
        else if (((uint16_t) duty_now + LEAD_TRIM_DUTY_PIN_RELEASE) < duty_pin) lead_trim_pinned = 0;
    } else {
        lead_trim_pinned = 0;
    }
    lead_trim_obs.hold = LEAD_TRIM_HOLD_NONE;
#endif
#if DIAG_FOC_ACTOR
    {   // the Id regulator (foc_act.h; stand and reg variants): one pass
        static uint32_t rails_seen = 0;
        uint32_t rails = DRIVE_RAILS();
        foc_act_in_t act_in;
        act_in.id = lead_trim_obs.id_corr;
        act_in.iq = lead_trim_obs.iq_corr;
        act_in.erps = ui16_motor_speed_erps;
        act_in.hall_errors = hall_pattern_error_counter;
        // the corridor of the lead trim at this speed, its bytes limited to the regulator's compiled bounds
#if FOC_ACT_RIDE
        // reg variant (M18b): the regulator reads the trim's corridor bytes NO WIDER THAN THEIR COMPILED START VALUES,
        // so that nothing written over the link widens it beyond the compiled mode (narrower is taken). The trim's
        // own use of the bytes (above) is unchanged.
        static const int8_t ride_upper[LEAD_TRIM_CORRIDOR_POINTS] = LEAD_TRIM_UPPER_DEFAULT, ride_lower[LEAD_TRIM_CORRIDOR_POINTS] = LEAD_TRIM_LOWER_DEFAULT;
        volatile int8_t reg_upper[LEAD_TRIM_CORRIDOR_POINTS], reg_lower[LEAD_TRIM_CORRIDOR_POINTS];
        for (uint32_t i = 0; i < LEAD_TRIM_CORRIDOR_POINTS; i++) {
            int8_t u = lead_trim_cfg.upper[i], l = lead_trim_cfg.lower[i];
            reg_upper[i] = (u < ride_upper[i]) ? u : ride_upper[i];
            reg_lower[i] = (l > ride_lower[i]) ? l : ride_lower[i];
        }
        act_in.corr_lo = (int16_t) lead_trim_corridor(reg_lower, pll_velocity_used, FOC_ACT_HARD_LO_DEG, 0);
        act_in.corr_hi = (int16_t) lead_trim_corridor(reg_upper, pll_velocity_used, 0, FOC_ACT_HARD_HI_DEG);
#else
        act_in.corr_lo = (int16_t) lead_trim_corridor(lead_trim_cfg.lower, pll_velocity_used, FOC_ACT_HARD_LO_DEG, 0);
        act_in.corr_hi = (int16_t) lead_trim_corridor(lead_trim_cfg.upper, pll_velocity_used, 0, FOC_ACT_HARD_HI_DEG);
#endif
        act_in.fresh = lead_trim_fresh;
        act_in.trim_why = lead_trim_obs.why;
        act_in.battery = ui8_adc_battery_current_filtered;
        act_in.duty = (uint8_t) (ui16_g_duty_cycle >> 8);
        act_in.fw = (fw_lead_offset_q8_8 != 0);
        // field weakening's "more" condition (further down): duty at its target band, the reading a margin under its
        // target - WHETHER OR NOT field weakening is switched on at the display (M18b, review finding 2): the drive is
        // at its voltage limit with current to spare, so a negative angle is given back; with field weakening off
        // nothing else would take it back above the hold speed. The field-weakening offset itself grows as before.
        act_in.fw_wants = (ui8_controller_adc_battery_current_target > 0)
            && (act_in.duty >= FW_DUTY_TARGET)
            && (((uint16_t) ui8_adc_battery_current_filtered + FW_ENABLE_CURRENT_MARGIN_ADC) <= (uint16_t) ui8_controller_adc_battery_current_target)
#if FOC_REL_ON
            && (foc_rel.r_q8_8 == 0)            // reg-rel (M22): no give-back while R holds the angle down
#endif
#if TQ_LIM_ON
            && !tq_lim_holding(&tq_lim)         // M27 / M32: no give-back while the torque law is at or over its level (its last pass: acting, step <= 0)
#endif
            ;
        act_in.trip_ready = (phase_trip.state == PHASE_TRIP_READY);
        act_in.trip_count = phase_trip.count;
        act_in.rail = (rails != rails_seen);
        act_in.duty_pin = lead_trim_cfg.duty_pin;
        // the filtered speed (the corridor's), for the taper, the speed edge and the speed hold; the pack voltage for the edge
        act_in.erps_f = (uint16_t) clamp32(pll_velocity_used / LEAD_TRIM_VEL_PER_ERPS, 0, 65535);
        act_in.volt_mv = ui16_battery_voltage_filtered_x1000;
        rails_seen = rails;
#if FOC_ACT_RIDE
        {   // reg image (M18d, M30): armed one second after a power-on reset (foc_act.h), the brake held or not (M30); off
            // for a power-on that began with a reset other than a power-on (M19f: a watchdog or lockup reset does not
            // re-arm it). The rule: foc_act.c.
            static uint8_t start_passes = 0;
            act_in.start = (uint8_t) foc_act_start_rule(&start_passes, diag_reset_reason);
        }
        act_in.trip_cut = foc_cut_trip;
#else
        act_in.start = FOC_ACT_START_NONE;
        act_in.trip_cut = 0;
#endif
        act_in.trip_release = (phase_trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) ? 1u : 0u;
#if DIAG_FOC_REC
        uint32_t state_before = foc_act.state, abort_before = foc_act.abort;
#endif
        foc_act_step(&foc_act, &act_in);
#if DIAG_FOC_REC
        foc_rec_pass(&foc_rec, state_before, foc_act.state, foc_act.why, foc_act.hold, abort_before, foc_act.abort);
#endif
        // one row for the hub's fast poll (foc_poll_t, foc_act.h): observe only
        foc_poll_t *fp = &foc_poll;
        fp->seq++;                              // odd: being written
        fp->erps = act_in.erps;
        fp->erps_f = act_in.erps_f;
        fp->id = act_in.id;
        fp->iq = act_in.iq;
        fp->delta = foc_act.delta_q8_8;
        fp->wanted = foc_act.delta_wanted;
        fp->trim_corr = (int16_t) lead_corr_q8_8;      // (as left by the pass before: this pass moves it further down)
        fp->fw = (int16_t) fw_lead_offset_q8_8;
        fp->duty = act_in.duty;
        fp->reading = act_in.battery;
        fp->target = ui8_controller_adc_battery_current_target;
        fp->hold = foc_act.hold;
        fp->flags = foc_act.flags;
        fp->cut_now = foc_cut_pass;
        fp->cut_recent = (uint8_t) (foc_cut_pass | foc_cut_half | foc_cut_prev);
        fp->state = foc_act.state;
        fp->why = foc_act.why;
        fp->latch = foc_act.latch;
        fp->mech_reversals = foc_act.mech_reversals;
        fp->mech_max = foc_act.mech_max;
        fp->hunt_max = foc_act.hunt_max;
        foc_cut_pass = 0;
        fp->seq++;                              // even: consistent
    }
#endif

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
#if DIAG_BUILD
#if DIAG_FOC_ACTOR
        if ((lead_trim_obs.mode >= LEAD_TRIM_MODE_CORRECTED) || foc_act.hold_trim || foc_act.latch) {                             // (the regulator has the trim in mode 1, or
                                                // latched it there (M19a): no jump either)
#else
        if (lead_trim_obs.mode >= LEAD_TRIM_MODE_CORRECTED) {
#endif
            // modes 2, 3 and 4 (M12, second independent review N4; mode 2 since M13): the
            // correction can still be away from zero here - the ramp from the envelope's lower
            // speed takes 0.44 s for 7 deg and 0.6 s for 10 deg, and the filtered speed falls
            // through 50 ... 13 erps in 0.1 s when the speed reading drops to zero. It goes to
            // zero at the slew, as everywhere else: a correction other than zero then exists
            // at near-zero speed for 0.44 s at most (mode 2), 0.63 s (mode 3). Nothing reads
            // "the correction is zero" as a condition: it enters the total lead (limited to
            // 0 ... 45 deg below), the observation struct and the display's debug value only.
            // Modes 0 and 1 keep the jump (mode 0 is the daily firmware, unchanged).
            if (lead_corr_q8_8 > (int32_t) LEAD_STEP_MAX_Q8_8) lead_corr_q8_8 -= LEAD_STEP_MAX_Q8_8;
            else if (lead_corr_q8_8 < -(int32_t) LEAD_STEP_MAX_Q8_8) lead_corr_q8_8 += LEAD_STEP_MAX_Q8_8;
            else lead_corr_q8_8 = 0;
        } else
#endif
        lead_corr_q8_8 = 0;
        // FW never applies at low speed; also clears a stale offset across a
        // fault-disable/re-enable — motor_enable_pwm() does not touch it and
        // motor.c consumes the total unconditionally (2026-08-23 review fix)
        fw_lead_offset_q8_8 = 0;
#if DIAG_BUILD
    } else if ((lead_trim_ramp == 1u) || (lead_trim_ramp && (fw_lead_offset_q8_8 < FW_LEAD_FREEZE_MIN_Q8_8))) {
        // no trim (mode 1), or the corrected trim outside its envelope: the correction goes
        // to zero at the trim's own largest step - never a jump, and the present trim does
        // not take over. In mode 2 the field-weakening freeze below comes first (M8b,
        // independent review F3): at light load above 180 erps the "why" code flickers
        // ("current low", "generating") and the correction would be ramped away from where
        // field weakening found it, as it is NOT for the present trim.
        if (lead_corr_q8_8 > (int32_t) LEAD_STEP_MAX_Q8_8) lead_corr_q8_8 -= LEAD_STEP_MAX_Q8_8;
        else if (lead_corr_q8_8 < -(int32_t) LEAD_STEP_MAX_Q8_8) lead_corr_q8_8 += LEAD_STEP_MAX_Q8_8;
        else lead_corr_q8_8 = 0;
#endif
    } else if (fw_lead_offset_q8_8 >= FW_LEAD_FREEZE_MIN_Q8_8) {
#if DIAG_BUILD
        if (lead_trim_ramp) lead_trim_obs.acting = 0;   // held, not ramped
#endif
        // freeze the integrator while field weakening holds the angle past the
        // Id null (2026-08-23 smoothness fix): "correcting" toward Id=0 during
        // FW just winds the correction to -7° against the FW offset (F3); hold
        // the pre-FW optimum instead — it resumes once the offset decays below
        // FW_LEAD_FREEZE_MIN_Q8_8 (a sub-threshold residual is absorbed by the
        // integrator like any other disturbance)
#if DIAG_BUILD
    } else if ((lead_corr_q8_8 > lead_trim_hi) || (lead_corr_q8_8 < lead_trim_lo)) {
        // The correction is outside the limits in force: the corridor moved past it with the
        // speed (modes 3, 4), or the mode was changed with the correction beyond +-7 deg.
        // Brought in at the slew, never a step. Cannot happen while the mode stays 0, 1 or 2.
        if (lead_corr_q8_8 > lead_trim_hi) {
            lead_corr_q8_8 -= LEAD_STEP_MAX_Q8_8;
            if (lead_corr_q8_8 < lead_trim_hi) lead_corr_q8_8 = lead_trim_hi;
        } else {
            lead_corr_q8_8 += LEAD_STEP_MAX_Q8_8;
            if (lead_corr_q8_8 > lead_trim_lo) lead_corr_q8_8 = lead_trim_lo;
        }
        lead_trim_obs.hold = LEAD_TRIM_HOLD_OUTSIDE;
    } else if (lead_trim_obs.mode >= LEAD_TRIM_MODE_CORRIDOR) {
        // modes 3 and 4 (lead_trim.h, M9): the correction lives inside the corridor of this speed
        static uint8_t id_gt_iq_passes = 0;
        uint8_t opts = lead_trim_cfg.opts, hold = LEAD_TRIM_HOLD_NONE;
        if (lead_trim_fresh) {
            if ((abs_Id > abs_Iq) && (ui8_adc_battery_current_filtered >= LEAD_TRIM_HOLD_BATT_STEPS)) {
                if (id_gt_iq_passes < LEAD_TRIM_HOLD_PASSES) id_gt_iq_passes++;
            } else {
                id_gt_iq_passes = 0;
            }
        }
        if ((opts & LEAD_TRIM_OPT_RAIL) && lead_trim_rail_seen()) hold = LEAD_TRIM_HOLD_RAIL;
        else if ((opts & LEAD_TRIM_OPT_ID_GT_IQ) && (id_gt_iq_passes >= LEAD_TRIM_HOLD_PASSES)) hold = LEAD_TRIM_HOLD_ID_GT_IQ;
        int32_t before = lead_corr_q8_8;
        if (lead_trim_obs.mode == LEAD_TRIM_MODE_MANUAL) {
            // manual: to the wanted value inside the corridor, at the slew
            int32_t want = clamp32(((int32_t) lead_trim_cfg.manual_x10 * 18204) / 1000, lead_trim_lo, lead_trim_hi);
            lead_corr_q8_8 = before + clamp32(want - before, -(int32_t) LEAD_STEP_MAX_Q8_8, (int32_t) LEAD_STEP_MAX_Q8_8);
        } else if (hold == LEAD_TRIM_HOLD_NONE) {
            if (Id_effective != 0) {
                int32_t den = abs_Iq, floor_15b = (int32_t) lead_trim_cfg.iq_floor_x8 * 64;     // x 8 counts -> count x 8 units
                if (den < floor_15b) den = floor_15b;
                int32_t step_max = clamp32(lead_trim_cfg.step_max, LEAD_STEP_MIN_Q8_8, LEAD_TRIM_STEP_LIMIT);
                int32_t step = (((abs(Id_effective) << 15) / den) * clamp32(lead_trim_cfg.step_gain, 0, LEAD_TRIM_STEP_LIMIT)) >> 15;
                step = clamp32(step, LEAD_STEP_MIN_Q8_8, step_max);
                if (Id_effective > 0) lead_corr_q8_8 += step;
                else if (!lead_trim_pinned) lead_corr_q8_8 -= step;     // pinned duty: no negative-going step
            }
            // pinned duty: a correction below -7 deg comes up to it at the slew (that is this
            // pass's whole movement, whatever the integrator wanted)
            if (lead_trim_pinned && (before < -(int32_t) MAX_LEAD_CORR_Q8_8)) {
                lead_corr_q8_8 = before + (int32_t) LEAD_STEP_MAX_Q8_8;
                if (lead_corr_q8_8 > -(int32_t) MAX_LEAD_CORR_Q8_8) lead_corr_q8_8 = -(int32_t) MAX_LEAD_CORR_Q8_8;
            }
            lead_corr_q8_8 = clamp32(lead_corr_q8_8, lead_trim_lo, lead_trim_hi);
        }
        lead_trim_obs.hold = hold;
#endif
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
#if DIAG_BUILD
    {   // observability (lead_trim.h); closes the write that lead_trim_prepare() opened
        static uint8_t at_stop_passes = 0;
        if ((lead_corr_q8_8 >= lead_trim_hi) || (lead_corr_q8_8 <= lead_trim_lo)) {
            if (at_stop_passes < LEAD_TRIM_AT_STOP_PASSES) at_stop_passes++;
        } else {
            at_stop_passes = 0;
        }
        lead_trim_obs.at_stop = (at_stop_passes >= LEAD_TRIM_AT_STOP_PASSES);
        lead_trim_obs.corr_q8_8 = (int16_t) lead_corr_q8_8;
        lead_trim_obs.limit_lo = (int16_t) lead_trim_lo;
        lead_trim_obs.limit_hi = (int16_t) lead_trim_hi;
        lead_trim_obs.pinned = lead_trim_pinned;
        lead_trim_obs.seq++;            // even: consistent
#if defined(__arm__) && !DIAG_FV    // not in the host harnesses, which compile this file whole; M46: not in 457 (a recorder)
        // ride summary (diag_ride.h): one observe-only step per 200 Hz pass
        diag_ride_tick(lead_trim_fresh, (uint8_t) (
              ((fw_lead_offset_q8_8 >= FW_LEAD_FREEZE_MIN_Q8_8) ? DIAG_RIDE_F_FW_FREEZE : 0)
            | ((lead_corr_q8_8 >= lead_trim_hi) ? DIAG_RIDE_F_STOP_POS : 0)
            | ((lead_corr_q8_8 <= lead_trim_lo) ? DIAG_RIDE_F_STOP_NEG : 0)
            | (lead_trim_pinned ? DIAG_RIDE_F_PINNED : 0)));
#endif
    }
#endif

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
#if DIAG_FOC_REC
    {   // stand probe (2) of M19d (foc_rec.h): a negative lead offset at full duty above 250 erps. ACTS ON THE DRIVE
        int32_t want = probe_rel.lead_deg, off = probe_rel.lead_qd;
        if (want > 0) want = 0;
        if (want < REL_PROBE_LEAD_MIN_DEG) want = REL_PROBE_LEAD_MIN_DEG;
        if (!(ui8_motor_enabled && (ui8_controller_adc_battery_current_target > 0) && !ui8_brake_state
              && ((ui16_g_duty_cycle >> 8) >= REL_PROBE_DUTY_MIN)
              && (pll_velocity_used >= (int32_t) (REL_PROBE_ERPS_MIN * LEAD_TRIM_VEL_PER_ERPS)))) want = 0;
        probe_rel.lead_deg = (int8_t) want;
        want *= 4;                                  // quarter degrees
        if (!ui8_motor_enabled) off = 0;
        else if ((ui32_ms_counter % 25u) < 5u) {    // one pass in five (the passes are 5 ms apart): a quarter degree per 25 ms
            if (off > want) off--;
            else if (off < want) off++;
        }
        probe_rel.lead_qd = (int8_t) off;
    }
#endif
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
#if DIAG_FOC_ACTOR
                // the Id regulator gives its negative angle back first (foc_act.h): no growth until it is at 0
                && !(foc_act.flags & FOC_ACT_F_GIVING)
#endif
#if FOC_REL_ON
                && (foc_rel.r_q8_8 >= 0)            // reg-rel (M22): no growth while R holds the angle down
#endif
#if TQ_LIM_ON
                && !tq_lim_holding(&tq_lim)         // M27 / M32: no growth while the torque law is at or over its level (its last pass: acting, step <= 0)
#endif
#if DIAG_FOC_REC
                && (probe_rel.lead_qd >= 0)         // stand probe (2) of M19d: no growth while its offset is below 0
#endif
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

#if FOC_REL_ON
    {   // reg-rel (M22): the release regime's 200 Hz pass (foc_rel.h), after field weakening
        foc_rel_in_t rin;
        rin.erps = ui16_motor_speed_erps;
        rin.erps_f = (uint16_t) clamp32(pll_velocity_used / LEAD_TRIM_VEL_PER_ERPS, 0, 65535);    // as act_in.erps_f
        rin.id = lead_trim_obs.id_corr;
        rin.iq = lead_trim_obs.iq_corr;
        rin.target = ui8_controller_adc_battery_current_target;
        rin.reading = ui8_adc_battery_current_filtered;
#if DIAG_FOC_ACTOR
        rin.frame = foc_act.frame_x16;
        uint32_t start = foc_act.start;
#else
        {   // L1 (557): the regulator's start rule alone (foc_act.c), decided once, a second after the start
            static uint8_t start_passes = 0;
            if (foc_start_code == FOC_ACT_START_NONE) foc_start_code = (uint8_t) foc_act_start_rule(&start_passes, diag_reset_reason);
        }
        rin.frame = FOC_ACT_FRAME_START;
        uint32_t start = foc_start_code;
#endif
        rin.mode = (uint8_t) foc_rel_gate(&foc_rel, start, ui8_motor_enabled, ui8_brake_state, ui8_controller_adc_battery_current_target,
                                        phase_trip.state == PHASE_TRIP_READY, fault_phase_current_peak, fault_idc_fast, ui8_m_system_state);
        foc_rel_step(&foc_rel, &rin);
#if TQ_LIM_ON
        tq_lim_pass();                  // M26-M28: the torque law's pass (tq_lim.h): after R's, so it sees R's flags
#endif
    }
#endif
    // Total: build in int32 and publish with ONE store (2026-08-23 review fix).
    // The old uint16 sum wrapped when lead_corr_q8_8 was more negative than the
    // base angle (low speed, low current) and the cap then latched 45° of lead;
    // it also published in three steps while the PWM ISR (motor.c) reads the
    // value every cycle, so intermediate sums could be commutated with.
    int32_t i32_lead_total_q8_8 = (int32_t)ui16_lead_base_total_q8_8
        + lead_corr_q8_8 + fw_lead_offset_q8_8;
#if DIAG_FOC_ACTOR
    i32_lead_total_q8_8 += foc_act.delta_q8_8;      // the Id regulator (foc_act.h): -12 ... +10 deg at most (reg images: +-9 deg)
#endif
#if FOC_REL_ON
    i32_lead_total_q8_8 += foc_rel.r_q8_8;          // reg-rel (M22): the release part, FOC_REL_MIN ... 0
#endif
#if DIAG_FOC_REC
    i32_lead_total_q8_8 += ((int32_t) probe_rel.lead_qd * 65536) / 1440;    // stand probe (2) of M19d: 0 ... -25 deg (quarter degrees)
#endif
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
#if TQ_LIM_EXCESS
static uint8_t tq_excess_down = 0;  // M47 (tq_lim.h): the law ramped down in this assist run - no start value until it ends
#endif

void update_duty_cycle(void){
#if DIAG_BUILD && DIAG_FV
    // M46 (R1, found by the race harness): in 457 the app's duty is 0 at every instant - written 0 and returned from as
    // the FIRST statement, whatever the state (a zero written only after this function left ISR0 a window)
    if (fv_app_duty_held()) { ui16_g_duty_cycle = 0; return; }
#endif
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
#if DIAG_FOC_ACT
        foc_rec_cut((uint8_t) ((fault_phase_rms ? FOC_REC_CUT_PHASE_RMS : 0u) | (fault_motor_rms ? FOC_REC_CUT_MOTOR_RMS : 0u)
                               | (fault_Idc_slow ? FOC_REC_CUT_BATT_SLOW : 0u)));
#endif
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
#if FOC_REL_ON
    uint32_t rel_cut = 0;
#endif
#if TQ_LIM_ON
    int32_t tq_step = tq_lim_act_step(&tq_lim);     // M27: TQ_LIM_NO_LIMIT unless mode 2 and in force
#if TQ_LIM_EXCESS
    if (!ui8_motor_enabled || !ui8_controller_adc_battery_current_target) tq_excess_down = 0;   // M47: the assist run ended
#endif
    {   // M27, path 2: the speed feed-forward's duty (tq_lim.h), taken once, on top of any ramp below; only ever down
        uint32_t ff = tq_lim.ff_due;
        if (ff) {
            tq_lim.ff_due = 0;
            ui16_g_duty_cycle = (uint16_t) ((ui16_g_duty_cycle > ff) ? (ui16_g_duty_cycle - ff) : 0u);
        }
    }
#endif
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
#if FOC_REL_ON
        rel_cut = 1u;                       // reg-rel (M22): a fast cut in this ms - no floor
#endif
#if DIAG_FOC_ACT
        foc_rec_cut(FOC_REC_CUT_OVERSHOOT);
#endif
    }

    if ((ui8_controller_duty_cycle_target < (ui16_g_duty_cycle >> 8))                     // requested duty cycle is lower than actual
            || (ui8_controller_adc_battery_current_target < ui8_adc_battery_current_filtered)  // requested current is lower than actual
            || (ui16_adc_motor_phase_current >  ui16_adc_motor_phase_current_max)               // motor phase is to high
    //      || (ui16_hall_counter_total < (HALL_COUNTER_FREQ / MOTOR_OVER_SPEED_ERPS))        // Erps is to high
            || (ui16_adc_voltage < ui16_adc_voltage_cut_off)                                  // voltage is to low
            || (ui8_brake_state)
#if TQ_LIM_ON
            || (tq_step < 0)                // M27: the torque law ramps down (mode 2; tq_lim.h)
#endif
            ) {                                                           // brake is ON
#if FOC_REL_ON
        // the reasons, once: for the record and for the release regime's floor (M22)
        uint32_t cut_why = (((ui8_controller_duty_cycle_target < (ui16_g_duty_cycle >> 8)) ? FOC_REC_CUT_DUTY_TARGET : 0u)
            | ((ui8_controller_adc_battery_current_target < ui8_adc_battery_current_filtered) ? FOC_REC_CUT_BATT_TARGET : 0u)
            | (((ui16_adc_motor_phase_current > ui16_adc_motor_phase_current_max) || (ui16_adc_voltage < ui16_adc_voltage_cut_off)) ? FOC_REC_CUT_OTHER : 0u)
            | (ui8_brake_state ? FOC_REC_CUT_BRAKE : 0u));
        foc_rec_cut((uint8_t) cut_why);
#elif DIAG_FOC_ACT
        // for the regulator's record and the poll row (foc_rec.h): which of the conditions above is taking the duty down
        foc_rec_cut((uint8_t) (((ui8_controller_duty_cycle_target < (ui16_g_duty_cycle >> 8)) ? FOC_REC_CUT_DUTY_TARGET : 0u)
            | ((ui8_controller_adc_battery_current_target < ui8_adc_battery_current_filtered) ? FOC_REC_CUT_BATT_TARGET : 0u)
            | (((ui16_adc_motor_phase_current > ui16_adc_motor_phase_current_max) || (ui16_adc_voltage < ui16_adc_voltage_cut_off)) ? FOC_REC_CUT_OTHER : 0u)
            | (ui8_brake_state ? FOC_REC_CUT_BRAKE : 0u)));
#endif
        // Old FW hall counter ramp-down — no longer used, FW is handled in update_lead_angle()
        // if (ui16_fw_hall_counter_offset > 0) {
        //     if(ui16_fw_hall_counter_offset > ui16_controller_duty_cycle_ramp_down_step){
        //         ui16_fw_hall_counter_offset -= ui16_controller_duty_cycle_ramp_down_step;
        //     } else {
        //         ui16_fw_hall_counter_offset = 0;
        //     }
        // } else {
            uint16_t ui16_ramp_down_step = ui16_controller_duty_cycle_ramp_down_step;
#if DIAG_FOC_REC
            {   // stand probe (1) of M19d (foc_rec.h): for a falling target alone the ramp-down is no faster than its step
                uint32_t inv = probe_rel.ramp_inv;
                if (inv < REL_PROBE_RAMP_MIN) inv = REL_PROBE_RAMP_MIN;
                if (inv > REL_PROBE_RAMP_MAX) inv = REL_PROBE_RAMP_MAX;
                probe_rel.ramp_inv = (uint8_t) inv;
                if ((inv > REL_PROBE_RAMP_MIN) && !(ui16_adc_motor_phase_current > ui16_adc_motor_phase_current_max)
                        && !(ui16_adc_voltage < ui16_adc_voltage_cut_off) && !ui8_brake_state) {
                    uint16_t probe = (uint16_t) (((((uint32_t) PWM_CYCLES_SECOND) / 1000) << 8) / inv);
                    if (probe < ui16_ramp_down_step) ui16_ramp_down_step = probe;
                }
            }
#endif
#if TQ_LIM_ON
            if (tq_step < 0) {              // M27: the torque law's ramp-down (tq_lim_down: the agreed hook)
                if (cut_why == 0u) tq_lim.acted++;
                ui16_ramp_down_step = (uint16_t) tq_lim_down(ui16_ramp_down_step, tq_step, cut_why != 0u);
#if TQ_LIM_EXCESS
                if (tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem)) tq_excess_down = 1u;     // M47
#endif
            }
#endif
#if FOC_REL_ON
            if (!rel_cut
#if TQ_LIM_ON
                    && !((tq_step < 0) && (cut_why == 0u))  // M27 (agreement 4): R's floor is not entered for the torque
                                            // law's reason alone (M28, review m1: written so that mode 0, step >= 0, is 233)
#endif
                    && !(cut_why & (FOC_REC_CUT_OTHER | FOC_REC_CUT_BRAKE))
                    && (!(cut_why & FOC_REC_CUT_DUTY_TARGET)
                        || ((ui8_controller_duty_cycle_target == 0) && (ui8_controller_adc_battery_current_target == 0)))) {
                // reg-rel (M22): a ramp-down for the battery target alone, or both targets 0 (M1: a duty-target mode -
                // cruise, testing, calibration - ramps as before) - the step is capped at the release regime's floor
                // (foc_rel.h): never under it, NEVER RAISING the duty
                uint32_t fl = foc_rel_floor(&foc_rel, ui16_motor_speed_erps, i32_pll_velocity_filt_q8_8X1024,
                                            ui16_battery_voltage_filtered_x1000);
                if (fl) {
                    uint32_t at_floor = 0;
                    ui16_ramp_down_step = (uint16_t) foc_rel_cap_step(ui16_g_duty_cycle, ui16_ramp_down_step, fl, &at_floor);
                    foc_rel.flags |= (uint8_t) (FOC_REL_F_FALL | (at_floor ? FOC_REL_F_FLOOR : 0u));
                }
            }
#endif
#if TQ_LIM_ON
            // M31 item 2: the graded phase-estimate step, ACTING (tq_lim.h; M29 item 6 recorded it only): today's step +
            // gain x (estimate steps over), at most 540, at 50 erps and above; gain 0 (power-on) returns today's step
            // unchanged. After R's floor, which never caps it: the estimate over its limit is FOC_REC_CUT_OTHER, and that
            // keeps the floor out of this ms (above) - as for the phase reason before
            // M31b (review n1): not at or above the base speed - R's zone edge by R's own test (min(hall, filtered speed) >=
            // 250 erps; the filtered speed >= 250 is i32_pll_velocity_filt_q8_8X1024 >= 250 x 67 exactly) or R's zone /
            // active flags (its hysteresis: a release under way stays in down to 150 erps); the speed test holds when R is
            // off. Tested inside tq_grade_ms, after its early return (12 B less than here)
            ui16_ramp_down_step = (uint16_t) tq_grade_ms(&z_tq_grade, ui16_adc_motor_phase_current, ui16_adc_motor_phase_current_max,
                                                         ui16_motor_speed_erps, ui16_ramp_down_step,
                                                         i32_pll_velocity_filt_q8_8X1024, foc_rel.flags);
#endif
            if (ui16_g_duty_cycle > ui16_ramp_down_step) {
                    ui16_g_duty_cycle  -= ui16_ramp_down_step;
            } else {
                ui16_g_duty_cycle = 0;
            }
        // }
    } else if((t_ramp_up_delay == 0)
#if FOC_REL_ON
            && !(foc_rel.flags & FOC_REL_F_ACTIVE)      // reg-rel (M22): no ramp-up while R holds the angle down
#endif
            ) { // ramp up but only if not delayed due to a security check
        if ((ui8_controller_duty_cycle_target > (ui16_g_duty_cycle >> 8))                     // requested duty cycle is higher than actual
                && (ui8_controller_adc_battery_current_target > ui8_adc_battery_current_filtered)) { //Requested current is higher than actual
#if TQ_LIM_ON
            uint32_t up = duty_up_step();
#if TQ_LIM_EXCESS
            if (tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem)) tq_step = TQ_LIM_NO_LIMIT;   // M47: (i) no law on a rise
#if TQ_LIM_EXCESS_373
            if (tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem) && (tq_lim.flags & TQ_LIM_F_ACT))
                tq_step = (tq_lim_step373 > 0) ? tq_lim_step373 : 0;
                                            // M47 F1: ... but never faster than 373's law at the level setting
#endif
#endif
            if (tq_step < (int32_t) up) {   // M27: the torque law's up-step (tq_step >= 0 here: < 0 ramped down above)
                up = (uint32_t) tq_step;
                tq_lim.acted++;
            }
            // M29: the start value - 30 as today; mode 3 while the lever commands: start3 (0 at power-on); mode 2: start2;
            // in the riding modes 1 ... 5 only (tq_lim_start)
            uint32_t start = tq_lim_start(&tq_lim, tq_lim_thr_cmd, z_tq_start3, tq_lim_mode_ok() && !z_tq_grade.tq_latch, tq_ped_dem != 0u) << 8;
#if TQ_LIM_EXCESS
            if (tq_excess_down && tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem)) start = 0;   // M47: (iii) no throw-back
#endif
            if (up) {                       // step 0: no ramp-up (and no start value)
            uint32_t temp_duty = ui16_g_duty_cycle + up;
            if (temp_duty < start) {
                temp_duty = start;
            }
#else
            uint32_t temp_duty = ui16_g_duty_cycle + ui16_controller_duty_cycle_ramp_up_step;
            // increment duty cycle
            if (temp_duty < (PWM_DUTY_CYCLE_STARTUP << 8)) {
                temp_duty = PWM_DUTY_CYCLE_STARTUP << 8;
            }
#endif
            else if (temp_duty > ((uint32_t)ui8_pwm_duty_cycle_max << 8)) {
                temp_duty = ((uint32_t)ui8_pwm_duty_cycle_max << 8);
            }
            ui16_g_duty_cycle = temp_duty;
#if TQ_LIM_ON
            }
#endif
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

#if DIAG_BUILD && TQ_WAVE_REC
// M48: the recorder's status values (rec_ring.h): q in counts / 4 (tq_lim.q / 32), erps / 2, the battery target
uint32_t tqrec_status_vals(void)
{
    int32_t q = tq_lim.q >> 5;
    uint32_t e = ui16_motor_speed_erps >> 1;
    return (uint32_t) ((q < 0) ? 0 : ((q > 255) ? 255 : q)) | ((e > 255u) ? 255u : e) << 8
         | (uint32_t) ui8_controller_adc_battery_current_target << 16;
}
#endif
