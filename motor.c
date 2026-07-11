
/*
 * TongSheng TSDZ2 motor controller firmware
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */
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

#define RPM_FOR_MOTOR_STOP        100UL    // par exemple 100 tr/min


// **************  to test slow rotation without using the hall sensor and so discover pattern sequence
// just to test rotation at a low speed and low power to verify the the hall sequence is OK
#define SPEED_COUNTER_MAX 19000 /360  // one electrical rotation per sec ; so 1 mecanical rotation takes 4 sec ; so 15 rpm
#define DUTY_CYCLE_TEST 30// 256 = 100% ; 40 gives a current = 1A from ADC on pin 2.8 with a 12V battery
#define ANGLE_INIT 0
// end of those test parameters

// ---------------- DEFINE for PLL ---------------- 
//#define DEBUG_PLL

#define NB_SECTORS      6
#define MOTOR_POLE_PAIRS          4UL      // nombre de paires de pôles moteur

#define PWM_HZ          19000u
#define PLL_HZ          1000u
#define HALL_TIMEOUT_MS (50U)  // millis sec

/* timeout exprimé en nombre de ticks PWM (arrondi vers le haut) */
#define HALL_TIMEOUT_TICKS   ( (uint32_t)(((uint32_t)HALL_TIMEOUT_MS * (uint32_t)PWM_HZ + 999UL) / 1000UL) )


#define HALLS_PER_ELEC_REV 6
#define HALLS_PER_MECH_REV (HALLS_PER_ELEC_REV * MOTOR_POLE_PAIRS)

#define KP_Q11   (500)     // 160 >> 11 => environ 0,1 ; 1000= environ 50%;  1<<11 =  2048 ; 500 = environ 25%
#define KI_Q11   (50)      // 16 >> 11 =>  environ 0,01

#define DEG_TO_Q8_8(d) ((int32_t)((d) * 65536 / 360))
#define HALL_OFFSET_DEG (30)
#define HALL_OFFSET_Q8_8 ( (uint16_t)DEG_TO_Q8_8(HALL_OFFSET_DEG) )

#define SNAP_THRESHOLD_Q8_8   DEG_TO_Q8_8(40)
#define BLEND_THRESHOLD_DEG   (5)
#define SPEED_FRAC_BITS       (16)
#define MAX_ANGLE_BETWEEN_HALL_Q8_24 (uint32_t)((DEG_TO_Q8_8(70)) << SPEED_FRAC_BITS)
#define INTEGRATOR_MAX_Q8_19  (1500 << 11) // we shift by 11 to multiply by 2048 because KI is in Q11
#define INTEGRATOR_MIN_Q8_19  (-1500 << 11)
#define MAX_SPEED_Q8_24  (400000 * 256)

#define MIN_SPEED_Q8_16  (0)
#define PWM_TICK_US     (1000000u / PWM_HZ)

// Nouveau defines pour smoothing
#define SMOOTHING_LIMIT_DEG 20
#define SMOOTHING_LIMIT_Q8_8 DEG_TO_Q8_8(SMOOTHING_LIMIT_DEG)
#define SMOOTHING_BITS 3  // split part exceeding the limit ; 
                          // use a shift to avoid division; here shift = 3 because at 6000rpm, there is about 8 pwm cycleper transition

#define RPM_LOW_SPEED   (300)   // below this speed, at each hall front, rotor position = hall centered (+ no interpolation)
                                // just above, at each hall front, rotor position = hall (+ interpolation based only on previous sector speed
#define RPM_START_PLL_SPEED   (500)   // above this speed, at each front position, rotor position is partly corrected (bend) when hall is in advance more than a threshold
                                    // interpolation is done with speed pll correction 
#define RPM_MAX_SPEED   (6000)  // above high, rotor position is not corrected at each front

#define RPM_MIN_SPEED_TO_CALIBRATE_HALL (500) // calibrate hall sensor only when this speed has been reached

/* convert RPM -> dt_us threshold between successive Hall transitions (microseconds) */
#define RPM_TO_DT_US(rpm)   ( (uint32_t)(60000000UL / ((uint32_t)(rpm) * (uint32_t)HALLS_PER_MECH_REV)) )

#define DT_US_LOW_SPEED        RPM_TO_DT_US(RPM_LOW_SPEED)
#define DT_US_START_PLL_SPEED  RPM_TO_DT_US(RPM_START_PLL_SPEED)
#define DT_US_TO_CALIBRATE     RPM_TO_DT_US(RPM_MIN_SPEED_TO_CALIBRATE_HALL)
#define DT_US_MAX_SPEED        RPM_TO_DT_US(RPM_MAX_SPEED)
#define US_PER_PWM_Q0_7       ((uint32_t)((1000000UL * 128UL + (PWM_HZ/2)) / PWM_HZ)) // 128 = (1<<7) to avoid overflow

#define FACTOR_INV_DT_US_Q0_16       ((uint32_t)((1000000ULL * 65536ULL) / 19000ULL)) // 3449263 (fit in 32 bits)


// ++++++++++++ DEFINE for clarck and park (optimising lead angle based on Id) // some are used only if cordic is used
#define SQRT3                                       (1.732050807569F)       /* √3 */
#define DIV_SQRT3                                   (591)                  /* ((int16_t)((1/SQRT3) * (1<<SCALE_SQRT3))) */
#define DIV_SQRT3_Q14                               (9459U)
#define SCALE_DIV_3                                 (14U)                   /* For 1/3 scaling. */
#define DIV_3                                       (5461U)                 /* ((int16_t)((1/3) * (1<<SCALE_DIV_3))) */

#define DEGREE_90                                   (4194304U << 8U)        /* 90° angle (0 ~ 2^23 represent electrical angle 0° ~ 180° in CORDIC) */
#define DEGREE_X                                    (DEGREE_90 * 1U)        /* X = 0°, 90°, 180°, or 270° */
#define DEGREE_SHIFT                                (652448U << 8U)         /* 14° angle shift */

#define CORDIC_VECTORING_MODE                       (0x62)                  /* CORDIC: Circular Vectoring Mode (default). MPS: Divide by 2 (default).*/
#define CORDIC_ROTATION_MODE                        (0x6A)                  /*  CORDIC: Circular Rotation Mode. MPS: Divide by 2 (default).*/
#define CORDIC_SHIFT                                (14U)             /* 8 ~ 16. Shift for CORDIC input / output registers, whose [7:0] are 0x00. Normally no need change.*/

// pattern sequence for hall sensor is 1,3,2,6,4, 5
// with full use of posif possibilities, this table should be read with expected pattern and so upload in shadow register for the next expected
// when current pattern is 1 and expected = 3 , the sadow register should be prepare for the next transition with current = 3 and exp=6 
// in current version, it is used only to detect if a transition is valid in irq0
const uint8_t expected_pattern_table[8] = {
    3, // 0 should not happen
    3, // after 1 => 3 
    6, // after 2 => 6
    2, // after 3 => 2
    5, // after 4 => 5
    1, // after 5 => 1
    4, // after 6 => 4
    1 // 7 should not happen 
};
// === Mapping des états Hall vers secteurs === Sequence is 1, 3, 2, 6, 4, 5 
//                                                 for sect 0, 1, 2, 3, 4, 5
const int8_t hall_to_sector[8] = {
    0, 0, 2, 1, 4, 5, 3, 0 // when hall pattern is invalid (0 or 7) we use sector 0 to avoid further checs
};

// table has to be updated if PWM frequency change !!!!!!!!!!!!!!
// table generated with sin(x) + 1/6*sin(3*x) scaled to -800/+800 to avoid being to close of the limits (-840/+840 for 19 kHz)
// first value in the table is for x = 90° (to be similar to TSDZ2)
static const int16_t i16_LUT_SINUS[256] = {
    770,770,770,771,772,773,775,776,778,780,782,784,786,789,791,793,
    795,796,798,799,800,800,800,799,798,796,794,791,787,782,776,770,
    762,754,744,733,722,709,695,680,664,647,629,609,589,567,544,521,
    496,470,443,416,387,358,328,297,266,234,201,168,135,102,68,34,
    0,-34,-68,-102,-135,-168,-201,-234,-266,-297,-328,-358,-387,-416,-443,-470,
    -496,-521,-544,-567,-589,-609,-629,-647,-664,-680,-695,-709,-722,-733,-744,-754,
    -762,-770,-776,-782,-787,-791,-794,-796,-798,-799,-800,-800,-800,-799,-798,-796,
    -795,-793,-791,-789,-786,-784,-782,-780,-778,-776,-775,-773,-772,-771,-770,-770,
    -770,-770,-770,-771,-772,-773,-775,-776,-778,-780,-782,-784,-786,-789,-791,-793,
    -795,-796,-798,-799,-800,-800,-800,-799,-798,-796,-794,-791,-787,-782,-776,-770,
    -762,-754,-744,-733,-722,-709,-695,-680,-664,-647,-629,-609,-589,-567,-544,-521,
    -496,-470,-443,-416,-387,-358,-328,-297,-266,-234,-201,-168,-135,-102,-68,-34,
    0,34,68,102,135,168,201,234,266,297,328,358,387,416,443,470,
    496,521,544,567,589,609,629,647,664,680,695,709,722,733,744,754,
    762,770,776,782,787,791,794,796,798,799,800,800,800,799,798,796,
    795,793,791,789,786,784,782,780,778,776,775,773,772,771,770,770
};

// this table says which phases are best read by ADC to have a larger window at mid point
// 1 = phase U and V ; 2 = phase U and W ; 3 = phase V and W
// this table is specific for lut sinus with sin(x) + 1/6 sin(3x)
static const uint8_t ui8_LUT_SECTOR_CASE[256] = {
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2
};

uint16_t ui16_base_sector_q8_8[NB_SECTORS]   = { // values are ovewritten at the end of hall calibration
    24<<8,  // 1 -> 24 * 360 / 256 degré
    66<<8,  // 3 -> 66 * 360 / 256 degré
    107<<8, // 2 -> 107 * 360 / 256 degré
    152<<8, // 6 -> 152 * 360 / 256 degré    
    195<<8, // 4 -> 195 * 360 / 256 degré
    235<<8, // 5 -> 235 * 360 / 256 degré
};
uint16_t ui16_sector_angle_q8_8[NB_SECTORS] = {  // values are ovewritten at the end of hall calibration
    (66-24)<<8,  // 1 -> 24 * 360 / 256 degré
    (107-66)<<8, // 2 -> 107 * 360 / 256 degré
    (152-107)<<8,  // 3 -> 66 * 360 / 256 degré
    (195-152)<<8, // 4 -> 195 * 360 / 256 degré
    (235-195)<<8, // 5 -> 235 * 360 / 256 degré
    (24+256-235)<<8, // 6 -> 152 * 360 / 256 degré
};



// use in hall irq to capture pattern and timestamp
typedef union __attribute__((aligned(4))) {
    struct {
        uint16_t ticks;     // timestamp (16 bits)
        uint8_t  pattern;   // hall pattern (3 bits utiles)
        uint8_t  flags;     // réservé (ex: sens, erreur, etc.)
    };
    uint32_t raw;           // accès 32 bits atomique
} hall_sample_t;
volatile hall_sample_t hall_irq_sample;   // mis à jour dans ISR HALL
volatile bool hall_event_pending = false; // flag lu dans ISR PWM

// Hall positions in Q8.8
// Position rotorique in Q8.8 et vitesse en Q16.16
typedef int32_t q16_16_t; // (signed) (16 bits for decimal, 16bits for unit, 1 unit = 360/256 = 1.4°)
/* Q8.8 typedefs */
typedef int16_t q8_8_t;     // valeur signée Q8.8 (−128..+127.996) si on veut signed
typedef uint16_t uq8_8_t;   // valeur non signée Q8.8 (0..255.996) pour index / LUT

// for hall position (pattern , sector, angle 
uint8_t ui8_curr_hall_pattern = 0;
uq8_8_t ui16_curr_base_angle_q8_8 = 0;  // position of hall at the begin of the current sector
uint16_t ui16_prev_base_angle_q8_8 = 0;          // position of hall at the begin of previous sector (valid only after a  second transition and if seq is OK)
uint8_t ui8_curr_sector = 0; //
uint8_t ui8_prev_sector = 0; 
volatile uint8_t ui8_hall_sensors_state = 0; // name used by ebike_app.c to identify ui8_curr_hall_pattern; added here for compatibility
uint16_t hall_pattern_error_counter = 0; // to debug only
bool motor_just_starting = true;    // is also set on true each time motor is enabled
bool valid_prev_hall_ticks = false; // is also set on false each time motor is enabled


    

uint8_t hall_reference_angle = 0 ; // !! Is not in Q8_8 but only in uint8 ;This value is initialised in ebike_app.c with DEFAULT_HALL_REFERENCE_ANGLE and m_config.global_offset_angle 
// Hall offset for current Hall state; This offset is added in the interpolation process (so based also on the erps)
// the value is in ticks = usec ; we need  about 60 usec : 
//     55usec = delay between measuring at begin of ISR0 and applying PWM change at end of PWM cycle;
//     There is also some delay in hall sensor but it is probably included in hall calibration process
// based on the regression tests, there should probably be a correction of about 2 depending it is a rising or a falling edge of hall pattern
// still this should have only a small impact
//uint8_t ui8_hall_counter_offset = 60;  !! currently not used in PLL interpol !!!!!!!!!!!!!

// to calculate Id and optimise lead angle
uint16_t ui16_angle_for_id_prev_q8_8; // position; saved at begin of ISR 0 to match with current iu,Iv,iw measured at begin of ISR 1
volatile uint16_t ADC_Bias_Iu = 1 << 11; // ADC is 12 bits, 0 = mid point 
volatile uint16_t ADC_Bias_Iv = 1 << 11; // ADC is 12 bits, 0 = mid point 
volatile uint16_t ADC_Bias_Iw = 1 << 11; // ADC is 12 bits, 0 = mid point 

// used in systick to optimise lead angle based on average Id, Iq
volatile int32_t i32_id_sum = 0;     // accumulate Id to use an average in systick based on 64 values
volatile int32_t i32_iq_sum = 0;     // idem for Iq
volatile uint8_t ui8_id_iq_counter = ID_IQ_COUNTER; // 64 ; used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 19000/200 = 95 measurements

// to debug or used with cordic
int16_t I_u; // to check current in each phase
int16_t I_v;
int16_t I_w;
int16_t I_t;



// for current calculation
uint32_t ui32_adc_battery_current_15b = 0; // value from adc
volatile uint8_t ui8_adc_battery_current_filtered = 0; // current in adc10 bits units (= moving average on 64 PWM cycles)

//uint32_t ui32_adc_battery_current_15b_moving_average = 0;
int battery_current_moving_avg_index = 0;
int battery_current_moving_avg_sum = 0;
int battery_current_moving_avg_buffer[64] = {0};

// for security checks ; shared with systick.c
volatile uint32_t ui32_Iu_rms_2_filt = 0;
volatile uint32_t ui32_Iv_rms_2_filt = 0;
volatile uint32_t ui32_Iw_rms_2_filt = 0;
volatile uint32_t ui32_Imotor_rms_2_filt = 0;

// For security checks : Flags fault shared with ebike.c
volatile bool fault_phase_current_peak = false;
volatile bool fault_idc_fast = false;

volatile motor_state_t motor_state = MOTOR_STATE_IDLE;

// check which permutation are valid
uint8_t debug_permutation = 0; // this field was used to test (with ucProbe) different permutation of I1,I2,I3 with IU, Iv,IW
                            // using this requires to uncomment some lines in ISR1

// to debug time spent in irq0 and irq1
volatile uint16_t debug_time_ccu8_irq0 = 0;
//volatile uint16_t debug_time_ccu8_irq1 = 0;
//volatile uint16_t debug_time_ccu8_irq1b = 0;
//volatile uint16_t debug_time_ccu8_irq1c = 0;
//volatile uint16_t debug_time_ccu8_irq1d = 0;
//volatile uint16_t debug_time_ccu8_irq1e = 0;

uint16_t irq0_min = 0xFFFF;
uint16_t irq0_max = 0;
uint16_t irq1_min = 0xFFFF;
uint16_t irq1_max = 0;

volatile int32_t debug_id = 0;
volatile int32_t debug_iq = 0;
volatile int32_t debug_I1 = 0;
volatile int32_t debug_I2 = 0;
volatile int32_t debug_I3 = 0;
int32_t volatile debug_Iu;
int32_t volatile debug_Iv;
int32_t volatile debug_Iw;
int32_t volatile debug_Iuvw;
int32_t volatile debug_Ialpha;
int32_t volatile debug_Ibeta;
int32_t volatile debug_angle;
int32_t volatile debug_va ; // to debug
int32_t volatile debug_vb ; // to debug
int32_t volatile debug_vc ;  // to debug
uint8_t cordic_offset =128;
int32_t debug_id_accum = 0;
int32_t debug_iq_accum = 0;
uint8_t debug_id_filter = 6;
int32_t volatile debug_foc = 0; 
int32_t debug_cordic_angle = 0;
int32_t debug_cordic_offset = 0;   
int32_t debug_raw_id = 0;
int32_t debug_raw_iq = 0;
int32_t debug_i32_Iu1 = 0;
int32_t debug_i32_Iv1 = 0;

#if USE_REAL_FOC
// FOC_PI_t defined in motor.h

FOC_PI_t PI_iq;
FOC_PI_t PI_id;

volatile int16_t i16_iq_ref = 0;
volatile int16_t i16_id_ref = 0;
volatile uint16_t foc_soft_clamp_cnt = 0;   // V2 telemetry: over-current envelope EPISODES (edge-counted)
volatile uint16_t foc_overcurrent_hold = 0; // V2: ms of forced iq_ref=0 remaining (ISR sets, systick decrements)
volatile uint16_t foc_align_abort_cnt = 0;  // V2 telemetry: PRE_POSITION aborts (rotor already spinning)
// V2.1 diagnostics: operating point frozen at the ISR cycle an over-current episode
// latches (display can only sample at 100 ms and misses the spike itself).
// Surfaced on debug modes 13/14/17/19 while the diagnostic mapping is active.
volatile int16_t foc_trip_id = 0;     // id at the trip cycle (ADC counts, ≈200/A)
volatile int16_t foc_trip_iq = 0;     // iq at the trip cycle
volatile uint8_t foc_trip_angle = 0;  // angle_cmd high byte at the trip cycle (256 = 1 elec rev)

// Derived from measured R=51.4 mΩ (VESC), L=210 µH (VESC), ωc=500 rad/s, pole-zero
// cancellation: Kp_SI = ωc·L = 0.105 V/A, Ki_SI = ωc·R = 25.7 V/(A·s). Converted to
// fixed-point via k=200 ADC_counts/A, m≈0.0515 V/Uk_count at Vdc=50V, Scale=17:
//   Kp_fixed = Kp_SI × 2^Scale / (m × k) = 1336
//   Ki_fixed = Ki_SI × Ts × 2^Scale / (m × k) = 17
// Ki/Kp = 0.01272 ≈ Ts × R/L → cancels plant pole at 245 rad/s.
//
// Pre-Stage-C.1 note: the historical comments below cite plant-limited ωc ≈ 25 rad/s and
// formula-derived Kp=30000 causing whine. Those observations were with the uncompensated
// ~2 V inverter dead-zone, which was the dominant bandwidth limiter. Stage C.1 dead-time
// feed-forward removes that limiter, so ωc=500 rad/s target is realistic post-C.1.
// Validate via FOC_KP_SWEEP; roll back to 500/5 if the plant still can't sustain it.
//
// Known failure modes (pre-C.1 bench, kept so future tuners don't repeat them):
//   Kp=30000 (ωc=1500 rad/s formula, pre-C.1) → audible whine, Ik locked at limit.
//   Ki=12 (at Kp=500) → startup jerks.
// 2026-04-24: FOC_KP_SWEEP at Kp 500-3000 showed load-dependent ~5 Hz ticks at constant
// rate with magnitude scaling linearly with Kp — signature of a periodic plant disturbance
// amplified by Kp, not a PI oscillation. Reverted to Kp=500 (least amplification) pending
// diagnosis of the disturbance source. Ki=6 is pole-zero match for new R/L (was 5 for old).
// V2.1 (2026-07-11): formula gains pulled forward from bench step 8. Trip-snapshot data
// showed every over-current fires at 16-60 erps during spin-up with iq large positive and
// id swinging both signs: the integrator winds up covering BEMF while the speed estimate
// lags, then vq_ff steps in on a hall edge and the sum dumps >20 A. With Kp=500/Ki=6 the
// loop needs ~30 ms to unwind a BEMF-sized error; the trip fires in ~1 ms. A feed-forward
// requires a loop fast enough to absorb its errors — the band-aid gains and V2's vq_ff
// were internally inconsistent. Set to 0 to restore the April pair (500/6) for A/B.
#define FOC_GAINS_FORMULA 1
#if FOC_GAINS_FORMULA
#define FOC_PI_KP       1336
#define FOC_PI_KI       17
#else
#define FOC_PI_KP       500
#define FOC_PI_KI       6
#endif
// Scale raised 14 → 16 (÷4) then → 17 (÷8) — "good sound" when PI backs off during coast suggests
// loop was still over-commanding. Slower PI = less torque ripple at cost of slower response.
#define FOC_PI_SCALE    17
#define FOC_PI_UK_LIMIT MIDDLE_SVM_TABLE

// d-q axis alignment offset in Q8.8 upper-byte units (32 = 45°, 64 = 90°, 128 = 180°).
// 2026-04-21 sweep {96,112,120,128,136,144,160} with Vq=200 open-loop:
//   step 11 (OFFSET 96)  → Id negative
//   step 13 (OFFSET 120) → Id ≈ 0, noise flips sign occasionally → zero-crossing region
//   step 14 (OFFSET 128) → Id small positive (~0–10 display units)
//   step 17 (OFFSET 160) → Id clearly positive
// Tried OFFSET=128 in closed loop → got dramatically jerkier than at 120.
// True optimum is between 120 and 128, sweep step (8) was too coarse. Reverted to 120
// as the known less-bad baseline. To fine-tune, try 124 next.
#define FOC_ANGLE_OFFSET 120
// soft current magnitude clamp (squared, compile-time derived from FOC_IQ_SOFT_LIMIT in motor.h)
#define FOC_IQ_SOFT_LIMIT_SQ  ((int32_t)FOC_IQ_SOFT_LIMIT * FOC_IQ_SOFT_LIMIT)

// ---- Pre-position (Stage 4) ----
// On motor_enable_pwm the state machine enters MOTOR_STATE_PRE_POSITION. For ~150 ms we
// apply Vd = ramped foc_align_vref, Vq = 0 through the existing inverse-Park path (so the
// stator voltage vector aligns with the d-axis direction the PLL/halls currently report).
// The rotor physically swings to that direction. At handoff we preload PI_id.Ik so the
// closed-loop PI's first Uk_d equals the Vd we were applying → no Vd/Vq step on transition.
// This addresses the ±30° hall uncertainty that caused startup jerks.
// Bring-up diagnostic (Stage 4.5): extend PRE_POSITION alignment to ~3 s and block the
// CLOSED_LOOP handoff so the user can read steady-state Id/Iq on the display to verify
// d-axis calibration. Revert to 0 after diagnostic.
#define FOC_DIAG_HOLD_ALIGN 0

// Stage 6 prep — phase R measurement via Vd sweep during held PRE_POSITION.
// Hold rotor on d-axis, step Vd through a table, user reads Mode 11 (Id)
// at each step and computes R = Vd_volts / Id_amps. See docs/foc_research/
// 07_next_steps.md "P1-alt" for the in-situ characterization procedure.
// 2026-04-22 result: R = 0.068 Ω, inverter dead-time ≈ 2 V. See FOC_PI_KP.
// Auto-enables FOC_DIAG_HOLD_ALIGN. Must be 0 in production builds.
#define FOC_R_SWEEP 0
// Dead-time sweep diagnostic — bench-only, must be 0 in production. Finer low-Vd table
// than FOC_R_SWEEP to bracket the inverter conduction threshold (= dead-time in SVM units).
// Run on bench and watch Mode 11 (Id measured) step through; record the first step with Id
// above noise. Mutual-exclusion with FOC_R_SWEEP is enforced by #error below.
#define FOC_DEADTIME_SWEEP 0

#if FOC_R_SWEEP && FOC_DEADTIME_SWEEP
#error "FOC_R_SWEEP and FOC_DEADTIME_SWEEP are mutually exclusive — both drive the Vd table"
#endif

#if FOC_R_SWEEP || FOC_DEADTIME_SWEEP
#undef FOC_DIAG_HOLD_ALIGN
#define FOC_DIAG_HOLD_ALIGN 1
#endif

#if FOC_R_SWEEP
#define FOC_ALIGN_CYCLES_TOTAL  190000u // 5 steps × 2 s @ 19 kHz (needs u32 counter)
#elif FOC_DEADTIME_SWEEP
#define FOC_ALIGN_CYCLES_TOTAL  381000u // 10 steps × 2 s @ 19 kHz + ramp
#elif FOC_DIAG_HOLD_ALIGN
#define FOC_ALIGN_CYCLES_TOTAL  60000u  // ~3.2 s @ 19 kHz, fits u16
#else
#define FOC_ALIGN_CYCLES_TOTAL  2850    // ~150 ms @ 19 kHz PWM
#endif
#define FOC_ALIGN_RAMP_DIV      10     // Vref reaches FOC_ALIGN_VREF_MAX at cycle RAMP_DIV*VREF_MAX
#define FOC_ALIGN_VREF_MAX      100    // ≈ 12% of FOC_PI_UK_LIMIT → ~10% Vdc

#if FOC_R_SWEEP
// Vd steps (PI-Uk units). Per research: Vd_volts ≈ Vd × Vdc / 1680.
// For Vdc=36V: {0.43, 0.86, 1.29, 1.71, 2.14} V. Last step may hit the 20A
// soft clamp if phase R is near 100 mΩ (Id = 2.14/0.1 = 21.4 A) → motor.c:1299
// collapses Vd→0 that ISR. That itself is a data point: R is at the low end.
static const int16_t foc_r_vd_table[] = { 20, 40, 60, 80, 100 };
#define FOC_R_NUM_STEPS    ((uint8_t)(sizeof(foc_r_vd_table)/sizeof(foc_r_vd_table[0])))
#define FOC_R_STEP_CYCLES  38000u       // 2 s per step @ 19 kHz
#endif

#if FOC_DEADTIME_SWEEP
// Vd steps focused on the dead-time transition region. At Vdc=52V: Vd_volts ≈ Vd × 52/1680.
// {0.31, 0.62, 0.93, 1.24, 1.55, 1.86, 2.17, 2.48, 2.79, 3.09} V — brackets the informally
// observed ~2 V threshold. Record the first step where Mode 11 (Id) exceeds noise.
static const int16_t foc_deadtime_vd_table[] = { 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };
#define FOC_DEADTIME_NUM_STEPS    ((uint8_t)(sizeof(foc_deadtime_vd_table)/sizeof(foc_deadtime_vd_table[0])))
#define FOC_DEADTIME_STEP_CYCLES  38000u       // 2 s per step @ 19 kHz (matches R sweep cadence)
#endif

// Dead-time feed-forward. SVM_UNITS is the bench-measured conduction threshold (≈60 PWM
// units ≈ 2 V at Vdc ≈ 48-52 V). I_THRESHOLD hysteresis is wide enough to silence audible
// sign-flip chatter that was present at low iq with threshold=200 (i32_I* is 15-bit = ADC<<3).
#define FOC_DEADTIME_COMP_ENABLE   1  // V2: enabled — value 60 measured via FOC_DEADTIME_SWEEP 2026-04-23
#define FOC_DEADTIME_SVM_UNITS     60
#define FOC_DEADTIME_I_THRESHOLD   1500
// Ik envelope toggle. Halved (0) caps Vq at ±420 → phase-current safety ceiling that
// prevents startup E7 when rotor is hall-stuck. Full (1) unlocks top speed but requires
// a low-ERPS iq_ref limit before it's safe in production. Dead-time comp runs in both modes.
// NOTE (V2): with FOC_BEMF_FF_ENABLE the integrator no longer holds the back-EMF term, so
// the halved cap no longer ceilings top speed — the feed-forward carries the BEMF voltage
// and Ik only covers R·i + transients. Keep halved.
// 2026-07-11: enabled. In-situ measurement (140 erps at Ik=420 Uk pinned, 51.1 V, no-load
// iq≈0) confirmed Ψ≈15.6 mWb — the halved cap WAS the top-speed ceiling. BEMF ff is
// abandoned for bring-up (correct scaling, but estimate-transient dynamics destabilize it:
// three bench flashes 512/512+slew/384 all limit-cycled while no-ff spins clean); the
// full-cap integrator carries BEMF instead, immune to estimator garbage. V2's dynamic Ik
// window still clamps to the live voltage radius every cycle.
#define FOC_UNHALVE_IK_ENABLE      0

// ---- V2 improvements (2026-07-08, see docs/foc_postmortem.md) ----
// Feed-forward voltage terms added AFTER the PI (VESC pattern: dec_vd / dec_vq / dec_bemf,
// mcpwm_foc.c). The PI then only regulates the R·i drop and transients — its integrator no
// longer winds up to the back-EMF operating point. This addresses three post-mortem items
// at once: the E7-on-release root cause (wound-up Ik), the top-speed loss from the halved
// Ik cap, and the missing plant decoupling that invalidated formula PI gains.
//
// Fixed-point scaling (derivation in postmortem):
//   Uk unit   = Vdc/1680 V   (svpwm_center_clamp maps Uk counts 1:1 to PWM compare counts)
//   speed s   = ui16_pll_step_q8_8 (q8.8 elec-angle per PWM tick); erps = s × 19000/65536
//   current   = i16_iq / i16_id in ADC counts, ≈200 counts per A
//   Vdc       = ui16_adc_voltage × 87 mV  (BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000)
//   BEMF:   Vq_ff  = ωe·Ψ_PM      →  (s × 512 / adc_voltage) Uk        (Ψ_PM = 14.57 mWb)
//   dec_vd  = −ωe·Lq·iq           →  −((s·iq)>>10) × 49 / adc_voltage  (Lq = 270 µH)
//   dec_vq += +ωe·Ld·id           →  +((s·id)>>10) × 27 / adc_voltage  (Ld = 150 µH)
// Division by adc_voltage uses ui16_foc_inv_adc_q16 (recomputed once per ms in systick —
// Cortex-M0 has no hardware divide; three software divides per 19 kHz ISR cost more).
// Sanity anchor: at 100 erps (s≈345) and 48 V (adc≈555): Vq_ff = 345×512/555 ≈ 318 Uk
// ≈ 9.1 V = 2π×100×0.01457 ✓.
// 2026-07-11 bench A/B: BOTH off → starts (a few strong jerks) then spins cleanly, Ik
// pinned at half-cap = voltage ceiling as modeled. ff alone back on (NUM=512) → the 2-3 Hz
// jerk/trip limit cycle returns, no steady spin. Verdict: vq_ff overshoots real BEMF —
// an ff constant even 10-15% high turns the feed-forward into positive feedback through
// the mechanical loop (speed → surplus volts → torque → speed), growing with speed until
// the 20 A trip. Immune to the slew limiter (2-3 Hz passes it) and to PI gains (the loop
// closes outside the current controller). Undershoot is benign: the integrator covers the
// deficit. So V2.2 runs ff at 75% (384) and calibrates in-situ: at steady full-throttle
// free-wheel, NUM_true = 384 × (1 + Ik_residual/vq_ff), with Ik from mode 16, erps from
// mode 17 (live, ×2), Vq from mode 12. Decoupling stays OFF until ff is calibrated.
// 2026-07-11 later: ff at 75% (384) STILL limit-cycles → the overshoot theory is dead
// too; the volts-per-erps constant is far from any computed value, or the no-ff Vq is
// not mostly BEMF at all (large no-load iq from a wrong angle offset would put resistive/
// cross-axis volts in it). STOP ASSUMING: this flash is a MEASUREMENT build — ff off
// (stable), live erps on mode 17; Vq (mode 12) vs erps at 2-3 steady speeds gives the
// real constant as a slope, R·iq as the intercept, and mode 10 exposes no-load iq.
#define FOC_BEMF_FF_ENABLE     0
#define FOC_DECOUPLING_ENABLE  0
// In-situ calibrated 2026-07-11: 455 Uk total Vq at 140 erps @ 51.1 V, no-load iq ≈ 0
// → NUM = 455×65536/(s×inv_adc) = 553 (Ψ ≈ 15.6 mWb). Used by the enable-time BEMF seed
// below even while the continuous ff stays disabled.
#define FOC_BEMF_FF_NUM        553
#define FOC_DEC_LQ_NUM         49
#define FOC_DEC_LD_NUM         27
// V2.1: vq_ff slew limit in Q4 Uk per PWM tick (0 = unlimited). Real BEMF changes only as
// fast as the rotor mechanically accelerates (≲0.1 Uk/ms even in a violent jerk); the
// speed ESTIMATE jumps instantaneously at sparse hall edges. Rate-limiting the ff lets it
// track real speed while the PI bridges estimate lag — this removes the BEMF double-count
// dump seen on the 2026-07-11 bench (integrator holds the lag volts, ff steps in on top,
// sum ≈ 2× BEMF → >20 A in ~1 ms → trip). 4/16 Uk per tick ≈ 4.75 Uk/ms ≈ 0.15 V/ms:
// ~30× real-BEMF slew, but a 170 Uk estimate step now spreads over ~36 ms of PI authority.
#define FOC_BEMF_FF_SLEW_Q4    4
// Priority anti-windup (AP32370 §7.4 / VESC): Vd has priority, Vq gets the remaining
// voltage radius √(840²−Vd²); PI_iq's Uk limits are set per cycle so PI output plus
// feed-forward stays inside the radius and the integrator can never wind past it.
#define FOC_PRIORITY_AW_ENABLE 1
#define FOC_UK_RADIUS_SQ       ((int32_t)FOC_PI_UK_LIMIT * (int32_t)FOC_PI_UK_LIMIT)
// Abort PRE_POSITION as soon as the freshly re-initialized PLL reports real speed —
// covers re-enabling while the rotor still spins (ebike_app re-engages up to
// ERPS_SPEED_OF_MOTOR_REENABLING = 160), where 150 ms of d-axis DC against a spinning
// rotor is a brake pulse + current spike. Decided INSIDE PRE_POSITION from post-pll_init
// data (a stale-speed check at motor_enable_pwm time is invalid: motor_just_starting
// forces pll_init on the first ISR0, and the pre-init hall_step/edge-age are stale and
// u16-wrap-prone — 2026-07-08 review findings 1 & 3). At 160 erps the PLL needs
// PLL_STARTUP_TRANSITIONS+1 edges ≈ 4 ms; alignment Vd is still < 1 V at that point.
// 226051 = 2^32/19000 = PLL q8.24 step per erps (see conversion table at pll_get_erps).
// FOC_STEP_20_ERPS_Q8_24 is shared by the abort threshold and the low-speed trust gate.
#define FOC_ALIGN_ABORT_ON_SPIN     1
#define FOC_STEP_20_ERPS_Q8_24      ((uint32_t)(226051u * 20u))  // 20 erps
// Over-current envelope hold: on isq > FOC_IQ_SOFT_LIMIT_SQ the ISR latches this many
// milliseconds of forced iq_ref = 0 (decremented + enforced by systick @1 kHz; the ISR
// itself uses a zero reference while the latch is set, so no ISR↔systick write race on
// i16_iq_ref and no 1 ms ramp-back while current is still over the limit).
#define FOC_OC_HOLD_MS  50
// Low-speed angle (post-mortem root cause #1): between ~50 and 300 motor rpm the stock PLL
// froze the angle at hall-center between edges (±30° sawtooth + 60° steps). Previous-sector
// speed IS valid there (any sector shorter than the 50 ms timeout), so extrapolate from the
// hall edge exactly like the 300–500 rpm regime; pll_on_pwm_tick's phase_acc_max clamp
// (+70° from the edge) bounds overshoot on deceleration, and the 50 ms timeout still resets
// to hall-center on stall. Also cut the forced hall-centered window after enable/timeout
// from 10 transitions (1.7 elec revs of six-step at every start) to 3.
#define FOC_LOWSPEED_INTERP          1
#define FOC_HALL_STARTUP_TRANSITIONS 3
// V2.3 (2026-07-11 night): rotate PI integrator states across angle-estimate steps larger
// than this threshold (q8.8; 2048 = 11.25°) so the stator voltage vector is continuous
// through hall-center jumps / interp corrections / handoffs. Smaller wander is left to
// the PI. Bench trip fingerprint proved 60° steps at ~20 A were the start/stop jerks.
#define FOC_ANGLE_STEP_ROTATE     0
#define FOC_ANGLE_STEP_MIN_Q8_8   2048
// V2.4 (2026-07-11): start CLOSED_LOOP directly from the hall-center angle — the legacy
// sine-commutation path proves on this motor that a ±30° start is smooth (it never
// aligns; its drive amplitude just ramps from 0, which our iq_ref ramp reproduces).
// PRE_POSITION's 150 ms 20 A bang-bang yank + handoff seam was the largest remaining
// start transient. The current loop is frame-consistent at standstill (applied and
// measured in the same estimated frame), the angle error costs ≤13% torque (cos 30°),
// and FOC_ANGLE_STEP_ROTATE keeps the first hall-center steps transient-free.
// foc_align_progress reads 253 for a direct-from-hall start (255 aligned, 254 abort).
// Set to 0 to restore alignment (required by the R/deadtime sweeps below).
// The define itself lives in motor.h — ebike_app.c's debug modes switch on it too.
#if FOC_ALIGN_SKIP && (FOC_R_SWEEP || FOC_DEADTIME_SWEEP || FOC_DIAG_HOLD_ALIGN)
#error "R/deadtime sweeps and DIAG_HOLD_ALIGN run inside PRE_POSITION: set FOC_ALIGN_SKIP 0"
#endif
// Gated on the same flag so FOC_LOWSPEED_INTERP=0 restores the EXACT pre-V2 PLL,
// including the 10-transition startup window — keeps the A/B fallback truly independent
// (round-2 review finding 7).
#if FOC_LOWSPEED_INTERP
#define PLL_STARTUP_TRANSITIONS      FOC_HALL_STARTUP_TRANSITIONS
#else
#define PLL_STARTUP_TRANSITIONS      10
#endif

// Counter widened to u32 so FOC_R_SWEEP's ~190000-cycle total doesn't wrap.
// Production builds (FOC_R_SWEEP=0, FOC_DIAG_HOLD_ALIGN=0) use only ~2850 counts
// so cost is academic.
static volatile uint32_t foc_align_cycle_cnt = 0;
volatile int16_t         foc_align_vref = 0;  // non-static so ebike_app.c mode-13 path can extern it
#if FOC_BEMF_FF_ENABLE && FOC_BEMF_FF_SLEW_Q4
// V2.1: slewed vq_ff state in Q4 Uk. ISR-only. Continuously maintained: ISR1 keeps
// firing while PWM is disabled, so the state keeps slewing toward the live speed
// target (decays to 0 at standstill via the hall timeout) — it cannot go stale
// across a disable/enable. Explicitly zeroed under the over-current hold and during
// PRE_POSITION cycles (when alignment is compiled in; FOC_ALIGN_SKIP builds rely on
// the continuous tracking above).
static int32_t foc_vq_ff_q4 = 0;
#endif
volatile uint8_t         foc_align_progress = 0;  // 0..255, exported for mode 18 telemetry

// ---- Stage 5: BREAK state ----
// Linear ramp of iq_ref from its value at release down to 0, over FOC_BREAK_CYCLES
// PWM ticks. PI stays in full control — no setpoint step, no wind-up, no E7 on release.
// Pattern from docs/foc_research/09_ap32370_v16_delta.md §3 (Infineon v1.6 FOC_CLOSED_LOOP_BREAK).
#define FOC_BREAK_CYCLES  3800u   // ~200 ms @ 19 kHz, fits u16
#define FOC_BREAK_ENTRY_IQ_MIN  8 // skip BREAK if iq_ref already below this (nothing to unwind)
static volatile uint16_t foc_break_cycle    = 0;
static volatile int16_t  foc_break_iq_start = 0;

// Bench-test override: bypass PI, drive a fixed Vq to prove the output stage independently of the
// current loop. Set to 1 only for bench validation; must be 0 on the road.
#define FOC_OPEN_LOOP_TEST 0
// Open-loop test Vq in PI-Uk units. ±MIDDLE_SVM_TABLE (840) is max.
// Only used when FOC_AUTO_SWEEP=0; otherwise overridden by sweep table entries.
#define FOC_TEST_VQ        200

// Bring-up override: disable PI_d (force Vd=0), run Iq-only closed loop.
// Diagnosis: Mode-13 readings show PI_d saturated at +803 → V vector points into +d instead of +q.
// With this set, PI_id is not called and Vd is forced 0; only PI_iq drives Vq.
// Re-enabled now that FOC_PI_SCALE is 16 (PI_d integrator winds 4× slower, should avoid saturation).
#define FOC_DISABLE_PI_D   0

// Auto-sweep: walks a table of (Vq, OFFSET) configurations while motor is enabled.
// Requires FOC_OPEN_LOOP_TEST=1. The current step number is exposed via foc_sweep_step_num
// and surfaced on the 860C display as "speed" (step 11 → 11.0 km/h).
#define FOC_AUTO_SWEEP     0
#define FOC_SWEEP_ON_MS    2000
#define FOC_SWEEP_GAP_MS   700

#if FOC_AUTO_SWEEP && !FOC_OPEN_LOOP_TEST
#error "FOC_AUTO_SWEEP requires FOC_OPEN_LOOP_TEST=1"
#endif

#if FOC_AUTO_SWEEP
typedef struct {
    int16_t  test_vq;
    uint8_t  angle_offset;  // Q8.8 upper byte (32=45°, 64=90°, 128=180°)
} foc_sweep_step_t;

static const foc_sweep_step_t foc_sweep_table[] = {
    // Fine sweep 2026-04-21: previous coarse sweep narrowed optimum to 120..128 range.
    // 2-count resolution, Vq=100 (halved from 200) to keep motor speed low → less back-EMF
    // disturbance → cleaner Id reading per step. Find OFFSET where Id ≈ 0 (display = 72
    // with the shifted +200 packing in ebike_app.c mode 11).
    { (int16_t) 100, (uint8_t)116 },
    { (int16_t) 100, (uint8_t)118 },
    { (int16_t) 100, (uint8_t)120 },
    { (int16_t) 100, (uint8_t)122 },
    { (int16_t) 100, (uint8_t)124 },
    { (int16_t) 100, (uint8_t)126 },
    { (int16_t) 100, (uint8_t)128 },
    { (int16_t)   0, (uint8_t)128 },  // cooldown
};
#define FOC_SWEEP_COUNT (sizeof(foc_sweep_table) / sizeof(foc_sweep_table[0]))

volatile int16_t  foc_sweep_vq_active = 0;
volatile uint8_t  foc_sweep_offset_active = 128;
volatile uint8_t  foc_sweep_step_num = 0;   // 0 = idle; 11..(10+COUNT) while sweeping
static uint8_t    foc_sweep_idx = 0;
static uint16_t   foc_sweep_elapsed_ms = 0;
static uint8_t    foc_sweep_in_gap = 0;

// Called from systick @ 1kHz. `active` gates the sweep — when false, resets state.
void foc_auto_sweep_tick(uint8_t active)
{
    if (!active) {
        foc_sweep_idx = 0;
        foc_sweep_elapsed_ms = 0;
        foc_sweep_in_gap = 0;
        foc_sweep_vq_active = 0;
        foc_sweep_step_num = 0;
        return;
    }
    if (foc_sweep_idx >= FOC_SWEEP_COUNT) {
        foc_sweep_vq_active = 0;  // sweep finished — stay quiet
        return;
    }
    foc_sweep_elapsed_ms++;
    if (!foc_sweep_in_gap) {
        foc_sweep_step_num      = foc_sweep_table[foc_sweep_idx].angle_offset;
        foc_sweep_vq_active     = foc_sweep_table[foc_sweep_idx].test_vq;
        foc_sweep_offset_active = foc_sweep_table[foc_sweep_idx].angle_offset;
        if (foc_sweep_elapsed_ms >= FOC_SWEEP_ON_MS) {
            foc_sweep_elapsed_ms = 0;
            foc_sweep_in_gap = 1;
            foc_sweep_vq_active = 0;  // gap: no power
        }
    } else {
        if (foc_sweep_elapsed_ms >= FOC_SWEEP_GAP_MS) {
            foc_sweep_elapsed_ms = 0;
            foc_sweep_in_gap = 0;
            foc_sweep_idx++;
        }
    }
}
#else  // !FOC_AUTO_SWEEP — keep symbols defined so systick/ebike_app can call unconditionally
volatile uint8_t foc_sweep_step_num = 0;
void foc_auto_sweep_tick(uint8_t active) { (void)active; }
#endif // FOC_AUTO_SWEEP

// Stage 6 diagnostic: step Kp/Ki through a table while motor runs, to find the
// largest gain the plant tolerates without soft-clamp thrash. Ki is pole-zero
// matched to each Kp via Ki = Kp × R·Ts/L (= Kp × 0.024 for R=68mΩ, L=150µH,
// Ts=1/19kHz). Step number on km/h field via foc_sweep_step_num. User reads
// Mode 16 (Ik) and Mode 12 (Vq) and motor behavior at each step.
// 2026-04-22 result: Kp=500 is near-optimal. Up-sweep showed growing jerks,
// down-sweep showed only slower accel with same steady state. Infrastructure
// retained off for future re-tuning (e.g., after dead-time comp lands).
#define FOC_KP_SWEEP 0

#if FOC_KP_SWEEP && FOC_AUTO_SWEEP
#error "FOC_KP_SWEEP and FOC_AUTO_SWEEP both write foc_sweep_step_num — pick one"
#endif
#if FOC_KP_SWEEP && FOC_R_SWEEP
#error "FOC_KP_SWEEP and FOC_R_SWEEP both use foc_sweep_step_num — pick one"
#endif
#if FOC_KP_SWEEP && FOC_DEADTIME_SWEEP
#error "FOC_KP_SWEEP and FOC_DEADTIME_SWEEP both use foc_sweep_step_num — pick one"
#endif

#if FOC_KP_SWEEP
#define FOC_KP_SWEEP_STEP_MS 4000u  // 4 s per step → 20 s total for 5 steps
typedef struct { uint16_t kp; uint16_t ki; } foc_kp_sweep_step_t;
static const foc_kp_sweep_step_t foc_kp_sweep_table[] = {
    // Span around the Stage C.2 derived default (1336/17). Ki/Kp maintains pole-zero
    // cancellation at R/L = 245 rad/s → Ki ≈ Kp × 0.01272. Best-sounding step identifies
    // where the plant actually lives post-dead-time-comp.
    {  500,  6 },  // 0.37× derived — pre-C.1 empirical floor
    {  900, 11 },  // 0.67× derived
    { 1336, 17 },  // 1.00× derived (new default)
    { 2000, 25 },  // 1.50× derived — probes higher bandwidth
    { 3000, 38 },  // 2.25× derived — probes where the plant breaks
};
#define FOC_KP_SWEEP_COUNT ((uint8_t)(sizeof(foc_kp_sweep_table)/sizeof(foc_kp_sweep_table[0])))

static uint8_t  foc_kp_sweep_idx      = 0xFF;   // sentinel: "not yet applied"
static uint16_t foc_kp_sweep_elapsed  = 0;

// Called from systick @ 1 kHz. Inactive (!active) → reset to step 0 on next activation.
void foc_kp_sweep_tick(uint8_t active) {
    if (!active) {
        foc_kp_sweep_idx     = 0xFF;
        foc_kp_sweep_elapsed = 0;
        foc_sweep_step_num   = 0;
        return;
    }
    uint8_t want_idx;
    if (foc_kp_sweep_idx == 0xFF) {
        // First tick of this engagement — start at step 0.
        want_idx = 0;
    } else {
        foc_kp_sweep_elapsed++;
        if (foc_kp_sweep_elapsed >= FOC_KP_SWEEP_STEP_MS
            && foc_kp_sweep_idx < FOC_KP_SWEEP_COUNT - 1) {
            foc_kp_sweep_elapsed = 0;
            want_idx = foc_kp_sweep_idx + 1;
        } else {
            want_idx = foc_kp_sweep_idx;
        }
    }
    if (want_idx != foc_kp_sweep_idx) {
        // Apply the new gains atomically; clear Ik (old integrator state was
        // accumulated against old Ki — applying new Ki to it would give a step
        // in Uk on the next cycle).
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        PI_iq.Kp = foc_kp_sweep_table[want_idx].kp;
        PI_iq.Ki = foc_kp_sweep_table[want_idx].ki;
        PI_id.Kp = foc_kp_sweep_table[want_idx].kp;
        PI_id.Ki = foc_kp_sweep_table[want_idx].ki;
        PI_iq.Ik = 0;
        PI_id.Ik = 0;
        __set_PRIMASK(primask);
        foc_kp_sweep_idx   = want_idx;
        foc_sweep_step_num = (uint8_t)(want_idx + 1);  // 1..N for display
    }
}
#else
void foc_kp_sweep_tick(uint8_t active) { (void)active; }
#endif // FOC_KP_SWEEP

__RAM_FUNC static __attribute__((always_inline)) inline void foc_pi_soft_reset(FOC_PI_t *pi) {
    pi->Ik = 0;
    pi->Uk = 0;
    pi->error = 0;
    pi->Uk_limit_status = 0;
}

static void foc_pi_reset(FOC_PI_t *pi) {
    pi->Kp = FOC_PI_KP;
    pi->Ki = FOC_PI_KI;
    pi->Scale_KpKi = FOC_PI_SCALE;
    // Halved Ik cap is a startup-E7 safety ceiling — full Uk lets Ik alone saturate Vq at
    // ±840 when rotor is hall-stuck, driving phase current past the peak trip before the
    // PI's error term ever rises to the mismatch. Full envelope gated behind a low-ERPS
    // iq_ref limit; see FOC_UNHALVE_IK_ENABLE above.
#if FOC_UNHALVE_IK_ENABLE
    pi->Ik_limit_max =  (int32_t)FOC_PI_UK_LIMIT << FOC_PI_SCALE;
#else
    pi->Ik_limit_max =  (int32_t)FOC_PI_UK_LIMIT << (FOC_PI_SCALE - 1);
#endif
    pi->Ik_limit_min = -pi->Ik_limit_max;
    pi->Uk_limit_min = -(int32_t)FOC_PI_UK_LIMIT;
    pi->Uk_limit_max =  (int32_t)FOC_PI_UK_LIMIT;
    foc_pi_soft_reset(pi);
}

__RAM_FUNC void foc_pi_init(void) {
    foc_pi_reset(&PI_iq);
    foc_pi_reset(&PI_id);
}
#endif // USE_REAL_FOC

// Startup window (in hall transitions) during which the PLL stays hall-centered with no
// interpolation. FOC builds shrink it (see FOC_HALL_STARTUP_TRANSITIONS above).
#ifndef PLL_STARTUP_TRANSITIONS
#define PLL_STARTUP_TRANSITIONS 10
#endif
int32_t debug_i32_Iw1 = 0;
int32_t debug_i_avg = 0;


// to debug isr 
volatile uint32_t debug_isr1_timer_start = 0;
volatile uint32_t debug_isr1_timer_end = 0;
volatile uint32_t debug_isr0_timer_start = 0;
volatile uint32_t debug_isr0_timer_end = 0;

//to check that adc conversion has been done when reading
volatile uint32_t ui32_adc_conversion_gr0 = 0;  
volatile uint32_t ui32_adc_conversion_gr1 = 0;


//+++++++++++++++  for cadence (and torque when spider logic is used)
// new wheel and cadence variables : moved to systick.c
// =============== VARIABLES PARTAGÉES =============== 
//volatile uint32_t ui32_pwm_ticks = 0;          // compteur soft 19kHz
//volatile uint32_t ui32_cadence_last_ticks[6] = {0};   // timestamps pédalage (codes 0..5)
//volatile uint32_t ui32_wheel_last_pwm_ticks = 0; // dernier front roue (ui32_pwm_ticks)

/****************************************************************************/
/*
    * - New pedal start/stop detection Algorithm (by MSpider65) -
    *
    * Pedal start/stop detection uses both transitions of both PAS sensors
    * ui8_temp stores the PAS1 and PAS2 state: bit0=PAS1,  bit1=PAS2
    * Pedal forward ui8_temp sequence is: 0x01 -> 0x00 -> 0x02 -> 0x03 -> 0x01
    * After a stop, the first forward transition is taken as reference transition
    * Following forward transition sets the cadence to 7RPM for immediate startup
    * Then, starting from the second reference transition, the cadence is calculated based on counter value
    * All transitions are a reference for the stop detection counter (4 time faster stop detection):
    */


//  -------- TABLE DE TRANSITION QUADRATURE 16→CODE -------------
//   index = (prev<<2) | curr
//   prev,curr ∈ [0..3] → 16 combinaisons possibles
//   mapping :
//     reverse : 00->01 (1), 01->11 (7), 11->10 (14), 10->00 (8)  ; table filled with 4
//     forward : 00->10 (2), 10->11 (11), 11->01 (13), 01->00 (4) ; table filled with 0...3
//     no-change / invalid : autres cas                           ; table filled with 5
const uint8_t ui8_cadence_transpose[16] = {
    /*0*/ 5,  /*1*/ 4,  /*2*/ 0,  /*3*/ 5,
    /*4*/ 3,  /*5*/ 5,  /*6*/ 5,  /*7*/ 4,
    /*8*/ 4,  /*9*/ 5,  /*10*/5,  /*11*/1,
    /*12*/5,  /*13*/2,  /*14*/4,  /*15*/5
};


        
// this function has to be called in ISR0 or ISR1 (at 19kHz) to collect the data that are processed in a systick irq at 1kHz
static inline __attribute__((always_inline))  void collect_wheel_cadence_data(){
    static uint8_t ui8_prev_cadence_state = 0;   // 2 bits combinés prev A/B
    static uint8_t ui8_prev_wheel_state = 0;
        
    static uint16_t ui16_wheel_blanking = 0;

    ui32_pwm_ticks++;
    // --- wheel sensor (with debounce blanking) ---
    uint8_t ui8_wheel_state = (uint8_t) XMC_GPIO_GetInput(IN_SPEED_PORT, IN_SPEED_PIN);
    if (ui16_wheel_blanking > 0) {
        ui16_wheel_blanking--;
    } else if (!ui8_prev_wheel_state && ui8_wheel_state) {
        ui32_wheel_last_pwm_ticks = ui32_pwm_ticks;
        ui16_wheel_blanking = WHEEL_SPEED_BLANKING_TICKS;
    }
    ui8_prev_wheel_state = ui8_wheel_state;

    // --- cadence sensor  (2 bits) ---
    uint8_t ui8_cadence_state = (uint8_t) (XMC_GPIO_GetInput(IN_PAS1_PORT, IN_PAS1_PIN ) | 
                                    ( XMC_GPIO_GetInput(IN_PAS2_PORT, IN_PAS2_PIN ) <<1 ));
    if ( ui8_cadence_state != ui8_prev_cadence_state) {
        uint8_t ui8_cadence_idx = ((ui8_prev_cadence_state << 2) | ui8_cadence_state) & 0x0F;
        uint8_t ui8_cadence_code = ui8_cadence_transpose[ui8_cadence_idx];
        ui32_cadence_last_ticks[ui8_cadence_code] = ui32_pwm_ticks; // enregistre l’instant du code
        ui8_prev_cadence_state = ui8_cadence_state;
    }    
}

// used to calculate hall angles based of linear regression of all ticks intervals
// are filled in irq0 and transmitted in ebike_app.c using segger_rtt_print 
#if ( GENERATE_DATA_FOR_REGRESSION_ANGLES == (1) )
uint16_t ticks_intervals[8]; // ticks intervals between 2 pattern changes;
uint8_t ticks_intervals_status; // 0 =  new data can be written; 1 data being written; 2 all data written, must be transmitted
#endif



static __attribute__((always_inline)) uint32_t update_moving_average(uint32_t new_value){
    battery_current_moving_avg_sum -= battery_current_moving_avg_buffer[battery_current_moving_avg_index];
    battery_current_moving_avg_buffer[battery_current_moving_avg_index] = new_value;
    battery_current_moving_avg_sum += new_value;
    battery_current_moving_avg_index = (battery_current_moving_avg_index + 1) & 0x3F; 
    // Retourne la moyenne actuelle
    return (battery_current_moving_avg_sum + 32) >> 6; // divide by 64; add 32 for better rounding
}
/*
inline __attribute__((always_inline)) uint32_t filtering_function(uint32_t ui32_temp_15b , uint32_t ui32_filtered_15b , uint32_t alpha){
    uint32_t ui32_temp_new = ui32_temp_15b * (16U - alpha);
    uint32_t ui32_temp_old =  ui32_filtered_15b * alpha;
    uint32_t ui32_filtered_value = ((ui32_temp_new + ui32_temp_old + (8)) >> 4);                    
    if (ui32_filtered_value == ui32_filtered_15b) {
        if (ui32_filtered_value < ui32_temp_15b)
            ui32_filtered_value++;
        else if (ui32_filtered_value > ui32_temp_15b)
            ui32_filtered_value--;
    }
    return ui32_filtered_value ;                  
}
*/


void VADC0_G0_0_IRQHandler() {  // VADC is configured to compare the total current (12bits) with "1000" and generate an irq
    ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT; // set the error to avoid that motor starts again
    // disable the motor
    motor_state = MOTOR_STATE_FAULT;
    ui8_motor_enabled = 0;
    motor_disable_pwm();
}

// Lecture atomique et rapide des Halls
__STATIC_INLINE uint8_t read_hall_pattern(void)
{
    // Supposons que HALL0, HALL1, HALL2 sont sur le même port
    uint32_t portval = IN_HALL0_PORT->IN;  // lecture unique du port
    // Extraction et positionnement exact des bits
    uint8_t pattern = 0;
    pattern |= (uint8_t)((portval >> IN_HALL0_PIN) & 1);      // Hall0 -> bit 0
    pattern |= (uint8_t)((portval >> IN_HALL1_PIN) & 1) << 1; // Hall1 -> bit 1
    pattern |= (uint8_t)((portval >> IN_HALL2_PIN) & 1) << 2; // Hall2 -> bit 2
    return pattern;
}

// this irq callback occurs when posif detects a new pattern 
__RAM_FUNC void POSIF0_0_IRQHandler(){
    hall_sample_t s;

    s.ticks   =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW); // Capture time stamp 
    s.pattern = read_hall_pattern() ;// capture hall pattern
    // Écriture atomique unique sur 32 bits
    hall_irq_sample.raw = s.raw;
    hall_event_pending = true; // juste un flag
}

// +++++++++++++    to calibrate ++++++++++++++++
uint8_t hall_calib_state = HALL_TO_CALIBRATE;
uint32_t hall_cal_sum[6];
uint16_t hall_cal_count[6];
uint16_t hall_cal_total_count;

// to debug
uint16_t base_angle_0;
uint16_t base_angle_1;
uint16_t base_angle_2;
uint16_t base_angle_3;
uint16_t base_angle_4;
uint16_t base_angle_5;
uint16_t sector_angle_0;
uint16_t sector_angle_1;
uint16_t sector_angle_2;
uint16_t sector_angle_3;
uint16_t sector_angle_4;
uint16_t sector_angle_5;

// function to call in main loop or every 25msec
void hall_calibrate(){
    if (hall_calib_state == HALL_MEASURED){
        uint32_t avg_duration[6];
        uint32_t total_duration = 0;
        uint16_t sector_angle[6] ; // angle in q8.8 (65356=360°) in this sector (begin with this index)
        uint16_t base_angle[6];    // angle at the begin of the sector

        // --- Moyenne par secteur ---
        for (int i = 0; i < 6; i++) {
            if (hall_cal_count[i] == 0) avg_duration[i] = 1; // éviter div0
            else avg_duration[i] = hall_cal_sum[i] / hall_cal_count[i];
            total_duration += avg_duration[i];
        }
    
        if (total_duration == 0) {
            hall_calib_state = HALL_CALIBRATION_ERROR; // sécurité
            return;
        }    
        // --- Calcul des angles Q16 (0..65536 = 360°) ---
        // accum_angle must be int32_t: sector_angle values sum to ~65536 and starting offset is
        // 6144, so the running total exceeds INT16_MAX. int16_t would overflow (UB) and also make
        // the rounding-correction branch below a no-op.
        int32_t offset = 24 << 8;
        int32_t accum_angle = offset; // 24 to match current table
        for (int i = 0; i < 6; i++) {
            // sector_angle[i] proportionnel à avg_duration[i] / total_duration
            sector_angle[i] = (uint16_t)((avg_duration[i] * 65536u) / total_duration);
            base_angle[i] = (uint16_t)accum_angle; // low 16 bits = angle mod 360°
            accum_angle += (int32_t)sector_angle[i];
        }
        // --- Corriger le dernier secteur pour compenser arrondi ---
        int32_t diff = (int32_t)(65536 + offset) - accum_angle;
        if (diff != 0) {
            sector_angle[5] = (uint16_t)((int32_t)sector_angle[5] + diff);
        }
        // fast copy in table used by iSR
        for (int i = 0; i < 6; i++) {
            ui16_sector_angle_q8_8[i] = sector_angle[i];
            ui16_base_sector_q8_8[i] = base_angle[i];
        }
        hall_calib_state = HALL_CALIBRATED;
        
        // to debug
        base_angle_0 = (base_angle[0] + 128) >> 8;
        base_angle_1 = (base_angle[1] + 128) >> 8;
        base_angle_2 = (base_angle[2] + 128) >> 8;
        base_angle_3 = (base_angle[3] + 128) >> 8;
        base_angle_4 = (base_angle[4] + 128) >> 8;
        base_angle_5 = (base_angle[5] + 128) >> 8;
        sector_angle_0 = sector_angle[0];
        sector_angle_1 = sector_angle[1];
        sector_angle_2 = sector_angle[2];
        sector_angle_3 = sector_angle[3];
        sector_angle_4 = sector_angle[4];
        sector_angle_5 = sector_angle[5];
    }
}
// ++++++++++++++ end for calibrate ++++++++++++++


// =========  filtrage sans reliquat du au calcul en entier =========
//int32_t diff = omega_mech - i32_omega_est X256;
//int32_t delta = diff >> OMEGA_ALPHA_SHIFT;
//if (delta == 0 && diff != 0)  delta = (diff > 0) ? 1 : -1;
//i32_omega_est X256 += delta;


void capture_3_phase_current_offset(){  // called by main
    // when motor is blocked since some time, we update first the ADC bias for Iu, iv, iW
    // when motor is not running (based on ui8_motor_enabled) we reset foc and foc PID
    // when motor is running we use a PI based on ID (calculated and filtered in ISR) to update FOC angle
    // in a second step we can calculate a value for foc angle based on rpm and current and apply pid as a correction.
    #define ADC_BIAS_SHIFT (9)
    #define SHIFT_BIAS_CURRENT_LPF 7

    static uint32_t ui32_ADC_Bias_Iu = 1<<(11+ADC_BIAS_SHIFT); // variable are shifted to increase accuracy
    static uint32_t ui32_ADC_Bias_Iv = 1<<(11+ADC_BIAS_SHIFT);
    static uint32_t ui32_ADC_Bias_Iw = 1<<(11+ADC_BIAS_SHIFT);
    // first when motor is not running, update adc bias
    if (ui8_motor_enabled == 0) {
            //ADC sequences - Iw -> Iv -> Iu  = default sequence set in ISR0
            //    VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            //    VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL); 
            // tests on Id Iq shows that Iu=I1, Iv= I2, Iw=I3 for this setting of alias !!!!!
        uint32_t I1 = VADC_I1_GROUP->RESD[VADC_I1_RESULT_REG]&0x0FFF; // IW is first measured current based on set up in ISR0
        uint32_t I2 = VADC_I2_GROUP->RESD[VADC_I2_RESULT_REG]&0x0FFF; // IV is second one
        uint32_t I3 = VADC_I3_GROUP->RESD[VADC_I3_RESULT_REG]&0x0FFF; // IU is third one 
        debug_I1 = I1; debug_I2 = I2; debug_I3 = I3;   
        // Read Iu ADC bias and apply filter
        //uint32_t Iu = ((uint32_t)(XMC_VADC_GROUP_GetResult(VADC_I1_GROUP , VADC_I1_RESULT_REG ) & 0x0FFF)) << 10 ; // << 10 to increase accuracy
        uint32_t Iu = I1 << ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iu =  (uint32_t) ((ui32_ADC_Bias_Iu * (((uint32_t) 1 << SHIFT_BIAS_CURRENT_LPF) - 1U)) + Iu) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iu = (uint16_t) (ui32_ADC_Bias_Iu >> ADC_BIAS_SHIFT) ;
        /* Read Iv ADC bias */
        //uint32_t Iv = ((uint32_t)XMC_VADC_GROUP_GetResult(VADC_I2_GROUP , VADC_I2_RESULT_REG ) & 0x0FFF) << 10;
        uint32_t Iv = I2 <<ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iv = (uint32_t) ((ui32_ADC_Bias_Iv * (((uint32_t) 1 << SHIFT_BIAS_CURRENT_LPF) - 1U)) + Iv) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iv = (uint16_t) (ui32_ADC_Bias_Iv >> ADC_BIAS_SHIFT) ;
        /* Read Iw ADC bias */
        //uint32_t Iw = ((uint32_t) XMC_VADC_GROUP_GetResult(VADC_I3_GROUP , VADC_I3_RESULT_REG ) & 0x0FFF) << 10;
        uint32_t Iw = I3 << ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iw = (uint32_t) ((ui32_ADC_Bias_Iw * (((uint32_t) 1 << SHIFT_BIAS_CURRENT_LPF) - 1U)) + Iw) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iw = (uint16_t) (ui32_ADC_Bias_Iw >> ADC_BIAS_SHIFT) ;
#if USE_REAL_FOC
        foc_pi_soft_reset(&PI_id);
        foc_pi_soft_reset(&PI_iq);
        i16_iq_ref = 0;
        i16_id_ref = 0;
#endif
    }
}

// ++++++++++++   for park transfom when sinus table is used +++++++++++++++++
#define SIN_TABLE_SIZE      256
#define ANGLE_TO_INDEX_SHIFT 8  // 16 bits Q8.8 → 8 bits d'index (256)

__attribute__((aligned(4), section(".rodata"))) const int16_t sin_table[SIN_TABLE_SIZE] = {
    0,804,1608,2411,3212,4011,4808,5602,6393,7180,7962,8740,9512,10279,11039,11793,
12540,13279,14010,14733,15447,16151,16846,17531,18205,18868,19520,20160,20788,21403,22006,22595,
23170,23732,24279,24812,25330,25833,26320,26791,27246,27684,28106,28511,28899,29269,29622,29957,
30274,30572,30853,31114,31357,31581,31786,31972,32138,32286,32413,32522,32610,32679,32729,32758,
32767,32758,32729,32679,32610,32522,32413,32286,32138,31972,31786,31581,31357,31114,30853,30572,
30274,29957,29622,29269,28899,28511,28106,27684,27246,26791,26320,25833,25330,24812,24279,23732,
23170,22595,22006,21403,20788,20160,19520,18868,18205,17531,16846,16151,15447,14733,14010,13279,
12540,11793,11039,10279,9512,8740,7962,7180,6393,5602,4808,4011,3212,2411,1608,804,
0,-804,-1608,-2411,-3212,-4011,-4808,-5602,-6393,-7180,-7962,-8740,-9512,-10279,-11039,-11793,
-12540,-13279,-14010,-14733,-15447,-16151,-16846,-17531,-18205,-18868,-19520,-20160,-20788,-21403,-22006,-22595,
-23170,-23732,-24279,-24812,-25330,-25833,-26320,-26791,-27246,-27684,-28106,-28511,-28899,-29269,-29622,-29957,
-30274,-30572,-30853,-31114,-31357,-31581,-31786,-31972,-32138,-32286,-32413,-32522,-32610,-32679,-32729,-32758,
-32768,-32758,-32729,-32679,-32610,-32522,-32413,-32286,-32138,-31972,-31786,-31581,-31357,-31114,-30853,-30572,
-30274,-29957,-29622,-29269,-28899,-28511,-28106,-27684,-27246,-26791,-26320,-25833,-25330,-24812,-24279,-23732,
-23170,-22595,-22006,-21403,-20788,-20160,-19520,-18868,-18205,-17531,-16846,-16151,-15447,-14733,-14010,-13279,
-12540,-11793,-11039,-10279,-9512,-8740,-7962,-7180,-6393,-5602,-4808,-4011,-3212,-2411,-1608,-804
};

// Multiplication Q15
__RAM_FUNC static __attribute__((always_inline)) inline int16_t mult_q15(int16_t a, int16_t b)
{
    int32_t temp = (int32_t)a * (int32_t)b;
    temp += 0x4000;  // arrondi
    return (int16_t)(temp >> 15);
}

__RAM_FUNC static __attribute__((always_inline)) inline void park_transform_q15(int16_t Ialpha, int16_t Ibeta, uint16_t angle_q8_8,
                        int16_t *Id, int16_t *Iq)
{
    // Index dans la table
    uint16_t index = (angle_q8_8 >> ANGLE_TO_INDEX_SHIFT) & (SIN_TABLE_SIZE - 1);
    uint16_t cos_index = (index + (SIN_TABLE_SIZE / 4)) & (SIN_TABLE_SIZE - 1);

    int16_t sin_t = sin_table[index];
    int16_t cos_t = sin_table[cos_index];

    // Park transform
    int16_t Id_tmp = mult_q15(Ialpha, cos_t) + mult_q15(Ibeta, sin_t);
    int16_t Iq_tmp = mult_q15(Ibeta, cos_t) - mult_q15(Ialpha, sin_t);

    *Id = Id_tmp;
    *Iq = Iq_tmp;
}

#if USE_REAL_FOC
__RAM_FUNC static __attribute__((always_inline)) inline int32_t foc_clamp(int32_t val, int32_t lo, int32_t hi)
{
    if (val > hi) return hi;
    if (val < lo) return lo;
    return val;
}

// Integer sqrt for the voltage-radius computation (input ≤ 840² < 2^20, ~10 iterations).
__RAM_FUNC static __attribute__((always_inline)) inline uint32_t foc_isqrt(uint32_t x)
{
    uint32_t res = 0;
    uint32_t bit = 1UL << 20;
    while (bit > x) bit >>= 2;
    while (bit) {
        if (x >= res + bit) { x -= res + bit; res = (res >> 1) + bit; }
        else res >>= 1;
        bit >>= 2;
    }
    return res;
}

__RAM_FUNC static __attribute__((always_inline)) inline void foc_pi_anti_windup(
    int32_t reference, int32_t feedback, FOC_PI_t *pi)
{
    pi->error = reference - feedback;
    // Plain Ik-clamping (per AP32370 §7.4 for current loops): always integrate,
    // rely on Ik limits to bound wind-up. Conditional-integration is reserved for
    // outer speed-loop PIs; on current loops it strands Ik wound up through
    // saturation events and breaks graceful stop-on-release (prior E7 cause).
    int32_t ik_new = ((int32_t)pi->Ki * pi->error) + pi->Ik;
    pi->Ik = foc_clamp(ik_new, pi->Ik_limit_min, pi->Ik_limit_max);
    int32_t uk_raw = (((int32_t)pi->Kp * pi->error) + pi->Ik) >> pi->Scale_KpKi;
    pi->Uk = foc_clamp(uk_raw, pi->Uk_limit_min, pi->Uk_limit_max);
    pi->Uk_limit_status = (pi->Uk != uk_raw) ? 1 : 0;  // informational only — mode 21 telemetry
}

__RAM_FUNC static __attribute__((always_inline)) inline void inverse_park_q15(
    int16_t Vd, int16_t Vq, uint16_t angle_q8_8,
    int16_t *Valpha, int16_t *Vbeta)
{
    uint16_t index = (angle_q8_8 >> ANGLE_TO_INDEX_SHIFT) & (SIN_TABLE_SIZE - 1);
    uint16_t cos_index = (index + (SIN_TABLE_SIZE / 4)) & (SIN_TABLE_SIZE - 1);
    int16_t sin_t = sin_table[index];
    int16_t cos_t = sin_table[cos_index];
    *Valpha = mult_q15(Vd, cos_t) - mult_q15(Vq, sin_t);
    *Vbeta  = mult_q15(Vd, sin_t) + mult_q15(Vq, cos_t);
}

#define SQRT3_OVER_2_Q15  28378  // sqrt(3)/2 * 32768 = 28377.7

__RAM_FUNC static __attribute__((always_inline)) inline void svpwm_center_clamp(
    int16_t Valpha, int16_t Vbeta,
    uint32_t *pwm_u, uint32_t *pwm_v, uint32_t *pwm_w)
{
    int32_t Va = (int32_t)Valpha;
    int32_t sqrt3_half_vbeta = ((int32_t)Vbeta * SQRT3_OVER_2_Q15 + 16384) >> 15;
    int32_t Vb = -(Va >> 1) + sqrt3_half_vbeta;
    int32_t Vc = -(Va >> 1) - sqrt3_half_vbeta;

    int32_t vmin = Va;
    if (Vb < vmin) vmin = Vb;
    if (Vc < vmin) vmin = Vc;
    int32_t vmax = Va;
    if (Vb > vmax) vmax = Vb;
    if (Vc > vmax) vmax = Vc;
    int32_t offset = MIDDLE_SVM_TABLE - ((vmax + vmin) >> 1);

    int32_t u = Va + offset;
    int32_t v = Vb + offset;
    int32_t w = Vc + offset;
    if (u < 0) u = 0; else if (u > PWM_COUNTER_MAX) u = PWM_COUNTER_MAX;
    if (v < 0) v = 0; else if (v > PWM_COUNTER_MAX) v = PWM_COUNTER_MAX;
    if (w < 0) w = 0; else if (w > PWM_COUNTER_MAX) w = PWM_COUNTER_MAX;
    *pwm_u = (uint32_t)u;
    *pwm_v = (uint32_t)v;
    *pwm_w = (uint32_t)w;
}
#endif // USE_REAL_FOC

volatile uint32_t debug_us_2_fronts = 0;
volatile uint32_t debug_angle_2_fronts = 0;

// ---------------- PLL types/state (kept visible to ISR1 so it can read pll.ui32_pll_step_q8_24) ----------------
typedef enum { PLL_STATE_FREE=0, PLL_STATE_SMOOTHING, PLL_STATE_FREEZE } pll_state_e;

typedef struct {
    uint32_t ui32_phase_acc_q8_24;
    uint32_t ui32_phase_acc_max_q8_24;
    uint32_t ui32_pll_step_q8_24; // step to add at each PWM (include pll correction or not depending on the case); there is a test to avoid negative value
    uint32_t ui32_hall_step_q8_24; // step to add at each PWM based only on the speed on previous sector
    int32_t  i32_integrator_q8_19;
    uint32_t pwm_counter;          // compteur global PWM only for pll purpose (timeout of hall)
    uint32_t ui32_last_hall_pwm_count;  // compteur capturé au dernier front hall

    uint16_t ui16_last_hall_phase_q8_8;

    // smoothing variables
    pll_state_e pll_state;
    uint32_t ui32_smoothing_step_q8_24;
    uint32_t ui32_smoothing_remaining_q8_24;
    uint32_t ui32_catchup_remaining_q8_24;

    uint8_t  hall_transition_count; // to detect we got at lest 2 transitions to calculate the speed
    bool     prev_seq_ok;           // V2: previous hall edge matched the forward sequence — a sector
                                    // dt is only trusted when TWO consecutive edges are seq-ok
                                    // (rocking across one boundary alternates ok/not-ok and would
                                    // otherwise fabricate a forward speed from the backward edge)
} pll_state_t;

// used variable (only in the 3 pll functions, and read-only from ISR1 for the inverse Park feedforward)
pll_state_t pll;
/* ---------------- Volatile / ISR shared ---------------- */
uint16_t g_pll_phase_q8_8 = 0; // is best position

// ************************************** begin of IRQ *************************
// *************** irq 0 of ccu8
//   it takes between 5 and 18 usec (so less than 26 usec)
__RAM_FUNC void CCU80_0_IRQHandler(void)
{
    // to debug


    static uint16_t ui16_prev_hall_ticks = 0;
    static uint8_t ui8_prev_hall_pattern = 0;
    
    // to set flux position
    uint16_t ui16_angle_no_ref_no_lead_q8_8;
    uint16_t ui16_angle_no_lead_q8_8;  // angle based on Hall or hybrid with ref angle but no lead angle
    //uint16_t ui16_hall_angle_no_ref_no_lead_q8_8;
    
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;   // local copy just for faster processing
    
    // read irq data before reading current time stamp (to be sure that time now follow the ISR timestamp)
    hall_sample_t hall_isr_sample_local;
    bool hall_event_pending_local = hall_event_pending;
    hall_isr_sample_local.raw = hall_irq_sample.raw;// Lecture atomique (32 bits)
        
    // get now timestamp
    uint16_t ui16_curr_ISR0_ticks = (uint16_t) (XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) );
    
    debug_isr0_timer_start = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);

    //uint16_t curr_ticks = (uint16_t)(XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW));
    //uint8_t curr_pattern = ui8_curr_hall_pattern;
    //hall_sample_t hs_local = hall_irq_sample;     // lecture atomique
    //bool hall_pending = hall_event_pending;

    if (motor_just_starting) {  // is true at first run and at each motor_enable
        motor_just_starting = false;
        valid_prev_hall_ticks = false;
        ui16_g_duty_cycle = 0;
        ui8_fw_hall_counter_offset = 0; // field weakening        
        ui8_curr_hall_pattern_local = read_hall_pattern();
        ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];               // get current sector
        ui16_curr_base_angle_q8_8 =  ui16_base_sector_q8_8[ui8_curr_sector] ;  // get current base angle
        ui8_prev_sector = (ui8_curr_sector>0) ? ui8_curr_sector-1 : 5;        // get previous sector
        pll_init(); // on initialise all PLL structure sur base de ui16_curr_base_angle_q8_8
#if USE_REAL_FOC
        foc_pi_init();
#endif
    }

    if (hall_event_pending_local) { //set on true in hall ISR when a new hall pattern occured
        hall_event_pending = false; // reset flag localement
        // split hall ISR data (pattern & timestamp)
        uint16_t ui16_curr_hall_ticks = hall_isr_sample_local.ticks; // Extraction from ISR
        ui8_curr_hall_pattern_local = hall_isr_sample_local.pattern;  

        ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];               // get current sector
        ui16_curr_base_angle_q8_8 =  ui16_base_sector_q8_8[ui8_curr_sector] ;  // get current base angle
        // get previous sector
        ui8_prev_sector = (ui8_curr_sector>0) ? ui8_curr_sector-1 : 5;
        //ui16_prev_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_prev_sector];  // get base of previous sector
        
        // Vérification de séquence
        bool seq_ok = (ui8_curr_hall_pattern_local == expected_pattern_table[ui8_prev_hall_pattern]);

        // Calculate time and angle interval only when previous timestamp is valid and sequence is valid
        uint16_t ui16_us_between_2_hall_fronts = 0;
        uint16_t ui16_angle_between_2_hall_fronts = 0;
        if (valid_prev_hall_ticks && seq_ok) {
            ui16_us_between_2_hall_fronts = ui16_curr_hall_ticks - ui16_prev_hall_ticks;
            if (ui16_us_between_2_hall_fronts == 0) ui16_us_between_2_hall_fronts = 1; // avoid division by 0
            ui16_angle_between_2_hall_fronts = ui16_curr_base_angle_q8_8 - ui16_prev_base_angle_q8_8;
        }
        // call even when sequence is wrong or when no valid_ui16_prev_hall_ticks
        pll_on_hall_event(ui16_us_between_2_hall_fronts, (uint16_t) ui16_curr_base_angle_q8_8, ui16_angle_between_2_hall_fronts, seq_ok);       // gère phase, speed, timeout
        ui16_prev_hall_ticks = ui16_curr_hall_ticks;
        ui8_prev_hall_pattern = ui8_curr_hall_pattern_local;  // used to check the sequence
        ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
        valid_prev_hall_ticks = true; // flag that says that we have a valid ticks
        
        // for debug
        debug_us_2_fronts = ui16_us_between_2_hall_fronts;
        debug_angle_2_fronts = (((uint32_t)ui16_angle_between_2_hall_fronts) * 360 ) >> 16;
        // check if hall calibration is required
        if (!seq_ok) {
            if (hall_calib_state == HALL_CALIBRATING) hall_calib_state = HALL_TO_CALIBRATE;
        } else if ((hall_calib_state == HALL_TO_CALIBRATE) && (ui16_us_between_2_hall_fronts < DT_US_TO_CALIBRATE)) { // vitesse > 500 rpm
            hall_calib_state = HALL_CALIBRATING;
            hall_cal_total_count = 6*200;
            for(uint8_t i=0;i<6;i++) { hall_cal_sum[i]=0; hall_cal_count[i]=0; }
        } else if ((hall_calib_state == HALL_CALIBRATING) && valid_prev_hall_ticks) {
            hall_cal_sum[ui8_prev_sector] += ui16_us_between_2_hall_fronts;
            hall_cal_count[ui8_prev_sector]++;
            hall_cal_total_count--;
            if (hall_cal_total_count == 0) hall_calib_state = HALL_MEASURED;
        }

    } // end of new hall front registerd in hall ISR

    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    
    // ---- incrémentation phase par step même si erreur séquence ----
    pll_on_pwm_tick();

    // ---- publication angle FOC/SVM ----
    ui16_angle_no_ref_no_lead_q8_8 = pll_get_angle_q8_8();
    ui16_angle_no_lead_q8_8 = ui16_angle_no_ref_no_lead_q8_8 + ((uint16_t)hall_reference_angle<<8);
    ui16_angle_for_id_prev_q8_8 = ui16_angle_no_lead_q8_8;
#if !USE_REAL_FOC
    // add lead angle
//    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (uint16_t)(ui8_g_foc_angle<<8);
    // here ui16_g_foc_angle_q8_8 is just based on hall velocity and a multiplicator (see systick).
    //ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (ui16_g_foc_angle_q8_8);
    // here we use the lead angle based on a table on velocity and a correction to set Id around 0
    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + ui16_lead_total_q8_8;
    uint8_t ui8_lut_index = (uint8_t)(ui16_SVM_table_index_q8_8 >> 8);

    // fill the PWM parameters;
    uint16_t temp_duty_cycle = (ui16_g_duty_cycle + 0x80) >> 8; // rounding
    uint8_t ui8_lut_index_A = (ui8_lut_index + 171) & 0xFF; // -120° = 256*2/3 ≈ 171
    int16_t svm_A = i16_LUT_SINUS[ui8_lut_index_A];
    PHASE_U_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_A * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256;

    uint8_t ui8_lut_index_B = ui8_lut_index ;
    int16_t svm_B = i16_LUT_SINUS[ui8_lut_index_B];
    PHASE_V_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_B * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256

    uint8_t ui8_lut_index_C = (ui8_lut_index + 85) & 0xFF; // + 120°
    int16_t svm_C = i16_LUT_SINUS[ui8_lut_index_C];
    PHASE_W_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256

    // updload of the shadow registers of PWM timers is done in ISR1 after the mid point
#endif // !USE_REAL_FOC
    

    #define DEBUG_IRQO_TIME (1) // 1 = calculate the time spent in irq0
    #if (DEBUG_IRQO_TIME == (1))
    debug_isr0_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    if (hall_calib_state == HALL_CALIBRATED) {  // we measure only when hall are calibrated to get more realistic values
        uint16_t temp  = XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) ;
        temp = temp - ui16_curr_ISR0_ticks;
        if (irq0_min > temp) irq0_min = temp; // store the in enlapsed time in the irq
        if (irq0_max < temp) irq0_max = temp; // store the max enlapsed time in the irq
    }
    #endif

    
    #if (uCPROBE_GUI_OSCILLOSCOPE == MY_ENABLED)
    //I_u = XMC_VADC_GROUP_GetResult(VADC_I1_GROUP , VADC_I1_RESULT_REG ) & 0x0FFF;
    //I_w = XMC_VADC_GROUP_GetResult(VADC_I3_GROUP , VADC_I3_RESULT_REG ) & 0x0FFF;
    //I_v = XMC_VADC_GROUP_GetResult(VADC_I2_GROUP , VADC_I2_RESULT_REG ) & 0x0FFF;
    
    // ProbeScope_Sampling must be called to update data displayed on PC in graph
    // if we do not require a high refresh rate, this could be set in another loop 
    ProbeScope_Sampling(); // this is here in a interrupt that run fast
    #endif

} // end of CCU80_0_IRQHandler

// ************* irq handler ******************************
#define DEBUG_IRQ1_TIME (1) // 1 = calculate time spent in irq1

__RAM_FUNC void CCU80_1_IRQHandler(){ // called when ccu8 Slice 3 reaches 1300 counting DOWN (= about 5 usec after mid point = adc conversion)    
// this function takes between 12 and 16 usec; so it ends before end of pwm cycle  (5+16 < 26)   
    #if (DEBUG_IRQ1_TIME == (1))
    // to debug max time in this iSR
    uint16_t start_ticks  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
    #endif

//    debug_isr1_timer_start = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW); // to know when ISR start running (at about timer 1200 when compare is set on 1300)
//    debug_isr1_timer_start++;

// collect wheel and cadence ticks to further process in 1 msec irq +++++++++++
    // this could be in isr0 or ISR1 (probably best in ISR0)
    collect_wheel_cadence_data();

// for debugging ; check when ADC conversion is done
//    ui32_adc_conversion_gr1 = ((VADC_G1->VFR) & 0xFF) ;
//    ui32_adc_conversion_gr0 = ((VADC_G0->VFR) & 0xFF) ;

#if !USE_REAL_FOC
// Enable shadow transfer for slice 0,1,2 for CCU80 Kernel (applies values ISR0 wrote to CR1S)
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2 );
#endif
// get phases currents (when ADC conversion is done)
        // it measures actual currents but angle must be one one that was apply for PWM and so it is the angle from isr 0 before update.
    // read the 3 ADC and substact the ADC bias and avg
    // calculate i_alpha and i_beta (clark transform)
    // fill cordic to get IQ ID (park transform)

    // Read current ADC (ADC synchronous conversion) 
    uint16_t I1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG]&0X0FFF; // first conversion = G1 ch 0
    uint16_t I2 = VADC_I2_GROUP->RES[VADC_I2_RESULT_REG]&0X0FFF; // second conversion = G0 ch 0
    uint16_t I3 = VADC_I3_GROUP->RES[VADC_I3_RESULT_REG]&0X0FFF; // third conversion = G1 ch 1
    
    // take care that result registers from ADC could contains different phase currents depending on rotor position (alias being used)
    // furthermore in some cases, only 2 currents from the 3 should be used (not in this version)
    // in this version, we just use a fix setting for alias
    // this is the alias being used and this code is normally not required because it is already in ADC init and here we use only 1 sequence for this debug
    
    //VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
    //VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
    
    int32_t i32_raw_Iu; int32_t i32_raw_Iv; int32_t i32_raw_Iw;
    // Here we use permutation 0 (see below) so Iu = I1, Iv=I2 , Iw = I3(with cordic offset = 128)
    i32_raw_Iu = (int32_t)I1; i32_raw_Iv = (int32_t)I2; i32_raw_Iw = (int32_t)I3; // here ADC in 12 bits

    int32_t i32_Iu = (i32_raw_Iu -(int32_t)ADC_Bias_Iu ) << 3; // change from 12 bits to 15 bits to use Q15 in cordic
    int32_t i32_Iv = (i32_raw_Iv - (int32_t)ADC_Bias_Iv ) << 3;
    int32_t i32_Iw = (i32_raw_Iw - (int32_t)ADC_Bias_Iw ) << 3;

    int32_t i_avg = (((i32_Iu + i32_Iv + i32_Iw) * (int32_t) DIV_3)) >>  SCALE_DIV_3 ; 
    i32_Iu -= i_avg;
    i32_Iv -= i_avg;
    i32_Iw -= i_avg;
    // here we have the 3 phase currents without offset in 15 bits

    debug_i32_Iu1 = i32_Iu;
    debug_i32_Iv1 = i32_Iv;
    debug_i32_Iw1 = i32_Iw;
    //debug_i_avg = i_avg;

// measure IDC
        //the resistance/gain in TSDZ8 is 4X smaller than in TSDZ2; still ADC is 12 bits instead of 10; so ADC 12bits TSDZ8 = ADC 10 bits TSDZ2
        // in TSDZ2, we used only the 8 lowest bits of adc; 1 adc step = 0,16A
        // In tsdz8, the resistance is (I expect) 0.003 Ohm ; So 1A => 0,003V => 0,03V (gain aop is 10)*4096/5Vcc = 24,576 steps
        //      SO 1 adc step 12bits = 1/24,576 = 0,040A
        // For 10 A, TSDZ2 should gives 10/0,16 = 62 steps
        // For 10 A, TSDZ8 shoud give 10*24,576 steps = 246 steps
        // to convert TSDZ8 steps 12bits  in the same units as TSDZ2, we shoud take ADC12bits *62/245,76 = 0,25 and divide by 4 (or >>2)
        // current is available in gr0 result 15 in queue 0 p2.8 and/or in gr1 result 152 (p2.8)
        // both results use IIR filters and so results are in 14 bits instead of 12 bits
        // use measurement from the 2 groups
    // changed when using infineon init for vadc (result in 12bits and in ch 1)
    uint32_t ui32_temp_adc_battery_current_15b = (XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_I4_RESULT_REG ) & 0xFFFF) <<3; // change from 12 to 15 digits 
    ui32_adc_battery_current_15b = ui32_temp_adc_battery_current_15b;

    uint32_t ui32_adc_battery_current_15b_moving_average = update_moving_average(ui32_temp_adc_battery_current_15b);
    if (ui32_adc_battery_current_15b_moving_average > (255 << 5)) { // clamp for safety ; << 5 because in TSDZ2 current is in ADC10 bits and max is 255
        ui32_adc_battery_current_15b_moving_average = 255 << 5;
    }  
    ui8_adc_battery_current_filtered = ui32_adc_battery_current_15b_moving_average  >> 5;

// perform security checks
    //security checks: could be moved after calculating Id, IQ if cordic is used
    // RMS IIR phase (32 bits suffisent)

    // carrés des phases
    uint32_t i32_Iu2 = (i32_Iu >> 3) * (i32_Iu >> 3); // reduce to 12 * 12 bits to avoid overflow in i32 in systicks
    uint32_t i32_Iv2 = (i32_Iv >> 3) * (i32_Iv >> 3);
    uint32_t i32_Iw2 = (i32_Iw >> 3) * (i32_Iw >> 3);

    // Phase current Peak protection
    if(i32_Iu2 > PHASE_PEAK_TRIP2 || i32_Iv2 > PHASE_PEAK_TRIP2 || i32_Iw2 > PHASE_PEAK_TRIP2) {
        fault_phase_current_peak = true;
        motor_state = MOTOR_STATE_FAULT;
        motor_disable_pwm();
        ui8_motor_enabled = 0;
    }

    // RMS IIR phase (assembleur-like)
    int32_t diff;
    diff = (int32_t)i32_Iu2 - (int32_t)ui32_Iu_rms_2_filt;
    ui32_Iu_rms_2_filt += diff >> PHASE_RMS_ALPHA;
    diff = (int32_t)i32_Iv2 - (int32_t)ui32_Iv_rms_2_filt;
    ui32_Iv_rms_2_filt += diff >> PHASE_RMS_ALPHA;
    diff = (int32_t)i32_Iw2 - (int32_t)ui32_Iw_rms_2_filt;
    ui32_Iw_rms_2_filt += diff >> PHASE_RMS_ALPHA;

    // RMS moteur (somme carrés)
    ui32_Imotor_rms_2_filt = ui32_Iu_rms_2_filt + ui32_Iv_rms_2_filt + ui32_Iw_rms_2_filt; 

    // Idc fast
    if(ui32_adc_battery_current_15b > IDC_FAST_TRIP) {
        fault_idc_fast = true;
        motor_state = MOTOR_STATE_FAULT;
        motor_disable_pwm();
        ui8_motor_enabled = 0;
    }

// calculate clack transform 
    int32_t I_Alpha_1Q31;
    int32_t I_Beta_1Q31;
    // when we use the 3 phase currents; I32_Ix is in 15 bits
    // V/W swapped in the output side (see PHASE_V/W CR1S assignment below) to match
    // the legacy SVM-LUT sequence. Iα is symmetric in (v,w); Iβ flips sign.
    I_Alpha_1Q31 = (((i32_Iu << 1) - (i32_Iw + i32_Iv)) * (int32_t) DIV_3) >> SCALE_DIV_3;
    I_Beta_1Q31 = ((i32_Iw - i32_Iv) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;
    //debug_Ialpha = I_Alpha_1Q31  ; // to get same units as Iu,Iv,Iw
    //debug_Ibeta = I_Beta_1Q31 ;

// apply park transform
    // 1) using table sinus
    // here we keep phases currents in 15 bits (it could be different for Cordic)
    // take care to use cordic_offset according to the used permutation (here 128 to be *256 for Q8_8)
#if USE_REAL_FOC
#if FOC_AUTO_SWEEP
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + ((uint16_t)foc_sweep_offset_active << 8);
#else
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + ((uint16_t)FOC_ANGLE_OFFSET << 8);
#endif
    // Feedforward for the ~1-PWM-cycle lag between ADC sample (θ₀, used for Park) and CR1S
    // application (θ₁ ≈ θ₀ + ω·T_pwm, used for inverse Park / SVM). pll.ui32_pll_step_q8_24
    // is the per-PWM-tick increment in Q8.24; shift by SPEED_FRAC_BITS (16) to Q8.8. At low
    // speed the step is ~0, so the correction self-disables.
    uint16_t ui16_pll_step_q8_8 = (uint16_t)(pll.ui32_pll_step_q8_24 >> SPEED_FRAC_BITS);
    uint16_t ui16_angle_cmd = ui16_angle + ui16_pll_step_q8_8;
#if FOC_ANGLE_STEP_ROTATE && USE_FULL_FOC_OUTPUT && !FOC_DISABLE_PI_D
    // V2.3: on an angle-estimate STEP (hall-center jumps, interp corrections at edges,
    // alignment handoff), rotate both PI integrators into the new frame so the applied
    // STATOR voltage vector stays continuous. Without this, unchanged (Vd,Vq) numbers at
    // a +60° angle mean the stator voltage instantly rotates 60° and V/L slews ~20 A of
    // current within a cycle — the trip fingerprint measured on the 2026-07-11 bench:
    // start trips (id,iq) ≈ (−0.87,+0.5)·22 A, stop trips mirrored. park_transform_q15
    // rotates a vector by −θ, which is exactly old-frame → new-frame for a +Δ step.
    // Compiled out under FOC_DISABLE_PI_D / duty-output fallbacks: there PI_id.Ik is a
    // dead variable and rotating into it would bleed the q integrator (review finding).
    {
        static uint16_t ui16_prev_park_angle_q8_8 = 0;
        int16_t i16_ang_step = (int16_t)(ui16_angle - ui16_prev_park_angle_q8_8);
        ui16_prev_park_angle_q8_8 = ui16_angle;
        // Magnitude in int32: -(int16)INT16_MIN wraps, and a 180° step (reachable via a
        // hall glitch / PLL re-seed) is exactly the case that must NOT skip the rotation.
        int32_t i32_step_mag = (i16_ang_step < 0) ? -(int32_t)i16_ang_step
                                                  : (int32_t)i16_ang_step;
        if (i32_step_mag > (int32_t)FOC_ANGLE_STEP_MIN_Q8_8) {
            // Rotate at Ik>>12 (= Uk×32, ≤ 26880, fits the q15 mult) instead of full
            // >>Scale: 32× less truncation per event — hall-center steps fire every
            // edge at low speed, so per-event floor bias accumulates audibly.
            int16_t vd_i = (int16_t)(PI_id.Ik >> 12);
            int16_t vq_i = (int16_t)(PI_iq.Ik >> 12);
            int16_t vd_r, vq_r;
            park_transform_q15(vd_i, vq_i, (uint16_t)i16_ang_step, &vd_r, &vq_r);
            PI_id.Ik = (int32_t)vd_r << 12;
            PI_iq.Ik = (int32_t)vq_r << 12;
        }
    }
#endif
#else
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);
#endif
    int16_t i16_id;
    int16_t i16_iq;
    // get Id, Iq with table
    park_transform_q15((int16_t) I_Alpha_1Q31, (int16_t) I_Beta_1Q31, ui16_angle, &i16_id, &i16_iq);
#if USE_REAL_FOC

#if USE_FULL_FOC_OUTPUT
#if FOC_OPEN_LOOP_TEST
    // Bench-test path: bypass PI and soft clamp so we isolate the output stage.
    int16_t Vd = 0;
#if FOC_AUTO_SWEEP
    int16_t Vq = foc_sweep_vq_active;
#else
    int16_t Vq = FOC_TEST_VQ;
#endif
#else
    // ---- Stage 5: BREAK state transition + handler ----
    // Rider released while we were driving: enter BREAK, snapshot current iq_ref.
    // Uses ui8_adc_battery_current_target (rider-intent signal, set by assist/throttle
    // logic at ebike_app.c:387,439,1353 — goes to 0 immediately on release, independent
    // of duty ramp). Entry skipped if iq_ref is already near zero (nothing to unwind).
    if (motor_state == MOTOR_STATE_CLOSED_LOOP
        && ui8_adc_battery_current_target == 0
        && i16_iq_ref > FOC_BREAK_ENTRY_IQ_MIN) {
        foc_break_iq_start = i16_iq_ref;
        foc_break_cycle    = 0;
        motor_state        = MOTOR_STATE_BREAK;
    }
    // BREAK handler: linearly ramp iq_ref from snapshot to 0 over FOC_BREAK_CYCLES.
    // PI runs normally below with this ramped value — no setpoint step, no wind-up.
    if (motor_state == MOTOR_STATE_BREAK) {
        int32_t remaining = (int32_t)(FOC_BREAK_CYCLES - foc_break_cycle);
        if (remaining < 0) remaining = 0;
        i16_iq_ref = (int16_t)(((int32_t)foc_break_iq_start * remaining) / FOC_BREAK_CYCLES);
        foc_break_cycle++;
        if (ui8_adc_battery_current_target > 0) {
            // Rider re-engaged mid-ramp — back to normal CLOSED_LOOP; Ik keeps its value.
            motor_state = MOTOR_STATE_CLOSED_LOOP;
        } else if (foc_break_cycle >= FOC_BREAK_CYCLES) {
            // Ramp complete; iq_ref = 0. Fall through to the flush block below and then
            // back to CLOSED_LOOP. ebike_app.c:591 disable path handles the IDLE transition.
            i16_iq_ref  = 0;
            motor_state = MOTOR_STATE_CLOSED_LOOP;
        }
    }
    // When user releases demand (iq_ref=0 and id_ref=0), flush the integrators so wound-up
    // Ik can't hold Vq high long after release. Avoid snapping Vq to 0 directly — that
    // causes a large di/dt on a spinning rotor (back-EMF into free-wheeling diodes) and
    // trips the battery-overcurrent fault. Letting PI run proportional-only gives a small
    // Vq that decays smoothly as the motor coasts down.
    if (i16_iq_ref == 0 && i16_id_ref == 0) {
        PI_id.Ik = 0;
        PI_iq.Ik = 0;
        PI_id.Uk_limit_status = 0;
        PI_iq.Uk_limit_status = 0;
    }
#if FOC_DISABLE_PI_D
    // Bring-up: PI_d disabled — force Vd=0, let inverse-Park produce pure q-axis voltage.
    foc_pi_anti_windup((int32_t)i16_iq_ref, (int32_t)i16_iq, &PI_iq);
    int16_t Vd = 0;
    int16_t Vq = (int16_t)PI_iq.Uk;

    int32_t isq = (int32_t)i16_id * i16_id + (int32_t)i16_iq * i16_iq;
    if (isq > FOC_IQ_SOFT_LIMIT_SQ) {
        Vd = 0; Vq = 0;
        foc_pi_soft_reset(&PI_iq);
    }
#else
    foc_pi_anti_windup((int32_t)i16_id_ref,  (int32_t)i16_id, &PI_id);
    int32_t Vd32 = PI_id.Uk;

    // ---- V2: over-current envelope + feed-forward + priority anti-windup ----
    // Order matters: the over-current latch is decided FIRST so the feed-forward terms can
    // be zeroed under it (round-2 review finding 2: an iq_ref=0 hold cannot cancel an
    // un-gated vq_ff — the PI's cancel authority is bounded at −840 while a bogus PLL step
    // can push vq_ff past that). With ff zeroed the PI window is the full ±840 and
    // regulating measured iq to a zero reference removes the drive within loop bandwidth —
    // no voltage snap (the old Vd=Vq=0 snap was the hex-2347 E7 mechanism).
    // PRE_POSITION is exempt from latching (round-2 finding 1): alignment bang-bangs at
    // the soft current limit BY DESIGN (its own isq back-off below), and latching there
    // killed the first 50 ms of every standstill start and polluted the episode counter.
    // A latch during BREAK also zeroes the BREAK ramp snapshot (round-2 finding 4), so the
    // reference cannot step back up to the remaining ramp when the hold expires.
    int32_t isq = (int32_t)i16_id * i16_id + (int32_t)i16_iq * i16_iq;
    if (isq > FOC_IQ_SOFT_LIMIT_SQ && motor_state != MOTOR_STATE_PRE_POSITION) {
        if (foc_overcurrent_hold == 0) {
            foc_soft_clamp_cnt++;   // edge-counted episodes
            // Freeze the trip-cycle operating point. Refreshes only on a NEW episode
            // (hold expired in between), so a ~2 Hz jerk cycle leaves a stable,
            // display-readable snapshot of the latest trip.
            foc_trip_id    = i16_id;
            foc_trip_iq    = i16_iq;
            foc_trip_angle = (uint8_t)(ui16_angle_cmd >> 8);
        }
        foc_overcurrent_hold = FOC_OC_HOLD_MS;
        if (motor_state == MOTOR_STATE_BREAK) foc_break_iq_start = 0;
    }
    int32_t oc_hold_active = (foc_overcurrent_hold != 0);

    int32_t s_q8_8 = (int32_t)ui16_pll_step_q8_8;        // elec speed, ≥0 (forward-only PLL)
    int32_t inv_adc_q16 = (int32_t)ui16_foc_inv_adc_q16; // 65536/Vdc_adc, refreshed @1 kHz
    int32_t vq_ff = 0;
#if FOC_BEMF_FF_ENABLE
    // ωe·Ψ_PM: max intermediate s×512 ≤ 707k, ×inv(≤218) after >>8 stays < 2^31.
    if (!oc_hold_active && motor_state != MOTOR_STATE_PRE_POSITION) {
        int32_t ff_target = (((s_q8_8 * FOC_BEMF_FF_NUM) >> 8) * inv_adc_q16) >> 8;
#if FOC_BEMF_FF_SLEW_Q4
        // V2.1: rate-limit toward the target so speed-estimate steps can't dump on top
        // of a wound integrator (see FOC_BEMF_FF_SLEW_Q4 comment at the define).
        int32_t d = (ff_target << 4) - foc_vq_ff_q4;
        if (d >  FOC_BEMF_FF_SLEW_Q4) d =  FOC_BEMF_FF_SLEW_Q4;
        if (d < -FOC_BEMF_FF_SLEW_Q4) d = -FOC_BEMF_FF_SLEW_Q4;
        foc_vq_ff_q4 += d;
        vq_ff = foc_vq_ff_q4 >> 4;
#else
        vq_ff = ff_target;
#endif
    }
#if FOC_BEMF_FF_SLEW_Q4
    else {
        foc_vq_ff_q4 = 0;   // hold / alignment: ff re-approaches BEMF from 0 via the slew
    }
#endif
#endif
#if FOC_DECOUPLING_ENABLE
    // −ωe·Lq·iq on d axis; +ωe·Ld·id on q axis. (s·i) ≤ 5.6M, >>10 then ×49 ×218 < 2^31.
    if (!oc_hold_active) {
        int32_t dec_vd = -(((((s_q8_8 * (int32_t)i16_iq) >> 10) * FOC_DEC_LQ_NUM) * inv_adc_q16) >> 16);
        Vd32 = foc_clamp(Vd32 + dec_vd, -(int32_t)FOC_PI_UK_LIMIT, (int32_t)FOC_PI_UK_LIMIT);
        vq_ff += ((((s_q8_8 * (int32_t)i16_id) >> 10) * FOC_DEC_LD_NUM) * inv_adc_q16) >> 16;
    }
#endif
    // PI_iq window. Always computed and always ff-aware (round-2 finding 6: with priority
    // AW off but ff on, a final clamp the PI cannot see re-creates hidden windup and makes
    // mode 21 lie). With all V2 flags off this reduces to the static ±840 / half-cap of
    // the April build. Vd priority under FOC_PRIORITY_AW_ENABLE: Vq gets the remaining
    // voltage radius; when ff exceeds it (over-speed) the window goes negative and the PI
    // is forced to pull back — correct field-limited behavior.
    {
#if FOC_PRIORITY_AW_ENABLE
        int32_t vq_avail = (int32_t)foc_isqrt((uint32_t)(FOC_UK_RADIUS_SQ - Vd32 * Vd32));
#else
        int32_t vq_avail = (int32_t)FOC_PI_UK_LIMIT;
#endif
        PI_iq.Uk_limit_max = foc_clamp(vq_avail - vq_ff, -(int32_t)FOC_PI_UK_LIMIT, (int32_t)FOC_PI_UK_LIMIT);
        PI_iq.Uk_limit_min = foc_clamp(-vq_avail - vq_ff, -(int32_t)FOC_PI_UK_LIMIT, (int32_t)FOC_PI_UK_LIMIT);
        // Tie the integrator to the same window (round-1 finding 5): Ik ≤ min(window,
        // static cap); foc_pi_anti_windup re-clamps Ik every cycle so an already-wound
        // integrator is pulled into the window within one PWM period. Degenerate-window
        // guard: when ff pushes both bounds below −cap the min must follow the max.
        // Static cap follows FOC_UNHALVE_IK_ENABLE (review 2026-07-11: a hardcoded
        // half-cap here silently defeated the flag — the q integrator, which carries
        // BEMF, stayed pinned at 420 Uk and the top-speed ceiling never moved).
#if FOC_UNHALVE_IK_ENABLE
        const int32_t ik_static_cap = (int32_t)FOC_PI_UK_LIMIT << FOC_PI_SCALE;
#else
        const int32_t ik_static_cap = (int32_t)FOC_PI_UK_LIMIT << (FOC_PI_SCALE - 1);
#endif
        int32_t ik_hi = PI_iq.Uk_limit_max << FOC_PI_SCALE;
        int32_t ik_lo = PI_iq.Uk_limit_min << FOC_PI_SCALE;
        if (ik_hi > ik_static_cap)  ik_hi = ik_static_cap;
        if (ik_lo < -ik_static_cap) ik_lo = -ik_static_cap;
        if (ik_lo > ik_hi)          ik_lo = ik_hi;
        PI_iq.Ik_limit_max = ik_hi;
        PI_iq.Ik_limit_min = ik_lo;
    }
    // While the hold is set, regulate to a zero reference (latched by ISR, decremented and
    // mirrored into i16_iq_ref by systick — no ISR↔systick RMW race, round-1 findings 7/8).
    int32_t iq_ref_now = oc_hold_active ? 0 : (int32_t)i16_iq_ref;
    foc_pi_anti_windup(iq_ref_now, (int32_t)i16_iq, &PI_iq);

    int16_t Vd = (int16_t)Vd32;
    int16_t Vq = (int16_t)foc_clamp(PI_iq.Uk + vq_ff,
                                    -(int32_t)FOC_PI_UK_LIMIT, (int32_t)FOC_PI_UK_LIMIT);
#endif // FOC_DISABLE_PI_D
#endif // FOC_OPEN_LOOP_TEST

    // ---- Stage 4: pre-position override ----
    // PI ran above (cheap — Uk is discarded here), but its Ik state will be preloaded
    // at the CLOSED_LOOP handoff, so any drift during alignment doesn't matter.
    if (motor_state == MOTOR_STATE_PRE_POSITION) {
#if FOC_ALIGN_ABORT_ON_SPIN
        // V2: rotor already spinning at re-engagement — abort alignment and hand off.
        // The PLL was re-initialized on the first ISR0 after enable, so a nonzero step
        // here is fresh data (needs PLL_STARTUP_TRANSITIONS+1 trusted edges ≈ 4 ms at
        // 160 erps; alignment Vd is still <1 V then). BEMF feed-forward picks up from
        // the same step value, so CLOSED_LOOP with soft-reset PIs is safe.
        // Telemetry (round-2 finding 9): progress reads 254 (vs 255 for a completed
        // alignment) on Mode 18, plus an abort counter for the debugger.
        if (pll.ui32_pll_step_q8_24 > FOC_STEP_20_ERPS_Q8_24) {
            foc_pi_soft_reset(&PI_id);
            foc_pi_soft_reset(&PI_iq);
            foc_overcurrent_hold = 0;
            foc_align_abort_cnt++;
            foc_align_progress = 254;
            motor_state = MOTOR_STATE_CLOSED_LOOP;
            // This cycle's Vd/Vq locals still hold the alignment-period wound-up PI
            // output (round-2 finding 3) — apply a null vector for this one cycle;
            // next cycle computes fresh PI + feed-forward.
            Vd = 0;
            Vq = 0;
        } else {
#endif
        if (foc_align_cycle_cnt < (uint32_t)(FOC_ALIGN_VREF_MAX * FOC_ALIGN_RAMP_DIV)) {
            foc_align_vref = (int16_t)(foc_align_cycle_cnt / FOC_ALIGN_RAMP_DIV);
        }
#if FOC_R_SWEEP
        else {
            // Post-ramp: step Vd through foc_r_vd_table. Each step holds for
            // FOC_R_STEP_CYCLES ticks. Step number surfaced via foc_sweep_step_num
            // so the km/h field (if wired to it) reflects the current step.
            uint32_t held = foc_align_cycle_cnt - (uint32_t)(FOC_ALIGN_VREF_MAX * FOC_ALIGN_RAMP_DIV);
            uint32_t idx  = held / FOC_R_STEP_CYCLES;
            if (idx >= FOC_R_NUM_STEPS) idx = FOC_R_NUM_STEPS - 1;
            foc_align_vref     = foc_r_vd_table[idx];
            foc_sweep_step_num = (uint8_t)(idx + 1);
        }
#elif FOC_DEADTIME_SWEEP
        else {
            uint32_t held = foc_align_cycle_cnt - (uint32_t)(FOC_ALIGN_VREF_MAX * FOC_ALIGN_RAMP_DIV);
            uint32_t idx  = held / FOC_DEADTIME_STEP_CYCLES;
            if (idx >= FOC_DEADTIME_NUM_STEPS) idx = FOC_DEADTIME_NUM_STEPS - 1;
            foc_align_vref     = foc_deadtime_vd_table[idx];
            foc_sweep_step_num = (uint8_t)(idx + 1);
        }
#else
        else {
            foc_align_vref = FOC_ALIGN_VREF_MAX;
        }
#endif
        Vd = foc_align_vref;
        Vq = 0;
        // Respect the soft-current clamp during alignment too: if a mis-aligned rotor
        // draws too much, back off. PI was reset by the same check above if it tripped.
        int32_t isq_pp = (int32_t)i16_id * i16_id + (int32_t)i16_iq * i16_iq;
        if (isq_pp > FOC_IQ_SOFT_LIMIT_SQ) { Vd = 0; Vq = 0; }

        foc_align_progress = (uint8_t)(((uint32_t)foc_align_cycle_cnt * 255u) / FOC_ALIGN_CYCLES_TOTAL);
        foc_align_cycle_cnt++;

        if (foc_align_cycle_cnt >= FOC_ALIGN_CYCLES_TOTAL) {
#if FOC_DIAG_HOLD_ALIGN
            // Diagnostic: stay in PRE_POSITION. Clamp counter so u16 doesn't wrap
            // and alignment progress pins at 255 on the display.
            foc_align_cycle_cnt = FOC_ALIGN_CYCLES_TOTAL;
            foc_align_progress  = 255;
#else
            // Handoff: preload Ik so Uk at first CLOSED_LOOP cycle equals what we're applying.
            PI_id.Ik = ((int32_t)foc_align_vref) << PI_id.Scale_KpKi;
            PI_iq.Ik = 0;
            PI_id.Uk_limit_status = 0;
            PI_iq.Uk_limit_status = 0;
            foc_overcurrent_hold = 0; // stale hold from a previous episode must not eat the start
            motor_state = MOTOR_STATE_CLOSED_LOOP;
            foc_align_progress = 255;
#endif
        }
#if FOC_ALIGN_ABORT_ON_SPIN
        } // end of abort-on-spin else
#endif
    }

    int16_t Valpha, Vbeta;
    inverse_park_q15(Vd, Vq, ui16_angle_cmd, &Valpha, &Vbeta);

    uint32_t pwm_a, pwm_b, pwm_c;
    svpwm_center_clamp(Valpha, Vbeta, &pwm_a, &pwm_b, &pwm_c);

#if FOC_DEADTIME_COMP_ENABLE
    // Corrects V_cmd by ±deadtime based on phase-current sign (V_actual = V_cmd - sign(I) × V_dt).
    // Hysteresis around zero avoids sign-flip chatter at current crossings.
    // pwm_a→U, pwm_c→V, pwm_b→W (V/W swap matches CR1S assignments below).
    int32_t dt_u = (i32_Iu > FOC_DEADTIME_I_THRESHOLD) ?  FOC_DEADTIME_SVM_UNITS
                 : (i32_Iu < -FOC_DEADTIME_I_THRESHOLD) ? -FOC_DEADTIME_SVM_UNITS : 0;
    int32_t dt_v = (i32_Iv > FOC_DEADTIME_I_THRESHOLD) ?  FOC_DEADTIME_SVM_UNITS
                 : (i32_Iv < -FOC_DEADTIME_I_THRESHOLD) ? -FOC_DEADTIME_SVM_UNITS : 0;
    int32_t dt_w = (i32_Iw > FOC_DEADTIME_I_THRESHOLD) ?  FOC_DEADTIME_SVM_UNITS
                 : (i32_Iw < -FOC_DEADTIME_I_THRESHOLD) ? -FOC_DEADTIME_SVM_UNITS : 0;
    pwm_a = (uint32_t)foc_clamp((int32_t)pwm_a + dt_u, 0, PWM_COUNTER_MAX);
    pwm_c = (uint32_t)foc_clamp((int32_t)pwm_c + dt_v, 0, PWM_COUNTER_MAX);
    pwm_b = (uint32_t)foc_clamp((int32_t)pwm_b + dt_w, 0, PWM_COUNTER_MAX);
#endif

    PHASE_U_TIMER_HW->CR1S = pwm_a;
    PHASE_V_TIMER_HW->CR1S = pwm_c;   // V/W swapped to match legacy SVM-LUT phase sequence
    PHASE_W_TIMER_HW->CR1S = pwm_b;
#else
    foc_pi_anti_windup((int32_t)i16_iq_ref, (int32_t)i16_iq, &PI_iq);

    int16_t vq = (int16_t)PI_iq.Uk;
    uint16_t foc_duty = (vq < 0) ? -vq : vq;
    uint16_t temp_duty = (foc_duty * 5 + 8) >> 4;
    uint16_t old_duty = (ui16_g_duty_cycle + 0x80) >> 8;
    if (temp_duty > old_duty) temp_duty = old_duty;

    // ui16_lead_total_q8_8 is 0 under FOC, so ui16_pll_step_q8_8 is the full feedforward here.
    uint16_t svm_index = ui16_angle_for_id_prev_q8_8 + ui16_lead_total_q8_8 + ui16_pll_step_q8_8;
    uint8_t lut_idx = (uint8_t)(svm_index >> 8);

    PHASE_U_TIMER_HW->CR1S = (uint32_t)(MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[(lut_idx + 171) & 0xFF] * temp_duty) >> 8));
    PHASE_V_TIMER_HW->CR1S = (uint32_t)(MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[lut_idx] * temp_duty) >> 8));
    PHASE_W_TIMER_HW->CR1S = (uint32_t)(MIDDLE_SVM_TABLE + ((i16_LUT_SINUS[(lut_idx + 85) & 0xFF] * temp_duty) >> 8));
#endif // USE_FULL_FOC_OUTPUT

    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 |
                        (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                        (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2 );

    if (ui8_id_iq_counter) {
        i32_id_sum += i16_id;
        i32_iq_sum += i16_iq;
        ui8_id_iq_counter--;
    }
#else
    if (ui8_id_iq_counter){ //used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 19000/200 = 95 measurements; here we take 64 measurements
        i32_id_sum += i16_id;
        i32_iq_sum += i16_iq;
        ui8_id_iq_counter--;
    }
#endif

    //debug_I1 = I1; debug_I2 = I2; debug_I3 = I3; // 12 bits
    //debug_Iu = i32_Iu; debug_Iv = i32_Iv; debug_Iw = i32_Iw;// 15 bits
    //debug_Iuvw =  debug_Iu + debug_Iv +debug_Iw;  // so in 15 bits
    //debug_va = ui16_a; debug_vb = ui16_b; debug_vc = ui16_c; // to debug
    //debug_cordic_offset = (int32_t)(((uint16_t)cordic_offset) <<8);
    //debug_Ialpha = (I_Alpha_1Q31 );  debug_Ibeta = (I_Beta_1Q31 ) ;
    //debug_id += ((i16_id - debug_id) + ((i16_id - debug_id > 0) ? 1 : (i16_id - debug_id < 0 ? -1 : 0))) >> 4;
    //debug_iq += ((i16_iq - debug_iq) + ((i16_iq - debug_iq > 0) ? 1 : (i16_iq - debug_iq < 0 ? -1 : 0))) >> 4;
    debug_angle = (int32_t) ui16_angle_for_id_prev_q8_8 ;
    debug_raw_id = i16_id; debug_raw_iq = i16_iq; // in 15 bits

    // to debug
    //uint16_t temp1e  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
    //temp1e = temp1e - start_ticks;
    //if (temp1e > debug_time_ccu8_irq1e) debug_time_ccu8_irq1e = temp1e; // store the max enlapsed time in the irq


    #if (DEBUG_IRQ1_TIME == (1))
    uint16_t temp1  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
    temp1 = temp1 - start_ticks;
    if (irq1_min > temp1) irq1_min = temp1; // store the min enlapsed time in the irq
    if (irq1_max < temp1) irq1_max = temp1; // store the min enlapsed time in the irq
    #endif
    debug_isr1_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
}  // end of CCU8_1_IRQ


void motor_enable_pwm(void) { //set posif with current position & restart the timers
#if USE_REAL_FOC
#if FOC_ALIGN_SKIP
    // V2.4: no alignment — closed loop from the first cycle, angle = hall-center from
    // the pll_init forced by motor_just_starting. iq_ref is still 0 here (systick ramps
    // it), and the release flush has zeroed the PI integrators, so voltage builds from
    // ~0 exactly like the legacy duty ramp. See FOC_ALIGN_SKIP comment at the define.
    foc_pi_soft_reset(&PI_id);               // don't rely on the release flush: a
    foc_pi_soft_reset(&PI_iq);               // FAULT-path disable can leave Ik wound
    // Rolling re-engagement (review 2026-07-11 finding 1): entering CLOSED_LOOP with
    // Ik=0 against live BEMF (~9 V at 100 erps) would brake hard through R+Ldi/dt until
    // Ki winds up. Seed the q integrator with the calibrated BEMF estimate; at standstill
    // (erps ≤ 10, hall timeout zeroes speed) the seed is skipped and Ik starts at 0.
    if (ui16_motor_speed_erps > 10) {
        int32_t s_seed = ((int32_t)ui16_motor_speed_erps * 226051) >> 16;  // erps → q8.8 step
        int32_t uk_seed = (((s_seed * FOC_BEMF_FF_NUM) >> 8) * (int32_t)ui16_foc_inv_adc_q16) >> 8;
        uk_seed = foc_clamp(uk_seed, 0, (int32_t)FOC_PI_UK_LIMIT);
        PI_iq.Ik = uk_seed << FOC_PI_SCALE;
        // The release flush (iq_ref==0 && id_ref==0 → Ik=0) would wipe the seed on the
        // first ISR cycle, up to 1 ms before systick applies the startup kick — arm the
        // reference here so the flush condition is false from cycle one.
        i16_iq_ref = FOC_IQ_REF_STARTUP_KICK;
    }
    motor_state = MOTOR_STATE_CLOSED_LOOP;   // also clears any prior FAULT
    foc_align_cycle_cnt = 0;
    foc_align_vref = 0;
    foc_align_progress = 253;                // mode-18 code: direct-from-hall start
    foc_overcurrent_hold = 0;                // stale hold must not eat the start
#else
    // Start with pre-position alignment; ISR1 transitions to CLOSED_LOOP after
    // FOC_ALIGN_CYCLES_TOTAL, or aborts early via FOC_ALIGN_ABORT_ON_SPIN once the
    // re-initialized PLL reports real speed (re-engagement while rolling). Deciding here
    // from pre-init PLL state is invalid — see the abort-on-spin comment in ISR1.
    motor_state = MOTOR_STATE_PRE_POSITION;  // also clears any prior FAULT
    foc_align_cycle_cnt = 0;
    foc_align_vref = 0;
    foc_align_progress = 0;
#endif
#endif
    motor_just_starting = true;
    // one solution to activate is to generate an event that starts all timers in a synchronized way
    // Enable Global Start Control CCU80  in a synchronized way
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0)){ // to be sure it is running
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    }
    // Note if we want to use one slice U, V or W to trigger VADC, we should activate the GPIO; see note for disable
}


void motor_disable_pwm(void) {
    // Preserve FAULT if a fault path set it just before calling us; otherwise go IDLE.
    if (motor_state != MOTOR_STATE_FAULT) motor_state = MOTOR_STATE_IDLE;
    // we stop and clear the 3 timers that control motor PWM
    XMC_CCU8_SLICE_StopClearTimer(PHASE_U_TIMER_HW);
    XMC_CCU8_SLICE_StopClearTimer(PHASE_V_TIMER_HW);
    XMC_CCU8_SLICE_StopClearTimer(PHASE_W_TIMER_HW);
    // slice CCU8_3 is not stopped becauses it is required to manage some tasks (speed, torque,...) 
    // Note: if we want to use slice 1 to manage a VADC trigger based on the channel 2 compare value, we should not stop the timer.
    //       we should then set all PWM gpio on Thri-state; this is still perhaps less secure
    // currently, when PWM timers are stopped, levels are set to passive LOW  
}

void get_curr_hall_pattern(){  // use to initialise at power on and in motor_enable()
    ui8_curr_hall_pattern = read_hall_pattern();
}


// ----------- here code used to manage pll ----------------

// ++++++++++ for debug ++++++++++++++++++++
uint32_t debug_phase_hall_acc_q8_24;
volatile int32_t debug_pll_angle = 0; // value of PLL (even when speed is to low for pll)
volatile int32_t debug_hall_angle= 0; // value on hall (interpolate only when there is enough transitions)
volatile uint32_t debug_dt_us_is_0_cnt = 0;
volatile uint32_t debug_pll_step = 0;
volatile uint32_t debug_hall_step = 0;  
volatile uint8_t debug_pll_case = 0;
volatile uint8_t debug_pll_phase_acc = 0;
volatile int32_t debug_pll_phase_error = 0;
volatile int32_t debug_p_term = 0;
volatile int32_t debug_i_term = 0;
volatile int32_t debug_angle_correction = 0;

volatile uint8_t debug_pll_phase_acc_max = 0;                
volatile uint32_t debug_pll_timeout_cnt = 0;
volatile uint32_t debug_case_smoothing = 0;
volatile uint32_t debug_case_freezing = 0;


/* ---------------- Helpers ---------------- */
//static inline int32_t i32_abs(int32_t v) { return (v < 0) ? -v : v; }

__RAM_FUNC static __attribute__((always_inline)) inline int32_t phase_diff_q8_8(uint16_t target, uint16_t current)
{
    int32_t d = (int32_t)target - (int32_t)current;
    if (d >  32767) d -= 65536;
    if (d < -32768) d += 65536;
    return d;
}

/* ---------------- Init ---------------- */
void pll_init(void)
{
    // se baser sur le secteur courant et la base angle déjà préparés
    uint16_t init_phase_q8_8 = ui16_curr_base_angle_q8_8;
    pll.ui32_phase_acc_q8_24 = ((uint32_t)init_phase_q8_8) << SPEED_FRAC_BITS;
    pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24 ;
    pll.ui32_pll_step_q8_24 = 0;
    pll.ui32_hall_step_q8_24 = 0;
    pll.i32_integrator_q8_19 = 0;
    pll.ui16_last_hall_phase_q8_8 = init_phase_q8_8;
    pll.hall_transition_count = 0;
    pll.pwm_counter = 0;
    pll.ui32_last_hall_pwm_count = 0;
    
    pll.pll_state = PLL_STATE_FREE;
    pll.ui32_smoothing_remaining_q8_24 = 0;
    pll.ui32_smoothing_step_q8_24 = 0;
    pll.ui32_catchup_remaining_q8_24 = 0;
    pll.prev_seq_ok = false;
}


/* ---------------- PWM tick integration (always called every PWM) ---------------- */
// called at each PWM cycle
// check for timeout (more than 50 msec since previous front -  check done in PWM ticks)
// When case = smoothing, apply smoothing step as long as needed, apply also pll step; when done switch to FREE
// When case =  freeze, do not apply pll step up to having catched all the catchup. ; when done, swtich to FREE
// When case = free, apply pll step (can be 0 or measured step depending on the way it has been filled at hall front)
// So, in most case position is interpolated but it can also be frozzen.
// clamp to a max value (usualy nex hall position + some margin e.g. 70° because hall interval is normally 60°)
// avoid moving position backward (pll step must be positive and in case on big error we freeze)
// Store position in Q8.8 in g_pll_phase_q8_8 used for updating PWM timers
__RAM_FUNC __attribute__((always_inline)) inline void pll_on_pwm_tick(void)
{
    pll.pwm_counter++;

    // Timeout handling
    if ((pll.pwm_counter - pll.ui32_last_hall_pwm_count) > HALL_TIMEOUT_TICKS) { // when time out occured
        uint16_t hall_center_q8_8 = pll.ui16_last_hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
#if USE_REAL_FOC && FOC_LOWSPEED_INTERP
        // V2 (guarded so the legacy USE_REAL_FOC=0 build stays behaviorally identical —
        // round-2 review finding 5): speed unknown on stall. In FOC builds the low-speed
        // regime keeps hall_step nonzero, so without this E04 blocked-motor detection
        // would never see erps drop; the legacy build zeroes hall_step in its own frozen
        // branch as before.
        pll.ui32_hall_step_q8_24 = 0;
        pll.prev_seq_ok = false;      // next sector dt spans the stall — don't trust it
#endif
        pll.i32_integrator_q8_19 = 0; // Q19 because ki is in Q11 (so it is q8 /q11)
        pll.hall_transition_count = 0;  // reset count
        // IMPORTANT: remettre la référence pour éviter rebouclage immédiat
        pll.ui32_last_hall_pwm_count = pll.pwm_counter;
        pll.pll_state = PLL_STATE_FREE;
        pll.ui32_smoothing_remaining_q8_24 = 0;
        pll.ui32_smoothing_step_q8_24 = 0;
        pll.ui32_catchup_remaining_q8_24 = 0;
        #ifdef DEBUG_PLL
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24 ;
        debug_pll_timeout_cnt++;
        #endif
        return;
    }
    
    
    uint32_t step_q8_24 = pll.ui32_pll_step_q8_24 ; 

    switch(pll.pll_state) {
        case PLL_STATE_FREE:
            
            break;
        case PLL_STATE_SMOOTHING:
            step_q8_24 += pll.ui32_smoothing_step_q8_24; // add smoothing to pll step
            if (pll.ui32_smoothing_remaining_q8_24 > pll.ui32_smoothing_step_q8_24) {
                pll.ui32_smoothing_remaining_q8_24 -= pll.ui32_smoothing_step_q8_24;
            } else {
                pll.pll_state = PLL_STATE_FREE;
            }
            break;
        case  PLL_STATE_FREEZE : 
            step_q8_24 = 0;              // avoid any increase
            // continue when catchup is not done
            if (pll.ui32_catchup_remaining_q8_24 > pll.ui32_pll_step_q8_24) {
                pll.ui32_catchup_remaining_q8_24 -= pll.ui32_pll_step_q8_24;
            } else {
                pll.pll_state = PLL_STATE_FREE;
            }
        break;    
    }

    // Protection contre overflow avant clamp
    uint32_t space_q8_24 = pll.ui32_phase_acc_max_q8_24 - pll.ui32_phase_acc_q8_24;

    uint32_t new_angle;
    if (step_q8_24 >= space_q8_24) {
        // Empêcher un overflow : saturer directement
        new_angle = pll.ui32_phase_acc_max_q8_24;
    } else {
        // Pas de risque d'overflow : addition normale
        new_angle = pll.ui32_phase_acc_q8_24 + step_q8_24;
    }

    // Clamp final (garde la logique originale : cast signed avec wrap-safe)
    if ((int32_t)(new_angle - pll.ui32_phase_acc_max_q8_24) > 0) {
        pll.ui32_phase_acc_q8_24 = pll.ui32_phase_acc_max_q8_24;
    } else {
        pll.ui32_phase_acc_q8_24 = new_angle;
    }
    
    g_pll_phase_q8_8 = pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS;

    #ifdef DEBUG_PLL
   // apply step on hall for debug (comparison haal/pll)
    debug_phase_hall_acc_q8_24 += pll.ui32_hall_step_q8_24; // automatic wrap
    debug_hall_angle = (uint16_t)(debug_phase_hall_acc_q8_24 >> SPEED_FRAC_BITS);

    debug_pll_angle = (uint16_t)(pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS);
    #endif
}

        
// ---------------- Hall event from ISR PWM (dt_us already computed) ---------------- 
// called when a hall front occurs, update phase_acc, speed to be used by ISR0; (keep also integrator for pll)
// apply different rules:
// when sequence is wrong, discard (keep phase and speed)
// When low number of transitions (at start) , position = hall centerd and speed = 0, case = FREE
// when speed is low, use hall position centered + speed = 0, case = FREE
// when speed is lower than start pwm, use hall position + speed from previous sector, case = FREE
// above this speed use PLL logic
//       if phase error exceed a limit (hall in advance on estimated and so we must increase furthermore the phase):
//             split the error in 2 parts : part exceeding the limit is handle by smooting, the limit part is handled by PLL)
//       if phase error is lower than limit, new pll step is calculated on the whole error but
//             exceeding part will be managed by freezing (no change of phase as long as the exceeding part has not been consumed by pll_step)
//       When error is within the limits, PLL is used based on the whole error

__RAM_FUNC __attribute__((always_inline)) inline void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8,bool seq_ok)
{
    // calculate measured speed based on previous sector using math.div
    if (dt_us < DT_US_MAX_SPEED) { 
        dt_us = DT_US_MAX_SPEED; 
        #ifdef DEBUG_PLL
        debug_dt_us_is_0_cnt++;
        #endif
    } // avoid overflow in some multiplication
    // start division; result will be in Q24
    /* Unsigned division is selected */
    #define MATH_DIVCON_USIGN_Pos                 (2UL)                     /*!< MATH DIVCON: USIGN (Bit 2)                                  */
    #define XMC_MATH_UNSIGNED_DIVISION                    ((uint32_t) 1 << MATH_DIVCON_USIGN_Pos)
    MATH->DIVCON = XMC_MATH_UNSIGNED_DIVISION;
    MATH->DVD    = (uint32_t)FACTOR_INV_DT_US_Q0_16;
    // Prevent division by zero - clamp to minimum safe value
    uint32_t dt_us_safe = (dt_us == 0) ? 1 : dt_us;
    MATH->DVS    = dt_us_safe;
    
    //pll.prev_hall_phase_q8_8 = pll.ui16_last_hall_phase_q8_8;
    pll.ui16_last_hall_phase_q8_8 = hall_phase_q8_8;

    // --- update pwm counter to avoid timeout
    pll.ui32_last_hall_pwm_count = pll.pwm_counter;

#if USE_REAL_FOC && FOC_LOWSPEED_INTERP
    // V2: a sector dt is trusted only after TWO consecutive seq-ok edges. Rocking across
    // one hall boundary alternates seq-ok/not-ok (the ignored backward edge still updates
    // the prev-edge timestamp in ISR0), so its dt values are garbage — extrapolating from
    // them applied torque up to ~100° off at rocking starts (2026-07-08 review finding 4).
    bool dt_trusted = seq_ok && pll.prev_seq_ok;
    pll.prev_seq_ok = seq_ok;
#endif
    if (!seq_ok) return; // keep phase & speed, next PWM increments by speed

    // when speed is unknow, phase is aligned on hall + 30° and speed is set on 0 (no interpolation)
    if (pll.hall_transition_count < PLL_STARTUP_TRANSITIONS) {
        uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.i32_integrator_q8_19 = 0;
        pll.hall_transition_count++;
        pll.ui32_hall_step_q8_24 = 0;
 
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24; // to debug
        debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
        debug_pll_case = 0;
        #endif
        return;
    }

#if USE_REAL_FOC && FOC_LOWSPEED_INTERP
    // V2 global trust gate (round-2 review finding 0): an untrusted dt must never become a
    // speed while the machine has no recent trusted speed — a rocking start can fabricate
    // a SHORT dt (backward edge updated the prev-edge timestamp), which would bypass a gate
    // placed only in the slow-dt branch and feed a bogus fast speed into the BEMF
    // feed-forward and the alignment abort. With recent trusted speed (> 20 erps) an
    // untrusted edge falls through to the pre-V2 machinery, whose ±20° smoothing/freeze
    // clamps handle a one-off glitched dt better than freezing the angle at speed would.
    if (!dt_trusted && pll.ui32_hall_step_q8_24 < FOC_STEP_20_ERPS_Q8_24) {
        uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.ui32_hall_step_q8_24 = 0;
        pll.i32_integrator_q8_19 = 0;
        pll.pll_state = PLL_STATE_FREE;
        return;
    }
#endif

    // here we perform some calculation waiting for the result of the math.div
    // at low speed, we do not have to wait for division result
    if (dt_us > DT_US_LOW_SPEED) { // very low speed
#if USE_REAL_FOC && FOC_LOWSPEED_INTERP
        // V2: when the previous-sector dt is trusted (two consecutive seq-ok edges, and
        // this branch only runs when the sector completed within the 50 ms timeout), do
        // NOT freeze at hall-center (±30° sawtooth — post-mortem root cause #1). Fall
        // through: the dt_us > DT_US_START_PLL_SPEED regime below applies edge-based
        // extrapolation identically for this speed too, and phase_acc_max (+70° from the
        // edge) bounds overshoot on deceleration. Untrusted dt (rocking, first edges
        // after a stall) keeps the original frozen hall-center behavior.
        if (!dt_trusted)
#endif
        {
            // use only hall position (centered)
            uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8;
            pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
            pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
            pll.ui32_pll_step_q8_24 = 0;
            pll.i32_integrator_q8_19 = 0;
            pll.ui32_hall_step_q8_24 = 0; // discard iterpolation
            pll.pll_state = PLL_STATE_FREE;
            #ifdef DEBUG_PLL
            debug_pll_case = 1;
            debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24; // to debug
            debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
            #endif
            return;
        }
    }

    // calculate phase error before having the result of division
    int32_t phase_est_q8_8 = (int32_t)(pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS);
    int32_t e_q8_8 = phase_diff_q8_8(hall_phase_q8_8, (uint16_t)phase_est_q8_8);
    #ifdef DEBUG_PLL
    debug_pll_phase_error = e_q8_8;
    #endif

    int32_t max_error_q8_8 = SMOOTHING_LIMIT_Q8_8;

    // Determine smoothing / freeze / free
    if (e_q8_8 > max_error_q8_8) {
        // hall ahead → apply smoothing
        pll.ui32_smoothing_remaining_q8_24 = (e_q8_8 - max_error_q8_8) << SPEED_FRAC_BITS;
        e_q8_8 = max_error_q8_8; // limit the part being used for pll because remaining is taken by smoothing
        pll.ui32_smoothing_step_q8_24 = pll.ui32_smoothing_remaining_q8_24 >> SMOOTHING_BITS; // split on 8 pwm cycle
        pll.pll_state = PLL_STATE_SMOOTHING;
        #ifdef DEBUG_PLL
        debug_pll_case = 3;
        debug_case_smoothing++;
        #endif
    } else if (e_q8_8 < -max_error_q8_8) {
        // hall behind → freeze PLL

        pll.ui32_catchup_remaining_q8_24 = (-e_q8_8 - max_error_q8_8) << SPEED_FRAC_BITS;
        pll.pll_state = PLL_STATE_FREEZE;
        #ifdef DEBUG_PLL
        debug_pll_case = 4;
        debug_case_freezing++;
        #endif
    } else {
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_pll_case = 5;
        #endif
    }

    //  next line (commented) gives normal code if we should not take care to increase precision of cumulative I term
    //int32_t p_term_q8_8 = (e_q8_8 * (int32_t) KP_Q11) >> 11; // Si KP = 160 => 160/2048 = environ 0,1:
    int32_t p_term_q8_19 = (e_q8_8 * (int32_t) KP_Q11) ; // here we keep the value *2048 for better accuracy in the sum

    //int32_t i_delta_q8_8 = (e_q8_8 * (int32_t) KI_Q11) >> 11;  // si Ki = 16 = > 16/2048 = environ 0,01
    int32_t i_delta_q8_19 = (e_q8_8 * (int32_t) KI_Q11) ;  // here we keep the value *2048 for better accuracy in the sum

    pll.i32_integrator_q8_19 += i_delta_q8_19;  // here we still have extended precision
    // clamp integrator 
    if (pll.i32_integrator_q8_19 > INTEGRATOR_MAX_Q8_19) pll.i32_integrator_q8_19 = INTEGRATOR_MAX_Q8_19;
    else if (pll.i32_integrator_q8_19 < INTEGRATOR_MIN_Q8_19) pll.i32_integrator_q8_19 = INTEGRATOR_MIN_Q8_19;

    // calculate angle correction in the same units as angle between 2 fronts (so q8.8)
    int32_t i32_angle_correction_q8_8 = (p_term_q8_19 + pll.i32_integrator_q8_19) >> 11; // angle correction is now in q8.8 = same units as angle interval


    // get result of division
    uint32_t inverse_dt_us_q16 = ((uint32_t) MATH->QUOT);
    uint32_t ui32_hall_step_q8_24 = ((uint32_t) ui16_angle_between_2_hall_fronts_q8_8) * inverse_dt_us_q16 ; // q24 to keep precision during cumul at low speed
    
    // clamp step ; !!! this is not 100% required
    if (ui32_hall_step_q8_24 > MAX_SPEED_Q8_24) ui32_hall_step_q8_24 = MAX_SPEED_Q8_24; // step when speed is more than 6000 rpm
    
    pll.ui32_hall_step_q8_24 = ui32_hall_step_q8_24; // used to provide RPM, ERPS and Velocity; could be avoided if using pll_step
    #ifdef DEBUG_PLL
    debug_hall_step = ui32_hall_step_q8_24 >> SPEED_FRAC_BITS;
    #endif

    if (dt_us > DT_US_START_PLL_SPEED) { // speed is less than required for PLL: use hall position with interpolation based on last sector speed
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_phase_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = ui32_hall_step_q8_24; 
        pll.i32_integrator_q8_19 = 0;
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_pll_case = 2;
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24;
        debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
        #endif
        return;
    } 

    // from here we can apply PLL (but perhaps with smooting or freezing)
    // total angle = ui16_angle_between_2_hall_fronts_q8_8 + angle_correction_q8_8; only if > 0
    int32_t i32_total_angle_q8_8 = (int32_t)ui16_angle_between_2_hall_fronts_q8_8 + i32_angle_correction_q8_8;
    if (i32_total_angle_q8_8 < 0) i32_total_angle_q8_8 = 0; // avoid backward rotating
    // calculate total step (including pll correction)
    uint32_t ui32_pll_step_q8_24 = ((uint32_t) i32_total_angle_q8_8)  * inverse_dt_us_q16 ; // in Q24
    // clamp to max 
    if (ui32_pll_step_q8_24 > MAX_SPEED_Q8_24) {
        ui32_pll_step_q8_24 = MAX_SPEED_Q8_24; // step when speed is more than 6000 rpm
    }
    pll.ui32_pll_step_q8_24 = ui32_pll_step_q8_24;
    // we do not updateppl.ui32_phase_acc_q8_24 because we use PLL
    pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
    
    #ifdef DEBUG_PLL
    // for debug
    debug_phase_hall_acc_q8_24 = ((uint32_t)hall_phase_q8_8) << SPEED_FRAC_BITS; // to debug
    debug_p_term = p_term_q8_19 >> 11;
    debug_i_term = pll.i32_integrator_q8_19 >> 11;
    debug_pll_step = ui32_pll_step_q8_24 >> SPEED_FRAC_BITS; // in q8.8
    debug_angle_correction = i32_angle_correction_q8_8;
    debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
    #endif
}



/* ---------------- Accessors ---------------- */
inline uint16_t pll_get_angle_q8_8(void) { return g_pll_phase_q8_8; }

//  rpm 	erps	us/rotation	us/transition	step_q8_24  velocity_q8_8X1024  PWM/transition
//  100	   7	     150000	        25000	   1507006           447               475,0
//  500	  33	      30000	         5000	   7535030          2237                95,0
// 3000	 200	       5000	          833	  45210182         13422                15,8
// 4700	 313	       3191	          532	  70829285         21027                10,1
// 6000	 400	       2500	          417	  90420364         26844                 7,9

// Ratios:  to convert, multiply by 
// step => rpm       0,00006635673344    = 4453  >> 26 (first >> 10 then * then >> 16)
// step => erps      0,000004423782229   = 1187  >> 28 (first >> 12 then * then >> 16)
// step => velocityQ8_8X104 0,000296875  = 4981 >> 24 (first >> 8 then * then >> 16)
// rpm => erps       0,06666667
// rpm  => velocity  4,473924267        = 
// rpm => step       15070
// erps => rpm       15
// erps => velocity  67
// erps => step      226051
// velocity => rpm   0,2235
// velocity => eprs  0,000004423782
// velocity => step  3368

// rpm
uint32_t pll_get_rpm(void){
    #define PLL_SPTEP_TO_RPM ((uint32_t)4453)                 
    return (((pll.ui32_hall_step_q8_24 >> 10) * PLL_SPTEP_TO_RPM) >> 16);
}

// erps = pll.speed_q8_24 >> 8  * 6 * PWM_HZ / (1<<24); Num exceed 1<<31, so we split 24 in 2 part 6 + 18
inline uint16_t pll_get_erps(void){
    #define PLL_STEP_TO_ERPS ((uint32_t)1187) 
    return (uint16_t)(( (pll.ui32_hall_step_q8_24 >> 12) * PLL_STEP_TO_ERPS) >> 16);
}

// velocity is in Q8.8 X1024
uint32_t pll_get_velocity(void){
    #define PLL_STEP_TO_VELOCITY ((uint32_t)4981) 
    return (uint32_t) (((pll.ui32_hall_step_q8_24 >> 8) * PLL_STEP_TO_VELOCITY) >> 16) ; // *4891 / 65536 = 0,076 to get velocity units
}


