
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
#include "diag_isr.h"
#if DIAG_BUILD && DIAG_L2_REC
#include "foc_l2.h"                 // M42 image 1: the L2 record, R and A (recording only)
extern l2_t l2_ram;                 // diag.c, in the NOLOAD section .l2_ram
#endif
#if DIAG_BUILD && DIAG_FV
#include "foc_fv.h"                 // M46 (457, STAND ONLY): the fixed-vector step - ISR0's two inputs under fv_drive
#endif
#if DIAG_BUILD && DIAG_HALL_COUNT
#include "hall_count.h"
#if DIAG_BUILD && DIAG_REC_PWM
#include "rec_pwm.h"                  // image 3: recipe 6, the PWM ring (recording only)
#endif
extern hall_count_t hall_count;     // diag.c
#endif
#if DIAG_BUILD && DIAG_L2H
#include "foc_l2h.h"                // M42 image 2: the hall cure's would-fire counters, H (recording only)
extern l2h_t l2h_ram;               // diag.c, in the NOLOAD section .l2_ram
// the PLL's state is defined further down; ISR0's shadow reads it through these (inlined, as pll_on_pwm_tick is)
static __RAM_FUNC __attribute__((always_inline)) inline bool l2_sh_tracking(void);
static __RAM_FUNC __attribute__((always_inline)) inline uint32_t l2_sh_velocity(void);
#endif
#include "battery_zero.h"
#if DIAG_LOOP
#include "loop_hook.h"              // L1 (557): the loop's shadow - ISR1's sum check and stored readings (observe only)
#endif
#if DIAG_ACT
#include "loop_act_hook.h"          // L2 (573): ACT_LOWER_BY (phase_trip's initial value), act_isr / act_set (ISR0's pass)
#endif

// two members of motor_isr (motor.h) under their old names, for this file only
#define cordic_offset   motor_isr.m_cordic_offset
#define irq1_max        motor_isr.m_irq1_max

// M11 (2026-12-04, ebike-docs research/isr-time-2026-12-04): stores in the two PWM interrupts
// that nothing in the firmware reads (they were for a debugger / uC-Probe session; no display
// debug mode, no diagnostics page and no hub tool uses them). 1 = compile them again.
#define MOTOR_DEBUG_STORES 0

// static (M6, 2026-12-04; motor.h says why); defined below, inlined into ISR0
static __RAM_FUNC __attribute__((always_inline)) inline void pll_on_pwm_tick(void);
static __RAM_FUNC __attribute__((always_inline)) inline void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8,bool seq_ok);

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

/*
// table generated with sin(x) scaled to -800/+800 to avoid being to close of the limits (-840/+840 for 19 kHz)
// first value in the table is for x = 90° (to be similar to TSDZ2)
static const int16_t i16_LUT_SINUS[256] = {
    800,800,799,798,796,794,791,788,785,781,776,771,766,760,753,746,
    739,731,723,715,706,696,686,676,665,654,643,631,618,606,593,579,
    566,552,537,523,508,492,477,461,444,428,411,394,377,360,342,324,
    306,288,270,251,232,213,194,175,156,137,117,98,78,59,39,20,
    0,-20,-39,-59,-78,-98,-117,-137,-156,-175,-194,-213,-232,-251,-270,-288,
    -306,-324,-342,-360,-377,-394,-411,-428,-444,-461,-477,-492,-508,-523,-537,-552,
    -566,-579,-593,-606,-618,-631,-643,-654,-665,-676,-686,-696,-706,-715,-723,-731,
    -739,-746,-753,-760,-766,-771,-776,-781,-785,-788,-791,-794,-796,-798,-799,-800,
    -800,-800,-799,-798,-796,-794,-791,-788,-785,-781,-776,-771,-766,-760,-753,-746,
    -739,-731,-723,-715,-706,-696,-686,-676,-665,-654,-643,-631,-618,-606,-593,-579,
    -566,-552,-537,-523,-508,-492,-477,-461,-444,-428,-411,-394,-377,-360,-342,-324,
    -306,-288,-270,-251,-232,-213,-194,-175,-156,-137,-117,-98,-78,-59,-39,-20,
    0,20,39,59,78,98,117,137,156,175,194,213,232,251,270,288,
    306,324,342,360,377,394,411,428,444,461,477,492,508,523,537,552,
    566,579,593,606,618,631,643,654,665,676,686,696,706,715,723,731,
    739,746,753,760,766,771,776,781,785,788,791,794,796,798,799,800
};
*/

#if DIAG_BUILD
// the table above for the FOC shadow (foc_shadow.h), which rebuilds the vector ISR0 applied:
// a pointer in flash, so that the table itself and ISR0 stay exactly as they are
const int16_t * const diag_svm_table = i16_LUT_SINUS;
#endif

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

#if DIAG_BUILD
// Defaults = THIS motor's measured table (hub task 2026-12-04): sector widths
// 62.8 58.0 61.1 61.0 56.1 61.0 deg as calibrated at run time on the second controller
// on 2026-12-04 (within 1.2 deg of the first controller's values of 2026-11-16). Used
// only until the run-time calibration has completed after a power-on; that calibration
// is unchanged and still overwrites both tables. First sector starts at 24/256 turn,
// as the calibration places it. ([6], not [NB_SECTORS]: tools/feel_sim extracts the
// generic table below by its declaration line.)
uint16_t ui16_base_sector_q8_8[6] = { 6144, 17576, 28135, 39258, 50363, 60576 };
uint16_t ui16_sector_angle_q8_8[6] = { 11432, 10559, 11123, 11105, 10213, 11104 };
#else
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
#endif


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
// M11: the variables ISR1 works on are members of motor_isr (motor.h says why; the names used
// below are macros for them). Start values as the separate variables had:
//   ui16_angle_for_id_prev_q8_8 - position; saved at begin of ISR 0 to match with current iu,Iv,iw measured at begin of ISR 1
//   ADC_Bias_Iu / Iv / Iw = 1 << 11 - ADC is 12 bits, 0 = mid point
//   ui8_id_iq_counter = ID_IQ_COUNTER (64) - used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 95 measurements
//   cordic_offset = 128; everything else 0 / false
motor_isr_t motor_isr = {
    .m_cordic_offset = 128,
    .m_id_iq_counter = ID_IQ_COUNTER,
    .m_bias_u = 1 << 11, .m_bias_v = 1 << 11, .m_bias_w = 1 << 11,
    .m_trip_level2 = (uint32_t) PHASE_TRIP_LEVEL_MAX * PHASE_TRIP_LEVEL_MAX,
    // not 0: the cycle counter is 1 in the first cycle after a reset, and "one more than the last cycle
    // above the level" must not be true there (found by executing the handler, M14). The same
    // coincidence remains for the one cycle that is 2^31 (first time) or 2^32 cycles after the last
    // one above the level: 31 / 63 hours of power-on.
    .m_trip_tick = 0x80000000u,
};
typedef char motor_isr_size_check[(sizeof(motor_isr_t) == (DIAG_LOOP ? 76 : 64)) ? 1 : -1];

// Phase-current trip (phase_trip.h): what the debug link reads; lower_by is THE SETTING.
extern uint16_t ui16_motor_speed_erps;
#if DIAG_ACT
phase_trip_t phase_trip = { .lower_by = ACT_LOWER_BY };    // L2 (573): Stand A's lowered trip, 28 A (the hub's ruling)
#else
phase_trip_t phase_trip;
#endif
// ISR1's two cycles of a trip ([0] the cycle before the cut, [1] the cut): raw - zero of the
// three channels, x 8
volatile int16_t phase_trip_sample[2][3];

// ISR1, only in a cycle with a current above the level (ordinary flash code, so that the
// interrupt code in RAM stays small and the cycles below the level cost nothing more).
// "Two consecutive cycles" by the PWM cycle counter: a cycle below the level stores nothing.
// The arguments: the three currents after the common-mode step and that step, raw counts
// x 8; a cycle is kept as raw - zero (x 8), the step put back.
__attribute__((noinline)) static void phase_trip_cut(int32_t du, int32_t dv, int32_t dw)
{
    motor_disable_pwm();
    ui8_motor_enabled = 0;
    phase_trip_hold = 1;
    phase_trip_sample[1][0] = (int16_t) du;     // [1]: the cycle of the cut
    phase_trip_sample[1][1] = (int16_t) dv;
    phase_trip_sample[1][2] = (int16_t) dw;
}
__attribute__((noinline)) static void phase_trip_above(int32_t iu, int32_t iv, int32_t iw, int32_t avg)
{
    uint32_t tick = ui32_pwm_ticks;
    uint32_t gap = tick - motor_isr.m_trip_tick;
    motor_isr.m_trip_tick = tick;
    iu += avg;
    iv += avg;
    iw += avg;
    if ((gap == 1u) && ui8_motor_enabled) {
        phase_trip_cut(iu, iv, iw);
        return;
    }
    if (phase_trip_hold) return;                // the service has not read the two cycles yet: keep them
    phase_trip_sample[0][0] = (int16_t) iu;     // [0]: the cycle before a cut
    phase_trip_sample[0][1] = (int16_t) iv;
    phase_trip_sample[0][2] = (int16_t) iw;
}

// once per millisecond, from the 1 kHz tick (systick.c)
void phase_trip_service(int32_t pll_velocity)
{
    phase_trip_t *t = &phase_trip;
    uint8_t out = phase_trip_step(t, ui32_ms_counter, phase_trip_hold);
#if DIAG_BUILD && DIAG_FV
    {   // M46 (X4): while the fixed-vector test holds it lowered, the level in force is min(level, 400)
        uint32_t lvl = t->level;
        if (fv_trip_low() && (lvl > FV_TRIP_LOW)) lvl = FV_TRIP_LOW;
        motor_isr.m_trip_level2 = lvl * lvl;
    }
#else
    motor_isr.m_trip_level2 = (uint32_t) t->level * t->level;
#endif
    if (out & PHASE_TRIP_OUT_NEW) {
        uint32_t erps = ui16_motor_speed_erps, duty = ui16_g_duty_cycle >> 8;
        uint32_t where = (erps > 1023u) ? 1023u : erps;
        where |= (duty << 10) | ((uint32_t) ui8_adc_battery_current_filtered << 18);
        // the release class (phase_trip.h, M19b): observe only - it acts on nothing here
        where |= phase_trip_release(erps, (pll_velocity > 0) ? ((uint32_t) pll_velocity / PHASE_TRIP_VEL_PER_ERPS) : 0u, duty);
        out = phase_trip_event(t, where, &phase_trip_sample[0][0], &motor_isr.m_bias_u);
    }
    if (out & PHASE_TRIP_OUT_LATCH) fault_phase_current_peak = true;
    if (out & PHASE_TRIP_OUT_RELEASE) phase_trip_hold = 0;
}

// used in systick to optimise lead angle based on average Id, Iq
// (i32_id_sum, i32_iq_sum - accumulate Id / Iq to use an average in systick based on 64 values - and
// ui8_id_iq_counter: in motor_isr)

// to debug or used with cordic
int16_t I_u; // to check current in each phase
int16_t I_v;
int16_t I_w;
int16_t I_t;



// for current calculation
// (ui32_adc_battery_current_15b - value from adc - and ui8_adc_battery_current_filtered - current in adc10
// bits units, moving average on 64 PWM cycles: in motor_isr)
// Zero level of the battery-current channel (battery_zero.h, M8 2026-12-04). ISR1 subtracts
// ui16_adc_battery_current_zero_15b from the reading; it is 0 until the one measurement at
// power-on has been accepted. ui8_adc_battery_current_raw is the filtered reading without
// the subtraction (what ui8_adc_battery_current_filtered was before), for observation only.
// (both in motor_isr)
batt_zero_t batt_zero;

//uint32_t ui32_adc_battery_current_15b_moving_average = 0;
// (battery_current_moving_avg_index and _sum: in motor_isr)
int battery_current_moving_avg_buffer[64] = {0};

// for security checks ; shared with systick.c
// (ui32_Iu / Iv / Iw_rms_2_filt and ui32_Imotor_rms_2_filt: in motor_isr)

// For security checks : Flags fault shared with ebike.c
// (fault_phase_current_peak and fault_idc_fast: in motor_isr)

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

uint16_t irq0_max = 0;
// (irq1_max: in motor_isr)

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
// (cordic_offset = 128: in motor_isr)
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
    // M11: the speed sensor and the two cadence inputs are on one port (P0.4, P0.5, P0.13): it is
    // read once per cycle instead of three times. The three are then sampled at the same
    // instant; before, the cadence pins were read about half a microsecond after the speed pin.
    #if (IN_SPEED_PORT_NUM != IN_PAS1_PORT_NUM) || (IN_SPEED_PORT_NUM != IN_PAS2_PORT_NUM)
    #error "speed sensor and cadence inputs are no longer on one port: read them separately"
    #endif
    uint32_t ui32_port_in = IN_SPEED_PORT->IN;
    uint8_t ui8_wheel_state = (uint8_t) ((ui32_port_in >> IN_SPEED_PIN) & 1U);
    if (ui16_wheel_blanking > 0) {
        ui16_wheel_blanking--;
    } else if (!ui8_prev_wheel_state && ui8_wheel_state) {
        ui32_wheel_last_pwm_ticks = ui32_pwm_ticks;
        ui16_wheel_blanking = WHEEL_SPEED_BLANKING_TICKS;
    }
    ui8_prev_wheel_state = ui8_wheel_state;

    // --- cadence sensor  (2 bits) ---
    uint8_t ui8_cadence_state = (uint8_t) (((ui32_port_in >> IN_PAS1_PIN) & 1U) |
                                    (((ui32_port_in >> IN_PAS2_PIN) & 1U) << 1));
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
        int32_t offset =  24<<8;
        int16_t accum_angle = offset; // 24 to match current tabel 
        for (int i = 0; i < 6; i++) {
            // sector_angle[i] proportionnel à avg_duration[i] / total_duration
            sector_angle[i] = (uint16_t)((avg_duration[i] * 65536u) / total_duration);
            base_angle[i] = (uint16_t)accum_angle;
            accum_angle += sector_angle[i];
        }
        // --- Corriger le dernier secteur pour compenser arrondi ---
        if (accum_angle != (65536u + offset))  {
            int32_t diff = 65536u + offset - accum_angle;
            sector_angle[5] = (uint16_t)((int32_t) sector_angle[5] + diff);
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
    // battery-current channel: its zero level, once per power-on (battery_zero.h). While it
    // is being measured the zero in use is 0, so ui32_adc_battery_current_15b is the raw reading.
#if DIAG_BUILD && DIAG_START_SAFE
    // M44 (round 13): "the drive off" for the zero learning is the flag 0 AND slice U stopped - with the bridge running
    // under the flag 0 the zeros would be learnt from live phase currents
    uint8_t drive_off = DIAG_DRIVE_OFF();     // (diag.h: the one definition, shared with diag_standstill)
    if (batt_zero_step(&batt_zero, ui32_adc_battery_current_15b, drive_off)) {
        ui16_adc_battery_current_zero_15b = batt_zero.zero_15b;
    }
    if (drive_off) {
#else
    if (batt_zero_step(&batt_zero, ui32_adc_battery_current_15b, ui8_motor_enabled == 0)) {
        ui16_adc_battery_current_zero_15b = batt_zero.zero_15b;
    }
    // first when motor is not running, update adc bias
    if (ui8_motor_enabled == 0) {
#endif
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

volatile uint32_t debug_us_2_fronts = 0;
volatile uint32_t debug_angle_2_fronts = 0;
#if DIAG_ACT
#include "loop_act_isr0.h"          // L2 (573): ISR0's part of the acting image (the pass every 4th cycle; its stops)
#endif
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
    // clear before copying the sample: an edge arriving later is processed next tick (a re-read duplicate is dropped below)
    if (hall_event_pending_local) hall_event_pending = false;
    hall_isr_sample_local.raw = hall_irq_sample.raw;// Lecture atomique (32 bits)
        
    // get now timestamp
    uint16_t ui16_curr_ISR0_ticks = (uint16_t) (XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) );
    #if DIAG_ACT
    act_isr0_entry();   // L2 (573), H-3: slice 3's timer at the entry (how far ISR1 ran into this cycle)
    #endif
    
    #if MOTOR_DEBUG_STORES
    debug_isr0_timer_start = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif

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
        ui8_prev_hall_pattern = ui8_curr_hall_pattern_local; // the PLL is anchored on this pattern: else a stale one can drop the first real front as a duplicate
        ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];               // get current sector
        ui16_curr_base_angle_q8_8 =  ui16_base_sector_q8_8[ui8_curr_sector] ;  // get current base angle
        ui8_prev_sector = (ui8_curr_sector>0) ? ui8_curr_sector-1 : 5;        // get previous sector
        pll_init(); // on initialise all PLL structure sur base de ui16_curr_base_angle_q8_8
        #if DIAG_BUILD && DIAG_L2H
        hall_shadow_resync(&l2h_ram.sh, ui8_prev_hall_pattern, ui16_prev_hall_ticks);   // M42 H: the shadow's re-sync at a start
        #endif
        #if DIAG_BUILD && DIAG_HALL_COUNT
        hall_count_put(&hall_count, HALL_COUNT_START | (uint32_t) ui8_prev_hall_pattern << 16);
        #endif
    }

    #if DIAG_BUILD && DIAG_L2H
    {   // M42 H (hall_shadow.h): the hall cure's would-fire counters on a shadow of the block's state, before the block
        // runs; the block below is unchanged and reads nothing of it
        // the PLL is read only when it is needed: at an event, and while an event is held (rule 4); a cycle with
        // neither tests one byte (hall_shadow_tick's own first test, made here)
        if (hall_event_pending_local)
            hall_shadow_event(&l2h_ram.sh, hall_isr_sample_local.pattern, hall_isr_sample_local.ticks, l2_sh_tracking(),
                              ui8_prev_hall_pattern, ui16_prev_hall_ticks, valid_prev_hall_ticks, l2_sh_velocity(),
                              expected_pattern_table);
        else if (l2h_ram.sh.hold)
            hall_shadow_tick(&l2h_ram.sh, l2_sh_tracking(), ui16_curr_ISR0_ticks, l2_sh_velocity());
    }
    #endif

    #if DIAG_BUILD && DIAG_HALL_COUNT
    if (hall_event_pending_local)       // (the sample's flags byte is not written: masked)
        hall_count_put(&hall_count, (hall_isr_sample_local.raw & 0x00FFFFFFu) | (uint32_t) ui8_motor_enabled << 31);     // (HALL_COUNT_DRIVE)
    #endif

    // an event reporting the pattern already processed is a glitch on a hall line (the sector did not change):
    // drop it, else it moves the timestamp and the next front computes a full sector over a partial time
    if (hall_event_pending_local && (hall_isr_sample_local.pattern == ui8_prev_hall_pattern)) {
        if (hall_pattern_error_counter < 0xFFFF) hall_pattern_error_counter++;
    } else if (hall_event_pending_local) { //set on true in hall ISR when a new hall pattern occured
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
        // count sequence errors (glitch evidence); not the first front after a start, whose previous pattern is unknown
        if (!seq_ok && valid_prev_hall_ticks && (hall_pattern_error_counter < 0xFFFF)) hall_pattern_error_counter++;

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
        #if MOTOR_DEBUG_STORES
        debug_us_2_fronts = ui16_us_between_2_hall_fronts;
        debug_angle_2_fronts = (((uint32_t)ui16_angle_between_2_hall_fronts) * 360 ) >> 16;
        #endif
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
    #if DIAG_ACT
    // L2 (573): the acting pass, in a pass cycle (never one with a hall event): it writes ui16_g_duty_cycle and
    // ui16_lead_total_q8_8, which this ISR0 turns below (SysTick's writers of them are out under ACT)
    act_isr0(hall_event_pending_local);
    #endif
    // add lead angle
//    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (uint16_t)(ui8_g_foc_angle<<8);
    // here ui16_g_foc_angle_q8_8 is just based on hall velocity and a multiplicator (see systick).
    //ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (ui16_g_foc_angle_q8_8);
    // here we use the lead angle based on a table on velocity and a correction to set Id around 0 
    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + ui16_lead_total_q8_8;
    uint8_t ui8_lut_index = (uint8_t)(ui16_SVM_table_index_q8_8 >> 8);
    #if DIAG_BUILD && DIAG_FV
    // M46 (foc_fv.h, X5): only while fv_drive is 1 the test's angle replaces the modulator's; ISR1's Park and the ring
    // use it too. fv_drive is read ONCE (volatile) for both of ISR0's test branches
    uint32_t fv_on = fv_drive;
    if (fv_on) {
        uint16_t fv_a = fv.angle;
        ui16_angle_for_id_prev_q8_8 = fv_a;
        ui8_lut_index = (uint8_t) (fv_a >> 8);
    }
    #endif

    /*
    if (ui8_motor_enabled) {
        ui8_measured_phases = ui8_LUT_SECTOR_CASE[ui8_lut_index];
    } else {
        // take care that this must be the same sequence as used to calibrate the ADC offset (done when motor is not enabled)
        ui8_measured_phases = 3; // use default config for bias when motor is off
    }
    */
    
    /*
    // in case 1, use phase u and v, 2 = phase u and w ,  3 = phase v and w
    switch (ui8_measured_phases){
        case 1:
            //ADC sequences - Iu -> Iv -> Iw 
            VADC_G1->ALIAS = (((uint32_t)VADC_IW_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
        break;
        case 2:
            //ADC sequences - Iw -> Iu -> Iv 
            VADC_G1->ALIAS = (((uint32_t)VADC_IV_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G0_CHANNEL);
        break;
        default:
            //ADC sequences - Iw -> Iv -> Iu
            VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL); 
        break;
    }
    */
    
    // fill the PWM parameters; 
    uint16_t temp_duty_cycle = (ui16_g_duty_cycle + 0x80) >> 8; // rounding
    #if DIAG_BUILD && DIAG_FV
    if (fv_on) {    // M46: the test's duty - the pulse while its count runs (counted down HERE: a pulse ends by itself, X6),
                    // else the hold (0 while waiting and between pulses); then min(the ceiling in RAM, 37 compiled)
        uint32_t fv_n = fv.pulse_n, fv_d;
        #if DIAG_FV_HOLD
        // 493 (F1): the hold only while its count runs (reloaded by every pass); out: duty 0 and the sticky flag
        if (fv_n) { fv_d = fv.pulse_duty; fv.pulse_n = (uint8_t) (fv_n - 1u); }
        else {
            uint32_t fv_h = fv.hold_n;
            if (fv_h) { fv_d = fv.hold_duty; fv.hold_n = (uint8_t) (fv_h - 1u); } else { fv_d = 0u; fv_hold_exp = 1u; }
        }
        #else
        if (fv_n) { fv_d = fv.pulse_duty; fv.pulse_n = (uint8_t) (fv_n - 1u); } else { fv_d = fv.hold_duty; }
        #endif
        uint32_t fv_c = fv.ceiling;
        if (fv_d > fv_c) fv_d = fv_c;
        if (fv_d > FV_CAP_COMPILED) fv_d = FV_CAP_COMPILED;
        temp_duty_cycle = (uint16_t) fv_d;
    }
    #endif
    #if DIAG_BUILD
    diag_isr0_duty = (uint8_t) temp_duty_cycle; // diagnostics capture v2: a store, read only by the capture hook
    #endif
    uint8_t ui8_lut_index_A = (ui8_lut_index + 171) & 0xFF; // -120° = 256*2/3 ≈ 171
    int16_t svm_A = i16_LUT_SINUS[ui8_lut_index_A];
    PHASE_U_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_A * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256;
    
    uint8_t ui8_lut_index_B = ui8_lut_index ;
    int16_t svm_B = i16_LUT_SINUS[ui8_lut_index_B];    
    PHASE_V_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_B * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256
    
    uint8_t ui8_lut_index_C = (ui8_lut_index + 85) & 0xFF; // + 120°
    int16_t svm_C = i16_LUT_SINUS[ui8_lut_index_C];
    PHASE_W_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256  
    #if DIAG_BUILD && DIAG_L2_REC
    // M42 R (after the three compare writes, so nothing before them waits for it): ISR1's readings of the previous
    // period with what the previous ISR0 left, into the ring; then what this ISR0 left (the angle just published, the
    // duty step just written, the hall pattern just updated, the enable) for the next record. Observe only
    l2_isr0_record(&l2_ram, ui16_angle_for_id_prev_q8_8, (uint8_t) temp_duty_cycle, ui8_curr_hall_pattern, ui8_motor_enabled);
    #endif
    #if DIAG_BUILD && DIAG_REC_PWM
    // image 3, recipe 6 (rec_pwm.h): the same record as M42's into the PWM ring, while a PWM-RAW card runs. Observe only
    if (pw_on) pw_isr0(ui16_angle_for_id_prev_q8_8, (uint8_t) temp_duty_cycle, ui8_curr_hall_pattern, ui8_motor_enabled);
    #endif

    // updload of the shadow registers of PWM timers is done in ISR1 after the mid point
    

    #define DEBUG_IRQO_TIME (1) // 1 = calculate the time spent in irq0
    #if (DEBUG_IRQO_TIME == (1))
    #if MOTOR_DEBUG_STORES
    debug_isr0_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
    if (hall_calib_state == HALL_CALIBRATED) {  // we measure only when hall are calibrated to get more realistic values
        uint16_t temp  = XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) ;
        temp = temp - ui16_curr_ISR0_ticks;
        // (irq0_min is no longer kept, M11: nothing read it)
        if (irq0_max < temp) irq0_max = temp; // store the max enlapsed time in the irq
    }
    #endif
    #if DIAG_ACT
    act_isr0_end();     // L2 (573), H-3: the end of a pass cycle, and the overrun check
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
// this function took between 12 and 16 usec when this was written; measured maximum on controller 2 with the
// diagnostics hooks: 14 to 18 usec (2026-12-04), so it ends about 2 usec before ISR0 is due (5 + 18 < 26)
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

// Enable shadow transfer for slice 0,1,2 for CCU80 Kernel
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2 );   
// get phases currents (when ADC conversion is done)
        // it measures actual currents but angle must be one one that was apply for PWM and so it is the angle from isr 0 before update.
    // read the 3 ADC and substact the ADC bias and avg
    // calculate i_alpha and i_beta (clark transform)
    // fill cordic to get IQ ID (park transform)

    // Read current ADC (ADC synchronous conversion) 
    uint16_t I1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG]&0X0FFF; // first conversion = G1 ch 0
    uint16_t I2 = VADC_I2_GROUP->RES[VADC_I2_RESULT_REG]&0X0FFF; // second conversion = G0 ch 0
    uint16_t I3 = VADC_I3_GROUP->RES[VADC_I3_RESULT_REG]&0X0FFF; // third conversion = G1 ch 1
    #if DIAG_BUILD
    diag_isr_store(I1, I2, I3); // diagnostics capture: store or not, nothing else
    #if !DIAG_LOOP
    diag_isr_peak(I1, I2, I3);  // phase-current peak-hold and counters: observe only, nothing acts on them
    #elif DIAG_RAIL_LATCH
    // the loop image (561; the review of 557, M1): the peak-hold is out, its rail latch is not. The same test as in
    // diag_isr_peak, which the regulator and the trim read through rail_n. A quiet sample is at no rail
    // (rail_quiet_test.c), so testing every sample counts exactly what the peak-hold's test counts
    if ((DIAG_AT_RAIL(I1) || DIAG_AT_RAIL(I2) || DIAG_AT_RAIL(I3)) && ui8_motor_enabled) rail_n++;
    #endif
    diag_isr_latch(I1, I2, I3); // FOC shadow: one sample per millisecond for the 1 kHz consumer, observe only
    #if DIAG_L2_REC
    l2_isr1_latch(&l2_ram, I1, I2, I3);  // M42 R: the three readings for ISR0's record (three stores)
    #endif
    #if DIAG_REC_PWM
    pw_isr1(I1, I2, I3);        // image 3, recipe 6: the three readings for ISR0's record, while a PWM-RAW card runs
    #endif
    #endif
    
    // take care that result registers from ADC could contains different phase currents depending on rotor position (alias being used)
    // furthermore in some cases, only 2 currents from the 3 should be used (not in this version)
    // in this version, we just use a fix setting for alias
    // this is the alias being used and this code is normally not required because it is already in ADC init and here we use only 1 sequence for this debug
    
    //VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
    //VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
    
    int32_t i32_raw_Iu; int32_t i32_raw_Iv; int32_t i32_raw_Iw;
    // Here we use permutation 0 (see below) so Iu = I1, Iv=I2 , Iw = I3(with cordic offset = 128)
    i32_raw_Iu = (int32_t)I1; i32_raw_Iv = (int32_t)I2; i32_raw_Iw = (int32_t)I3; // here ADC in 12 bits
    
    // Whe have also to take care that there are 6 permutations of I1, I2, I3 with Iu, Iv, IW
    // It seems that 3 could be used but each of them requires a different cordic offset to get valid Id, Iq (at park transform)
    /*
    // This code allows to test all 6 permutations changing debug_permutation and cordic_offset within ucProbe
    // take care that a function updates bias when motor is disabled and must use a fix setting for alias!!
    switch (debug_permutation) {
        case 0:
            i32_raw_Iu = (int32_t)I1; i32_raw_Iv = (int32_t)I2; i32_raw_Iw = (int32_t)I3; break; //cordic offset 128
        case 1:
            i32_raw_Iu = I1; i32_raw_Iv = I3; i32_raw_Iw = I2; break;
        case 2:
            i32_raw_Iu = I2; i32_raw_Iv = I1; i32_raw_Iw = I3; break;
        case 3:
            i32_raw_Iu = I2; i32_raw_Iv = I3; i32_raw_Iw = I1; break; // cordic offset 42
        case 4:
            i32_raw_Iu = I3; i32_raw_Iv = I1; i32_raw_Iw = I2; break; // cordic offset 213
        default:
            i32_raw_Iu = I3; i32_raw_Iv = I2; i32_raw_Iw = I1; break;
    }
    */
       
    /* 
    // here some code that was prepared to use different settings for alias in order to sample the 2 most signicant currents depending on rotor position
    // take care that this code has not been updated to use the good permutation between I12,3 and Iu,v,w.
    // the code from infineon did not use a good permutation and so can't be used as model
    switch (ui8_measured_phases){ // in case 1, use phase u and v, 2 = phase u and w ,  3 = phase v and w
        case 1:
            //ADC sequences - Iu -> Iv -> Iw 
            //VADC_G1->ALIAS = (((uint32_t)VADC_IW_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G1_CHANNEL);
            //VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
            i16_raw_Iu = I1;
            i16_raw_Iv = I2;
            i16_raw_Iw = I3;
        break;
        case 2:
            //ADC sequences - Iw -> Iu -> Iv 
            //VADC_G1->ALIAS = (((uint32_t)VADC_IV_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            //VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G0_CHANNEL);
            i16_raw_Iu = I2;
            i16_raw_Iv = I3;
            i16_raw_Iw = I1;
        break;
        default:
            //ADC sequences - Iw -> Iv -> Iu
            //VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            //VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
            i16_raw_Iu = I3;
            i16_raw_Iv = I2;
            i16_raw_Iw = I1;
        break;
    }
    */
    
    int32_t i32_Iu = (i32_raw_Iu -(int32_t)ADC_Bias_Iu ) << 3; // change from 12 bits to 15 bits to use Q15 in cordic
    int32_t i32_Iv = (i32_raw_Iv - (int32_t)ADC_Bias_Iv ) << 3;
    int32_t i32_Iw = (i32_raw_Iw - (int32_t)ADC_Bias_Iw ) << 3;

    int32_t i_avg = (((i32_Iu + i32_Iv + i32_Iw) * (int32_t) DIV_3)) >>  SCALE_DIV_3 ; 
    i32_Iu -= i_avg;
    i32_Iv -= i_avg;
    i32_Iw -= i_avg;
    // here we have the 3 phase currents without offset in 15 bits

    #if MOTOR_DEBUG_STORES
    debug_i32_Iu1 = i32_Iu;
    debug_i32_Iv1 = i32_Iv;
    debug_i32_Iw1 = i32_Iw;
    #endif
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
    // M8 (2026-12-04, battery_zero.h): the channel's zero level is taken off both readings,
    // never below 0. The moving average itself runs on the raw reading as before.
    uint32_t ui32_battery_zero_15b = ui16_adc_battery_current_zero_15b;
    ui32_adc_battery_current_15b = (ui32_temp_adc_battery_current_15b > ui32_battery_zero_15b)
                                   ? (ui32_temp_adc_battery_current_15b - ui32_battery_zero_15b) : 0;

    uint32_t ui32_adc_battery_current_15b_moving_average = update_moving_average(ui32_temp_adc_battery_current_15b);
    if (ui32_adc_battery_current_15b_moving_average > (255 << 5)) { // clamp for safety ; << 5 because in TSDZ2 current is in ADC10 bits and max is 255
        ui32_adc_battery_current_15b_moving_average = 255 << 5;
    }  
    ui8_adc_battery_current_raw = ui32_adc_battery_current_15b_moving_average >> 5;
    ui8_adc_battery_current_filtered = (ui32_adc_battery_current_15b_moving_average > ui32_battery_zero_15b)
                                       ? ((ui32_adc_battery_current_15b_moving_average - ui32_battery_zero_15b) >> 5) : 0;

// perform security checks
    //security checks: could be moved after calculating Id, IQ if cordic is used
    // RMS IIR phase (32 bits suffisent)

    // carrés des phases
    uint32_t i32_Iu2 = (i32_Iu >> 3) * (i32_Iu >> 3); // reduce to 12 * 12 bits to avoid overflow in i32 in systicks
    uint32_t i32_Iv2 = (i32_Iv >> 3) * (i32_Iv >> 3);
    uint32_t i32_Iw2 = (i32_Iw >> 3) * (i32_Iw >> 3);

    #ifndef DISABLE_PHASE_CURRENT_PEAK_PROTECTION
    // Phase-current trip (M14, phase_trip.h): a current above the level in two consecutive
    // cycles with the drive enabled cuts the PWM. Not latched here: the 1 kHz service
    // (phase_trip_service) counts it, blocks re-enabling for 0.5 s and latches the old fault
    // on the third trip in 60 s or with a channel at a rail. The level is a RAM word that
    // only the service writes; it took the place of PHASE_PEAK_TRIP2 (2240 counts squared,
    // which no measurement could reach). The two cycles are kept for the service.
    uint32_t ui32_trip_level2 = motor_isr.m_trip_level2;
    if(__builtin_expect(i32_Iu2 > ui32_trip_level2 || i32_Iv2 > ui32_trip_level2 || i32_Iw2 > ui32_trip_level2, 0)) {
        phase_trip_above(i32_Iu, i32_Iv, i32_Iw, i_avg);    // ordinary flash code, as motor_disable_pwm()
    }
    #endif

    // RMS IIR phase (assembleur-like)
    // M11: each filter is read once into a local, stepped and stored once (the variables are
    // volatile, so the old form loaded each one three times). Same arithmetic, same values:
    // new = old + ((square - old) >> ALPHA); the sum is of the three new values, as before.
    uint32_t ui32_rms_u = ui32_Iu_rms_2_filt, ui32_rms_v = ui32_Iv_rms_2_filt, ui32_rms_w = ui32_Iw_rms_2_filt;
    ui32_rms_u += ((int32_t)i32_Iu2 - (int32_t)ui32_rms_u) >> PHASE_RMS_ALPHA;
    ui32_rms_v += ((int32_t)i32_Iv2 - (int32_t)ui32_rms_v) >> PHASE_RMS_ALPHA;
    ui32_rms_w += ((int32_t)i32_Iw2 - (int32_t)ui32_rms_w) >> PHASE_RMS_ALPHA;
    ui32_Iu_rms_2_filt = ui32_rms_u;
    ui32_Iv_rms_2_filt = ui32_rms_v;
    ui32_Iw_rms_2_filt = ui32_rms_w;

    // RMS moteur (somme carrés)
    ui32_Imotor_rms_2_filt = ui32_rms_u + ui32_rms_v + ui32_rms_w; 

    #ifndef DISABLE_IDC_FAST_PROTECTION
    // Idc fast protection
    if(ui32_adc_battery_current_15b > IDC_FAST_TRIP) {
        fault_idc_fast = true;
        motor_disable_pwm();
        ui8_motor_enabled = 0;
    }
    #endif
    #if DIAG_LOOP
    // L1 (the hub's ruling of 2026-12-12 11:08): the peak-hold is out; the ride record keeps the three channels' largest
    // since the first second (peak_all), as the trip's own squares (the save takes the root): a compare and a store a channel
    if (i32_Iu2 > motor_isr.m_peak2[0]) motor_isr.m_peak2[0] = i32_Iu2;
    if (i32_Iv2 > motor_isr.m_peak2[1]) motor_isr.m_peak2[1] = i32_Iv2;
    if (i32_Iw2 > motor_isr.m_peak2[2]) motor_isr.m_peak2[2] = i32_Iw2;
    // L1, the loop's shadow (loop_hook.h). 565 (M4 of 561's review; the hub's ruling of 2026-12-13 02:52): ISR1 has no
    // counter and no store of the loop's own (561's: up to 63 cycles over 553); the set is diag_latch's, filled above by
    // diag_isr_latch (this cycle's raw readings, the angle, the lead, the duty step; the state last) while SysTick's
    // pass has released it, and rebuilt there as (raw - bias) << 3. The fill stands BEFORE the trip and the Idc stop
    // (in 553's place): not "protections first" in the code's order, but on a fill cycle both still cut the PWM earlier
    // than 553's do (the peak-hold's compares are out); trip_latency.py holds that in make test. After them it cost
    // +29 cycles a cycle (the readings kept across the trip's call), against +10 here
    #endif

// calculate clack transform 
    int32_t I_Alpha_1Q31;
    int32_t I_Beta_1Q31;
    // when we use the 3 phase currents; I32_Ix is in 15 bits
    I_Alpha_1Q31 = (((i32_Iu << 1) - (i32_Iv + i32_Iw)) * (int32_t) DIV_3) >> SCALE_DIV_3 ; // !! here in 15 bits even if less accurate
    I_Beta_1Q31 = ((i32_Iv - i32_Iw) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;
    //debug_Ialpha = I_Alpha_1Q31  ; // to get same units as Iu,Iv,Iw
    //debug_Ibeta = I_Beta_1Q31 ;

    /* // if we want to use only 2 phases depending on rotor position; this was with cordic and so with 14 more bits!!!!!
    switch (ui8_measured_phases){
        case 1:
            //ADC sequences - Iu -> Iv -> Iw
            I_Alpha_1Q31 = i32_Iu << CORDIC_SHIFT;
            I_Beta_1Q31 = (i32_Iu + (i32_Iv << 1)) * (DIV_SQRT3_Q14 <<(CORDIC_SHIFT-14));
            break;
        case 2:
            //ADC sequences - Iw -> Iu -> Iv 
            I_Alpha_1Q31 =  i32_Iu << CORDIC_SHIFT;
            I_Beta_1Q31 =  (i32_Iu + (i32_Iw << 1)) * (-(DIV_SQRT3_Q14 <<(CORDIC_SHIFT-14)));
            break;
        default:
            //ADC sequences - Iw -> Iv -> Iu
            I_Alpha_1Q31 = (-(i32_Iv + i32_Iw)) << CORDIC_SHIFT;
            I_Beta_1Q31 = (i32_Iv - i32_Iw) * (DIV_SQRT3_Q14 << (CORDIC_SHIFT-14));
            break;
    }
    */                    
// apply park transform
    // 1) using table sinus
    // here we keep phases currents in 15 bits (it could be different for Cordic)
    // take care to use cordic_offset according to the used permutation (here 128 to be *256 for Q8_8) 
    // M11: Id / Iq are used for nothing but the two sums below, so the transform runs only while
    // the averaging window is open (64 of about 95 cycles between two 200 Hz passes). The sums
    // and the counter get exactly what they got before.
    #if MOTOR_DEBUG_STORES
    int16_t i16_id = 0;
    int16_t i16_iq = 0;
    #endif
    if (ui8_id_iq_counter){ //used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 19000/200 = 95 measurements; here we take 64 measurements
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);
    #if !MOTOR_DEBUG_STORES
    int16_t i16_id;
    int16_t i16_iq;
    #endif
    // get Id, Iq with table
    park_transform_q15((int16_t) I_Alpha_1Q31, (int16_t) I_Beta_1Q31, ui16_angle, &i16_id, &i16_iq);
        i32_id_sum += i16_id;
        i32_iq_sum += i16_iq;
        ui8_id_iq_counter--;
    } 

    //debug_I1 = I1; debug_I2 = I2; debug_I3 = I3; // 12 bits  
    //debug_Iu = i32_Iu; debug_Iv = i32_Iv; debug_Iw = i32_Iw;// 15 bits
    //debug_Iuvw =  debug_Iu + debug_Iv +debug_Iw;  // so in 15 bits
    //debug_va = ui16_a; debug_vb = ui16_b; debug_vc = ui16_c; // to debug
    //debug_cordic_offset = (int32_t)(((uint16_t)cordic_offset) <<8);
    //debug_Ialpha = (I_Alpha_1Q31 );  debug_Ibeta = (I_Beta_1Q31 ) ;
    //debug_id += ((i16_id - debug_id) + ((i16_id - debug_id > 0) ? 1 : (i16_id - debug_id < 0 ? -1 : 0))) >> 4;
    //debug_iq += ((i16_iq - debug_iq) + ((i16_iq - debug_iq > 0) ? 1 : (i16_iq - debug_iq < 0 ? -1 : 0))) >> 4;
    #if MOTOR_DEBUG_STORES
    debug_angle = (int32_t) ui16_angle_for_id_prev_q8_8 ;
    debug_raw_id = i16_id; debug_raw_iq = i16_iq; // in 15 bits (0 outside the averaging window)
    #endif

    /*
    // With cordic ; !!!!!!!!!! code has to be checked ; there are some schanges required
    // calculate I alpha and I beta
    // I_Alpha = (2 * I_U - (I_V + I_W))/3   // ou Ialpha = (2/3) * (Ia - 0.5*Ib - 0.5*Ic)
    //HandlePtr->I_Alpha_1Q31 = ((CurrentPhaseU << 1) - (CurrentPhaseV + CurrentPhaseW)) * (DIV_3 << (CORDIC_SHIFT-14));
    // DIV3 = 5461 ; 1/3 = 5461 / (1<<14).; we avoid dividing by 1<<14 in order to get the value from 12 bit to 12+14 = 28 bit
    //    I_Alpha_1Q31 = ((i32_Iu << 1) - (i32_Iv + i32_Iw)) * DIV_3 ;

    //  I_Beta = (I_V - I_W)/√3 in 1Q31
    //HandlePtr->I_Beta_1Q31 = (CurrentPhaseV - CurrentPhaseW) * (DIV_SQRT3_Q14 << (CORDIC_SHIFT-14));
    // here also we avoid >>14 in order to get the adc 12 bits +14 bits for better accuracy
    //    I_Beta_1Q31 = (i32_Iv - i32_Iw) * DIV_SQRT3_Q14 ;
    // prepare parktransform with cordic
    // General control of CORDIC Control Register 
    MATH->CON = CORDIC_ROTATION_MODE;
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);
    MATH->CORDZ = (( int32_t) ui16_angle) << 16; // we convert angle in 0/65536 to Q31 
    // Y = I_Alpha 
    MATH->CORDY = I_Alpha_1Q31;
    // X = I_Beta. Input CORDX data, and auto start of CORDIC calculation (~62 kernel clock cycles) 
    MATH->CORDX = I_Beta_1Q31;
    // Wait if CORDIC is still running calculation 
    while (MATH->STATC & 0x01)
    {
        continue;
    }
    // Read CORDIC results Iq and Id - 32-bit. CORDIC Result Register [7:0] are 0x00 
    int32_t i32_iq = MATH->CORRX;
    i32_iq >>= CORDIC_SHIFT; // shift 14
    i32_iq = (i32_iq * 311) >> 8;   // x MPS/K.;
    //Idem for Id
    int32_t i32_id = MATH->CORRY;
    i32_id >>= CORDIC_SHIFT;
    i32_id = (i32_id * 311) >> 8;   // x MPS/K.;    
    // here id and iq are equivalent to 15 bits
    debug_id = i32_id;
    debug_iq = i32_iq;
    */

    // to debug
    //uint16_t temp1e  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
    //temp1e = temp1e - start_ticks;
    //if (temp1e > debug_time_ccu8_irq1e) debug_time_ccu8_irq1e = temp1e; // store the max enlapsed time in the irq


    #if (DEBUG_IRQ1_TIME == (1))
    uint16_t temp1  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
    temp1 = temp1 - start_ticks;
    // (irq1_min is no longer kept, M11: nothing read it)
    if (irq1_max < temp1) irq1_max = temp1; // store the max enlapsed time in the irq
    #endif
    #if MOTOR_DEBUG_STORES
    debug_isr1_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
}  // end of CCU8_1_IRQ


/*  !!!!!!!!!! perhaps better to do it like infineon
// still to disable, perhaps better to set all pins used by PWM to LOW level instead of tristate (same level as when PWM is disabled)
// to check what happens in debug mode when cpu is halted (what happens with PWM pins???)

void pmsm_foc_disable_inverter(void){
    // added by MStrens to discard INVERTER_EN_PIN for TSDZ8
    #ifdef INVERTER_EN_PIN
    XMC_GPIO_SetOutputLevel(INVERTER_EN_PIN, DISABLE_LEVEL); // Disable gate driver. 
    #endif
    XMC_GPIO_SetMode(PHASE_U_HS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    XMC_GPIO_SetMode(PHASE_U_LS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    XMC_GPIO_SetMode(PHASE_V_HS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    XMC_GPIO_SetMode(PHASE_V_LS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    XMC_GPIO_SetMode(PHASE_W_HS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    XMC_GPIO_SetMode(PHASE_W_LS_PIN, XMC_GPIO_MODE_INPUT_TRISTATE);
    Motor.Inverter_status = 0;
  
  }
  void pmsm_foc_enable_inverter(void){
    // added by MStrens to discard INVERTER_EN_PIN for TSDZ8
    #ifdef INVERTER_EN_PIN
    XMC_GPIO_SetOutputLevel(INVERTER_EN_PIN, ENABLE_LEVEL); // Enable gate driver.
    #endif
    XMC_GPIO_SetMode(PHASE_U_HS_PIN, PHASE_U_HS_ALT_SELECT);
    XMC_GPIO_SetMode(PHASE_U_LS_PIN, PHASE_U_LS_ALT_SELECT);
    XMC_GPIO_SetMode(PHASE_V_HS_PIN, PHASE_V_HS_ALT_SELECT);
    XMC_GPIO_SetMode(PHASE_V_LS_PIN, PHASE_V_LS_ALT_SELECT);
    XMC_GPIO_SetMode(PHASE_W_HS_PIN, PHASE_W_HS_ALT_SELECT);
    XMC_GPIO_SetMode(PHASE_W_LS_PIN, PHASE_W_LS_ALT_SELECT);
    Motor.Inverter_status = 1;
  
  }
*/  

#if DIAG_BUILD && DIAG_RAIL_LATCH
volatile uint32_t rail_n BSS_TAIL(04);      // the rail latch (diag.h): the samples with a channel at a rail, the drive on
#endif
#if DIAG_BUILD && DIAG_START_SAFE
// M44 (research/foc/enable-clause-trip-window-2026-12-09.md, critique round 13, the hub's dispatch of 2026-12-10): the
// counts of the start path for the power-on (0 at power-on): bits 0-7 the belt's events, bits 8-15 the starts that failed (each stops at 255).
// Copied into the extension page's spare word (diag_ext_t.reserved, offset 252) when a ride record is saved
// (diag_store.c), and read by the hub's status line from RAM.
// Next base (477-F3, the hub's ruling of 2026-12-10): the three variables of the start path sit in the explicit tail
// section that linker.ld places last in .bss, so no RAM address of the base moves (diag.h BSS_TAIL; the members' numbers
// in tools/diag/bss_tail.py's table: 01 start_safe_n, 02 start_safe_seen, 03 start_safe_main, 04 rail_n - today's order)
volatile uint16_t start_safe_n BSS_TAIL(01);
#define START_SAFE_TRIES        10u     // the retry's tries after the first start, as its author meant (motor.c before M44)
#define START_SAFE_BELT_FATAL   3u      // the 3rd belt event of a power-on: the sticky fatal error (the hub's condition)
static void start_safe_count(uint32_t shift)
{
    uint32_t n = start_safe_n;
    if (((n >> shift) & 0xFFu) != 0xFFu) start_safe_n = (uint16_t) (n + (1u << shift));
}
// The enable. The caller (ebike_app.c's enable clause) has written ui8_motor_enabled = 1 just before. Each try is ONE
// short step with every interrupt masked: the flag, the trip hold and the clause's refusals (the latched trip flags,
// the error bits) are read again, the global start is pulsed, slice U is read. A cut between two tries or after the
// flag write (ISR1's phase trip or fast battery trip, the VADC overcurrent interrupt) wrote the flag 0; one between the
// clause's tests and its flag write left its latched flag or error bit: either way no pulse follows it - and once the
// timers run with the flag 1,
// every later cut finds them running. No moment exists in which a cut can be followed by a start: the window of the
// 2026-12-09 trace is gone. Between the tries the interrupts run, so the masked time is one try's, not eleven
// (start_mask_cycles.py measures it). The start is retried at most 10 times; if slice U still does not run, the drive
// is left off with the sticky fatal error (no reset loop, no endless spin). After the belt's 3rd event of a power-on
// every enable ends the same way.
void motor_enable_pwm(void) {
    uint32_t primask = __get_PRIMASK();
    uint32_t tries = 1u + START_SAFE_TRIES;             // the first start and at most 10 retries
    uint32_t ok = 0, fatal = 0;
    for (;;) {
        __disable_irq();
        if (!ui8_motor_enabled || phase_trip_hold) break;           // a cut: the flag is 0 already, the timers stopped
        // a trip that landed between the clause's tests and its flag write (the flag written 1 over the trip's 0):
        // the clause's own refusals read again here, under the mask (the critique of 2026-12-10, finding 1)
        if (fault_idc_fast || fault_phase_current_peak
            || (ui8_m_system_state & (ERROR_MOTOR_BLOCKED | ERROR_BATTERY_OVERCURRENT | ERROR_THROTTLE | ERROR_FATAL))) break;
        if ((start_safe_n & 0xFFu) >= START_SAFE_BELT_FATAL) { fatal = 1; break; }
        motor_just_starting = true;
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
        if ((ok = XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW))) break;
        if (!--tries) { start_safe_count(8u); fatal = 1; break; }
        __set_PRIMASK(primask);                         // between two tries: the interrupts run
    }
    if (!ok) {                                          // (still masked)
        motor_disable_pwm();
        ui8_motor_enabled = 0;
        if (fatal) ui8_m_system_state |= ERROR_FATAL;   // the tries failed, or the belt's 3rd event: no assist to power-off
    }
    __set_PRIMASK(primask);
}

// The belt, once per ms from SysTick (lowest priority: it never interrupts ISR0 / ISR1 / the VADC interrupt). Slice U
// running while the flag is 0 at a tick, and still at a later tick AFTER the main loop has passed its top in between:
// the bridge is stopped and the event counted. One tick is not enough: the main loop's disable clause writes the flag
// before it stops the timers - and a second tick that comes before the main loop ran again (a SysTick longer than
// 1 ms, the next one tail-chained: the critique of 2026-12-10, finding 2) would find the same gap; once the main loop
// has passed its top, a disable clause it was in has stopped the timers. No trip hold (the hub's ruling (b) of
// 2026-12-10): the hold would be read as a new phase trip with stale samples.
volatile uint8_t start_safe_main BSS_TAIL(03);
uint8_t start_safe_seen BSS_TAIL(02);      // the belt's first tick seen (file scope: ASSERT (f) sees it - the review's F3)
void start_safe_belt(void)
{
    if (!ui8_motor_enabled && XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) {
        if (!start_safe_seen) {
            start_safe_seen = 1;
            start_safe_main = 0;                // armed: the main loop must pass its top before the event counts
        } else if (start_safe_main) {
            motor_disable_pwm();
            start_safe_count(0u);
            start_safe_seen = 0;
        }
    } else {
        start_safe_seen = 0;
    }
}
#else
void motor_enable_pwm(void) { //set posif with current position & restart the timers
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
#endif


void motor_disable_pwm(void) {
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
// ---------------- PLL states ----------------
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
} pll_state_t;

// used variable (only in the 3 pll functions)
pll_state_t pll;
#if DIAG_BUILD && DIAG_L2H
static __RAM_FUNC __attribute__((always_inline)) inline bool l2_sh_tracking(void) { return HALL_SHADOW_TRACKING(pll); }
static __RAM_FUNC __attribute__((always_inline)) inline uint32_t l2_sh_velocity(void) { return HALL_SHADOW_VELOCITY(pll.ui32_hall_step_q8_24); }
#endif
/* ---------------- Volatile / ISR shared ---------------- */
uint16_t g_pll_phase_q8_8 = 0; // is best position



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
static __RAM_FUNC __attribute__((always_inline)) inline void pll_on_pwm_tick(void)
{
    pll.pwm_counter++;

    // Timeout handling
    if ((pll.pwm_counter - pll.ui32_last_hall_pwm_count) > HALL_TIMEOUT_TICKS) { // when time out occured
        uint16_t hall_center_q8_8 = pll.ui16_last_hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.ui32_hall_step_q8_24 = 0; // no hall front for 50 ms: speed is 0 (else erps stays latched if the rotor stops inside one sector)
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

static __RAM_FUNC __attribute__((always_inline)) inline void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8,bool seq_ok)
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

    if (!seq_ok) return; // keep phase & speed, next PWM increments by speed

    // when speed is unknow, phase is aligned on hall + 30° and speed is set on 0 (no interpolation)
    if (pll.hall_transition_count < 10) {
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
 
    // here we perform some calculation waiting for the result of the math.div
    // at low speed, we do not have to wait for division result
    if (dt_us > DT_US_LOW_SPEED) { // very low speed  = use only hall position (centered)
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
    #if defined(__arm__)
    // M11: the divide was started further up and until now simply had enough instructions behind
    // it (72 cycles or more by count). The handler got shorter around it, so the divider is
    // asked whether it has finished. (XMCLib's own divide wrapper reads QUOT at once, without this.)
    while (MATH->DIVST & MATH_DIVST_BSY_Msk) { }
    #endif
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

#if DIAG_BUILD && DIAG_HALL_COUNT
typedef char hall_count_fast_check[(HALL_COUNT_FAST_US == DT_US_MAX_SPEED) ? 1 : -1];
// the speed the hall cure would go by, 0 while it would not act
uint32_t pll_hall_cure_velocity(void) { return HALL_SHADOW_TRACKING(pll) ? HALL_SHADOW_VELOCITY(pll.ui32_hall_step_q8_24) : 0u; }
#endif
// velocity is in Q8.8 X1024
uint32_t pll_get_velocity(void){
    #define PLL_STEP_TO_VELOCITY ((uint32_t)4981) 
    return (uint32_t) (((pll.ui32_hall_step_q8_24 >> 8) * PLL_STEP_TO_VELOCITY) >> 16) ; // *4891 / 65536 = 0,076 to get velocity units
}


