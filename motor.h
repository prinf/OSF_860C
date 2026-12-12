#pragma once

#include "cybsp.h"
#include "SEGGER_RTT.h"
#include "main.h"



// copied from TSDZ2
// motor states
#define BLOCK_COMMUTATION 			            0
#define SINEWAVE_INTERPOLATION_60_DEGREES 	    0x80

//Hall calibration
#define HALL_TO_CALIBRATE 0
#define HALL_CALIBRATING    1
#define HALL_MEASURED       2
#define HALL_CALIBRATION_CANCELED 3
#define HALL_CALIBRATION_ERROR    4
#define HALL_CALIBRATED     5

#define ID_IQ_COUNTER (64)

// ---- what irq0_max / irq1_max do NOT see (M11, independent finding 2026-12-04) -------------
// Each handler times itself between two reads of the 1 MHz hall timer. Outside that span lie
// the exception entry (16 core cycles), the instructions before the first read and after the
// last, and the exception return (16). Counted from the image by tools/diag/isr_path.py
// (32 cycles = 1 us) - RECOUNT after any change to a handler:
//   builds 59-62 and before (as build 34):  ISR0 90 cycles = 2.8 us,  ISR1 56 cycles = 1.8 us
//   from build 63:                          ISR0 82 cycles = 2.6 us,  ISR1 63 cycles = 2.0 us
// irq0_max / irq1_max keep their meaning (the span between the two reads, microseconds), so
// they compare with every earlier build. Time the handler really occupies = max + this.
#define ISR0_UNSEEN_CYCLES  82u
#define ISR1_UNSEEN_CYCLES  63u

// ---- the state ISR1 (CCU80_1_IRQHandler) works on, in ONE struct (M11, 2026-12-04; ebike-docs
// research/isr-time-2026-12-04): as separate globals each access cost the handler a load of
// the variable's address first; in one struct they share one base register. The variables
// keep their names everywhere: the names below are macros for the struct's members, so no
// line that uses them changed. Order: bytes, then half words, then words - the handler's
// instructions reach bytes up to offset 31, half words up to 62, words up to 124.
// The host harnesses (tools/) define these variables themselves: there they stay ordinary
// globals, declared below.
#if defined(__arm__)
#include "diag_variant.h"                  // DIAG_LOOP: the struct's tail (every file that sees motor_isr_t must have it)
typedef struct {
    uint8_t           m_cordic_offset;             // 0   cordic_offset
    volatile uint8_t  m_id_iq_counter;             // 1   ui8_id_iq_counter
    volatile uint8_t  m_battery_filtered;          // 2   ui8_adc_battery_current_filtered
    volatile uint8_t  m_battery_raw;               // 3   ui8_adc_battery_current_raw
    volatile bool     m_fault_phase_peak;          // 4   fault_phase_current_peak
    volatile bool     m_fault_idc_fast;            // 5   fault_idc_fast
    volatile uint16_t m_bias_u, m_bias_v, m_bias_w; // 6, 8, 10   ADC_Bias_Iu / Iv / Iw
    volatile uint16_t m_battery_zero_15b;          // 12  ui16_adc_battery_current_zero_15b
    uint16_t          m_angle_for_id;              // 14  ui16_angle_for_id_prev_q8_8
    uint16_t          m_irq1_max;                  // 16  irq1_max
    uint8_t           m_reserved;                  // 18
    volatile uint8_t  m_trip_hold;                 // 19  phase_trip_hold: ISR1 cut the PWM; no re-enable until the 1 kHz service clears it
    uint32_t          m_battery_15b;               // 20  ui32_adc_battery_current_15b
    volatile int32_t  m_id_sum, m_iq_sum;          // 24, 28   i32_id_sum, i32_iq_sum
    volatile uint32_t m_rms_u, m_rms_v, m_rms_w;   // 32, 36, 40   ui32_Iu / Iv / Iw_rms_2_filt
    volatile uint32_t m_rms_motor;                 // 44  ui32_Imotor_rms_2_filt
    int               m_mavg_index;                // 48  battery_current_moving_avg_index
    int               m_mavg_sum;                  // 52  battery_current_moving_avg_sum
    // phase-current trip (M14, phase_trip.h)
    volatile uint32_t m_trip_level2;               // 56  the level in force, squared (counts^2); written by the 1 kHz service only
    uint32_t          m_trip_tick;                 // 60  ui32_pwm_ticks of the last cycle above the level (start: 0x80000000)
#if DIAG_LOOP
    // L1: the three channels' largest squares since the first second (the trip's own measure, the mean of three off),
    // kept for the ride record's peak_all: in ISR1 a compare and a store per channel
    uint32_t          m_peak2[3];                  // 64, 68, 72
#endif
} motor_isr_t;                                     // 64 bytes (the loop image: 76)
extern motor_isr_t motor_isr;
// (cordic_offset and irq1_max are also names of members of other structs, so they get no macro
// here: motor.c defines the two for itself, other files name the members)
#define ui8_id_iq_counter                   motor_isr.m_id_iq_counter
#define ui8_adc_battery_current_filtered    motor_isr.m_battery_filtered
#define ui8_adc_battery_current_raw         motor_isr.m_battery_raw
#define fault_phase_current_peak            motor_isr.m_fault_phase_peak
#define fault_idc_fast                      motor_isr.m_fault_idc_fast
#define phase_trip_hold                     motor_isr.m_trip_hold
#define ADC_Bias_Iu                         motor_isr.m_bias_u
#define ADC_Bias_Iv                         motor_isr.m_bias_v
#define ADC_Bias_Iw                         motor_isr.m_bias_w
#define ui16_adc_battery_current_zero_15b   motor_isr.m_battery_zero_15b
#define ui16_angle_for_id_prev_q8_8         motor_isr.m_angle_for_id
#define ui32_adc_battery_current_15b        motor_isr.m_battery_15b
#define i32_id_sum                          motor_isr.m_id_sum
#define i32_iq_sum                          motor_isr.m_iq_sum
#define ui32_Iu_rms_2_filt                  motor_isr.m_rms_u
#define ui32_Iv_rms_2_filt                  motor_isr.m_rms_v
#define ui32_Iw_rms_2_filt                  motor_isr.m_rms_w
#define ui32_Imotor_rms_2_filt              motor_isr.m_rms_motor
#define battery_current_moving_avg_index    motor_isr.m_mavg_index
#define battery_current_moving_avg_sum      motor_isr.m_mavg_sum
#else
// power variables
extern volatile uint8_t ui8_adc_battery_current_filtered;
// the same reading without the channel's zero subtracted (battery_zero.h); the
// phase-current estimate of systick.c uses it. Host harnesses (tools/) model no zero
// level, both readings are one variable there
#define ui8_adc_battery_current_raw ui8_adc_battery_current_filtered
extern uint32_t ui32_adc_battery_current_15b;   // latest raw sample, 15-bit (>> 5 = ADC10 steps of 0.16 A)
extern volatile int32_t i32_id_sum ;
extern volatile int32_t i32_iq_sum ;
extern volatile uint8_t ui8_id_iq_counter ;
extern volatile uint32_t ui32_Iu_rms_2_filt;
extern volatile uint32_t ui32_Iv_rms_2_filt;
extern volatile uint32_t ui32_Iw_rms_2_filt;
extern volatile uint32_t ui32_Imotor_rms_2_filt;
extern volatile bool fault_phase_current_peak;
extern volatile bool fault_idc_fast;
extern volatile uint8_t phase_trip_hold;        // phase_trip.h: 1 = no re-enable (set by ISR1 at a trip)
#endif
extern volatile uint16_t ui16_hall_counter_total;    
extern volatile uint16_t ui16_hall_calib_cnt[6];
extern uint8_t ui8_hall_ref_angles[8];  // was 6 in tsdz2
extern const uint8_t ui8_hall_counter_offsets[8]; // was 6 in tsdz2
extern volatile uint8_t ui8_hall_sensors_state;

// Sensors
extern volatile uint16_t ui16_adc_torque;


// added by mstrens because defined in ebike_app.c and used in motor.c
extern uint8_t ui8_adc_battery_overcurrent;

// added by mstrens to debug

#if ( GENERATE_DATA_FOR_REGRESSION_ANGLES == (1) )
extern uint16_t ticks_intervals[8]; // ticks intervals between 2 pattern changes;
extern uint8_t ticks_intervals_status; // 0 =  new data can be written; 1 data being written; 2 all data written, must be transmitted
#endif

void CCU80_0_IRQHandler(); // called when ccu8 Slice 4 reaches 840  counting UP (= 1/4 of 19mhz cycles)
void CCU80_1_IRQHandler(); // called when ccu8 Slice 4 reaches 840  counting DOWN (= 1/4 of 19mhz cycles)
void POSIF0_1_IRQHandler(); // called when posif generate a SR 1 ( used currently to debug)

uint32_t getHallPosition(void);
void posif_init_position();
void update_shadow_pattern(uint8_t current_pattern);

#include "phase_trip.h"
extern phase_trip_t phase_trip;  // motor.c
void phase_trip_service(int32_t pll_velocity);   // motor.c: the 1 kHz part of the phase-current trip (phase_trip.h); the PLL's
                                                // filtered velocity (systick.c), read only at a new trip for its class
void motor_enable_pwm(void) ;
void motor_disable_pwm(void) ;

void get_curr_hall_pattern();

void set_rotor_angle( uint8_t angle, uint8_t duty_cycle);

void check_current_during(uint32_t during_ms, uint16_t max_A);

void log_hall_sensor_position();

uint16_t get_current_adc_10bits();

uint32_t calculate_average_angle(uint8_t pattern);

void update_foc_pid();

void update_foc_optimiser(void);

//__RAM_FUNC static inline void calculate_id_part1();

//__RAM_FUNC static inline void calculate_id_part2();

void hall_calibrate();
void hall_positions_init();

void capture_3_phase_current_offset();


void pll_init(void);
// pll_on_pwm_tick() and pll_on_hall_event() are static in motor.c (M6, 2026-12-04): they are
// inlined into ISR0 only, and as external functions a second, unused copy of each stayed
// in the RAM code (532 bytes of flash and of RAM)
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

//extern volatile uint16_t ui16_g_foc_angle_q8_8; // not used anymore with optimised lead angle in systick.c
extern uint32_t ui32_hall_velocity_q8_8X1024;

// (i32_id_sum, i32_iq_sum, ui8_id_iq_counter, the four RMS filters shared with systick.c and
// the two fault flags shared with ebike_app.c: in motor_isr above)



extern volatile int32_t debug_id ;
extern volatile int32_t debug_iq ;

extern volatile int32_t debug_Iu;
extern volatile int32_t debug_Iv;
extern volatile int32_t debug_Iw;
extern volatile int32_t debug_Iuvw;

extern volatile int32_t debug_va ; // to debug
extern volatile int32_t debug_vb ; // to debug
extern volatile int32_t debug_vc ;  // to debug
extern volatile int32_t debug_Ialpha;
extern volatile int32_t debug_Ibeta;
extern volatile int32_t debug_angle;

extern volatile int32_t debug_foc; 

extern int32_t debug_raw_id;
extern int32_t debug_raw_iq;

