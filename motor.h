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

// power variables
extern volatile uint8_t ui8_adc_battery_current_filtered;
extern volatile uint16_t ui16_hall_counter_total;    
extern volatile uint16_t ui16_hall_calib_cnt[6];
extern uint8_t ui8_hall_ref_angles[8];  // was 6 in tsdz2
extern const uint8_t ui8_hall_counter_offsets[8]; // was 6 in tsdz2
extern volatile uint8_t ui8_hall_sensors_state;

// Sensors
extern volatile uint16_t ui16_adc_torque;


// added by mstrens because defined in ebike_app.c and used in motor.c
extern uint8_t ui8_adc_battery_overcurrent;
// Rider-intent signal: 0 when rider released demand, >0 while engaged. Used by Stage 5
// BREAK state entry check (motor.c CCU8 ISR). Defined in ebike_app.c:91.
extern uint8_t ui8_adc_battery_current_target;
extern uint8_t ui8_adc_battery_current_max;
// App-level motor speed (ebike_app.c:99, refreshed from pll_get_erps every 25 ms; the
// PLL keeps tracking while PWM is off and the 50 ms hall timeout zeroes it at standstill).
// Used by motor_enable_pwm's BEMF seed — deliberately NOT raw hall_step (stale/wrap-prone).
extern uint16_t ui16_motor_speed_erps;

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

// Motor state machine. Enum values line up with display mode-15 codes.
// PRE_POSITION / BREAK / HOLD / STOP are reserved for later FOC stages — added now
// so mode 15 decoding stays stable as the state machine grows.
typedef enum {
    MOTOR_STATE_IDLE         = 0,
    MOTOR_STATE_PRE_POSITION = 1,
    MOTOR_STATE_CLOSED_LOOP  = 2,
    MOTOR_STATE_BREAK        = 3,
    MOTOR_STATE_FAULT        = 4,
    MOTOR_STATE_HOLD         = 5,
    MOTOR_STATE_STOP         = 6,
} motor_state_t;

extern volatile motor_state_t motor_state;

// Pre-position alignment progress 0..255 (Stage 4). Exported for mode-18 telemetry.
extern volatile uint8_t foc_align_progress;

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
void pll_on_pwm_tick(void);
void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8,bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

//extern volatile uint16_t ui16_g_foc_angle_q8_8; // not used anymore with optimised lead angle in systick.c
extern uint32_t ui32_hall_velocity_q8_8X1024;

extern volatile int32_t i32_id_sum ;
extern volatile int32_t i32_iq_sum ;
extern volatile uint8_t ui8_id_iq_counter ;

// for security checks ; shared with systicks
extern volatile uint32_t ui32_Iu_rms_2_filt;
extern volatile uint32_t ui32_Iv_rms_2_filt;
extern volatile uint32_t ui32_Iw_rms_2_filt;
extern volatile uint32_t ui32_Imotor_rms_2_filt;
// Flags fault shared with ebike_app.c
extern volatile bool fault_phase_current_peak;
extern volatile bool fault_idc_fast;



extern volatile int32_t debug_id ;
extern volatile int32_t debug_iq ;

extern uint16_t irq1_max;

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

#if USE_REAL_FOC
typedef struct {
    int32_t  error;
    int32_t  Uk;
    int32_t  Ik;
    int32_t  Ik_limit_min;
    int32_t  Ik_limit_max;
    int32_t  Uk_limit_min;
    int32_t  Uk_limit_max;
    uint16_t Kp;
    uint16_t Ki;
    int16_t  Scale_KpKi;
    uint8_t  Uk_limit_status;
    uint8_t  _pad;
} FOC_PI_t;

extern FOC_PI_t PI_iq;
extern FOC_PI_t PI_id;
extern volatile int16_t i16_iq_ref;
extern volatile int16_t i16_id_ref;

// V2.4: start CLOSED_LOOP directly from the hall-center angle — no PRE_POSITION
// alignment (see the rationale block in motor.c). Lives in this header because
// ebike_app.c's debug-mode packing (modes 13/18) switches on it too.
#define FOC_ALIGN_SKIP          1

// dq-vector soft clamp; ~20A at 15-bit current scale (4000 counts ≈ 20A)
#define FOC_IQ_SOFT_LIMIT       4000
// iq reference cap kept below soft limit so the dq soft clamp never fires in normal operation
#define FOC_IQ_REF_MAX          (FOC_IQ_SOFT_LIMIT - 500)

// iq_ref ramp: match old duty>>3 feel (~500ms full, faster down so mid-ride throttle
// reduction feels snappy; BREAK state still owns full release to zero).
#define FOC_IQ_REF_RAMP_UP_MS     500
#define FOC_IQ_REF_RAMP_DOWN_MS   200
#define FOC_IQ_REF_RAMP_UP_STEP   (FOC_IQ_REF_MAX / FOC_IQ_REF_RAMP_UP_MS)    // 7/ms
#define FOC_IQ_REF_RAMP_DOWN_STEP (FOC_IQ_REF_MAX / FOC_IQ_REF_RAMP_DOWN_MS)  // 17/ms
// Rising-edge kick clears cogging dead-zone on throttle onset.
#define FOC_IQ_REF_STARTUP_KICK   200

// V2: fast battery-current envelope (EBiCS pattern). Integrating limiter in systick @1 kHz
// that scales the iq_ref target back while filtered battery current (64-PWM MA, ~3.4 ms)
// exceeds ui8_adc_battery_current_max. Down 35/ms → full-scale cut in ~100 ms; recovery
// 7/ms matches the normal up-ramp. The 25 ms ebike_app loop and hard trips stay as backstops.
#define FOC_IQ_BATT_ENV_DOWN_STEP 35
#define FOC_IQ_BATT_ENV_UP_STEP   7

// V2: 65536 / ui16_adc_voltage, recomputed once per ms in systick (M0 has no divider).
// Used by the ISR feed-forward terms (BEMF, dq decoupling) to convert volts → Uk counts.
extern volatile uint16_t ui16_foc_inv_adc_q16;
// V2 telemetry: count of over-current soft-envelope EPISODES (edge-counted in ISR).
extern volatile uint16_t foc_soft_clamp_cnt;
// V2: ms of forced iq_ref=0 remaining after an over-current episode (ISR sets to
// FOC_OC_HOLD_MS, systick decrements and enforces i16_iq_ref = 0 while nonzero).
extern volatile uint16_t foc_overcurrent_hold;
// V2.1 diagnostics: operating point frozen at the ISR cycle each over-current
// episode latched (surfaced on display debug modes 13/14/19).
extern volatile int16_t foc_trip_id;
extern volatile int16_t foc_trip_iq;
extern volatile uint8_t foc_trip_angle;

void foc_pi_init(void);

// Auto-sweep hooks. Only wired when FOC_AUTO_SWEEP=1 in motor.c; otherwise no-op.
extern volatile uint8_t foc_sweep_step_num;
void foc_auto_sweep_tick(uint8_t active);
// Stage 6 Kp/Ki sweep (FOC_KP_SWEEP in motor.c). No-op when flag is 0.
void foc_kp_sweep_tick(uint8_t active);
#endif // USE_REAL_FOC

extern int32_t debug_raw_id;
extern int32_t debug_raw_iq;

