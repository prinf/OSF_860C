/*
 * TongSheng TSDZ2 motor controller firmware
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */
#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"
#include "ebike_app.h"
#include "main.h"
#include "motor.h"
#include "common.h"
#include "battery_scale.h"
#include "adc.h"
#include "systick.h"
#include "diag.h"
#if DIAG_MATH_CHECK
#include "diag_math.h"
#endif

//#include "uart.h"

// for debug


// Motor init state
#define MOTOR_INIT_STATE_RESET                  0
#define MOTOR_INIT_STATE_NO_INIT                1
#define MOTOR_INIT_STATE_INIT_START_DELAY       2
#define MOTOR_INIT_STATE_INIT_WAIT_DELAY        3
#define MOTOR_INIT_OK                           4

// Motor init status
#define MOTOR_INIT_STATUS_RESET                 0
#define MOTOR_INIT_STATUS_GOT_CONFIG            1
#define MOTOR_INIT_STATUS_INIT_OK               2

// Communications package frame type
#define COMM_FRAME_TYPE_ALIVE                         0
#define COMM_FRAME_TYPE_STATUS                        1
#define COMM_FRAME_TYPE_PERIODIC                      2
#define COMM_FRAME_TYPE_CONFIGURATIONS                3
#define COMM_FRAME_TYPE_FIRMWARE_VERSION              4

// variables for various system functions
uint8_t ui8_m_system_state = ERROR_NOT_INIT; // start with system error because configurations are empty at startup
// mstrens remove static to use them as extern in main.c
uint8_t ui8_m_motor_init_state = MOTOR_INIT_STATE_RESET;
uint8_t ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
static uint8_t m_ui8_got_configurations_timer = 0;

// Initial configuration values
static uint16_t ui16_battery_low_voltage_cut_off_x10 = 300; 	// 36 V battery, 30.0V (3.0 * 10)
static uint8_t ui8_voltage_cut_off_flag = 0;
static uint16_t ui16_wheel_perimeter = 2050 ;               	// 26'' wheel: 2050 mm perimeter
static uint8_t ui8_wheel_speed_max = 25;                  		// 25 Km/h
uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100 = 67;
static uint8_t ui8_target_battery_max_power_div25 = 20;    		// 500W (500/25 = 20)
static uint8_t ui8_target_battery_max_power_div25_temp = 0;
static uint16_t ui16_battery_voltage_x1000_at_power_max = 0; // filtered voltage the power limit was last converted at
static uint8_t ui8_optional_ADC_function = 0;               	// 0 = no function

// system
static uint8_t ui8_assist_level_flag = 0;
static uint8_t ui8_riding_mode = OFF_MODE;
uint8_t ui8_riding_mode_parameter = 0;
static uint8_t ui8_walk_assist_parameter = 0;
//static uint8_t ui8_cruise_parameter = 0;
volatile uint8_t ui8_motor_enabled = 1; // volatile: ISR1 clears it on a hard trip
uint8_t ui8_assist_without_pedal_rotation_threshold = 0;
static uint8_t ui8_assist_without_pedal_rotation_enabled = 0;
static uint8_t ui8_lights_configuration = 0;
static uint8_t ui8_assist_with_error_enabled = 0;
uint8_t ui8_lights_state = 0;
static uint8_t ui8_field_weakening_feature_enabled = 0;
uint8_t ui8_error_battery_overcurrent = 0;
static uint8_t ui8_error_battery_overcurrent_counter = 0;
static uint8_t ui8_battery_overcurrent_delay = 2;
uint8_t ui8_adc_battery_overcurrent = BATTERY_OVERCURRENT_MAX_STEPS;  // = min(149 + 50, 193), battery_scale.h
static uint16_t ui16_adc_voltage_shutdown = 0;
static uint8_t ui8_voltage_shutdown_flag = 0;

// power control
static uint8_t ui8_battery_current_max = DEFAULT_VALUE_BATTERY_CURRENT_MAX;
uint8_t ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_up_inverse_step_default = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step_default = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
static uint8_t ui8_battery_current_filtered_x5 = 0;
static uint8_t ui8_motor_current_filtered_x5 = 0;
static uint8_t ui8_motor_stress_index = STRESS_INDEX_NOT_COMPUTED; // UI v2 tx[26]: 0-100 %, 255 = not computed
static uint8_t ui8_motor_iq_current_x5 = 0; // UI v2 tx[25]: |Iq| x5 (0.2 A/LSB), same snapshot as the stress index
static uint16_t ui16_adc_battery_voltage_filtered = 0;
uint8_t ui8_adc_battery_current_max = BATTERY_CURRENT_MAX_STEPS;  // battery_scale.h
uint8_t ui8_adc_battery_current_target = 0;
uint8_t ui8_duty_cycle_target = 0;
volatile uint16_t ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;

extern volatile uint16_t ui16_adc_motor_phase_current;


// Motor ERPS
uint16_t ui16_motor_speed_erps = 0;

// cadence sensor
// CADENCE_SENSOR_CALC_COUNTER_MIN = 4270 is from TSDZ2; here divided by 19 to take care that timeout counter is at 1khz instead of 19khz 
uint16_t ui16_cadence_ticks_count_min_speed_adj = (CADENCE_SENSOR_CALC_COUNTER_MIN/19);
static uint8_t ui8_pedal_cadence_RPM = 0;
// added by mstrens to allow faster torque decrease 
uint8_t ui8_pedal_cadence_RPM_previous = 0;
//int16_t i16_pedal_cadence_RPM_decrease_ratio = 0 ;

// torque sensor
static uint16_t ui16_adc_pedal_torque_offset = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
static uint16_t ui16_adc_pedal_torque_offset_init = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
//static uint16_t ui16_adc_pedal_torque_offset_cal = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; // mstrens : not used in adapted logic 
static uint16_t ui16_adc_pedal_torque_offset_set = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
static uint16_t ui16_adc_pedal_torque_offset_min = ADC_TORQUE_SENSOR_OFFSET_DEFAULT - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD; // 120
static uint16_t ui16_adc_pedal_torque_offset_max = ADC_TORQUE_SENSOR_OFFSET_DEFAULT ; // mstrens in new logic init may not exceed offset 
static uint8_t ui8_adc_pedal_torque_offset_error = 0;
static uint8_t ui8_adc_torque_calibration_offset = 0;
static uint8_t ui8_adc_torque_middle_offset_adj = 0;
static uint8_t ui8_adc_pedal_torque_offset_adj = 0;
static uint8_t ui8_adc_pedal_torque_delta_adj = 0;
static uint8_t ui8_adc_pedal_torque_range_adj = 0;
static uint16_t ui16_adc_pedal_torque_range = 160;
static uint16_t ui16_adc_pedal_torque_range_ingrease_x100 = 0;
static uint8_t ui8_adc_pedal_torque_angle_adj = 0;
//static uint16_t ui16_adc_pedal_torque_range_target_max = 0; // mstrens not used anymore 
uint16_t ui16_adc_coaster_brake_threshold = 0;
uint8_t ui8_coaster_brake_enabled = 0;
static uint8_t ui8_coaster_brake_torque_threshold = 0;
static uint16_t ui16_adc_pedal_torque = 0;
static uint16_t ui16_adc_pedal_torque_delta = 0;
static uint16_t ui16_adc_pedal_torque_delta_temp = 0;
// defined with the torque linearization table (~line 1760); declared here because
// the assist-mode functions above that point compare against converted thresholds
static uint16_t torque_report_linearize(uint16_t ui16_norm_old);
static uint16_t torque_assist_linearize(uint16_t ui16_norm_old);
static uint16_t ui16_adc_pedal_torque_delta_no_boost = 0;
static uint8_t ui8_torque_sensor_calibration_enabled = 0;
static uint8_t ui8_hybrid_torque_parameter = 0;
static uint8_t ui8_eMTB_based_on_power = 1;

// wheel speed sensor
static uint16_t ui16_wheel_speed_x10 = 0;
static uint8_t ui8_speed_limit_high_exceeded = 0;
uint8_t ui8_wheel_speed_simulate = 0;  //added by mstrens to simulate a fixed speed whithout having a speed sensor like for non 860C version


// motor temperature control
static uint16_t ui16_motor_temperature_filtered_x10 = 0;
static uint8_t ui8_motor_temperature_max_value_to_limit = 0;
static uint8_t ui8_motor_temperature_min_value_to_limit = 0;

// throttle control
static uint8_t ui8_adc_throttle_assist = 0;
// Latched copy of the effective throttle command, valid ACROSS 25 ms cycles
// (2026-08-26 fix, regime-map report §5): ui8_adc_throttle_assist is zeroed at
// the end of every apply_throttle() pass, so readers that run before
// apply_throttle() in the cycle — the FW arm gate and check_system()'s
// riding-torque-mode test — always saw 0 and their throttle conditions were
// dead code (upstream bug, present since the first upload). This latch is
// cleared right before the optional-ADC dispatch and re-set by apply_throttle()
// when a throttle (ADC or virtual) is actually commanding, so those readers see
// the previous cycle's state: one 25 ms of lag, never a permanent 0.
static uint8_t ui8_throttle_assist_latched = 0;
static uint8_t ui8_throttle_adc_in = 0;
static uint8_t ui8_throttle_virtual = 0;
static uint8_t ui8_throttle_legal = 0;
static uint8_t ui8_throttle_feature_enabled = 0;
// added by mstrens to allow to change the limit with the display
#if TQ_LIM_ON
// M28 (reg-rel): the lever's settings are read by the torque throttle's mapping (systick.c, tq_lim.h, mode 3); read only there
uint8_t ui8_throttle_min = ADC_THROTTLE_MIN_VALUE ;
uint8_t ui8_throttle_max = ADC_THROTTLE_MAX_VALUE ;
#else
static uint8_t ui8_throttle_min = ADC_THROTTLE_MIN_VALUE ;
static uint8_t ui8_throttle_max = ADC_THROTTLE_MAX_VALUE ;
#endif
#if TQ_LIM_ON
// M28 (reg-rel): bit 0 = the ADC lever set the battery target in the last 25 ms cycle (the torque throttle, mode 3, is in
// force only then: tq_lim.h); bit 1 = the cycle's working copy, set by apply_throttle(). Bit 0 changes only in the one
// store after the optional-ADC dispatch, so the 200 Hz pass (it reads bit 0) never sees a half-made value. Defined in
// systick.c, in the padding beside the torque law's other bytes (no RAM address moves)
extern uint8_t tq_lim_thr_cmd;
// M34: the pedals' demand for the torque law (tq_lim.h), counts: written once per cycle by apply_power_assist, 0 in every
// cycle that does not run Power mode (ebike_control_motor). Defined in systick.c
extern uint16_t tq_ped_dem;
// M34 commit 2: the setting (systick.c, 0 at power-on), what the raise's gate reads, and Power mode's raised target of
// this cycle (apply_power_assist; used by apply_ped_raise after the lever's comparison)
extern uint8_t z_tq_up;
#define FOC_REL_DECL_ONLY
#include "foc_rel.h"
extern uint8_t z_tq_up_target;       // (systick.c: a name at the end of .bss, so no RAM address moves)
// M29: the stall rule (tq_lim.h, tq_stall_tick): its setting (seconds at 900 counts, a byte over the link at 0x20003E5A)
// and its state are defined in systick.c; the setting is written at power-on by tq_lim_boot and read with its bounds,
// so no byte is "off"
#define TQ_LIM_DECL_ONLY
#include "tq_lim.h"
#include "lead_trim.h"
extern uint8_t tq_lim_stall;
extern tq_stall_t z_tq_stall;
extern tq_lim_t tq_lim;
extern tq_grade_t z_tq_grade;
#endif

// cruise control
static uint8_t ui8_cruise_PID_initialize = 1;
static uint16_t ui16_wheel_speed_target_received_x10 = 0;
static uint8_t ui8_cruise_legal = 0;

// walk assist
static uint8_t ui8_walk_assist_speed_target_x10 = 0;
static uint8_t ui8_walk_assist_duty_cycle_counter = 0;
static uint8_t ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint16_t ui16_walk_assist_erps_target = 0;
static uint16_t ui16_walk_assist_erps_min = 0;
static uint16_t ui16_walk_assist_erps_max = 0;
#if DIAG_DERIVED_WHEEL_SPEED
// same factor as the derived speed, so a walk target in km/h and the speed it is gated on agree
#if (DIAG_WHEEL_SPEED_K_X256 < WALK_ASSIST_ERPS_SPEED_RATIO_MIN) || (DIAG_WHEEL_SPEED_K_X256 > WALK_ASSIST_ERPS_SPEED_RATIO_MAX)
#error "DIAG_WHEEL_SPEED_K_X256 is outside the walk-assist ratio range"
#endif
static uint16_t ui16_walk_assist_erps_speed_ratio_x256 = DIAG_WHEEL_SPEED_K_X256;
#else
static uint16_t ui16_walk_assist_erps_speed_ratio_x256 = WALK_ASSIST_ERPS_SPEED_RATIO_DEFAULT;
#endif
static uint32_t ui32_walk_assist_last_wheel_ticks = 0;

// chain-lubrication mode (Ivan's chain-lube request 2026-09-13; docs-agent safety framing)
// — state of the latched walk variant, see apply_chain_lube() and the chain_lube_* functions
static uint8_t ui8_chain_lube_latched = 0;
static uint8_t ui8_chain_lube_request_prev = 0;          // rx[8] == 9 (the display's lube request) in the previous frame
static uint8_t ui8_riding_mode_normal = OFF_MODE;        // last rx[8] that was not the lube request
static uint8_t ui8_chain_lube_walk_prev = 0;             // walk bit of the previous periodic frame
static uint8_t ui8_chain_lube_walk_running_prev = 0;     // walk assist decided by the previous frame
static uint16_t ui16_chain_lube_ticks = 0;               // 25 ms ticks since latch (timeouts)
static uint8_t ui8_chain_lube_settled = 0;               // erps window reached and dwelt
static uint8_t ui8_chain_lube_settle_cnt = 0;
static uint8_t ui8_chain_lube_stall_cnt = 0;
static uint8_t ui8_chain_lube_sag_cnt = 0;
static uint8_t ui8_chain_lube_iq_cnt = 0;
static uint8_t ui8_chain_lube_duty_stop = 0;             // no-load duty + allowed rise, set at settle
static uint8_t ui8_chain_lube_iq_stop_x5 = 0;            // no-load |Iq| x5 + allowed rise, set at settle

// startup boost
// NOT IN THE STAND IMAGE (DIAG_STAND_LEAN, diag.h; M17): its 240-byte table is RAM the stage-1 cells need.
// A stand image never applies startup boost, whatever the display's setting says. Ride and trim: unchanged.
#if !DIAG_STAND_LEAN
static uint8_t ui8_startup_boost_enabled = 0;
static uint8_t ui8_startup_boost_at_zero = 0;
static uint8_t ui8_startup_boost_flag = 0;
// M23 item 1 (2026-12-06): the 120-entry factor table (240 bytes of RAM) is computed on demand from its first value and
// the step, with the recurrence the config frame used to fill it; the same value for every index, start value and step
// (tools/diag/boost_test.c, exhaustive). Before the first config frame the start value is 0, as the table was.
static uint16_t ui16_startup_boost_factor_0 = 0;
static uint8_t ui8_startup_boost_cadence_step = 0;
#define STARTUP_BOOST_FACTORS 120u      // the table's length: index 0 ... 119
static uint16_t startup_boost_factor(uint8_t ui8_index)
{
	uint32_t ui32_f = ui16_startup_boost_factor_0;
	for (uint8_t ui8_i = 1; ui8_i <= ui8_index; ui8_i++) {
		ui32_f = ((ui32_f << 8) - (ui32_f * (uint32_t) ui8_startup_boost_cadence_step)) >> 8;
	}
	return (uint16_t) ui32_f;
}
#endif

// smooth start
static uint8_t ui8_smooth_start_enabled = 1;
static uint8_t ui8_smooth_start_flag = 0;
static uint8_t ui8_smooth_start_counter = 0;
static uint8_t ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
static uint8_t ui8_smooth_start_counter_set_temp = SMOOTH_START_RAMP_DEFAULT;

// startup assist
static uint8_t ui8_startup_assist_flag = 0;
static uint8_t ui8_startup_assist_adc_battery_current_target = 0;

// UART
#define UART_NUMBER_DATA_BYTES_TO_RECEIVE   88
#define UART_NUMBER_DATA_BYTES_TO_SEND      29

volatile uint8_t ui8_received_package_flag = 0;
volatile uint8_t ui8_rx_buffer[UART_NUMBER_DATA_BYTES_TO_RECEIVE];
//volatile uint8_t ui8_rx_counter = 0;
volatile uint8_t ui8_rx_cnt = 0;
volatile uint8_t ui8_rx_len = 0;
volatile uint8_t ui8_tx_buffer[UART_NUMBER_DATA_BYTES_TO_SEND];
// initialize the ui8_tx_counter like at the end of send operation to enable the first send.
//volatile uint8_t ui8_tx_counter = UART_NUMBER_DATA_BYTES_TO_SEND + 1;
static volatile uint8_t ui8_m_tx_buffer_index = 0;
volatile uint8_t ui8_i = 0;
volatile uint8_t ui8_byte_received = 0;
volatile uint8_t ui8_state_machine = 0;
static uint16_t ui16_crc_rx = 0;
static uint16_t ui16_crc_tx = 0;
//volatile uint8_t ui8_message_ID = 0;
static uint8_t ui8_comm_error_counter = 0;

static void communications_controller(void);
static void communications_process_packages(uint8_t ui8_frame_type);
//static void uart_receive_package(void);
//static void uart_send_package(void);
// to debug
uint16_t debug1 =0;
uint16_t debug2 =0;
uint16_t debug3 =0;
uint16_t debug4 =0;
uint16_t debug5 =0;
uint16_t debug6 =0;
uint16_t debug7 =0;
uint16_t debug8 =0;
uint16_t debug9 =0;

// added by mstrens to optimise hall positions
//extern volatile uint8_t ui8_best_ref_angles[8];

uint16_t ui16_adc_pedal_torque_delta_to_remap = 0;
uint16_t ui16_adc_pedal_torque_delta_remapped = 0;
int i32_adc_pedal_torque_delta_expo = 0;

uint16_t ui16_adc_throttle;
// added by mstrens in order to allow changes in ucPorobe for testing with different speed  and same load
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
// added by mstrens for using testing mode
uint8_t ui8_test_mode_flag = DEFAULT_TEST_MODE_FLAG ; // can be changed in uc_probe
uint8_t ui8_battery_current_target_testing = DEFAULT_BATTERY_CURRENT_TARGET_TESTING_A ; // value is in A ; this is a default value that can be changed with uc_probe
uint8_t ui8_duty_cycle_target_testing = DEFAULT_DUTY_CYCLE_TARTGET_TESTING; // max is 245, this is a default value that can be changed with uc_probe
#define AVERAGING_BITS 6
#define AVERAGING_CNT (1<<AVERAGING_BITS) // 25 msec per cycle; 64 = 1,5 sec
uint32_t ui32_battery_current_mA_acc =0;
uint32_t ui32_battery_current_mA_cnt = AVERAGING_CNT;
uint32_t ui32_battery_current_mA_avg = 0;


uint32_t ui32_current_1_rotation_ma = 0; // average current over 1 electric rotation

uint8_t ui8_lead_angle_to_display = 10; // select the lead angle to transmit to the display
                                       // 10 = total lead angle, 
									   // 11 =  part of base lead angle depending on rpm
									   // 12 =  part of base lead angle depending on current
									   // 13 = base lead angle (sum of 2 parts)
									   // 14 = correction based on Id 

// system functions
static void get_battery_voltage(void);
static void get_pedal_torque(void);
static void calc_wheel_speed(void);
static void calc_cadence(void);

static void ebike_control_lights(void);
static void ebike_control_motor(void);
static void check_system(void);

static void set_motor_ramp(void);
#if !DIAG_STAND_LEAN
static void apply_startup_boost(void);
#endif
static void apply_smooth_start(void);

static void apply_power_assist(void);
static void apply_torque_assist(void);
static void apply_cadence_assist(void);
static void apply_emtb_assist(void);
static void apply_hybrid_assist(void);
static void apply_cruise(void);
static void apply_walk_assist(void);
static void apply_calibration_assist(void);
static void walk_assist_regulate_duty(uint8_t ui8_duty_min, uint8_t ui8_duty_max);
static void apply_chain_lube(void);
static void chain_lube_latch(void);
static void chain_lube_stop(void);
static void chain_lube_frame_update(uint8_t ui8_rx_riding_mode, uint8_t ui8_walk_bit, uint8_t ui8_walk_running);
static void chain_lube_control_update(void);
static void apply_throttle(void);
#if TQ_LIM_ON
static void apply_ped_raise(void);     // M34 commit 2
#endif
static void apply_temperature_limiting(void);
static void apply_speed_limit(void);


void ebike_app_controller(void) // is called every 25ms by main()
{
	// calculate motor ERPS = electrical rotation per sec ; ui16_hall_counter_total is the number of tick (4usec/tick) for a full electric rotation
    // 0x8000 was the value for TSDZ2; 
	// TSDZ8 should test on a value that is 2 * because there is 4 poles instead of 8 and so it takes more ticks for the same mecanical speed
	//if ((ui16_hall_counter_total >= 0x8000 ) || (ui16_hall_counter_total < 10)) { For TSDZ2
	// > 0X8000 = >32000 ; *4 usec = 0,131 sec per electric rotation ; for TSDZ2 * 8 = 1 sec per rotation = 60 rotations mecanical /sec
	// normally this should not happens because there is already a check in motor.c that set ui16_hall_counter_total = 0xffff when enlapsed time is more than a value
	// So, we should not exceed a uint16_t variable
	
	//if ((ui16_hall_counter_total >= 0xF000 ) || (ui16_hall_counter_total < 10)) {
    //    ui16_motor_speed_erps = 0;  // speed is 0 if number of ticks is to high
    //} else {
        //ui16_motor_speed_erps = (uint16_t)(HALL_COUNTER_FREQ >> 2) / (uint16_t)(ui16_tmp >> 2); // 250000/nrOfTicks; so in sec
	//	ui16_motor_speed_erps = ((uint32_t) HALL_COUNTER_FREQ) / ui16_hall_counter_total; // 250000/nrOfTicks; so rotation in sec
	//}
	ui16_motor_speed_erps = pll_get_erps(); // speed is calculated in PLL based on interval between 2 hall front (usually with pll correction)
	// calculate the wheel speed
	calc_wheel_speed();
	
	// calculate the cadence and set limits from wheel speed
	calc_cadence();

	// Calculate filtered Battery Voltage (mV)
    get_battery_voltage(); // get a ui16_adc_voltage filtered value and convert it in mv with ui16_battery_voltage_filtered_x1000
	
    
    // Calculate filtered Battery Current (Ampx5)
    // real amps since M10 (battery_scale.h): steps x 0.16 x 25 / 27
    ui8_battery_current_filtered_x5 = (uint8_t) battery_steps_to_amps_x5(ui8_adc_battery_current_filtered);
	
	// Calculate filtered Motor Current (Ampx5)
	// ui16_adc_motor_phase_current is an unclamped estimate (Ibatt/duty, systick.c) that can
	// exceed 318 ADC counts at low duty; saturate at 255 so tx[20] doesn't wrap mod 256
    {
        uint32_t ui32_motor_current_x5 = ((uint32_t) ui16_adc_motor_phase_current * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) / 20;
        ui8_motor_current_filtered_x5 = (ui32_motor_current_x5 > 255) ? 255 : (uint8_t) ui32_motor_current_x5;
    }

	// UI v2 tx[25]/tx[26]: one snapshot of |Iq| and the PWM state feeds both bytes, so the
	// current and the stress index describe the same instant (can't disagree or straddle a
	// motor disable). Stress index: 100 * |Iq| / I_allowed(erps), clamped 0-100 (101-254
	// reserved on the wire); 255 = not computed (PWM off -> Iq stale). Curve parameters
	// and rationale: main.h STRESS_* (compute and show only, no limiting)
    {
        uint16_t ui16_iq10 = ui16_adc_motor_current_iq10;
        if (ui8_motor_enabled == 0) {
            ui8_motor_iq_current_x5 = 0; // Iq is stale while PWM is off
            ui8_motor_stress_index = STRESS_INDEX_NOT_COMPUTED;
        } else {
            // |Iq| in x5 amps (0.2 A/LSB), saturate at 255 = ">= 51 A"
            uint32_t ui32_iq_x5 = ((uint32_t) ui16_iq10 * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) / 20;
            ui8_motor_iq_current_x5 = (ui32_iq_x5 > 255) ? 255 : (uint8_t) ui32_iq_x5;

            uint16_t ui16_i_allowed = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
            if (ui16_motor_speed_erps < STRESS_I_ALLOWED_KNEE_ERPS) {
                ui16_i_allowed = STRESS_I_ALLOWED_STANDSTILL_ADC10
                    + (uint16_t)(((uint32_t)(ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX - STRESS_I_ALLOWED_STANDSTILL_ADC10)
                        * ui16_motor_speed_erps) / STRESS_I_ALLOWED_KNEE_ERPS);
            }
            uint32_t ui32_stress = ((uint32_t) ui16_iq10 * 100) / ui16_i_allowed;
            ui8_motor_stress_index = (ui32_stress > 100) ? 100 : (uint8_t) ui32_stress;
        }
    }
	
	// get pedal torque ; calculate ui16_adc_pedal_torque_delta and the no_boost value for tx[12..13]
	get_pedal_torque();
	
	// send/receive data every 2 cycles (25ms * 2)
	// control external lights every 4 cycles (25ms * 4)
	// check system errors every 4 cycles (25ms * 4)	
    static uint8_t ui8_counter;

	switch (ui8_counter++ & 0x03) {
		case 0: 
			communications_controller();
			break;
		case 1:
			ebike_control_lights();
#if DIAG_MATH_CHECK
			diag_math_poll(!ui8_motor_enabled && (ui16_motor_speed_erps == 0u));   // M35: the MATH self-check, on request
#endif
			break;
		case 2:
			communications_controller(); 
			break;
		case 3:
			check_system();
			hall_calibrate();  // calibrate the hall position (using result of data saved by ISR when speed is high enough)
			/*
			// added by mstrens
			ui8_best_ref_angles[1] = ui8_best_ref_angles1;
			ui8_best_ref_angles[2] = ui8_best_ref_angles2;
			ui8_best_ref_angles[3] = ui8_best_ref_angles3;
			ui8_best_ref_angles[4] = ui8_best_ref_angles4;
			ui8_best_ref_angles[5] = ui8_best_ref_angles5;
			ui8_best_ref_angles[6] = ui8_best_ref_angles6; 			break;
			*/
			break;
	}
	
	// use received data and sensor input to control motor
    ebike_control_motor();

    /*------------------------------------------------------------------------

     NOTE: regarding function call order

     Do not change order of functions if not absolutely sure it will
     not cause any undesirable consequences.

     ------------------------------------------------------------------------*/
	// for debugging
	//debug1 = ui8_best_ref_angles[2];
	//debug2 = ui8_best_ref_angles[3];
	//debug3 = ui8_best_ref_angles[4];
	//debug4 = ui8_best_ref_angles[5];
	//debug5 = ui8_best_ref_angles[6];
	
	#if ( GENERATE_DATA_FOR_REGRESSION_ANGLES == (1) )
	// allow to calculate the regressions for each interval; 
	// first is the duty cycle
	// second value is the previous ticks for 360°
	// next one is the ticks between 5 and 1; then between 1 and 3, between 3 and 2 ...
	if (ticks_intervals_status == 2) { // when all 8 values have been written by irq0 in motor.c
		SEGGER_RTT_printf(0,"%u,%u,%u,%u,%u,%u,%u,%u\r\n", ticks_intervals[7],ticks_intervals[0],ticks_intervals[1],ticks_intervals[3],ticks_intervals[2],ticks_intervals[6],ticks_intervals[4],ticks_intervals[5] );
		ticks_intervals_status = 0; // reset status to allow a new capture
	}
	#endif
}


static void ebike_control_motor(void) // is called every 25ms by ebike_app_controller()
{
    // reset control variables (safety)
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;
	
	// field weakening enable
	// 2026-08-26, option C of the regime-map report (Ivan's pick): the flag is
	// now only "FW is legitimate" — the display feature toggle.
	// The erps condition is GONE from here: the inherited hard cliff at erps 245
	// sat above the loaded full-duty speed (~200-260 erps at 48 V) and locked FW
	// out of the very region it exists for. Speed now scales a 0..10° ALLOWANCE
	// (linear over erps FW_ERPS_TAPER_LOW..HIGH) inside update_lead_angle(), which
	// also ramps an over-allowance offset down at the normal 10°/s when erps drops
	// — one mechanism, no stacked gates.
	// Throttle intentionally does not gate FW — Ivan 2026-08-26 field decision
	// after riding the option-E build (throttle-only capped ~250 erps base-only;
	// throttle-while-pedaling killed the FW offset mid-climb). Upstream's
	// !throttle arm term was never-functional dead code (ui8_adc_throttle_assist
	// is always 0 here — zeroed at the end of every apply_throttle() pass) and we
	// do not adopt it: throttle-with-FW is the long field-tested behavior. FW
	// stays bounded under throttle by the erps taper + current-target headroom +
	// duty >= FW_DUTY_TARGET in update_lead_angle() (sim-checked 2026-08-26 for
	// the gate-removal option, regime-map report §7).
	// (The old hall-counter-offset computation that lived here served the removed
	// pre-lead-angle FW scheme; its outputs had no remaining consumers.)
	if (ui8_field_weakening_feature_enabled) {
			ui8_field_weakening_enabled = 1;
	}
	else {
		ui8_field_weakening_enabled = 0;
	}

    // reset initialization of Cruise PID controller
    if (ui8_riding_mode != CRUISE_MODE) {
		ui8_cruise_PID_initialize = 1;
	}
	
	

	// added by mstrens (test mode flag)
	 // ********************* here the 2 main ways to run the motor (one for test/calibration, the other for normal use) *****************
	// chain-lube mode: fast unlocks (brake, pedals, throttle, rolling, errors, test mode,
	// timeouts) and the auto-stop-on-load rules run every 25 ms, before the mode is
	// dispatched — outside the test-mode branch so a latch cannot outlive a mode switch
	chain_lube_control_update();
	if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {
    // select riding mode and calculate ui8_adc_battery_current_target and ui8_duty_cycle_target is 255 (or 0)
    //        It also adapt the ramp up and down inverse step that has an impact on how fast the motor react to a change.
		switch (ui8_riding_mode) {
			case POWER_ASSIST_MODE: apply_power_assist(); break;
			case TORQUE_ASSIST_MODE: apply_torque_assist(); break;
			case CADENCE_ASSIST_MODE: apply_cadence_assist(); break;
			case eMTB_ASSIST_MODE: apply_emtb_assist(); break;
			case HYBRID_ASSIST_MODE: apply_hybrid_assist(); break;
			case CRUISE_MODE: apply_cruise(); break;
			case WALK_ASSIST_MODE: apply_walk_assist(); break;
			case MOTOR_CALIBRATION_MODE: apply_calibration_assist(); break;
			// only ever reached through chain_lube_latch() (a bare 9 in rx[8] is a request,
			// never the riding mode) and left by chain_lube_stop(); the guard is defensive
			case CHAIN_LUBE_MODE: if (ui8_chain_lube_latched) { apply_chain_lube(); } break;
		}
#if TQ_LIM_ON
		if (ui8_riding_mode != POWER_ASSIST_MODE) tq_ped_dem = 0;     // M34: only Power mode's pedals ask the law
#endif
	} else { // we are in testing mode 
		// for testing, we force the 4 parameters used to control the motor
		ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;     // 194
		ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;  //73
		// set current target to the testing value and check with max
		// clamp before narrowing to 8 bits: 41 A or more wrapped (41 A -> 0, 50 A -> ~9 A)
		// real amps since M10 (battery_scale.h)
		uint16_t ui16_adc_battery_current_target_testing = (uint16_t) battery_amps_x100_to_steps((uint32_t) ui8_battery_current_target_testing * 100U);
		if (ui16_adc_battery_current_target_testing > BATTERY_CURRENT_MAX_STEPS)
				ui16_adc_battery_current_target_testing = BATTERY_CURRENT_MAX_STEPS;
		ui8_adc_battery_current_target = (uint8_t) ui16_adc_battery_current_target_testing;
		// in case of error, force current target to 0 to avoid that motor starts again (with code for motor enable)
		// todo : added by mstrens change ui8_system_state because 860c uses another field
		if(	ui8_m_system_state )  {
			ui8_adc_battery_current_target = 0;
		}	
		// set duty cycle target to the tesing value and check against max
		ui8_duty_cycle_target = ui8_duty_cycle_target_testing;
		if (ui8_duty_cycle_target >= ui8_pwm_duty_cycle_max ) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;  
		}
		ui8_riding_mode_parameter =  50; // if it is set on 0 , it means that there is no assist and motor stays/goes off in safety checks
		// todo : check if those fields are ok for 860C version
		ui8_duty_cycle_ramp_up_inverse_step = DEFAULT_RAMP_UP_INVERSE_TESTING;
		ui8_duty_cycle_ramp_down_inverse_step = DEFAULT_RAMP_DOWN_INVERSE_TESTING;
#if TQ_LIM_ON
		tq_ped_dem = 0;                 // M34
#endif
	}

    // select optional ADC function
	// clear the throttle latch first: apply_throttle() re-sets it below when a
	// throttle is actually commanding; on paths where apply_throttle() does not
	// run at all (virtual throttle released, function switched) the latch must
	// not hold a stale nonzero forever (2026-08-26 throttle-disable fix)
	ui8_throttle_assist_latched = 0;
#if TQ_LIM_ON
	tq_lim_thr_cmd &= 1u;               // M28: the working copy cleared, bit 0 kept
#endif
    switch (ui8_optional_ADC_function) {   //  received from display
		case THROTTLE_CONTROL:    // 2 = throttle
			apply_throttle();
			break;
		case TEMPERATURE_CONTROL:  // 1 = temperature
			apply_temperature_limiting();
			if (ui8_throttle_virtual) {apply_throttle();}
			break;
		default:
			if (ui8_throttle_virtual) {apply_throttle();}
			break;
    }
#if TQ_LIM_ON
	tq_lim_thr_cmd = (uint8_t) (tq_lim_thr_cmd >> 1);     // M28: the cycle's result into bit 0, in one store
	apply_ped_raise();                  // M34 commit 2: after the lever's comparison (2b), before the speed fade
#endif

    // speed limit :  reduce ui8_adc_battery_current_target progressively (up to 0) when close to speed limit (or exceed)
    apply_speed_limit();

	// used only in 860C version
	// check if motor init delay has to be done (from v.1.1.0)
	switch (ui8_m_motor_init_state)	{
	  case MOTOR_INIT_STATE_INIT_START_DELAY:
		m_ui8_got_configurations_timer = 40;
		ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_WAIT_DELAY;
		// no break to execute next code

	  case MOTOR_INIT_STATE_INIT_WAIT_DELAY:
		if (m_ui8_got_configurations_timer > 0) {
			m_ui8_got_configurations_timer--;
		}
		else {
			ui8_m_motor_init_state = MOTOR_INIT_OK;
			ui8_m_motor_init_status = MOTOR_INIT_STATUS_INIT_OK;
			ui8_m_system_state &= ~ERROR_NOT_INIT;
		}
	  break;
	}

	// only for 860C version (strange!)
	// Check battery voltage if lower than shutdown value (safety)
	if ((ui16_adc_voltage < ui16_adc_voltage_shutdown)
	  &&(ui8_m_motor_init_state == MOTOR_INIT_OK)) {
		ui8_m_system_state |= ERROR_FATAL; // Undervoltage
		ui8_voltage_shutdown_flag = 1;
	}
	
	// Check battery Over-current (read current here in case PWM interrupt for some error was disabled)
	//the resistance/gain in TSDZ8 is 4X smaller than in TSDZ2; still ADC is 12 bits instead of 10; so ADC 12bits TSDZ8 = ADC 10 bits TSDZ2
	// in TSDZ2, we used only the 8 lowest bits of adc; 1 adc step = 0,16A
	// In tsdz8, the resistance is (I expect) 0.003 Ohm ; So 1A => 0,003V => 0,03V (gain aop is 10)*4096/5Vcc = 24,576 steps
	//      SO 1 adc step = 1/24,576 = 0,040A
	// For 10 A, TSDZ2 should gives 10/0,16 = 62 steps
	// For 10 A, TSDZ8 shoud give 10*24,576 steps
	// to convert TSDZ8 steps in the same units as TSDZ2, we shoud take ADC *62/245,76 = 0,25 and divide by 4 (or >>2)
	// current is available in gr0 ch1 result 8 in queue 0 p2.8 and/or in gr0 ch0 result in 12 (p2.8)
	
	// modified by mstrens (a reset was missing; we use the filtered value (based on moving average))
	if (ui8_battery_overcurrent_delay > 0) {  // OVERCURRENT_DELAY
		// E07 line = max(cap + 50 as set with the cap, slewed cap + 50): after a cap drop it comes down with
		// ui8_overshoot_ref_cap (systick.c) instead of at once (Ivan 2026-11-14). Keep the max(): the slewed
		// cap is 0 at boot and takes up to 1 ms to follow a cap rise.
		// never above 193 steps (battery_scale.h, hub ruling 2026-12-04)
		uint16_t ui16_e07_threshold = (uint16_t) battery_overcurrent_steps(ui8_overshoot_ref_cap, ADC_10_BIT_BATTERY_EXTRACURRENT);
		if (ui16_e07_threshold < ui8_adc_battery_overcurrent) ui16_e07_threshold = ui8_adc_battery_overcurrent;
		if ( ui8_adc_battery_current_filtered > ui16_e07_threshold){
			ui8_error_battery_overcurrent_counter++;
		} else {
			ui8_error_battery_overcurrent_counter = 0;
		}
		if (ui8_error_battery_overcurrent_counter >= ui8_battery_overcurrent_delay) {
			//ui8_m_system_state |= ui8_error_battery_overcurrent;
			ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT ; 
		}
	}
	// added by mstrens to use also checks done in motor.c (in ISR) that are only to protect controller (does not take care of user parameter in congig or 860c setup)
	if (fault_phase_current_peak || fault_idc_fast) ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT ;

	// for debug
	// calculate an average in mA (to find parameters giving lowest current)
	ui32_current_1_rotation_ma = (ui8_adc_battery_current_filtered * 10 * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) ;
	
	ui32_battery_current_mA_acc += ui32_current_1_rotation_ma;
	ui32_battery_current_mA_cnt--;
	if (ui32_battery_current_mA_cnt == 0){ // so about 1.5 sec
		// calculate avg current of avg of each rotation
		ui32_battery_current_mA_avg = ui32_battery_current_mA_acc >> AVERAGING_BITS;
		//  Var = (SumSq − (Sum × Sum) / n) / (n − 1)  Wikipedia
		ui32_battery_current_mA_cnt = AVERAGING_CNT ;
		ui32_battery_current_mA_acc = 0;		
	}

    // reset control parameters if... (safety)
    if ((ui8_brake_state)
	  || (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
	  || (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
	  || (ui8_m_system_state & ERROR_THROTTLE)
	  || (ui8_m_system_state & ERROR_FATAL)
	  || (!ui8_motor_enabled)
	  || (!ui8_assist_level_flag)
	  || ((ui8_m_system_state)&&(!ui8_assist_with_error_enabled))) {
        ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
		ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
		ui8_controller_adc_battery_current_target = 0;
		ui8_controller_duty_cycle_target = 0;
    }
	else { // motor can run (no safety issue)
        // limit max current if higher than configured hardware limit (safety)
        if (ui8_adc_battery_current_max > BATTERY_CURRENT_MAX_STEPS) {
            ui8_adc_battery_current_max = BATTERY_CURRENT_MAX_STEPS;
        }

        // limit target current if higher than max value (safety)
        if (ui8_adc_battery_current_target > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }

        // limit target duty cycle if higher than max value
        if (ui8_duty_cycle_target > ui8_pwm_duty_cycle_max) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		
        // limit target duty cycle ramp up inverse step if lower than min value (safety)
        if (ui8_duty_cycle_ramp_up_inverse_step < PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
        }

        // limit target duty cycle ramp down inverse step if lower than min value (safety)
        if (ui8_duty_cycle_ramp_down_inverse_step < PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
        }
		
        // set duty cycle ramp up in controller
        ui8_controller_duty_cycle_ramp_up_inverse_step = ui8_duty_cycle_ramp_up_inverse_step;

        // set duty cycle ramp down in controller
        ui8_controller_duty_cycle_ramp_down_inverse_step = ui8_duty_cycle_ramp_down_inverse_step;

        // set target battery current in controller
        ui8_controller_adc_battery_current_target = ui8_adc_battery_current_target;

        // set target duty cycle in controller
        ui8_controller_duty_cycle_target = ui8_duty_cycle_target;
	}
	
    // check if the motor should be enabled or disabled
	// stop the motor e.g. if erps = 0 and current target and duty cycle are both 0
    if (ui8_motor_enabled
		&& ((ui8_brake_state)
			|| (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
			|| (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
			|| (ui8_m_system_state & ERROR_THROTTLE)
			|| (ui8_m_system_state & ERROR_FATAL)
			|| ((ui16_motor_speed_erps == 0u)
				&& (ui8_adc_battery_current_target == 0u)
				&& (ui16_g_duty_cycle == 0u)))) {
        ui8_motor_enabled = 0;
        motor_disable_pwm();
    }
	else if (!ui8_motor_enabled
			&& (!ui8_brake_state)
			// the errors that disable the motor above must also keep it disabled: else, latched while the rider
			// pedals (app target still > 0), the motor was re-enabled and disabled on alternate loops
			&& (!(ui8_m_system_state & (ERROR_MOTOR_BLOCKED | ERROR_BATTERY_OVERCURRENT | ERROR_THROTTLE | ERROR_FATAL)))
			// an ISR1 hard trip landing after this pass folded the flags into the error state above disabled
			// the motor without the error bit yet: read the latched trip flags here too
			&& (!fault_phase_current_peak) && (!fault_idc_fast)
			&& (!phase_trip_hold) // phase-current trip (phase_trip.h): 0.5 s without re-enabling
			&& (ui16_motor_speed_erps < ERPS_SPEED_OF_MOTOR_REENABLING) // enable the motor only if it rotates slowly or is stopped
			&& (ui8_adc_battery_current_target > 0U)
#if DIAG_BUILD
			&& (!diag_drive_locked()) // no drive while a diagnostics capture is written to flash
#endif
			) {
		ui8_motor_enabled = 1;
		motor_enable_pwm(); // restarts the PWM timers (sets motor_just_starting); it does
		// NOT clear the FW lead offset — update_lead_angle() zeroes that below the
		// low-speed threshold (the old "reset fw" note referred to the removed
		// hall-counter FW scheme)
	}

	/*  is not in 860C tsdz2 version ?????
	// current limit with power limit
	ui8_adc_battery_current_max_temp_2 = (uint8_t)((uint32_t)(ui32_adc_battery_power_max_x1000_array[m_configuration_variables.ui8_street_mode_enabled]
		/ ui16_battery_voltage_filtered_x1000));
	
	// set max battery current
	ui8_adc_battery_current_max = ui8_min(ui8_adc_battery_current_max_temp_1, ui8_adc_battery_current_max_temp_2);
			
	mstest6=ui8_adc_battery_current_target;
	*/
}


// calculate motor ramp depending on speed and cadence
static void set_motor_ramp(void)
{
	uint8_t ui8_tmp;
	if (ui16_wheel_speed_x10 >= 200) {
        ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
    }
	else {
        ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10>>2),
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM,
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
        if (ui8_tmp < ui8_duty_cycle_ramp_up_inverse_step) {
            ui8_duty_cycle_ramp_up_inverse_step = ui8_tmp;
		}
        ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10>>2),
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM,
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
        if (ui8_tmp < ui8_duty_cycle_ramp_down_inverse_step) {
            ui8_duty_cycle_ramp_down_inverse_step = ui8_tmp;
		}
    }
}


// calculate startup boost & new pedal torque delta
#if !DIAG_STAND_LEAN
static void apply_startup_boost(void)
{
	// startup boost mode
	switch (ui8_startup_boost_at_zero) {
		case CADENCE:
			ui8_startup_boost_flag = 1;
			break;
		case SPEED:
			if (!ui16_wheel_speed_x10) {
				ui8_startup_boost_flag = 1;
			}
			else if (ui8_pedal_cadence_RPM > 45) {
				ui8_startup_boost_flag = 0;
			}
			break;
	}
	// pedal torque delta & startup boost
	if (ui8_startup_boost_flag) {
		// cadence is clamped to 120 but the table ends at index 119: index 120 read the next variable
		uint8_t ui8_boost_index = ui8_min(ui8_pedal_cadence_RPM, STARTUP_BOOST_FACTORS - 1U);
		uint32_t ui32_temp = ((uint32_t)(ui16_adc_pedal_torque_delta * startup_boost_factor(ui8_boost_index))) / 100;
		ui16_adc_pedal_torque_delta += (uint16_t) ui32_temp;
	}
}
#endif


// calculate smooth start & new pedal torque delta
static void apply_smooth_start(void)
{
	if ((!ui8_pedal_cadence_RPM)&&(!ui16_motor_speed_erps)) {
		ui8_smooth_start_flag = 1;
		ui8_smooth_start_counter = ui8_smooth_start_counter_set;
	}
	else if (ui8_smooth_start_flag) {
		if (ui8_smooth_start_counter > 0) {
			ui8_smooth_start_counter--;
		}
		else {
			ui8_smooth_start_flag = 0;
		}
		// pedal torque delta & smooth start
		uint16_t ui16_temp = 100 - ((ui8_smooth_start_counter * 100) / ui8_smooth_start_counter_set);
		ui16_adc_pedal_torque_delta = (ui16_adc_pedal_torque_delta * ui16_temp) / 100;
	}
}


static void apply_power_assist(void)
{
	//mstrens :here current is based on adc_pedal_torque_delta * cadence * assist_factor * some ratio
	uint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter;
#if TQ_LIM_ON
	uint32_t ui32_ped_dem = 0;          // M34: 0 unless the cadence gate below lets the pedals assist
	z_tq_up_target = 0;                 // M34 commit 2: the same
	uint8_t ui8_cadence_real = ui8_pedal_cadence_RPM;  // M34 (review n3 / n4): before the substitution below
#endif

	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((!ui8_pedal_cadence_RPM) &&
		   (ui16_adc_pedal_torque_delta > torque_assist_linearize((uint16_t)(120 - ui8_assist_without_pedal_rotation_threshold)))) {
				ui8_pedal_cadence_RPM = 5; // substitute cadence for power formula (1 gives near-zero at low PAS)
		}
	}

  	// startup boost
#if !DIAG_STAND_LEAN
	if (ui8_startup_boost_enabled) {
		apply_startup_boost();
	}
#endif
	
	if ((ui8_pedal_cadence_RPM)||(ui8_startup_assist_adc_battery_current_target)) {
		// calculate torque on pedals + torque startup boost
		uint32_t ui32_pedal_torque_x100 = (uint32_t)(ui16_adc_pedal_torque_delta * ui8_pedal_torque_per_10_bit_ADC_step_x100);
#if TQ_LIM_ON
		// M34: the same push as a torque demand for the law: level value x pedal torque unit x one constant (tq_lim.h)
		ui32_ped_dem = ((uint32_t) ui8_power_assist_multiplier_x50 * ui16_adc_pedal_torque_delta * TQ_LIM_PED_K) >> 11;
		if (ui32_ped_dem > TQ_LIM_LEVEL_MAX) ui32_ped_dem = TQ_LIM_LEVEL_MAX;
#endif
	
		// calculate power assist by multiplying human power with the power assist multiplier
		uint32_t ui32_power_assist_x100 = (((uint32_t)(ui8_pedal_cadence_RPM * ui8_power_assist_multiplier_x50))
            * ui32_pedal_torque_x100) >> 8; // see note below ; IN tsdz2, it is 9; with 8 we can double the current for the same level

		/*------------------------------------------------------------------------

		NOTE: regarding the human power calculation

		(1) Formula: pedal power = torque * rotations per second * 2 * pi
		(2) Formula: pedal power = torque * rotations per minute * 2 * pi / 60
		(3) Formula: pedal power = torque * rotations per minute * 0.1047
		(4) Formula: pedal power = torque * 100 * rotations per minute * 0.001047
		(5) Formula: pedal power = torque * 100 * rotations per minute / 955
		(6) Formula: pedal power * 100  =  torque * 100 * rotations per minute * (100 / 955)
		(7) Formula: assist power * 100  =  torque * 100 * rotations per minute * (100 / 955) * (ui8_power_assist_multiplier_x50 / 50)
		(8) Formula: assist power * 100  =  torque * 100 * rotations per minute * (2 / 955) * ui8_power_assist_multiplier_x50
		(9) Formula: assist power * 100  =  torque * 100 * rotations per minute * ui8_power_assist_multiplier_x50 / 480

		------------------------------------------------------------------------*/

		// calculate target current
		uint32_t ui32_battery_current_target_x100 = (ui32_power_assist_x100 * 1000) / ui16_battery_voltage_filtered_x1000;
	
		// set battery current target in ADC steps
		uint16_t ui16_adc_battery_current_target = (uint16_t)ui32_battery_current_target_x100 / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
	
		// set motor acceleration / deceleration
		set_motor_ramp();
	
		// set battery current target
		if (ui16_adc_battery_current_target > ui8_adc_battery_current_max) {
			ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		}
		else {
			ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target;
		}
	
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
#if TQ_LIM_ON
		// M34 commit 2 (form B, condition 2a): the same formula with the cadence in the product raised below 80 rpm to
		// min(cadence + 12, 80) - in a copy; ui8_pedal_cadence_RPM is not written. With the startup assist on, its target
		// (as today's). Used only by apply_ped_raise, after the lever's comparison
		if (ui8_startup_assist_flag || !ui8_cadence_real) {
			// the startup assist; or no real cadence (0, or "assist without rotation"'s substituted 5): no raise
			// (review n3 / n4)
			z_tq_up_target = ui8_adc_battery_current_target;
		} else {
			uint32_t c = ui8_pedal_cadence_RPM;
			if (c < TQ_PED_RAISE_RPM) {
				c += TQ_PED_RAISE_ADD;
				if (c > TQ_PED_RAISE_RPM) c = TQ_PED_RAISE_RPM;
			}
			uint32_t p = ((uint32_t) (c * ui8_power_assist_multiplier_x50) * ui32_pedal_torque_x100) >> 8;
			uint32_t t = (p * 1000) / ui16_battery_voltage_filtered_x1000;
			uint16_t a = (uint16_t) t / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;     // (today's truncation, as above)
			z_tq_up_target = (a > ui8_adc_battery_current_max) ? ui8_adc_battery_current_max : (uint8_t) a;
		}
#endif
	
		// set duty cycle target
		if (ui8_adc_battery_current_target) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
		}
		else {
			ui8_duty_cycle_target = 0;
		}
	}
#if TQ_LIM_ON
	tq_ped_dem = (uint16_t) ui32_ped_dem;   // M34: one store a cycle (the 200 Hz pass reads it)
#endif
}


static void apply_torque_assist(void)
{
	// here current is based on torque * assist_factor
	// smooth start
	if (ui8_smooth_start_enabled) {
		apply_smooth_start();
	}
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > torque_assist_linearize((uint16_t)(120 - ui8_assist_without_pedal_rotation_threshold)))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}

    // calculate torque assistance
    if (((ui16_adc_pedal_torque_delta)&&(ui8_pedal_cadence_RPM > 0U))
	  ||(ui8_startup_assist_adc_battery_current_target)) {
        // get the torque assist factor
        uint8_t ui8_torque_assist_factor = ui8_riding_mode_parameter;

        // calculate torque assist target current
        uint16_t ui16_adc_battery_current_target_torque_assist = (ui16_adc_pedal_torque_delta
                * ui8_torque_assist_factor) / TORQUE_ASSIST_FACTOR_DENOMINATOR;

        // set motor acceleration / deceleration (adapt the ramp up and down inverse step) based on wheel speed and cadence (to react faster when running fast)
		set_motor_ramp();
		
        // set battery current target
        if (ui16_adc_battery_current_target_torque_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_torque_assist;
        }
		
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
		
		// set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}// at this point, ui8_adc_battery_current_target is set and ui8_duty_cycle_target is 255 (or 0)

static void apply_cadence_assist(void)
{
    // here we simulate a torque based on cadence * assist_factor
	if (ui8_pedal_cadence_RPM > 0U) {
		// simulated pedal torque delta ; riding mode parameter is the value based on assist mode and assist level selected on the display
		ui16_adc_pedal_torque_delta = ((uint16_t)ui8_riding_mode_parameter + (uint16_t)ui8_pedal_cadence_RPM) >> 2;
		
		// smooth start (increase progressively adc_pedal_torque_delta from 0 up to the asked value)
		if (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT) {
			 ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
		}
		apply_smooth_start();
		ui8_smooth_start_counter_set = ui8_smooth_start_counter_set_temp;
		
        // set cadence assist current target
		uint16_t ui16_adc_battery_current_target_cadence_assist = ui16_adc_pedal_torque_delta;
		
		// restore pedal torque delta
		ui16_adc_pedal_torque_delta = ui16_adc_pedal_torque_delta_temp;
		
		// set motor acceleration / deceleration // calculate motor ramp depending on speed and cadence
		set_motor_ramp();
		
        // set battery current target
        if (ui16_adc_battery_current_target_cadence_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_cadence_assist;
        }
		
		// set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}


static void apply_emtb_assist(void)
{
#define eMTB_ASSIST_DENOMINATOR_MIN			10
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > torque_assist_linearize((uint16_t)(120 - ui8_assist_without_pedal_rotation_threshold)))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}
	
	if (((ui16_adc_pedal_torque_delta)&&(ui8_pedal_cadence_RPM > 0U))
	  ||(ui8_startup_assist_adc_battery_current_target)) {
		
		// for compatibility with v20.1C-4.4 display
		if (ui8_riding_mode_parameter < 21) {
			uint16_t ui16_temp = (uint16_t)(ui8_riding_mode_parameter * 127) / 10;
			ui8_riding_mode_parameter = (uint8_t) ui16_temp;
		}
		// get the eMTB assist denominator torque based
		uint16_t ui16_eMTB_assist_denominator = (508 - (ui8_riding_mode_parameter << 1));
		// get the eMTB assist denominator power based
		if (ui8_eMTB_based_on_power) {
			if (ui16_eMTB_assist_denominator >= ui8_pedal_cadence_RPM) {
				ui16_eMTB_assist_denominator -= ui8_pedal_cadence_RPM;
			}
			else {
				ui16_eMTB_assist_denominator = 0;
			}
		}
		ui16_eMTB_assist_denominator += eMTB_ASSIST_DENOMINATOR_MIN;
		
		// eMTB pedal torque delta calculation (progressive)
		uint16_t ui16_eMTB_adc_pedal_torque_delta = (uint16_t)((uint32_t)((ui16_adc_pedal_torque_delta * ui16_adc_pedal_torque_delta) + ui16_eMTB_assist_denominator)
			/ ui16_eMTB_assist_denominator);
		
		// set eMTB assist target current
		uint16_t ui16_adc_battery_current_target_eMTB_assist = ui16_eMTB_adc_pedal_torque_delta;
		
        // set motor acceleration / deceleration
		set_motor_ramp();
		
        // set battery current target
        if (ui16_adc_battery_current_target_eMTB_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_eMTB_assist;
        }
		
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
		
        // set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}


static void apply_hybrid_assist(void)
{
	// here current is max of current calculated based on power and on torque assist mode.
	uint16_t ui16_adc_battery_current_target_power_assist;
	uint16_t ui16_adc_battery_current_target_torque_assist;
	uint16_t ui16_adc_battery_current_target;
	
	// smooth start
	if (ui8_smooth_start_enabled) {
		apply_smooth_start();
	}
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > torque_assist_linearize((uint16_t)(120 - ui8_assist_without_pedal_rotation_threshold)))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}
	
	if ((ui8_pedal_cadence_RPM > 0U)||(ui8_startup_assist_adc_battery_current_target)) {
		// calculate torque assistance
		if (ui16_adc_pedal_torque_delta > 0U) {
			// get the torque assist factor
			uint8_t ui8_torque_assist_factor = ui8_hybrid_torque_parameter;
		
			// calculate torque assist target current
			ui16_adc_battery_current_target_torque_assist = ((uint16_t) ui16_adc_pedal_torque_delta * ui8_torque_assist_factor) / TORQUE_ASSIST_FACTOR_DENOMINATOR;
		}
		else {
			ui16_adc_battery_current_target_torque_assist = 0;
		}
	
		// calculate power assistance
		// get the power assist multiplier
		uint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter;

		// calculate torque on pedals here (not in get_pedal_torque) because startup boost / expo
		// may have changed ui16_adc_pedal_torque_delta since then (upstream c8fecc7)
		uint32_t ui32_pedal_torque_x100 = (uint32_t)(ui16_adc_pedal_torque_delta * ui8_pedal_torque_per_10_bit_ADC_step_x100);

		// calculate power assist by multiplying human power with the power assist multiplier
		uint32_t ui32_power_assist_x100 = (((uint32_t)(ui8_pedal_cadence_RPM * ui8_power_assist_multiplier_x50))
				* ui32_pedal_torque_x100) >> 8; // see note below
	
		// calculate power assist target current x100
		uint32_t ui32_battery_current_target_x100 = (ui32_power_assist_x100 * 1000) / ui16_battery_voltage_filtered_x1000;
	
		// calculate power assist target current
		ui16_adc_battery_current_target_power_assist = (uint16_t)ui32_battery_current_target_x100 / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
	
		// set battery current target in ADC steps
		if (ui16_adc_battery_current_target_power_assist > ui16_adc_battery_current_target_torque_assist) {
			ui16_adc_battery_current_target = ui16_adc_battery_current_target_power_assist;
		}
		else {
			ui16_adc_battery_current_target = ui16_adc_battery_current_target_torque_assist;
		}
		// set motor acceleration / deceleration
		set_motor_ramp();
	
		// set battery current target
		if (ui16_adc_battery_current_target > ui8_adc_battery_current_max) {
			ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		}
		else {
			ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target;
		}
	
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
	
		// set duty cycle target
		if (ui8_adc_battery_current_target) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
		}
		else {
			ui8_duty_cycle_target = 0;
		}
	}
}

static void apply_walk_assist(void)
{
	if (ui8_assist_with_error_enabled) {
		// get walk assist duty cycle target
		ui8_walk_assist_duty_cycle_target = ui8_walk_assist_parameter + 20;
	}
	else {
		ui8_walk_assist_speed_target_x10 = ui8_walk_assist_parameter;

		if (ui16_motor_speed_erps == 0U) {
			// motor not spinning yet — apply startup duty to get it moving
			ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_STARTUP;
			ui8_walk_assist_duty_cycle_counter = 0;
		}
		else {
			// guard against corruption — ratio must never be zero (would fault on division)
			if (ui16_walk_assist_erps_speed_ratio_x256 < WALK_ASSIST_ERPS_SPEED_RATIO_MIN)
				ui16_walk_assist_erps_speed_ratio_x256 = WALK_ASSIST_ERPS_SPEED_RATIO_MIN;

			ui16_walk_assist_erps_target = (uint16_t)(
				((uint32_t)ui8_walk_assist_speed_target_x10 << 8) / ui16_walk_assist_erps_speed_ratio_x256);

			// proportional deadband: 25% of target, minimum 3 ERPS
			uint16_t ui16_erps_deadband = ui16_walk_assist_erps_target >> 2;
			if (ui16_erps_deadband < WALK_ASSIST_ERPS_DEADBAND_MIN) ui16_erps_deadband = WALK_ASSIST_ERPS_DEADBAND_MIN;
			ui16_walk_assist_erps_min = (ui16_walk_assist_erps_target > ui16_erps_deadband)
				? (ui16_walk_assist_erps_target - ui16_erps_deadband) : 0;
			ui16_walk_assist_erps_max = ui16_walk_assist_erps_target + ui16_erps_deadband;

			// regulate: ±1 duty every 5 ticks (125 ms) — shared with chain-lube mode
			walk_assist_regulate_duty(WALK_ASSIST_DUTY_CYCLE_MIN, WALK_ASSIST_DUTY_CYCLE_MAX);

			// calibrate ratio on each new wheel pulse
			uint32_t ui32_ticks_now = ui32_wheel_speed_sensor_ticks_total;
			if (ui32_ticks_now != ui32_walk_assist_last_wheel_ticks) {
				ui32_walk_assist_last_wheel_ticks = ui32_ticks_now;

				if ((ui16_motor_speed_erps > WALK_ASSIST_ERPS_CALIBRATION_MIN)
					&& (ui16_wheel_speed_x10 >= WALK_ASSIST_SPEED_CALIBRATION_MIN_X10)) {

					uint32_t ui32_ideal = ((uint32_t)ui16_wheel_speed_x10 << 8) / ui16_motor_speed_erps;
					if (ui32_ideal < WALK_ASSIST_ERPS_SPEED_RATIO_MIN)
						ui32_ideal = WALK_ASSIST_ERPS_SPEED_RATIO_MIN;
					if (ui32_ideal > WALK_ASSIST_ERPS_SPEED_RATIO_MAX)
						ui32_ideal = WALK_ASSIST_ERPS_SPEED_RATIO_MAX;
					uint16_t ui16_ideal = (uint16_t)ui32_ideal;

					// move ratio ~10% toward ideal, minimum step of 1
					if (ui16_ideal > ui16_walk_assist_erps_speed_ratio_x256) {
						uint16_t step = (ui16_ideal - ui16_walk_assist_erps_speed_ratio_x256) / 10;
						if (step == 0) step = 1;
						ui16_walk_assist_erps_speed_ratio_x256 += step;
					}
					else if (ui16_ideal < ui16_walk_assist_erps_speed_ratio_x256) {
						uint16_t step = (ui16_walk_assist_erps_speed_ratio_x256 - ui16_ideal) / 10;
						if (step == 0) step = 1;
						ui16_walk_assist_erps_speed_ratio_x256 -= step;
					}
				}
			}
		}
	}

	if (ui8_walk_assist_duty_cycle_target > WALK_ASSIST_DUTY_CYCLE_MAX) {
		ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MAX;
	}
	
	// set motor acceleration / deceleration
	ui8_duty_cycle_ramp_up_inverse_step = WALK_ASSIST_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;	
	ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
	
	// set battery current target
	ui8_adc_battery_current_target = ui8_min(WALK_ASSIST_ADC_BATTERY_CURRENT_MAX, ui8_adc_battery_current_max);
	
	// set duty cycle targett   // so here duty_cycle_target can be less than 255
	ui8_duty_cycle_target = ui8_walk_assist_duty_cycle_target;
}

// --- chain-lube begin --- (tools/lube_sim extracts this block verbatim at build time; keep both markers)
// Chain-lubrication mode — Ivan's request 2026-09-13, docs-agent safety framing;
// v2 trigger 2026-09-19 (contract §Chain-lube v2).
//
// A LATCHED walk-assist variant: lube the chain with the rear wheel lifted without
// holding "-" the whole time. The display owns the gesture (hold "-" so walk runs,
// click "+") and asks for the mode explicitly: while its request is latched the
// periodic frame carries rx[8] = 9 instead of the normal riding mode, every other byte
// as usual. (v1 sniffed the gesture off the assist-level bytes; that detection is gone.)
//
// LOCK   : the request RISES (rx[8] becomes 9) while walk assist has been running for
//          at least one full frame (walk bit + speed condition on two consecutive
//          frames), with the motor turning and none of the unlock inputs active — all
//          in the frame of the edge. An edge that finds any of that missing (cadence
//          still decaying, brake, PLL still reading 0 in walk's first moments) is
//          consumed: nothing stays pending, so the mode can never start at a moment
//          the rider no longer associates with the click. A request that is merely held
//          never latches: after any stop or refusal a fresh rising edge is needed, and
//          a 9 outside a running walk (mid-ride, standing) is inert — the last normal
//          rx[8] applies.
// RUN    : the existing walk erps regulator (+-1 duty / 125 ms) holds
//          CHAIN_LUBE_ERPS_TARGET with its own duty floor/ceiling and a battery-current
//          cap of CHAIN_LUBE_ADC_BATTERY_CURRENT_MAX. The walk bit dropping (~0.4 s
//          after "-" is released) is ignored; rx[9] reverting from the 6 km/h walk
//          substitute to the road limit is irrelevant — 30 erps is 0.9-5.9 km/h at the
//          wheel depending on the gear, below any limit's low edge.
// UNLOCK : the request gone from the wire (the display drops it on any button event,
//          on config entry and on its own timeout); brake; walk bit rising again;
//          cadence > 0 (pedals moved); any throttle input (ADC or virtual); wheel speed
//          at/above walk's own threshold (the bike is rolling — lube is not a ride
//          mode); any system error, PWM off (config frame, comms watchdog); test mode;
//          CHAIN_LUBE_TIMEOUT_TICKS hard timeout; the load rules below. Every stop is an
//          unlock, never a fault: the latch clears, no error bit is set, and the riding
//          mode goes straight back to the last normal rx[8]; the next periodic frame
//          (<= 100 ms) re-decides as always (walk if "-" is held, cruise, normal rx[8]).
// AUTO-STOP ON LOAD (wheel touches the ground, hand on the wheel): stall (erps under
//          CHAIN_LUBE_STALL_ERPS for 250 ms, any phase); never settling into the erps
//          band within CHAIN_LUBE_SETTLE_TIMEOUT_TICKS; |Iq| above
//          CHAIN_LUBE_IQ_NOLOAD_MAX_X5 at settle (the wheel was not free); and once
//          settled (band held for the dwell with the regulator not pushing up, no-load
//          duty and |Iq| latched): erps sagging out of the band for 250 ms, duty
//          CHAIN_LUBE_DUTY_RISE above the no-load value (the regulator pushing against
//          a load), or |Iq| CHAIN_LUBE_IQ_RISE_X5 above no-load for 250 ms.
//          Host-checked in tools/lube_sim (a plausibility model, not bench truth).
//
// No WALK_ASSIST_* constant and no hardware limit is touched; the latched state only
// ever narrows what walk assist may already do.

// walk-assist erps regulator: +-1 duty every 5 ticks (125 ms) toward the
// [ui16_walk_assist_erps_min, ui16_walk_assist_erps_max] window, bounded to [min, max]
static void walk_assist_regulate_duty(uint8_t ui8_duty_min, uint8_t ui8_duty_max)
{
	if (++ui8_walk_assist_duty_cycle_counter >= 5) {
		ui8_walk_assist_duty_cycle_counter = 0;
		if (ui16_motor_speed_erps < ui16_walk_assist_erps_min) {
			if (ui8_walk_assist_duty_cycle_target < ui8_duty_max)
				ui8_walk_assist_duty_cycle_target++;
		}
		else if (ui16_motor_speed_erps > ui16_walk_assist_erps_max) {
			if (ui8_walk_assist_duty_cycle_target > ui8_duty_min)
				ui8_walk_assist_duty_cycle_target--;
		}
	}
}

static void apply_chain_lube(void)
{
	// the erps window and the inherited walk duty were set once in chain_lube_latch();
	// the regulator's own bounds keep the duty inside [MIN, MAX] from there on
	walk_assist_regulate_duty(CHAIN_LUBE_DUTY_CYCLE_MIN, CHAIN_LUBE_DUTY_CYCLE_MAX);

	// same ramps as walk assist
	ui8_duty_cycle_ramp_up_inverse_step = WALK_ASSIST_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;
	ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;

	// battery current cap far below walk's (safety framing item 2)
	ui8_adc_battery_current_target = ui8_min(CHAIN_LUBE_ADC_BATTERY_CURRENT_MAX, ui8_adc_battery_current_max);

	ui8_duty_cycle_target = ui8_walk_assist_duty_cycle_target;
}

// the inputs that both refuse a latch and end a running one (the frame-level
// unlocks — request dropped, walk bit rising — live in chain_lube_frame_update())
static uint8_t chain_lube_blocked(void)
{
	// any throttle input: virtual (rx[11]) or the mapped ADC pot when it is the optional
	// ADC function (ui8_throttle_assist_latched is a strict, one-cycle-late subset)
	uint8_t ui8_throttle_input = ui8_throttle_virtual
		|| ((ui8_optional_ADC_function == THROTTLE_CONTROL) && ui8_throttle_adc_in);

	return ui8_brake_state
		|| ui8_pedal_cadence_RPM
		|| ui8_throttle_input
		|| (ui16_wheel_speed_x10 >= WALK_ASSIST_THRESHOLD_SPEED_X10)
		|| ui8_m_system_state
		|| (!ui8_motor_enabled)
		|| (ui8_test_mode_flag != NORMAL_RUNNING_MODE);
}

static void chain_lube_latch(void)
{
	ui8_chain_lube_latched = 1;
	ui16_chain_lube_ticks = 0;
	ui8_chain_lube_settled = 0;
	ui8_chain_lube_settle_cnt = 0;
	ui8_chain_lube_stall_cnt = 0;
	ui8_chain_lube_sag_cnt = 0;
	ui8_chain_lube_iq_cnt = 0;
	// fixed erps window; the regulator carries on from the walk duty it inherits
	// (clamped into the lube range), so the speed change is a regulated descent
	ui16_walk_assist_erps_min = CHAIN_LUBE_ERPS_TARGET - CHAIN_LUBE_ERPS_DEADBAND;
	ui16_walk_assist_erps_max = CHAIN_LUBE_ERPS_TARGET + CHAIN_LUBE_ERPS_DEADBAND;
	ui8_walk_assist_duty_cycle_target = ui8_max(CHAIN_LUBE_DUTY_CYCLE_MIN,
		ui8_min(ui8_walk_assist_duty_cycle_target, CHAIN_LUBE_DUTY_CYCLE_MAX));
}

// ends the latched state; safe from the 25 ms loop and from the frame handler (same
// main-loop context). Back to normal riding at once — not left to the next frame's
// decision, whose cruise arm can leave the riding mode unassigned
static void chain_lube_stop(void)
{
	ui8_chain_lube_latched = 0;
	ui8_riding_mode = ui8_riding_mode_normal;
	// walk assist resuming straight out of lube (erps != 0, so its own startup branch
	// is skipped) must not start from the lube duty, far under its floor of 40
	ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_STARTUP;
}

// periodic-frame half (100 ms): called after a CRC-checked periodic frame is parsed and
// before the riding-mode decision, with the frame's rx[8] (9 = lube request, anything
// else = the normal riding mode), its walk bit and whether walk assist would run this
// frame (walk bit + speed condition).
static void chain_lube_frame_update(uint8_t ui8_rx_riding_mode, uint8_t ui8_walk_bit, uint8_t ui8_walk_running)
{
	uint8_t ui8_request = (ui8_rx_riding_mode == CHAIN_LUBE_MODE);
	if (!ui8_request) {
		// M30 (M24 item 1, safety, every build): only the riding modes this motor has (1 Power ... 5 Hybrid, 3 Cadence
		// included); anything else - the internal cruise / walk / calibration modes 6 / 7 / 8 among them - is OFF_MODE:
		// no pedal assist, the throttle and the speed limit still run (contract: "Riding mode in rx[8]")
		ui8_riding_mode_normal = ((uint8_t) (ui8_rx_riding_mode - POWER_ASSIST_MODE) <= (HYBRID_ASSIST_MODE - POWER_ASSIST_MODE))
			? ui8_rx_riding_mode : OFF_MODE;
	}

	if (ui8_chain_lube_latched) {
		if ((!ui8_request) || (ui8_walk_bit && !ui8_chain_lube_walk_prev)) {
			// request dropped (any button event on the display, config entry, its
			// timeout), or "-" held long again (walk resumes if it is held)
			chain_lube_stop();
		}
	}
	else if (ui8_request && (!ui8_chain_lube_request_prev)
	  && ui8_walk_running && ui8_chain_lube_walk_running_prev
	  && (ui16_motor_speed_erps > 0U)
	  && ui8_walk_assist_parameter
	  && (!chain_lube_blocked())) {
		// rising edge only, and safety framing item 3: engage only from a walk-assist
		// state that has already run a full frame
		chain_lube_latch();
	}

	ui8_chain_lube_request_prev = ui8_request;
	ui8_chain_lube_walk_prev = ui8_walk_bit;
	ui8_chain_lube_walk_running_prev = ui8_walk_running;
}

// "condition has held for ui8_ticks consecutive calls" — the counter resets on any false
static uint8_t chain_lube_held(uint8_t *ui8_cnt, uint8_t ui8_cond, uint8_t ui8_ticks)
{
	if (!ui8_cond) {
		*ui8_cnt = 0;
		return 0;
	}
	if (*ui8_cnt < ui8_ticks) {
		(*ui8_cnt)++;
	}
	return (*ui8_cnt >= ui8_ticks);
}

// control-loop half (25 ms): fast unlocks, timeouts and the auto-stop-on-load rules
static void chain_lube_control_update(void)
{
	if (!ui8_chain_lube_latched) {
		return;
	}

	if (chain_lube_blocked() || (++ui16_chain_lube_ticks >= CHAIN_LUBE_TIMEOUT_TICKS)) {
		chain_lube_stop();
		return;
	}

	// stall: the PLL reports 0 under ~20 erps, so this also covers "reads zero"
	if (chain_lube_held(&ui8_chain_lube_stall_cnt,
			ui16_motor_speed_erps < CHAIN_LUBE_STALL_ERPS, CHAIN_LUBE_STALL_TICKS)) {
		chain_lube_stop();
		return;
	}

	if (!ui8_chain_lube_settled) {
		// approach: from the walk speed down (or, with a tiny walk factor, up) to the band
		if (ui16_chain_lube_ticks >= CHAIN_LUBE_SETTLE_TIMEOUT_TICKS) {
			chain_lube_stop();
			return;
		}
		// "at rest" band: below the regulator's own floor it is still pushing the duty
		// up, so the no-load references would be taken off a transient
		uint8_t ui8_at_rest = (ui16_motor_speed_erps >= (CHAIN_LUBE_ERPS_TARGET - CHAIN_LUBE_ERPS_DEADBAND))
			&& (ui16_motor_speed_erps <= (CHAIN_LUBE_ERPS_TARGET + CHAIN_LUBE_ERPS_SETTLE_BAND));
		if (chain_lube_held(&ui8_chain_lube_settle_cnt, ui8_at_rest, CHAIN_LUBE_SETTLE_DWELL_TICKS)) {
			// a free lifted wheel at 30 erps draws very little: more than that at
			// settle means the wheel was already loaded when the mode was latched
			if (ui8_motor_iq_current_x5 > CHAIN_LUBE_IQ_NOLOAD_MAX_X5) {
				chain_lube_stop();
				return;
			}
			ui8_chain_lube_settled = 1;
			// stop thresholds = no-load references + the allowed rise (no overflow:
			// duty <= CHAIN_LUBE_DUTY_CYCLE_MAX, |Iq| <= CHAIN_LUBE_IQ_NOLOAD_MAX_X5 here)
			ui8_chain_lube_duty_stop = ui8_walk_assist_duty_cycle_target + CHAIN_LUBE_DUTY_RISE;
			ui8_chain_lube_iq_stop_x5 = ui8_motor_iq_current_x5 + CHAIN_LUBE_IQ_RISE_X5;
		}
	}
	else {
		// settled at no load: leaving the band downward, the regulator pushing the duty
		// up, or the phase current rising all mean an external load
		if (chain_lube_held(&ui8_chain_lube_sag_cnt,
				ui16_motor_speed_erps < (CHAIN_LUBE_ERPS_TARGET - CHAIN_LUBE_ERPS_SETTLE_BAND), CHAIN_LUBE_SAG_TICKS)
		  || (ui8_walk_assist_duty_cycle_target >= ui8_chain_lube_duty_stop)
		  || chain_lube_held(&ui8_chain_lube_iq_cnt,
				ui8_motor_iq_current_x5 > ui8_chain_lube_iq_stop_x5, CHAIN_LUBE_IQ_TICKS)) {
			chain_lube_stop();
			return;
		}
	}
}
// --- chain-lube end ---

static void apply_cruise(void)
{
#define CRUISE_PID_KP							4
#define CRUISE_PID_KD							6
// KI = 0.6, written as the fraction 3 / 5 (M6, 2026-12-04): the constant 0.6 made the whole
// sum double precision and linked the double library (about 3.4 KB) for this one line.
// (3 * integral) / 5 with integral 0..1000 gives, after the two clamps below, the same
// output as the double form for every reachable input: tools/diag/cruise_ki_check.c.
#define CRUISE_PID_KI_NUM						3
#define CRUISE_PID_KI_DEN						5
#define CRUISE_PID_INTEGRAL_LIMIT				1000
#define CRUISE_PID_OUTPUT_LIMIT					1000
	static int16_t i16_error;
	static int16_t i16_last_error;
	static int16_t i16_integral;
	static int16_t i16_derivative;
	static int16_t i16_control_output;
	static uint16_t ui16_wheel_speed_target_x10;
	
    if ((ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)
	  ||((ui16_wheel_speed_x10 > WALK_ASSIST_THRESHOLD_SPEED_X10)&&(!ui8_cruise_PID_initialize))) {
		// initialize cruise PID controller
		if (ui8_cruise_PID_initialize) {
			ui8_cruise_PID_initialize = 0;
			
			// reset PID variables
			i16_error = 0;
			i16_last_error = 0;
			i16_integral = 500; // initialize integral to a value so the motor does not start from zero
			i16_derivative = 0;
			i16_control_output = 0;
			
            // check what target wheel speed to use (received or current)
            //uint16_t ui16_wheel_speed_target_received_x10 = ui8_riding_mode_parameter * (uint8_t)10;
			
			if (ui16_wheel_speed_target_received_x10) {
                // set received target wheel speed to target wheel speed
				ui16_wheel_speed_target_x10 = ui16_wheel_speed_target_received_x10;
			}
			else {
                // set current wheel speed to maintain
				ui16_wheel_speed_target_x10 = ui16_wheel_speed_x10;
			}
		}
		
		// calculate error
		i16_error = (ui16_wheel_speed_target_x10 - ui16_wheel_speed_x10);
		
		// calculate integral
		i16_integral = i16_integral + i16_error;
		
		// limit integral
		if (i16_integral > CRUISE_PID_INTEGRAL_LIMIT) {
			i16_integral = CRUISE_PID_INTEGRAL_LIMIT;
		}
		else if (i16_integral < 0) {
			i16_integral = 0;
		}
		
		// calculate derivative
		i16_derivative = i16_error - i16_last_error;
		
		// save error to last error
		i16_last_error = i16_error;

		// calculate control output ( output =  P I D )
		i16_control_output = (CRUISE_PID_KP * i16_error)
							+ ((CRUISE_PID_KI_NUM * i16_integral) / CRUISE_PID_KI_DEN)
							+ (CRUISE_PID_KD * i16_derivative);
		
		// limit control output to just positive values
		if (i16_control_output < 0) {
			i16_control_output = 0;
		}
		
		// limit control output to the maximum value
		if (i16_control_output > CRUISE_PID_OUTPUT_LIMIT) {
			i16_control_output = CRUISE_PID_OUTPUT_LIMIT;
		}
		
		// set motor acceleration / deceleration
        ui8_duty_cycle_ramp_up_inverse_step = CRUISE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
		
		// set battery current target
		ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		
		// set duty cycle target  |  map the control output to an appropriate target PWM value
		ui8_duty_cycle_target = map_ui8((uint8_t) (i16_control_output >> 2),
			(uint8_t) 0,					// minimum control output from PID
			(uint8_t) 250,					// maximum control output from PID
			(uint8_t) 0,					// minimum duty cycle
			(uint8_t) ui8_pwm_duty_cycle_max);	// maximum duty cycle
	}
}


static void apply_calibration_assist(void)
{
    // ui8_riding_mode_parameter contains the target duty cycle
    uint8_t ui8_calibration_assist_duty_cycle_target = ui8_riding_mode_parameter;

    // limit cadence assist duty cycle target
    if (ui8_calibration_assist_duty_cycle_target >= ui8_pwm_duty_cycle_max) {
        ui8_calibration_assist_duty_cycle_target = (uint8_t)(ui8_pwm_duty_cycle_max-1);
    }

    // set motor acceleration / deceleration
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;

    // set battery current target
    ui8_adc_battery_current_target = ui8_adc_battery_current_max;

    // set duty cycle target
    ui8_duty_cycle_target = ui8_calibration_assist_duty_cycle_target;
}



#if TQ_LIM_ON
// M34 commit 2 (form B): Power mode's raised battery target replaces the target if larger, while the law may act on the
// pedals (tq_lim_raise_ok: the setting, mode 3, not latched, below the edge, R out; Power mode itself: a pedal demand
// written this cycle). Called after the lever's comparison, so the lever is judged against today's unraised pedal
// target (2b) and the larger of the two then counts; before apply_speed_limit, so the fade still scales the result
static void apply_ped_raise(void)
{
	if (tq_ped_dem && tq_lim_raise_ok(&tq_lim, z_tq_up, z_tq_grade.tq_latch, foc_rel.flags)
			&& (z_tq_up_target > ui8_adc_battery_current_target)) {
		ui8_adc_battery_current_target = z_tq_up_target;
		ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;     // (as Power mode does for any target above 0)
	}
}
#endif

static void apply_throttle(void)
{
	//Next line has been moved from motor.c to here to save time in irq 1 ; >>2 because we use 10 bits instead of 12 bits
	//ui16_adc_throttle = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , 5 ) & 0x0FFF) >> 2; // throttle gr1 ch7 result 5  in bg  p2.5
    // changed by mstrens to take care of infineon init
	ui16_adc_throttle = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_POT_RESULT_REG ) & 0x0FFF) >> 2; // throttle gr1 ch7 result 7  in bg  p2.5
    if (ui8_throttle_feature_enabled) {
		// map adc value from 0 to 255. A span below THROTTLE_MIN_SPAN_ADC (min >= max included) is not a
		// throttle calibration: limits left from the previous pin function (0 / 0 "unused", 65 / 85
		// temperature) while the display menu switches the pin to throttle would give full throttle with
		// the lever at rest or at a quarter of its travel. Treat it as no ADC throttle (2026-11-13/14)
		ui8_throttle_adc_in = (((uint16_t) ui8_throttle_min + THROTTLE_MIN_SPAN_ADC) <= ui8_throttle_max)
			? map_ui8((uint8_t)(ui16_adc_throttle >> 2), ui8_throttle_min, ui8_throttle_max, (uint8_t) 0, (uint8_t) 255)
			: 0;
			
		// set throttle assist, virtual or adc
		if (ui8_throttle_virtual) {
			ui8_adc_throttle_assist = ui8_throttle_virtual;
		}
		else if ((ui8_optional_ADC_function == THROTTLE_CONTROL)&&(ui8_throttle_adc_in)) {
			ui8_adc_throttle_assist = ui8_throttle_adc_in;
		}
		else {
			ui8_adc_throttle_assist = 0;
		}
		
		// throttle with pedaling
		if ((ui8_throttle_legal)&&(ui8_pedal_cadence_RPM == 0U)) {
			ui8_adc_throttle_assist = 0;
		}

		// latch the effective throttle command for the cross-cycle reader
		// (check_system's E02 riding-torque-mode test) — ui8_adc_throttle_assist
		// itself is zeroed again at the end of this function (2026-08-26 fix).
		// The FW arm gate no longer reads it: Ivan's 2026-08-26 field decision,
		// throttle does not gate FW (see the gate comment)
		ui8_throttle_assist_latched = ui8_adc_throttle_assist;

		if (ui8_adc_throttle_assist) {
			// map ADC throttle value from 0 to max battery current
			uint8_t ui8_adc_battery_current_target_throttle = map_ui8(ui8_adc_throttle_assist,
				(uint8_t) 0,
				(uint8_t) 255,
				(uint8_t) 0,
				(uint8_t) ui8_adc_battery_current_max);
			
			if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_target) {
				// set motor acceleration / deceleration // 255= 25,5 km/h
				if (ui16_wheel_speed_x10 >= 255) {
					ui8_duty_cycle_ramp_up_inverse_step = THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
					ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
				}
				else {
					ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t) ui16_wheel_speed_x10,
						(uint8_t) 40,
						(uint8_t) 255,
						(uint8_t) THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT,
						(uint8_t) THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);

					ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t) ui16_wheel_speed_x10,
						(uint8_t) 40,
						(uint8_t) 255,
						(uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,
						(uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
				}
				
				// set battery current target
				if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_max) {
					ui8_adc_battery_current_target = ui8_adc_battery_current_max;
				}
				else {
					ui8_adc_battery_current_target = ui8_adc_battery_current_target_throttle;
				}

				// set duty cycle target
				ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
#if TQ_LIM_ON
				if (!ui8_throttle_virtual) tq_lim_thr_cmd |= 2u;  // M28: the ADC lever (not the virtual one) set the target
#endif
			}
		}
		ui8_adc_throttle_assist = 0;
	}
}

static void apply_temperature_limiting(void)
{
	static uint16_t ui16_adc_motor_temperature_filtered;
	
    // get ADC measurement
    uint16_t ui16_temp = ui16_adc_throttle;

    // filter ADC measurement to motor temperature variable
    ui16_adc_motor_temperature_filtered = filter(ui16_temp, ui16_adc_motor_temperature_filtered, 8);

    // convert ADC value
    ui16_motor_temperature_filtered_x10 = (uint16_t)(((uint32_t) ui16_adc_motor_temperature_filtered * 10000) / 2048);

    // min temperature value can not be equal or higher than max temperature value
    if (ui8_motor_temperature_min_value_to_limit >= ui8_motor_temperature_max_value_to_limit) {
        ui8_adc_battery_current_target = 0;
#if TQ_LIM_ON
        z_tq_up_target = 0;             // M34 (review M1): the raised target limited as the target is
#endif
    }
	else {
        // adjust target current if motor over temperature limit
        ui8_adc_battery_current_target = map_ui16((uint16_t) ui16_motor_temperature_filtered_x10,
				(uint16_t) ((uint8_t)ui8_motor_temperature_min_value_to_limit * (uint8_t)10U),
				(uint16_t) ((uint8_t)ui8_motor_temperature_max_value_to_limit * (uint8_t)10U),
				ui8_adc_battery_current_target,
				0);
#if TQ_LIM_ON
        // M34 (review M1): the same scaling of Power mode's raised target, so that apply_ped_raise (after this) can
        // never lift the target above what the temperature allows (map_ui16 is monotone in its output range)
        z_tq_up_target = (uint8_t) map_ui16((uint16_t) ui16_motor_temperature_filtered_x10,
				(uint16_t) ((uint8_t)ui8_motor_temperature_min_value_to_limit * (uint8_t)10U),
				(uint16_t) ((uint8_t)ui8_motor_temperature_max_value_to_limit * (uint8_t)10U),
				z_tq_up_target,
				0);
#endif
	}
}


static void apply_speed_limit(void)
{
    if (ui8_wheel_speed_max > 0U) {
		uint16_t speed_limit_low  = (uint16_t)((uint8_t)(ui8_wheel_speed_max - 2U) * (uint8_t)10U); // casting literal to uint8_t ensures usage of MUL X,A
		uint16_t speed_limit_high = (uint16_t)((uint8_t)(ui8_wheel_speed_max + 2U) * (uint8_t)10U);
		
		ui8_speed_limit_high_exceeded = 0;
		if (ui16_wheel_speed_x10 > speed_limit_high) {
			if (ui8_adc_battery_current_target > 0U) {
				ui8_speed_limit_high_exceeded = 1;
			}
			ui8_duty_cycle_target = 0;
		}
		
        // set battery current target
        ui8_adc_battery_current_target = (uint8_t)map_ui16(ui16_wheel_speed_x10,
                speed_limit_low,
                speed_limit_high,
                ui8_adc_battery_current_target,
                0U);
    }
}


static void calc_wheel_speed(void)
{
    static uint16_t ui16_prev_speed_ticks = 0;
    static uint32_t ui32_speed_change_ms = 0;
    static uint16_t ui16_raw_speed_x10 = 0;

    uint16_t ui16_tmp = ui16_wheel_speed_sensor_ticks;

    if (ui16_tmp != ui16_prev_speed_ticks) {
        ui16_prev_speed_ticks = ui16_tmp;

        if (ui16_tmp) {
            ui16_raw_speed_x10 = (uint16_t)(((uint32_t) ui16_wheel_perimeter * ((PWM_CYCLES_SECOND/1000)*36U)) / ui16_tmp);
        } else {
            #if WHEEL_SPEED_SENSOR_SIMULATION
            if(ui16_motor_speed_erps > 2) {
                ui16_raw_speed_x10 = (ui16_motor_speed_erps * 8) / 14;
            } else {
                ui16_raw_speed_x10 = 0;
            }
            #else
            ui16_raw_speed_x10 = 0;
            #endif
        }

        if (ui16_raw_speed_x10 > ui16_wheel_speed_x10) {
            uint32_t elapsed_ms = ui32_ms_counter - ui32_speed_change_ms;
            if (elapsed_ms < 25) elapsed_ms = 25;
            if (elapsed_ms > 3000) elapsed_ms = 3000;
            uint16_t max_increase = (uint16_t)(elapsed_ms >> 1);
            if (max_increase > WHEEL_SPEED_MAX_JUMP_X10) max_increase = WHEEL_SPEED_MAX_JUMP_X10;
            if ((ui16_raw_speed_x10 - ui16_wheel_speed_x10) > max_increase) {
                ui16_raw_speed_x10 = ui16_wheel_speed_x10 + max_increase;
            }
        }
        ui32_speed_change_ms = ui32_ms_counter;

        uint16_t ui16_speed_filtered = (ui16_wheel_speed_x10 + ui16_raw_speed_x10) >> 1;
        if (ui16_speed_filtered == ui16_wheel_speed_x10 && ui16_speed_filtered != ui16_raw_speed_x10) {
            if (ui16_raw_speed_x10 > ui16_speed_filtered) ui16_speed_filtered++;
            else ui16_speed_filtered--;
        }
        ui16_wheel_speed_x10 = ui16_speed_filtered;
    } else if (ui16_wheel_speed_x10 > 0 && ui16_raw_speed_x10 == 0) {
        ui16_wheel_speed_x10--;
    }

    if (ui8_wheel_speed_simulate > 0) {
        ui16_wheel_speed_x10 = ui8_wheel_speed_simulate * 10;
    }

#if DIAG_DERIVED_WHEEL_SPEED
    // diagnostic build, stand runs with the speed sensor unplugged (diag.h): the speed is
    // the motor's, whatever the sensor says. Direct, not through the filter above: its
    // decay would hold the speed above 0 after a stop and delay diag_standstill()
    ui16_wheel_speed_x10 = diag_derived_speed_x10(ui16_motor_speed_erps, DIAG_WHEEL_SPEED_K_X256);
#endif
}

static void calc_cadence(void)
{
    // get the cadence sensor ticks from the ISR
    uint16_t ui16_cadence_sensor_ticks_temp = ui16_cadence_sensor_ticks;

    // adjust cadence sensor ticks counter min depending on wheel speed
    ui16_cadence_ticks_count_min_speed_adj = map_ui16(ui16_wheel_speed_x10,
            40,
            400,
            CADENCE_SENSOR_CALC_COUNTER_MIN / 19,            //4270
            CADENCE_SENSOR_TICKS_COUNTER_MIN_AT_SPEED /19); //341

    // calculate cadence in RPM and avoid zero division
    // !!!warning if PWM_CYCLES_SECOND > 21845
	// * 3 because 60 sec in 1 min and 20 magnetic in one pedal rotation
    if (ui16_cadence_sensor_ticks_temp > 0U) {
        // clamp before narrowing to 8 bits: a period of 223 ticks or less would otherwise wrap to an arbitrary cadence
        uint16_t ui16_pedal_cadence_RPM = (uint16_t)((PWM_CYCLES_SECOND * 3U) / ui16_cadence_sensor_ticks_temp);
		
		if (ui16_pedal_cadence_RPM > 120) {
			ui16_pedal_cadence_RPM = 120;
		}
		ui8_pedal_cadence_RPM = (uint8_t) ui16_pedal_cadence_RPM;
	}
	else {
        ui8_pedal_cadence_RPM = 0;
	}
	
	/*-------------------------------------------------------------------------------------------------

     NOTE: regarding the cadence calculation

     Cadence is calculated by counting how many ticks there are between two LOW to HIGH transitions.

     Formula for calculating the cadence in RPM:

     (1) Cadence in RPM = (60 * PWM_CYCLES_SECOND) / CADENCE_SENSOR_NUMBER_MAGNETS) / ticks

     (2) Cadence in RPM = (PWM_CYCLES_SECOND * 3) / ticks

     -------------------------------------------------------------------------------------------------*/
	 // added by mstrens
	 // we also calculate the ratio of decrease of cadence in order to allow faster reaction of assistance when pedal pressure reduce
	// i16_pedal_cadence_RPM_decrease_ratio = 0;
	// if ( ui8_pedal_cadence_RPM > 0){
	//	int16_t i16_pedal_cadence_RPM_difference = (int16_t) ui8_pedal_cadence_RPM_previous - (int16_t) ui8_pedal_cadence_RPM;
	//	if (i16_pedal_cadence_RPM_difference > 0) {
	//		i16_pedal_cadence_RPM_decrease_ratio = (i16_pedal_cadence_RPM_difference << 8) / ui8_pedal_cadence_RPM;
	//	} 
	//} 
	 ui8_pedal_cadence_RPM_previous = ui8_pedal_cadence_RPM;
}



void get_battery_voltage(void) 
{
#define READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT   2

    /*---------------------------------------------------------
     NOTE: regarding filter coefficients

     Possible values: 0, 1, 2, 3, 4, 5, 6
     0 equals to no filtering and no delay, higher values
     will increase filtering but will also add a bigger delay.
     ---------------------------------------------------------*/

    static uint16_t ui16_adc_battery_voltage_accumulated;

    // seed the accumulator from the first (nonzero) ADC reading: statically
    // zero-initialized it made the filtered voltage ramp up from 0 after
    // power-on, and that value divides the power->current-target conversions
    // (an under-read voltage briefly inflates current targets). 10-bit ADC
    // << 2 fits uint16; with a live battery the accumulator never returns
    // to 0, so this runs once.
    if (ui16_adc_battery_voltage_accumulated == 0) {
        ui16_adc_battery_voltage_accumulated = ui16_adc_voltage << READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    }

    // low pass filter the voltage readed value, to avoid possible fast spikes/noise
    ui16_adc_battery_voltage_accumulated -= ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_adc_battery_voltage_accumulated += ui16_adc_voltage;
	ui16_adc_battery_voltage_filtered = ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_battery_voltage_filtered_x1000 = ui16_adc_battery_voltage_filtered * BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
}

//in openTX expo : f(x) = (k*x*x*x/(1024*1024) + x*(256-k) + 128) / 256 ; k is between 0 and 256, x is between 0 and 1024
//expo : f(x) = (k*x*x*x/(256*256) + x*(256-k) + 128) / 256 ; k is between 0 and 256, x is between 0 and 256

// return is in range 0/255
//#define EXTENDED_EXPO 1
// calculate expo only for positive number with positive ratio
unsigned int expou(unsigned int x, unsigned int k)
{
#if defined(EXTENDED_EXPO)
  bool extended;
  if (k > 204) {  // it was 80 when k was in range 0/100 ; so 80* 256 /100 = 204
    extended=true;
  }
  else {
    k += (k>>2);  // use bigger values before extend, because the effect is anyway very very low
    extended=false;
  }
#endif

  //k = calc100to256(k);  // was activated when k was in range 0/100

  uint32_t value = (uint32_t) x*x;
  value *= (uint32_t)k;
  value *= (uint32_t)x;

#if defined(EXTENDED_EXPO)
  if (extended) {  // for higher values do more multiplications to get a stronger expo curve
    value >>= 16;
    value *= (uint32_t)x;
    value >>= 4;
    value *= (uint32_t)x;
  }
#endif

  value >>= 16;
  value += (uint32_t)(256-k) * x + 128;

  return value >> 8;
}

//#define RESXu 1024u for openTX
#define RESXu 256u
// calculate expo for positive or negative parameters
int expo(int x, int k)
{
  if (k == 0) {
    return x;
  }

  int y;
  bool neg = (x < 0);

  if (neg) {
    x = -x;
  }
  if (x > (int)RESXu) {
    x = RESXu;
  }
  if (k < 0) {
    y = RESXu - expou(RESXu-x, -k);
  }
  else {
    y = expou(x, k);
  }
  return neg ? -y : y;
}

// here the code for get_pedal_torque()
#define TOFFSET_CYCLES 120 // 3sec (25ms*120)
static uint8_t toffset_cycle_counter = 0;
// get_pedal_torque has been totally rewrittent for TSDZ8 (do not update based on TSDZ2)

#if  (USE_SPIDER_LOGIC_FOR_TORQUE > (0)) 
static uint16_t ui16_TSamples[21];
static uint8_t ui8_TSamplesNum = 0;
static uint8_t ui8_TSamplesPos = 0;
static uint16_t ui16_TSum = 0;
//static uint8_t ui8_adc_pedal_torque_delta = 0;  // added by mstrens to save the remap torque in uint8_t
#if (USE_SPIDER_LOGIC_FOR_TORQUE == (2))
static uint16_t ui16_TExpected[21];  // expected torque value based on expected in previous rotation and difference in TSamples
static uint16_t ui16_TExpectedNew ;
#endif
static uint16_t ui16_adc_pedal_torque_filtered_noExpo ;
uint16_t ui16_TSampleOld;
// PWM IRQ set ui8_pas_new_transition when a new PAS signal transition is detected.
// 20 transtions/revolution (one every 18 deg)
// @120 rmp: 40 transitions/sec 1 every 25 ms
// on exit, ui16_TSum contains the sum of 20 values (if ui8_TSampleNum = 20 = buffer is full)
void new_torque_sample() {

    if (ui8_pas_new_transition & 0x80) {
    	// Pedal stop or backward rotation -> reset all
        ui8_pas_new_transition = 0;
        ui8_TSamplesNum = 0;
        ui16_TSum = 0;
        ui8_TSamplesPos = 0;
        return;
    }

    ui8_pas_new_transition = 0; // reset the flag saying there is a PAS transition
	uint16_t ui16_TorqueDeltaADC_norm = 0; // will contain the raw remap delta value
	uint16_t ui16_adc_torque = ui16_adc_torque_filtered; // save the value being calculated in motor.c because it can change in irq
	if ( ui16_adc_torque > ui16_adc_pedal_torque_offset) {
    	// map the delta value to max 160.
		ui16_TorqueDeltaADC_norm = ((uint32_t)(ui16_adc_torque - ui16_adc_pedal_torque_offset) * ADC_TORQUE_SENSOR_RANGE_TARGET) /ui16_adc_pedal_torque_range ;
		if (ui16_TorqueDeltaADC_norm > ADC_TORQUE_SENSOR_RANGE_TARGET) { // for safety
			ui16_TorqueDeltaADC_norm = ADC_TORQUE_SENSOR_RANGE_TARGET;
		}
	}
    #if ((USE_SPIDER_LOGIC_FOR_TORQUE == (1)) || (USE_SPIDER_LOGIC_FOR_TORQUE == (2)))
	// when define == 3, we do not reset the buffer
	if (ui16_TorqueDeltaADC_norm == 0) {   // perhaps this could be omitted
    	// torque adc value less than 0 torque reference ADC -> reset all
        ui8_TSamplesNum = 0;
        ui16_TSum = 0;
        ui8_TSamplesPos = 0;
        return;
    }
	#endif
	ui16_TSampleOld = ui16_TSamples[ui8_TSamplesPos] ; // latest value that will be lost (valid only if buffer is full = TSamplesNum == 20)
    ui16_TSamples[ui8_TSamplesPos] = ui16_TorqueDeltaADC_norm; // store the new delta value value
    ui16_TSum += ui16_TorqueDeltaADC_norm; // Add to the average the new sample
    if (ui8_TSamplesNum == 20) { // when buffer is already full
        // Remove from the sum the sample at the same pedal position of the previous pedal stroke (saved in old)
        if (ui16_TSum > ui16_TSampleOld) { 
			ui16_TSum -= ui16_TSampleOld;
		} else {              // this should not happen because the value should already be part of the sum; added for safety
			ui16_TSum = 0; 
		}
		#if (USE_SPIDER_LOGIC_FOR_TORQUE == (2))
		// calculate new expected = old Expected(in the same pedal position) + new torque - old torque (only if result is posiif, else 0)
		ui16_TExpectedNew = ui16_TExpected[ui8_TSamplesPos] + ui16_TorqueDeltaADC_norm;
		if (ui16_TExpectedNew > ui16_TSampleOld) {
			ui16_TExpectedNew -= ui16_TSampleOld;
		} else {
			ui16_TExpectedNew = 0; 
		}
		// save the expected torque; to be used in get_pedal_torque;
		ui16_TExpected[ui8_TSamplesPos] = ui16_TExpectedNew;
		#endif
    } else {
		ui8_TSamplesNum++;
		#if (USE_SPIDER_LOGIC_FOR_TORQUE == (2))
		if (ui8_TSamplesNum == 20){ 
        	// fill expected array with the average
			ui16_TExpectedNew = ui16_TSum / 20;
			for (uint8_t i=0;i<20;i++){
				ui16_TExpected[i] = ui16_TExpectedNew;
			}
		}
		#endif
	}
	ui8_TSamplesPos++;  // increase the pos
	if (ui8_TSamplesPos >= 20) {
        ui8_TSamplesPos = 0;
    }
    
}

//( (USE_SPIDER_LOGIC_FOR_TORQUE > 0 (so 1, 2, 3)
#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX 100 // max value is 160

// ---------------------------------------------------------------------------
// Torque linearization — reported delta (tx[12..13]) AND, since Stage A
// (2026-08-24, Ivan's go), the assist input via torque_assist_linearize below.
// The display derives kg (delta * step_x100 / 167, step 67) and human W from
// the reported value; with these anchors the glass shows true kg. The assist
// path uses the same map capped at the ~32 kg knee, so motor response is
// uniform per true kg (the 2026-08-23 "assist untouched" stance was Stage 0;
// superseded by Ivan's Stage A go after the kg-trust gate passed).
//
// Anchors: precision fit, 2026-08-23 water-bucket session (1-11 kg in 1 kg
// steps, boot offset 237) + inferred light test loads (18/32 kg) + measured adult
// presses — ebike-docs/research/torque-calibration/fit-2026-08-23.md.
// Deltas are raw ADC counts above the BOOT-measured offset. Output
// norm = kg * 167 / 67; the 160 wire cap = ~64 kg. Worst-case residual
// 0.39 kg over the trusted points (the old single 0->137 segment read the
// whole 1-11 kg region 20-30% low). Cap anchor 225 per Ivan's 2026-08-23
// amendment, pinning the measured adult presses: press A delta 223.5,
// press B delta 225 (raw 462) -> the 64 display cap. One ADC count
// swings up to ~11 kg in the 223-225 band — that IS the sensor's honest
// resolution there (saturated above ~32 kg; steep segments = honest jitter,
// not precision).
static const uint16_t torque_lin_delta[] = {0, 9, 25, 45, 69, 137, 213, 224, 225};
static const uint16_t torque_lin_norm[]  = {0, 5, 12, 20, 27,  45,  80, 132, 160};
#define TORQUE_LIN_POINTS (sizeof(torque_lin_delta) / sizeof(torque_lin_delta[0]))

static uint16_t torque_report_linearize(uint16_t ui16_norm_old) {
	if (ui16_norm_old == 0) {
		return 0; // no measured torque above the config offset. Without this
		// guard, configs where offset_set > offset_init (allowed by the
		// calibration window) reconstructed norm 0 to the offset gap and
		// reported phantom kg at rest (2026-08-23 review fix)
	}
	// Harden against a poisoned boot capture (2026-08-24 field bug): offset_init
	// is measured from the live ADC in the first 3 s after power-on, and a foot
	// on the pedal during that window lands it near/above the reconstruction
	// ceiling (offset_set + range), silently zeroing every reported kg for the
	// whole session (and with it the E03 cadence check, which keys on this
	// value). A genuine sensor zero sits near the configured offset, so clamp
	// the boot value used by THIS REPORT PATH ONLY to offset_set +/-
	// ADC_TORQUE_SENSOR_OFFSET_THRESHOLD (the firmware's own offset-validity
	// tolerance, 60): a bad boot then degrades to slightly-shifted readings
	// instead of silent zeros. Assist is unaffected either way (it never uses
	// offset_init); the real boot capture itself is left untouched.
	uint16_t ui16_offset_init_used = ui16_adc_pedal_torque_offset_init;
	if (ui16_offset_init_used > ui16_adc_pedal_torque_offset_set + ADC_TORQUE_SENSOR_OFFSET_THRESHOLD) {
		ui16_offset_init_used = ui16_adc_pedal_torque_offset_set + ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
	} else if (ui16_offset_init_used + ADC_TORQUE_SENSOR_OFFSET_THRESHOLD < ui16_adc_pedal_torque_offset_set) {
		ui16_offset_init_used = ui16_adc_pedal_torque_offset_set - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
	}
	// invert the linear wire normalization back to raw ADC counts. The forward
	// normalization floors, so a reported norm corresponds to raws starting at
	// ceil(norm * range / 160) above the config offset — ceil picks the low end
	// of the ~1.66-count quantization bucket, a smaller (downward) bias than
	// midpoint rounding, which overshot by a count that the steep 213-225
	// segments turn into multiple kg (host-verified worst residual 0.40 kg)
	uint16_t ui16_adc_equiv = ui16_adc_pedal_torque_offset_set
		+ (uint16_t)(((uint32_t)ui16_norm_old * ui16_adc_pedal_torque_range
			+ (ADC_TORQUE_SENSOR_RANGE_TARGET - 1)) / ADC_TORQUE_SENSOR_RANGE_TARGET);
	if (ui16_adc_equiv <= ui16_offset_init_used) {
		return 0; // at/below the boot-measured zero
	}
	uint16_t ui16_d = ui16_adc_equiv - ui16_offset_init_used;
	if (ui16_d >= torque_lin_delta[TORQUE_LIN_POINTS - 1]) {
		return ADC_TORQUE_SENSOR_RANGE_TARGET; // at/above the cap anchor
	}
	uint8_t ui8_i = 1;
	while (ui16_d > torque_lin_delta[ui8_i]) {
		ui8_i++;
	}
	return map_ui16(ui16_d, torque_lin_delta[ui8_i - 1], torque_lin_delta[ui8_i],
		torque_lin_norm[ui8_i - 1], torque_lin_norm[ui8_i]);
}

// Assist-path linearization (Stage A of the assist redesign, 2026-08-24, Ivan's
// go — research/assist-redesign-notes-2026-08-23.md). Same map as the reported
// delta, so the assist input becomes proportional to TRUE kg (kg = value * 67/167
// and the motor-side human-power estimate delta*step*cadence becomes true watts),
// but capped at the ~32 kg knee: the map's top segments (delta 213-225 -> norm
// 80-160) span 32-64 kg over ~12 ADC counts — following them for assist would
// turn sensor noise at high load into assist surges. Above ~32 kg of real force
// the assist input holds flat (the sensor is saturated there anyway).
// NO new engagement threshold: like today, response is proportional from zero —
// but the phantom baseline (~19 norm counts at zero force, from the config
// offset 205 sitting below the true sensor idle) maps to 0, so the free assist
// at zero pedal force disappears.
#define TORQUE_ASSIST_LIN_CAP	80	// linearized norm at the ~32 kg knee

static uint16_t torque_assist_linearize(uint16_t ui16_norm_old) {
	uint16_t ui16_lin = torque_report_linearize(ui16_norm_old);
	if (ui16_lin > TORQUE_ASSIST_LIN_CAP) {
		ui16_lin = TORQUE_ASSIST_LIN_CAP;
	}
	return ui16_lin;
}

static void get_pedal_torque(void) {
	if (toffset_cycle_counter < TOFFSET_CYCLES) {  // less than 3 sec
		ui16_adc_pedal_torque_offset_init = filter(ui16_adc_torque_filtered, ui16_adc_pedal_torque_offset_init , 4) ; // get filtered torque captured in motor.c irq1
        toffset_cycle_counter++;
		if ((toffset_cycle_counter == TOFFSET_CYCLES)&&(ui8_torque_sensor_calibration_enabled)) {
			if ((ui16_adc_pedal_torque_offset_init > ui16_adc_pedal_torque_offset_min)&& 
			  (ui16_adc_pedal_torque_offset_init < ui16_adc_pedal_torque_offset_max)) {
				ui8_adc_pedal_torque_offset_error = 0;
			}
			else {
				ui8_adc_pedal_torque_offset_error = 1;
			}
		}
		ui16_adc_pedal_torque = ui16_adc_pedal_torque_offset_init;
	} else { // after 3 sec
		ui16_adc_pedal_torque = ui16_adc_torque_filtered; // ui16_adc_torque_filtered is the value calculated in irq
	}
	ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set ; // this value is received from the config (in 860C)
	ui16_adc_pedal_torque_delta = 0; // this is the final value to retun 
	uint16_t ui16_TorqueDeltaADC_norm = 0;
	uint16_t ui16_adc_torque = ui16_adc_torque_filtered; // save the value being calculated in motor.c because it can change in irq
	if ( ui16_adc_torque > ui16_adc_pedal_torque_offset) {
		// map the delta value to max 160.
		ui16_TorqueDeltaADC_norm = ((uint32_t)(ui16_adc_torque - ui16_adc_pedal_torque_offset) * ADC_TORQUE_SENSOR_RANGE_TARGET) /ui16_adc_pedal_torque_range ;
		if (ui16_TorqueDeltaADC_norm > ADC_TORQUE_SENSOR_RANGE_TARGET) { // for safety
			ui16_TorqueDeltaADC_norm = ADC_TORQUE_SENSOR_RANGE_TARGET;
		}	
	} else {
		ui16_adc_pedal_torque_filtered_noExpo = 0 ;  // reset filtered no expo when torque is 0
	}	
#if ((USE_SPIDER_LOGIC_FOR_TORQUE == (1)) || (USE_SPIDER_LOGIC_FOR_TORQUE == (3)) )
	// when TSampleNum == 20,
	//                     if difference with previous at the same position,is low, use the average (no filter because already average over one rotation)
	//                     else ; use new value but with filtering
	// else use the new value after some filtering
	if (ui8_TSamplesNum == 20)  { // replace by an average when difference is low
		uint16_t ui16_tmp ;  // difference with previous position
		if (ui16_TorqueDeltaADC_norm > ui16_TSampleOld) {
			ui16_tmp =  ui16_TorqueDeltaADC_norm - ui16_TSampleOld;
		} else {
			ui16_tmp = ui16_TSampleOld - ui16_TorqueDeltaADC_norm;
		}

		if (ui16_tmp < TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX  ) {
			ui16_adc_pedal_torque_filtered_noExpo = ui16_TSum / ((uint8_t)20); // overwrite with avg when difference with previous rotation is low
		} else {      // when difference is big, apply a filter
			ui16_adc_pedal_torque_filtered_noExpo = filter( ui16_TorqueDeltaADC_norm , ui16_adc_pedal_torque_filtered_noExpo , 5);
		}
	} else {   // when buffer is not full
		#if (USE_SPIDER_LOGIC_FOR_TORQUE == (1)) 
		ui16_adc_pedal_torque_filtered_noExpo = filter( ui16_TorqueDeltaADC_norm , ui16_adc_pedal_torque_filtered_noExpo , 5); 
		#else // (USE_SPIDER_LOGIC_FOR_TORQUE == (3) we use the average
		if (ui8_TSamplesNum > 0 && ui16_TorqueDeltaADC_norm > 0) {
			ui16_adc_pedal_torque_filtered_noExpo = ui16_TSum / ui8_TSamplesNum; // partial rotation: avg of 1-19 samples
		} else {
			// No samples yet, or no current torque (foot off pedal) — use filtered ADC.
			// Decays to 0 when rider stops; responds instantly at standstill.
			ui16_adc_pedal_torque_filtered_noExpo = filter(ui16_TorqueDeltaADC_norm,
				ui16_adc_pedal_torque_filtered_noExpo, 5);
		}
		#endif
	}

#else  // (USE_SPIDER_LOGIC_FOR_TORQUE == (2))
	// when ui8_TSamplesNum == 20, we can compare with previous sample and we use Texpected that has been calculated
	// else, we use current value (remapped to 160) and filtered
	if (ui8_TSamplesNum == 20){
		ui16_adc_pedal_torque_filtered_noExpo = filter( ui16_TExpectedNew, ui16_adc_pedal_torque_filtered_noExpo, 4);
	} else {  // TSampleNum =0/19;
		ui16_adc_pedal_torque_filtered_noExpo = filter( ui16_TorqueDeltaADC_norm , ui16_adc_pedal_torque_filtered_noExpo , 5); 
	}
#endif	
	// Stage A assist linearization (2026-08-24): the assist input is the
	// linearized (true-kg-proportional) delta, capped at the ~32 kg knee —
	// see torque_assist_linearize. expo still applies afterwards, now shaping
	// response over true kg (neutral at range_adj 20 -> k=0, identity).
	ui16_adc_pedal_torque_delta =  expo(
				(int) torque_assist_linearize(ui16_adc_pedal_torque_filtered_noExpo)  ,
					((int) ui8_adc_pedal_torque_range_adj - 20) * 12 ); // apply expo ; *12 because expo expect a value in range -256/+256

	// here ui16_adc_pedal_torque_delta is known
	ui16_adc_pedal_torque_delta_temp = ui16_adc_pedal_torque_delta;

	// for cadence sensor check and sent in TX_buffer[12..13] for calculation of human power by display 860c
	// must be the pre-expo value (upstream c8fecc7); linearized so the display's
	// kg / human W read true (precision 2026-08-23 fit — see torque_report_linearize).
	// Deliberately UNCAPPED (unlike the assist input): the display should show the
	// honest 32-64 kg saturation band even though assist ignores it.
	ui16_adc_pedal_torque_delta_no_boost = torque_report_linearize(ui16_adc_pedal_torque_filtered_noExpo);

}
#else // NORMAL or KATANA logic : (USE_SPIDER_LOGIC_FOR_TORQUE == (0))
      //       so with KATANA logic or Max logic
#if (USE_KATANA1234_LOGIC_FOR_TORQUE == (1))
#define KATANA_BUFFER_LEN 40
uint8_t katana_buffer[KATANA_BUFFER_LEN] ;
uint8_t katana_index = 0;
uint8_t katana_count = 0;
uint16_t katana_sum = 0; 	
#endif
#if (USE_KATANA1234_LOGIC_FOR_TORQUE == (2))
#define KATANA_BUFFER_LEN_MAX (40)
#define KATANA_BUFFER_LEN_MIN (40)
#define KATANA_2_POWER (6)                    // for a size of 64
#define KATANA_MODULO ((1<<KATANA_2_POWER)-1)
uint8_t katana_buffer[1<<KATANA_2_POWER] ; // using a power of 2 allow faster modulo: 64 = 2^6

uint8_t katana_buffer_len = KATANA_BUFFER_LEN_MAX; 
uint8_t katana_next_read = 0;
uint8_t katana_next_write = 0;
uint8_t katana_count = 0;
uint16_t katana_sum = 0; 	
#endif

static uint16_t ui16_adc_pedal_torque_noExpo;

static void get_pedal_torque(void)
{
			// parameters that could be filled by the user are
			// adc_pedal_torque_offset_adj (range 0/34 in 860C param, default 20,Rx_buf[50] ); Not used because in javaconfigurator range is -20/+20
			//                            value transmitted is display * range/160 when calib is enabled, display value when disabled 
			// adc_pedal_torque_range_adj (range 0/40, default 20, Rx_buf[51]) : is used for expo
			// adc_pedal_torque_angle_adj (range 160/16 based on an index being filled by the user, Rx_buf[52]); so can't be used here
			// ui16_adc_pedal_torque_offset_set (Rx_buf[76-77])= ADC whith no load + a margin (= value as defined in 860C but user has to add the margin
			// in 860C, user can fill an offset_max but this is not transmitted (but used to calculate range)
			// ui8_pedal_torque_per_10_bit_ADC_step_x100 (Tx_buf[83]) is used to calculate human torque.
			//            The transmitted value is filled in torque_sensor_Step (not calibrated) or in torque_sensor_Step_adv (calibrated) 
			// ui8_assist_without_pedal_rotation_threshold (Tx_buf[84]) is transmitted and used
			// 
			// some values are transmitted but can't be filled by user
			// ui16_adc_pedal_torque_range (Rx_buf[78-79])=  range calculated in 860c base on torque_sensor_ADC_offset and torque_sensor_ADC_max filled in 860C
			// ui8_adc_torque_calibration_offset (Rx_buf[53]); it is not used because it can't be modified by user and depends on calib is enabled or not
			// ui8_adc_torque_middle_offset_adj (Rx_buf[54]) ; it is not used ; replaced by a fixed value 20 as middel of range_adj

		// we have to take care of an offset in ADC torque value.
		// Experience shows that for TSDZ8 ADC value with no load depends on the position of the pedal.
		// So the value measured during the first 3 sec (with no load) is not valid for further handling
		// Best is to use a value provided by the user.
		// We have also to add a margin (for safety and to allow a kind of dead zone for small pressure).
		// In TSDZ2 there are 2 margins (one hardcoded and one to be filled by user).
		// Furthermore, the applied margin depends on range and on calibration enabled or not.
		// Furthermore, the margin has a range 0/34 in 860c and -20/+20 (but transmitted 0/40) in VLCD5 javaconfigurator 
		// this is complex.
		// to make it easier, for TSDZ8, margin has to be included in ui16_adc_pedal_torque_offset
		// So ui16_adc_pedal_torque_offset has to be provided by the user and should be
		//   the max ADC value of the torque sensor with no load (but over a 360° pedal rotation) + a margin
		
	if (toffset_cycle_counter < TOFFSET_CYCLES) {  // less than 3 sec
        // filter again the adc_torque_filtered value
		ui16_adc_pedal_torque_offset_init = filter(ui16_adc_torque_filtered, ui16_adc_pedal_torque_offset_init , 4) ; // get filtered torque captured in motor.c irq1
        toffset_cycle_counter++;
		
		// check the offset calibration at the end of the 3 sec delay with
		// the value min and max calculated based on the offset (no load) value sent by 860c and some tolerances (for min)
		if ((toffset_cycle_counter == TOFFSET_CYCLES)&&(ui8_torque_sensor_calibration_enabled)) {
			if ((ui16_adc_pedal_torque_offset_init > ui16_adc_pedal_torque_offset_min)&& 
			  (ui16_adc_pedal_torque_offset_init < ui16_adc_pedal_torque_offset_max)) {
				ui8_adc_pedal_torque_offset_error = 0;
			}
			else {
				ui8_adc_pedal_torque_offset_error = 1;
			}
		}
		ui16_adc_pedal_torque = ui16_adc_pedal_torque_offset_init;
		ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set ;	
	} else { // after 3 sec
		// we recalculate the offset because changing some value on the display did not updated the offset without a reset
		ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set ;
		// commented by mstrens 
		/*
		if (ui8_pedal_cadence_RPM) {
			ui16_adc_pedal_torque_offset -= ui8_adc_torque_middle_offset_adj; // take care of the ratio range/target (160)
			ui16_adc_pedal_torque_offset += ui8_adc_pedal_torque_offset_adj; // take care of the ratio range/target (160)
		}
		
		if ((ui8_coaster_brake_enabled)&&(ui16_adc_pedal_torque_offset > ui8_coaster_brake_torque_threshold)) {
			//ui16_adc_coaster_brake_threshold = ui16_adc_pedal_torque_offset - ui8_coaster_brake_torque_threshold;
			ui16_adc_coaster_brake_threshold = ui16_adc_pedal_torque_offset_cal - ui8_coaster_brake_torque_threshold;
		}
		else {
			ui16_adc_coaster_brake_threshold = 0;
		}
		*/
		
		// was used only when katana and spider was not used
		// When cadence decrease ratio exceed some value, we reset the current and previous Max rotation value
		// max cadence is 120; so max cadence decrease ratio is (120-1)*256/(120+1) = 256
		// (2-1)*256/1 = 256
		// (110-90)*256/100 = 25
 		//#define CADENCE_DECREASE_RATIO 25
		//if (i16_pedal_cadence_RPM_decrease_ratio > CADENCE_DECREASE_RATIO) {
		//	ui16_adc_torque_actual_rotation = 0;
		//	ui16_adc_torque_previous_rotation = 0 ;
		//	ui8_adc_torque_rotation_reset = 1 ; // will force also a reset in the motor.c irq to be safe and reset rpm counter
		//}
		
		/*
        // get adc pedal torque
		// by default we use ui16_adc_torque_filtered (calculated in motor.c irq)
		// when cadence is high enough, we use the max between actual value, actual rotation and previous rotation
		ui16_adc_pedal_torque = ui16_adc_torque_filtered; // copy the value from irq because it can change
		#if (USE_KATANA1234_LOGIC_FOR_TORQUE == (0)) // when we use the logic based on the max of current, max of current rotation, max of previous rotation
		#define PEDAL_CADENCE_MIN_FOR_USING_ROTATION 30
		if (ui8_pedal_cadence_RPM > PEDAL_CADENCE_MIN_FOR_USING_ROTATION) { 
			if ( ui16_adc_pedal_torque < ui16_adc_torque_actual_rotation) ui16_adc_pedal_torque = ui16_adc_torque_actual_rotation ;
			if ( ui16_adc_pedal_torque < ui16_adc_torque_previous_rotation) ui16_adc_pedal_torque = ui16_adc_torque_previous_rotation ;
		} else {
			ui8_adc_torque_rotation_reset = 1 ; // will force also a reset of torque rotation in the motor.c irq and so we use the actual value 
		}
		#endif
		*/
    }
	
	// here we know the ui16_adc_pedal_torque but we still have to take care of 
	// - offset
	// - remap in order to have a max range of 160 (value used by TSDZ2 
	uint16_t ui16_adc_pedal_torque_delta_160 = 0; // first set delat = 0 (= delta when lower than offset)
	if (ui16_adc_pedal_torque > ui16_adc_pedal_torque_offset ) {
		ui16_adc_pedal_torque_delta_160 = ((ui16_adc_pedal_torque - ui16_adc_pedal_torque_offset) * ADC_TORQUE_SENSOR_RANGE_TARGET) / ui16_adc_pedal_torque_range ;
		if (ui16_adc_pedal_torque_delta_160 > ADC_TORQUE_SENSOR_RANGE_TARGET) ui16_adc_pedal_torque_delta_160 = ADC_TORQUE_SENSOR_RANGE_TARGET;
	}
	
	#if (USE_KATANA1234_LOGIC_FOR_TORQUE == (1))
		// no cadence -> immediately clear the buffer to have a quicker starting / stopping reaction
		// fill the value one or several times in the buffer and calculate average
		if (ui8_pedal_cadence_RPM == 0U) { 			
			katana_sum = 0;
			katana_count = 0;
			katana_index = 0;
		}
		uint16_t katana_dif = 0;
		uint8_t katana_factor = 16;
		if (ui16_adc_pedal_torque_delta_160 > ui16_adc_pedal_torque_noExpo) katana_dif = ui16_adc_pedal_torque_delta_160 - ui16_adc_pedal_torque_noExpo;
		else katana_dif = ui16_adc_pedal_torque_noExpo - ui16_adc_pedal_torque_delta_160;
		
		if (katana_dif < 60) katana_factor = 1;
		else if (katana_dif < 80) katana_factor = 2;
		else if (katana_dif < 100) katana_factor = 4;
		else if (katana_dif < 130) katana_factor = 8;
		while ( katana_factor){  // fill buffer one or several times
			katana_sum += ui16_adc_pedal_torque_delta_160;
			if (katana_count < KATANA_BUFFER_LEN) katana_count++;
			else katana_sum -= katana_buffer[katana_index];
			katana_buffer[katana_index] = ui16_adc_pedal_torque_delta_160 ;
			katana_index++;
			if (katana_index >= KATANA_BUFFER_LEN) katana_index = 0;
			katana_factor--;
		}
		if (katana_count > 0) {
			ui16_adc_pedal_torque_delta_160 = katana_sum / katana_count ;
		}					
	#endif
	#if (USE_KATANA1234_LOGIC_FOR_TORQUE == (2))
		// no cadence -> immediately clear the buffer to have a quicker starting / stopping reaction
		// fill the value one or several times in the buffer and calculate average
		if (ui8_pedal_cadence_RPM == 0U) { 			
			katana_sum = 0;
			katana_count = 0;
			katana_next_read = 0;
			katana_next_write = 0;
			katana_buffer_len = KATANA_BUFFER_LEN_MAX;
		} else {
			// increase or decrease logical buffer length based on the cadence if required
			// cadence is in RPM; this function is called 60sec* 40call/sec = 2400 per min.
			// we try that buffer len == number of call per rotation.
			// still we respect some min/max limit and we increase/decrease the length only only by 1 at each call if needed
			// reduce execution time and smooth changes.
			uint16_t katana_len_max_cadence = 2400/ ui8_pedal_cadence_RPM;
			if (( katana_len_max_cadence > katana_buffer_len ) && (katana_buffer_len < KATANA_BUFFER_LEN_MAX )) {
				katana_buffer_len++;
			} else if (( katana_len_max_cadence < katana_buffer_len ) && (katana_buffer_len > KATANA_BUFFER_LEN_MIN )) {
				katana_buffer_len--;
				if (katana_count > 0) {
					katana_sum -= katana_buffer[katana_next_read];
					katana_count--;
					katana_next_read++;
					katana_next_read &= KATANA_MODULO; // reset to 0 when reach 64
				}
			}		
		}
		// number of values added depends on the (absolute) difference between current value and new one	
		uint16_t katana_dif = 0;
		uint8_t katana_factor = 16;
		if (ui16_adc_pedal_torque_delta_160 > ui16_adc_pedal_torque_noExpo) katana_dif = ui16_adc_pedal_torque_delta_160 - ui16_adc_pedal_torque_noExpo;
		else katana_dif = ui16_adc_pedal_torque_noExpo - ui16_adc_pedal_torque_delta_160;
		if (katana_dif < 60) katana_factor = 1;
		else if (katana_dif < 80) katana_factor = 2;
		else if (katana_dif < 100) katana_factor = 4;
		else if (katana_dif < 130) katana_factor = 8;
		while ( katana_factor){  // fill buffer one or several times
			if ( katana_count == katana_buffer_len){ // when buffer is totally used, first remove oldiest value (but do not increase count)
				katana_sum -= katana_buffer[katana_next_read];
				katana_next_read++;
				katana_next_read &= KATANA_MODULO;
			} else {                                // when there is place in the buffer, increase count
				katana_count++;
			}
			// add new value to sum and in the buffer
			katana_sum += ui16_adc_pedal_torque_delta_160;
			katana_buffer[katana_next_write] = ui16_adc_pedal_torque_delta_160 ;
			katana_next_write++;
			katana_next_write &= KATANA_MODULO;
			katana_factor--;
		}
		if (katana_count > 0) {
			ui16_adc_pedal_torque_delta_160 = katana_sum / katana_count ; // calculate average as final result
		}
			// check maximum : should not happen but added for safety.
		if 	(ui16_adc_pedal_torque_delta_160 > ADC_TORQUE_SENSOR_RANGE_TARGET) ui16_adc_pedal_torque_delta_160 = ADC_TORQUE_SENSOR_RANGE_TARGET;
	#endif
	// save the value before applying expo in order to calculate variation in katana1234 logic on next loop (here above)
	ui16_adc_pedal_torque_noExpo = ui16_adc_pedal_torque_delta_160 ; 
	
	// apply expo : value is in range 0/256 and so does not need to be remaped 
	//              coeff expect a value in range-256/256 while range_adj is in range 0/40
	//                      so we have to substract 20 and multiply by 12.
	ui16_adc_pedal_torque_delta =  expo(
		(int) ui16_adc_pedal_torque_noExpo  ,
			((int) ui8_adc_pedal_torque_range_adj - 20) * 12 ); // apply expo ; *12 because expo expect a value in range -256/+256

	// here ui16_adc_pedal_torque_delta is known
	ui16_adc_pedal_torque_delta_temp = ui16_adc_pedal_torque_delta;
	
	// for cadence sensor check and sent in TX_buffer[12..13] for calculation of human power by display 860c
	// must be the pre-expo value; this path's variable is ui16_adc_pedal_torque_noExpo (upstream c8fecc7 used
	// filtered_noExpo here too, which looks spider-specific/wrong for this path)
	ui16_adc_pedal_torque_delta_no_boost = ui16_adc_pedal_torque_noExpo;

	/*------------------------------------------------------------------------

    NOTE: regarding the human power calculation
    
    (1) Formula: power = torque * rotations per second * 2 * pi
    (2) Formula: power = torque * rotations per minute * 2 * pi / 60
    (3) Formula: power = torque * rotations per minute * 0.1047
    (4) Formula: power = torque * 100 * rotations per minute * 0.001047
    (5) Formula: power = torque * 100 * rotations per minute / 955
    (6) Formula: power * 10  =  torque * 100 * rotations per minute / 96
    
	------------------------------------------------------------------------*/
}
#endif // get_pedal_torque


static void check_system(void)
{
// voltage cut-off warning msg
	if(ui16_adc_voltage < ui16_adc_voltage_cut_off) {
		ui8_voltage_cut_off_flag = 1;
	}
	else {
		ui8_voltage_cut_off_flag = 0;
	}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E02 ERROR_TORQUE_SENSOR
	static uint8_t ui8_riding_torque_mode = 0;
	
	// set riding torque mode
	if (((ui8_riding_mode == POWER_ASSIST_MODE)
	  ||(ui8_riding_mode == TORQUE_ASSIST_MODE)
	  ||(ui8_riding_mode == HYBRID_ASSIST_MODE)
	  ||(ui8_riding_mode == eMTB_ASSIST_MODE))
	  && (ui8_throttle_assist_latched == 0U)) { // latched: the raw variable is
		// always 0 by the time check_system() runs (2026-08-26 throttle fix)
		ui8_riding_torque_mode = 1;
	}
	else {
		ui8_riding_torque_mode = 0;
	}
    // check torque sensor
    if (ui8_riding_torque_mode) {
		if ((ui16_adc_pedal_torque_offset > 300)
		  ||(ui16_adc_pedal_torque_offset < 10)
		  ||(ui16_adc_pedal_torque > 700)
		  ||(ui8_adc_pedal_torque_offset_error)) {
			// set torque sensor error code
			ui8_m_system_state |= ERROR_TORQUE_SENSOR;
		}
	}
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E03 ERROR_CADENCE_SENSOR
#define CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD          250 // 250 * 100ms = 25 seconds
#define ADC_TORQUE_SENSOR_DELTA_THRESHOLD				(uint16_t)((ADC_TORQUE_SENSOR_RANGE_TARGET >> 1) + 20)
	static uint8_t ui8_check_cadence_sensor_counter;
	
	// check cadence sensor
	if ((ui16_adc_pedal_torque_delta_no_boost > ADC_TORQUE_SENSOR_DELTA_THRESHOLD)
	  &&(!ui8_startup_assist_flag)&&(ui8_riding_torque_mode)
	  &&((ui8_pedal_cadence_RPM > 130)||(ui8_pedal_cadence_RPM == 0U))) {
		ui8_check_cadence_sensor_counter++;
	}
	else {
		ui8_check_cadence_sensor_counter = 0;
		// auto-clear cadence error when condition goes away (no restart needed)
		ui8_m_system_state &= ~ERROR_CADENCE_SENSOR;
	}

	if (ui8_check_cadence_sensor_counter > CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD) {
		// set cadence sensor error code
		ui8_m_system_state |= ERROR_CADENCE_SENSOR;
	}
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E08 ERROR_SPEED_SENSOR
#define CHECK_SPEED_SENSOR_COUNTER_THRESHOLD          125 // 125 * 100ms = 12.5 seconds
#define MOTOR_ERPS_SPEED_THRESHOLD	                  90 // 180 for TSDZ2; should be 2 X less for TSDZ8 (4 poles instead of 8)
// "if" added by mstrens to avoid error while testing
	if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {  // check only in normal running mode ; not when
		static uint16_t ui16_check_speed_sensor_counter;
		
		// check speed sensor
		if ((ui16_motor_speed_erps > MOTOR_ERPS_SPEED_THRESHOLD)
		&&(ui8_riding_mode != WALK_ASSIST_MODE)
		&&(ui8_riding_mode != CRUISE_MODE)) {
			ui16_check_speed_sensor_counter++;
		}
		else {
			ui16_check_speed_sensor_counter = 0;
		}
		
		if (ui16_wheel_speed_x10) {
			ui16_check_speed_sensor_counter = 0;
		}
		
		if (ui16_check_speed_sensor_counter > CHECK_SPEED_SENSOR_COUNTER_THRESHOLD) {
			// set speed sensor error code
			ui8_m_system_state |= ERROR_SPEED_SENSOR;
		}
	} // end speed sensor
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E04 ERROR_MOTOR_BLOCKED
#define MOTOR_BLOCKED_COUNTER_THRESHOLD               	10  // 10 * 100ms = 1.0 seconds
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10   	30 // 30 = 3.0 amps
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5   	(uint8_t)(MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10 / 2)
#define MOTOR_BLOCKED_ERPS_THRESHOLD                  	10 // 20 ERPS for TSDZ2; so 10 for TSDZ8 (4 poles instead of 8 poles)

    static uint8_t ui8_motor_blocked_counter;
    
	// if battery current is over the current threshold and the motor ERPS is below threshold start setting motor blocked error code
	// M12 (second independent review N1): compared in steps converted the OLD way (0.16 A per step), so that
	// E04 acts from 20 steps as it did before the display value was scaled (M10) - with the scaled value it
	// would have been 22 steps. In real amps: more than 2.96 A (battery_scale.h).
	if ((battery_steps_to_amps_x5_nominal(ui8_adc_battery_current_filtered) > MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5)
	  && (ui16_motor_speed_erps < MOTOR_BLOCKED_ERPS_THRESHOLD)) {
		// increment motor blocked counter with 100 milliseconds
		++ui8_motor_blocked_counter;

		// check if motor is blocked for more than some safe threshold
		if (ui8_motor_blocked_counter > MOTOR_BLOCKED_COUNTER_THRESHOLD) {
			// set error code
			ui8_m_system_state |= ERROR_MOTOR_BLOCKED;
		}
	}
	else {
		// current is below the threshold and/or motor ERPS is above the threshold so reset the counter
		ui8_motor_blocked_counter = 0;
	}
#if TQ_LIM_ON
	// M29 (reg-rel; the hub's ruling S1 of 2026-12-06): the stall rule, I^2 x t on the current's amplitude while the speed
	// reads 0 (ui16_motor_speed_erps under the threshold above = under 20 erps or before the 10th hall edge), its own
	// state; E04 set by it is cleared after 3 s with the command released (the app's battery target 0) and the motor off.
	// NOT in the testing mode (review m29b m1): there the target is forced to 0 by any error bit, so it would read as
	// released and the motor would restart hands-off every ~6 s at a held wheel - in the testing mode E04 stays until
	// power-off, as before M29. (Calibration needs no exception: its target is the maximum in every cycle, never 0.)
	// The battery rule above is today's, unchanged (tq_lim.h: tq_stall_tick)
	{
		uint32_t r = tq_stall_tick(&z_tq_stall, ui8_m_system_state & ERROR_MOTOR_BLOCKED,
				ui16_motor_speed_erps < MOTOR_BLOCKED_ERPS_THRESHOLD, lead_trim_obs.id_corr, lead_trim_obs.iq_corr,
				tq_lim_stall, (ui8_adc_battery_current_target == 0u) && (ui8_test_mode_flag == NORMAL_RUNNING_MODE),
				!ui8_motor_enabled);
		if (r == TQ_STALL_SET) ui8_m_system_state |= ERROR_MOTOR_BLOCKED;
		else if (r == TQ_STALL_CLEAR) ui8_m_system_state &= (uint8_t) ~ERROR_MOTOR_BLOCKED;
	}
#endif
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E05 ERROR_THROTTLE
#define THROTTLE_CHECK_COUNTER_THRESHOLD		 20 // 20 * 100ms = 2.0 seconds
#define ADC_THROTTLE_MIN_VALUE_THRESHOLD		(uint8_t)(ADC_THROTTLE_MIN_VALUE + 5)

    static uint8_t ui8_throttle_check_counter;
	
	if ((ui8_throttle_feature_enabled)&&(ui8_optional_ADC_function == THROTTLE_CONTROL)) {
		if (ui8_throttle_check_counter < THROTTLE_CHECK_COUNTER_THRESHOLD) {
			ui8_throttle_check_counter++;
		
			if ((ui16_adc_throttle >> 2) > ADC_THROTTLE_MIN_VALUE_THRESHOLD) {
				ui8_m_system_state |= ERROR_THROTTLE;
			}
		}
	}
}


void ebike_control_lights(void)
{
#define DEFAULT_FLASH_ON_COUNTER_MAX      3
#define DEFAULT_FLASH_OFF_COUNTER_MAX     2
#define BRAKING_FLASH_ON_COUNTER_MAX      1
#define BRAKING_FLASH_OFF_COUNTER_MAX     1

    static uint8_t ui8_default_flash_state;
    static uint8_t ui8_default_flash_state_counter; // increments every function call -> 100 ms
    static uint8_t ui8_braking_flash_state;
    static uint8_t ui8_braking_flash_state_counter; // increments every function call -> 100 ms

    /****************************************************************************/

    // increment flash counters
    ++ui8_default_flash_state_counter;
    ++ui8_braking_flash_state_counter;

    /****************************************************************************/

    // set default flash state
    if ((ui8_default_flash_state) && (ui8_default_flash_state_counter > DEFAULT_FLASH_ON_COUNTER_MAX)) {
        // reset flash state counter
        ui8_default_flash_state_counter = 0;

        // toggle flash state
        ui8_default_flash_state = 0;
    }
	else if ((!ui8_default_flash_state) && (ui8_default_flash_state_counter > DEFAULT_FLASH_OFF_COUNTER_MAX)) {
        // reset flash state counter
        ui8_default_flash_state_counter = 0;

        // toggle flash state
        ui8_default_flash_state = 1;
    }

    /****************************************************************************/

    // set braking flash state
    if ((ui8_braking_flash_state) && (ui8_braking_flash_state_counter > BRAKING_FLASH_ON_COUNTER_MAX)) {
        // reset flash state counter
        ui8_braking_flash_state_counter = 0;

        // toggle flash state
        ui8_braking_flash_state = 0;
    }
	else if ((!ui8_braking_flash_state) && (ui8_braking_flash_state_counter > BRAKING_FLASH_OFF_COUNTER_MAX)) {
        // reset flash state counter
        ui8_braking_flash_state_counter = 0;

        // toggle flash state
        ui8_braking_flash_state = 1;
    }

    /****************************************************************************/

    // select lights configuration
    switch (ui8_lights_configuration) {
      case 0:
        // set lights
        lights_set_state(ui8_lights_state);
        break;
      case 1:
        // check lights state
        if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 2:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 3:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 4:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 5:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 6:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 7:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 8:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
	  default:
        // set lights
        lights_set_state(ui8_lights_state);
        break;
    }

    /*------------------------------------------------------------------------------------------------------------------

     NOTE: regarding the various light modes

     (0) lights ON when enabled
     (1) lights FLASHING when enabled

     (2) lights ON when enabled and BRAKE-FLASHING when braking
     (3) lights FLASHING when enabled and ON when braking
     (4) lights FLASHING when enabled and BRAKE-FLASHING when braking

     (5) lights ON when enabled, but ON when braking regardless if lights are enabled
     (6) lights ON when enabled, but BRAKE-FLASHING when braking regardless if lights are enabled

     (7) lights FLASHING when enabled, but ON when braking regardless if lights are enabled
     (8) lights FLASHING when enabled, but BRAKE-FLASHING when braking regardless if lights are enabled

     ------------------------------------------------------------------------------------------------------------------*/
}


void fillRxBuffer(void)
{
	// when there is a byte received and we are not yet processing the frame
	while ((XMC_USIC_CH_RXFIFO_IsEmpty(	CYBSP_DEBUG_UART_HW	) == false) && (ui8_received_package_flag == 0)){
		// get the byte
		uint8_t	ui8_byte_received = (uint8_t) XMC_USIC_CH_RXFIFO_GetData(CYBSP_DEBUG_UART_HW);
 		switch (ui8_state_machine) {
			case 0:
				if (ui8_byte_received == 0x59) { // see if we get start package byte
					ui8_rx_buffer[0] = ui8_byte_received;
					ui8_state_machine = 1;
				}
				else {
					ui8_state_machine = 0;
				}
				break;

			case 1:
				if (ui8_byte_received > (UART_NUMBER_DATA_BYTES_TO_RECEIVE - 2)) {
					ui8_state_machine = 0;
				}
				else {
					ui8_rx_buffer[1] = ui8_byte_received;
					ui8_rx_len = ui8_byte_received;
					ui8_state_machine = 2;
				}
				break;

			case 2:
				ui8_rx_buffer[ui8_rx_cnt + 2] = ui8_byte_received;
				++ui8_rx_cnt;

				if (ui8_rx_cnt >= ui8_rx_len) {
					ui8_rx_cnt = 0;
					ui8_state_machine = 0;
					ui8_received_package_flag = 1; // signal that we have a full package to be processed
				}
				break;

			default:
				break;
		}
	}
}

static void communications_controller(void)
{
	uint8_t ui8_frame_type_to_send = 0;
	uint8_t ui8_len;

	if (ui8_received_package_flag) {
		// just to make easy next calculations
		ui16_crc_rx = 0xffff;
		ui8_len = ui8_rx_buffer[1];
		for (ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
			crc16(ui8_rx_buffer[ui8_i], &ui16_crc_rx);
		}

		// if CRC is correct read the package
		if (((((uint16_t) ui8_rx_buffer[ui8_len + 1]) << 8) +
           ((uint16_t) ui8_rx_buffer[ui8_len])) == ui16_crc_rx) {
			ui8_comm_error_counter = 0;

			if (ui8_m_motor_init_state == MOTOR_INIT_STATE_RESET) {
				ui8_m_motor_init_state = MOTOR_INIT_STATE_NO_INIT;
			}
			ui8_frame_type_to_send = ui8_rx_buffer[2];
			communications_process_packages(ui8_frame_type_to_send);
		}
		else {
			ui8_received_package_flag = 0;
			ui8_comm_error_counter++;
		}
	}
	else {
		ui8_comm_error_counter++;
	}

	// check for communications fail or display master fail
	// can't fail more then 1000ms ??? 20 * 50ms
	if (ui8_comm_error_counter > 30) {
		motor_disable_pwm();
		ui8_motor_enabled = 0;
		ui8_m_system_state |= ERROR_FATAL; // Comms failed
	}

	if (ui8_m_motor_init_state == MOTOR_INIT_STATE_RESET) {
		communications_process_packages(COMM_FRAME_TYPE_ALIVE); 
	}
}


static void communications_process_packages(uint8_t ui8_frame_type)
{
	uint8_t ui8_temp;
	uint16_t ui16_temp;
	//uint32_t ui32_temp;
	uint8_t ui8_len = 3; // 3 bytes: 1 type of frame + 2 CRC bytes

	// start up byte
	ui8_tx_buffer[0] = 0x43;
	ui8_tx_buffer[2] = ui8_frame_type;

	// prepare payload
	switch (ui8_frame_type) {
	  // periodic data
	  case COMM_FRAME_TYPE_PERIODIC:
		// display will send periodic command after motor init ok, now reset so the state machine will be ready for next time
		ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
	  
		//m_config_vars.ui16_assist_level_factor_x1000 = (((uint16_t) ui8_rx_buffer[4]) << 8) + ((uint16_t) ui8_rx_buffer[3]);
		// riding mode parameter
		ui8_riding_mode_parameter = ui8_rx_buffer[3];
		
		// hybrid torque parameter
		ui8_hybrid_torque_parameter = ui8_rx_buffer[4];
		
		ui8_temp = ui8_rx_buffer[5];
		// lights state
		ui8_lights_state = ui8_temp & 1;
		// walk assist
		uint8_t ui8_walk_assist = (ui8_temp & 2) >> 1;
		// assist level flag
		ui8_assist_level_flag = (ui8_temp & 4) >> 2;
		// cruise enabled
		uint8_t ui8_cruise_enabled = (ui8_temp & 8) >> 3;
		// startup assist
		ui8_startup_assist_flag = (ui8_temp & 16) >> 4;
		// throttle enabled
		ui8_throttle_feature_enabled = (ui8_temp & 32) >> 5;
		// throttle legal
		ui8_throttle_legal = (ui8_temp & 64) >> 6;
		// cruise legal
		ui8_cruise_legal = (ui8_temp & 128) >> 7;
		
		// battery max power target
		// (no power clamp here: removed by Ivan in 37bca85 — the 23 A battery ceiling at
		// ADC_10_BIT_BATTERY_CURRENT_MAX binds independently below and per control cycle;
		// upstream re-added a 1200 W clamp in b644c4b, re-removed 2026-08-23)
		ui8_target_battery_max_power_div25 = ui8_rx_buffer[6];

		// calculate max battery current in ADC steps
		// from the received battery current limit & power limit
		// (also when the filtered pack voltage has moved > 1 V since the last conversion: converted once, the
		// watt limit stayed a fixed current cap all ride - e.g. 1000 W at 54.6 V = 18.3 A, only 805 W at 44 V.
		// On a voltage move only the battery cap and the overcurrent threshold follow; the phase max stays
		// scaled from the cap at configuration time, as the power-task design of record requires)
		uint8_t ui8_power_limit_configured = (ui8_target_battery_max_power_div25 != ui8_target_battery_max_power_div25_temp);
		if ((ui8_power_limit_configured)
				|| (ui16_battery_voltage_filtered_x1000 > ui16_battery_voltage_x1000_at_power_max + 1000U)
				|| (ui16_battery_voltage_filtered_x1000 + 1000U < ui16_battery_voltage_x1000_at_power_max)) {
			ui8_target_battery_max_power_div25_temp = ui8_target_battery_max_power_div25;
			ui16_battery_voltage_x1000_at_power_max = ui16_battery_voltage_filtered_x1000;
			
			// Clamp both operands to the hardware limit BEFORE narrowing to uint8
			// (post-commit review 2026-08-23, findings 1+2). temp_1 reaches 256 at a
			// (mis)configured 41 A (4100/16) — unguarded it wraps to 0 = no assist;
			// clamping to 255 instead (first attempt in 141631d) let
			// ui8_adc_battery_overcurrent = max + 50 wrap a uint8 and latch
			// ERROR_BATTERY_OVERCURRENT at ~0.3 A. temp_2 reaches ~295 at 1200 W on a
			// sagged ~25 V pack — unguarded it truncates to 39 steps ≈ 6 A. With both
			// clamped to the firmware's ceiling, the stored max can never exceed it and the
			// overcurrent threshold tops out at 193. (That ceiling was ADC_10_BIT_BATTERY_CURRENT_MAX,
			// 143 steps, when this was written; it is BATTERY_CURRENT_MAX_STEPS, 149, since M10.)
			// M10 (2026-12-04, battery_scale.h): the amps are real amps now - steps = amps x 27 / (0.16 x 25),
			// ceiling 149 steps (22.0 A real); the overcurrent threshold is the limit + 50, at most 193.
			// The *_nominal values are the same limits converted the old way (0.16 A per step, ceiling
			// 143): the phase-current limit below is still derived from them, so it does not move.
			uint32_t ui32_battery_current_limit_x100 = (uint32_t) ui8_battery_current_max * 100U;
			uint32_t ui32_adc_battery_current_max_temp_1 = battery_amps_x100_to_steps(ui32_battery_current_limit_x100);
			if (ui32_adc_battery_current_max_temp_1 > BATTERY_CURRENT_MAX_STEPS) {
				ui32_adc_battery_current_max_temp_1 = BATTERY_CURRENT_MAX_STEPS;
			}
			uint8_t ui8_adc_battery_current_max_temp_1 = (uint8_t) ui32_adc_battery_current_max_temp_1;
			uint32_t ui32_nominal_1 = battery_amps_x100_to_steps_nominal(ui32_battery_current_limit_x100);
			if (ui32_nominal_1 > BATTERY_CURRENT_MAX_STEPS_NOMINAL) ui32_nominal_1 = BATTERY_CURRENT_MAX_STEPS_NOMINAL;

			// calculate max battery current in ADC steps from the received power limit
			uint32_t ui32_battery_current_max_x100 = ((uint32_t) ui8_target_battery_max_power_div25 * 2500000)
					/ ui16_battery_voltage_filtered_x1000;
			uint32_t ui32_adc_battery_current_max_temp_2 = battery_amps_x100_to_steps(ui32_battery_current_max_x100);
			if (ui32_adc_battery_current_max_temp_2 > BATTERY_CURRENT_MAX_STEPS) {
				ui32_adc_battery_current_max_temp_2 = BATTERY_CURRENT_MAX_STEPS;
			}
			uint8_t ui8_adc_battery_current_max_temp_2 = (uint8_t) ui32_adc_battery_current_max_temp_2;
			uint32_t ui32_nominal_2 = battery_amps_x100_to_steps_nominal(ui32_battery_current_max_x100);
			if (ui32_nominal_2 > BATTERY_CURRENT_MAX_STEPS_NOMINAL) ui32_nominal_2 = BATTERY_CURRENT_MAX_STEPS_NOMINAL;

			// set max battery current
			ui8_adc_battery_current_max = ui8_min(ui8_adc_battery_current_max_temp_1, ui8_adc_battery_current_max_temp_2);
			
			// set max motor phase current (from the limit converted the old way: unchanged by M10)
			if (ui8_power_limit_configured) {
				ui16_temp = (uint16_t)(((ui32_nominal_1 < ui32_nominal_2) ? ui32_nominal_1 : ui32_nominal_2) * ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX);
				ui16_adc_motor_phase_current_max = (ui16_temp / ADC_10_BIT_BATTERY_CURRENT_MAX);
				// limit max motor phase current if higher than configured hardware limit (safety)
				if (ui16_adc_motor_phase_current_max > ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX) {
					ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
				}
			}
			// set limit battery overcurrent
			ui8_adc_battery_overcurrent = (uint8_t) battery_overcurrent_steps(ui8_adc_battery_current_max, ADC_10_BIT_BATTERY_EXTRACURRENT);
		}
		
		// walk assist parameter
		ui8_walk_assist_parameter = ui8_rx_buffer[7];
		
		// --- riding-mode decision begin --- (tools/lube_sim: the M30 test compiles this block verbatim)
		// riding mode
		uint8_t ui8_walk_running = (ui8_walk_assist)&&(ui16_wheel_speed_x10 < WALK_ASSIST_THRESHOLD_SPEED_X10);
		// chain-lube mode (v2, 2026-09-19): rx[8] == 9 is the display's lube request, never
		// a riding mode of its own — latch / frame-level unlocks first, then the latched
		// state is the first arm of the decision below. While the request is on the wire
		// without a latch (refused, or after any stop) the last normal rx[8] applies
		// (ui8_riding_mode_normal, tracked in chain_lube_frame_update()), so every stop
		// hands control back to normal riding
		chain_lube_frame_update(ui8_rx_buffer[8], ui8_walk_assist, ui8_walk_running);
		if (ui8_chain_lube_latched) {
			ui8_riding_mode = CHAIN_LUBE_MODE;
		}
		else if (ui8_walk_running) {
			// enable walk assist depending on speed
			ui8_riding_mode = WALK_ASSIST_MODE;
		}
		else if ((ui8_cruise_enabled)&& (ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)) {
			if (((ui8_cruise_legal)&&(ui8_pedal_cadence_RPM))||(!ui8_cruise_legal)) {
				// enable cruise function depending on speed
				ui8_riding_mode = CRUISE_MODE;
			}
			else {
				// legal cruise needs pedalling: without this, a cruise already engaged kept driving after the pedals stopped
				ui8_riding_mode = ui8_riding_mode_normal;
			}
		}
		else {
			ui8_riding_mode = ui8_riding_mode_normal;
		}
		// --- riding-mode decision end ---
		if (!ui8_walk_assist) {
			// sync wheel tick snapshot so re-entry doesn't see a stale "new pulse"
			ui32_walk_assist_last_wheel_ticks = ui32_wheel_speed_sensor_ticks_total;
		}
		// wheel max speed
		ui8_wheel_speed_max = ui8_rx_buffer[9];

		// optional ADC function, temperature sensor or throttle or not in use
		ui8_optional_ADC_function = ui8_rx_buffer[10];
		
		// virtual throttle
		ui8_throttle_virtual = ui8_rx_buffer[11];

		// UI v2 contract (2026-08-23): appended byte [13] = live debug-telemetry selector,
		// same values as config [81]. Present only when the display sends len >= 14 (frame
		// grew 15 -> 16 bytes); old displays send len 13 forever and config [81] keeps
		// ruling. Kills the ~1 s PWM cut a config-frame mode switch costs.
		if (ui8_rx_buffer[1] >= 14) {
			ui8_lead_angle_to_display = ui8_rx_buffer[13];
		}

		///////////////////////////////////////////////////////////////////////////////////////
		
		// --- reply-frame begin --- (tools/diag: the M30 frame test compiles this block verbatim)
		// now send data back
		// ADC 10 bits battery voltage
		ui8_tx_buffer[3] = (ui16_adc_battery_voltage_filtered & 0xff);
		ui8_tx_buffer[4] = ((uint8_t) (ui16_adc_battery_voltage_filtered >> 4)) & 0x30;

		// send battery_current_x5
		ui8_tx_buffer[5] = ui8_battery_current_filtered_x5;

		// wheel speed
		ui8_tx_buffer[6] = (uint8_t) (ui16_wheel_speed_x10 & 0xff);
		ui8_tx_buffer[7] = ((uint8_t) (ui16_wheel_speed_x10 >> 8)) & 0x07;
		// M30 (M24 trimmed): REG / R_ON in tx[4] bits 0-2, TRIPS in tx[7] bits 3-5 (the contract's table; 0 in every
		// image without the regulator)
		{
			uint8_t ui8_st = (uint8_t) foc_tx_status();
			ui8_tx_buffer[4] |= ui8_st & 0x07;
			ui8_tx_buffer[7] |= ui8_st & 0x38;
		}

		// brake state
		ui8_tx_buffer[8] = (ui8_brake_state & 1);
		// add the hall sensors state, that should be 3 bits only, value from 0 to 7
		ui8_tx_buffer[8] |= (ui8_hall_sensors_state << 1);
		ui8_tx_buffer[8] |= ((ui8_speed_limit_high_exceeded & 1) << 4);
		ui8_tx_buffer[8] |= ((ui8_voltage_cut_off_flag & 1) << 5);
		ui8_tx_buffer[8] |= ((ui8_voltage_shutdown_flag & 1) << 6);
		// ui8_tx_buffer[8] |= ((available & 1) << 7);

		// raw P2.5 ADC (the throttle pin; the sensor in temperature mode), read here so it is live in every
		// state. Same register and scaling as apply_throttle()'s read, which keeps its own gated copy
		// ui16_adc_throttle - change both together
		ui8_tx_buffer[9] = (uint8_t)((XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_POT_RESULT_REG ) & 0x0FFF) >> 4);
		// adjusted throttle value or temperature limit depending on user setup
		if (ui8_optional_ADC_function == TEMPERATURE_CONTROL) {
			// temperature value
			ui8_tx_buffer[10] = (uint8_t) (ui16_motor_temperature_filtered_x10 / 10);
		}
		else {
			// throttle value with offset removed and mapped to 255
			ui8_tx_buffer[10] = ui8_throttle_adc_in;
		}
		
		// ADC torque_sensor // changed by ms to use filtered value
		ui8_tx_buffer[11] = (uint8_t) (ui16_adc_torque_filtered & 0xff);
		// ADC torque_sensor (higher bits), this bits are shared with wheel speed bits
		ui8_tx_buffer[7] |= (uint8_t) ((ui16_adc_torque_filtered & 0x300) >> 2); //xx00 0000

		// pedal torque delta no boost
		ui8_tx_buffer[12] = (uint8_t) (ui16_adc_pedal_torque_delta_no_boost & 0xff);
		ui8_tx_buffer[13] = (uint8_t) (ui16_adc_pedal_torque_delta_no_boost >> 8);
		// --- reply-frame end ---
		
		// PAS cadence
		ui8_tx_buffer[14] = ui8_pedal_cadence_RPM;
		
		// PWM duty_cycle
		// convert duty-cycle to 0 - 100 %
		ui16_temp = (uint16_t) (ui16_g_duty_cycle >> 8); // avoid exceeding max in next line
		ui16_temp = (ui16_temp * 100) / ui8_pwm_duty_cycle_max;
		ui8_tx_buffer[15] = (uint8_t) ui16_temp;
		
		// motor speed in ERPS 
		ui8_tx_buffer[16] = (uint8_t) (ui16_motor_speed_erps & 0xff);
		ui8_tx_buffer[17] = (uint8_t) (ui16_motor_speed_erps >> 8);
		
		// FOC angle
		//ui8_tx_buffer[18] = (uint8_t)(ui16_lead_total_q8_8 >> 8);
		// modified by mstrens to allow to select the lead angle to display
		//ui8_lead_angle_to_display = 0; // select the lead angle to transmit to the display
                                       // 10 = total lead angle, 
									   // 11 =  part of base lead angle depending on rpm
									   // 12 =  part of base lead angle depending on current
									   // 13 = base lead angle (sum of 2 parts)
									   // 14 = correction based on Id
									   // 15 = field weakening offset (raw unsigned, 1/16° per count)
			uint8_t ui8_lead_angle_temp = 0;
			switch (ui8_lead_angle_to_display) {
			case 11:
				ui8_lead_angle_temp = (int16_t)(ui16_lead_base_rpm_q8_8 >> 8);
				break;
			case 12:
				ui8_lead_angle_temp = (int16_t)(ui16_lead_base_current_q8_8 >> 8);
				break;
			case 13:
				ui8_lead_angle_temp = (int16_t)(ui16_lead_base_total_q8_8 >> 8);
				break;
			case 14:
				ui8_lead_angle_temp = (uint8_t)(ui16_lead_corr_q8_8 >> 8);
				break;
			case 15:
				// FW lead offset, contract 2026-08-26 (display renders raw: no -128,
				// no x14/10): exact 1/16° per count — the offset is q8_8 with
				// 360° = 65536, so deg x 16 = q8_8 x 45 >> 9 (65536 x 45 / 360 = 8192
				// exactly); range 0..159 for the 0-10° offset. Written to the buffer
				// directly because values 128..159 would be mangled by the
				// negative-value encode below.
				ui8_tx_buffer[18] = (uint8_t)((fw_lead_offset_q8_8 * 45) >> 9);
				break;
			default :
				ui8_lead_angle_temp = (uint8_t)(ui16_lead_total_q8_8 >> 8);
				break;		
		}
		if (ui8_lead_angle_to_display == 15) {
			// tx[18] already written raw in the case above
		} else if (ui8_lead_angle_temp < 128) {
			ui8_tx_buffer[18] = ui8_lead_angle_temp;  // use when positive displayed values will be 0, 1, 2, 4, 5, 7
		} else {
			// Display apply a ratio *14/10; it can't display more than 255 (uint8) ,nor negative figures.
			// here we want that e.g. 255 (=-1,4°) becomes 201, 254 (-2,8°) becomes 203 ; 253=>204, ...; so the 2 of 2xx replaces the sign
			// so negative values will becomes 201, 203, 204, 205, 207
			ui8_tx_buffer[18] = (2000U/14 + 1 + 256U) - ui8_lead_angle_temp; 
		}

		// system state
		ui8_tx_buffer[19] = ui8_m_system_state;

		// send motor_current_x5
		ui8_tx_buffer[20] = ui8_motor_current_filtered_x5;
		
		// wheel_speed_sensor_tick_counter
		ui8_tx_buffer[21] = (uint8_t) (ui32_wheel_speed_sensor_ticks_total & 0xff);
		ui8_tx_buffer[22] = (uint8_t) ((ui32_wheel_speed_sensor_ticks_total >> 8) & 0xff);
		ui8_tx_buffer[23] = (uint8_t) ((ui32_wheel_speed_sensor_ticks_total >> 16) & 0xff);

		// UI v2 contract (2026-08-23, specs/display-motor-contract.md "UI v2 wire additions"):
		// tx[24] = active battery-current limit x5 (0.2 A/LSB) — the binding value after the
		// limit chain above (min of configured amps and power-limit-derived current), clamped
		// with the hardware limit because the safety clamp in ebike_control_motor() only runs
		// while the motor may run (not while braking/level-0/error) — the advertised limit
		// must never exceed the enforced one (pre-flash review 2026-08-23, finding 2)
		{
			uint8_t ui8_adc_limit = ui8_adc_battery_current_max;
			if (ui8_adc_limit > BATTERY_CURRENT_MAX_STEPS) {
				ui8_adc_limit = BATTERY_CURRENT_MAX_STEPS;
			}
			ui8_tx_buffer[24] = (uint8_t) battery_steps_to_amps_x5(ui8_adc_limit);    // real amps (battery_scale.h)
		}

		// tx[25] = honest motor current x5 (0.2 A/LSB) — |Iq| measured in the FOC IRQ, not
		// the Ibatt/duty estimate of tx[20]; saturate 255 = ">= 51 A", 0 while PWM is off.
		// Computed in the 25 ms loop from the same |Iq| snapshot as the stress index tx[26]
		ui8_tx_buffer[25] = ui8_motor_iq_current_x5;

		// UI v2 contract (2026-08-23): tx[26] = stress index 0-100 %, 255 = not computed
		// (was: raw ADC battery current, redundant Technical-menu diag)
		ui8_tx_buffer[26] = ui8_motor_stress_index;
	  
		ui8_len += 24;
		break;

	  // set configurations
	  case COMM_FRAME_TYPE_CONFIGURATIONS:
		// disable the motor to avoid a quick of the motor while configurations are changed
		// disable the motor, lets hope this is safe to do here, in this way
		// the motor should be enabled again on the ebike_control_motor()
		motor_disable_pwm();
		ui8_motor_enabled = 0;
		ui8_m_system_state |= ERROR_NOT_INIT;
		ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_START_DELAY;
		ui8_m_motor_init_status = MOTOR_INIT_STATUS_GOT_CONFIG;

		// battery low voltage cut-off x10
		ui16_battery_low_voltage_cut_off_x10 = (((uint16_t) ui8_rx_buffer[4]) << 8) + ((uint16_t) ui8_rx_buffer[3]);

		// set low voltage cutoff (10 bit)
		ui16_adc_voltage_cut_off = (ui16_battery_low_voltage_cut_off_x10 * 100U) / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
		
		// set low voltage shutdown (10 bit)
		ui16_adc_voltage_shutdown = ui16_adc_voltage_cut_off - DIFFERENCE_CUT_OFF_SHUTDOWN_10_BIT;
		
		// wheel perimeter
		ui16_wheel_perimeter = (((uint16_t) ui8_rx_buffer[6]) << 8) + ((uint16_t) ui8_rx_buffer[5]);

		// battery max current
		//ebike_app_set_battery_max_current(ui8_rx_buffer[7]);
		ui8_battery_current_max = ui8_rx_buffer[7];
		ui8_target_battery_max_power_div25_temp = 0;

		ui8_temp = ui8_rx_buffer[8];
#if !DIAG_STAND_LEAN
		ui8_startup_boost_enabled = ui8_temp & 1;
		ui8_startup_boost_at_zero = (ui8_temp & 2) >> 1;
#endif
		ui8_smooth_start_enabled = (ui8_temp & 4) >> 2;
		ui8_torque_sensor_calibration_enabled = (ui8_temp & 8) >> 3;
		ui8_assist_with_error_enabled = (ui8_temp & 16) >> 4;
		ui8_assist_without_pedal_rotation_enabled = (ui8_temp & 32) >> 5;
		uint8_t ui8_motor_type = (ui8_temp & 64) >> 6;
		ui8_eMTB_based_on_power = (ui8_temp & 128) >> 7;
		
		//ui8_motor_inductance_x1048576
		// motor inductance & cruise pid parameter
		/* mstrens not used anymore due to optimised lead angle
		if (ui8_motor_type == 0) {
			// 48 V motor
			ui8_foc_angle_multiplicator = FOC_ANGLE_MULTIPLIER; // mstrens : for TSDZ8, we do not take care of the motor type
		}
		else {
			// 36 V motor
			ui8_foc_angle_multiplicator = FOC_ANGLE_MULTIPLIER; // mstrens : for TSDZ8, we do not take care of the motor type
		}
		*/
		// startup boost
#if !DIAG_STAND_LEAN
		// the table's start value and step (M23 item 1: the rest is computed on demand, startup_boost_factor())
		ui16_startup_boost_factor_0 = (uint16_t) ui8_rx_buffer[10] << 1;
		ui8_startup_boost_cadence_step = ui8_rx_buffer[11];
#endif

		// motor over temperature min value limit and throttle min
		ui8_motor_temperature_min_value_to_limit = ui8_rx_buffer[12];
		ui8_throttle_min = ui8_rx_buffer[12]; // added by mstrens
		// motor over temperature max value limit and throttle max
		ui8_motor_temperature_max_value_to_limit = ui8_rx_buffer[13];
		ui8_throttle_max = ui8_rx_buffer[13]; // added by mstrens
		
		// motor acceleration adjustment
		uint8_t ui8_motor_acceleration_adjustment = ui8_rx_buffer[14];
	  
		// set duty cycle ramp up inverse step default
		ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8((uint8_t)ui8_motor_acceleration_adjustment,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
		
		// received target speed for cruise
		//ui16_wheel_speed_target_received_x10 = (uint16_t) (ui8_rx_buffer[15] * 10);
		// motor deceleration adjustment
		uint8_t ui8_motor_deceleration_adjustment = ui8_rx_buffer[15];
	  
		// set duty cycle ramp down inverse step default
		ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8((uint8_t)ui8_motor_deceleration_adjustment,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
		
		// Torque ADC offset adjustment (0 / 34)
		ui8_adc_pedal_torque_offset_adj = ui8_rx_buffer[50];
		
		// Torque ADC range adjustment (0 / 40)
		ui8_adc_pedal_torque_range_adj = ui8_rx_buffer[51];
		
		// Torque ADC angle adjustment (0 / 40)
		ui8_adc_pedal_torque_angle_adj = ui8_rx_buffer[52];
		
		// Parameters for torque ADC offset adjustment
		ui8_adc_torque_calibration_offset = ui8_rx_buffer[53];
		ui8_adc_torque_middle_offset_adj = ui8_rx_buffer[54];
		
		// Torque ADC delta adjustment
		ui8_adc_pedal_torque_delta_adj = (ui8_adc_torque_middle_offset_adj * 2) - ui8_adc_torque_calibration_offset - ui8_adc_pedal_torque_offset_adj;
		
		// Smooth start counter set
		ui8_temp = ui8_rx_buffer[55];
		ui8_smooth_start_counter_set = map_ui8((uint8_t)ui8_temp,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) 255,
                (uint8_t) SMOOTH_START_RAMP_MIN);
		
		// overcurrent check delay 
		ui8_battery_overcurrent_delay = ui8_rx_buffer[57];
		
		// for old display version
		uint8_t ui8_display_eeprom_version = ui8_rx_buffer[56];
		if (ui8_display_eeprom_version < 0x50) {
			ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
			ui8_battery_overcurrent_delay = 2; // * 25ms
		}
		
		// pedal torque adc offset min, max, for check calibration
		ui16_adc_pedal_torque_offset_set = (((uint16_t) ui8_rx_buffer[77]) << 8) + ((uint16_t) ui8_rx_buffer[76]);
		ui16_adc_pedal_torque_offset_min = ui16_adc_pedal_torque_offset_set - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
		ui16_adc_pedal_torque_offset_max = ui16_adc_pedal_torque_offset_set ; // mstrens :  in new logic offset_init may not exceed offset_set

		// pedal torque range (Right ADC8 - Right ADC1, weight=max)
		ui16_adc_pedal_torque_range = (((uint16_t) ui8_rx_buffer[79]) << 8) + ((uint16_t) ui8_rx_buffer[78]);
		ui16_adc_pedal_torque_range_ingrease_x100 = (ADC_TORQUE_SENSOR_RANGE_TARGET * 50) / ui16_adc_pedal_torque_range; //  / 2 * 100
		
		// pedal torque range target max
		//ui16_adc_pedal_torque_range_target_max = (ADC_TORQUE_SENSOR_RANGE_TARGET_MIN
		//	* (100 + ui8_adc_pedal_torque_range_adj)) / 100;

		ui8_temp = ui8_rx_buffer[80];
		//uint8_t ui8_pedal_cadence_fast_stop = ui8_temp & 1; // not used
		ui8_field_weakening_feature_enabled = (ui8_temp & 2) >> 1;
		ui8_coaster_brake_enabled = (ui8_temp & 4) >> 2;
		// free for future use

		// if coast brake enabled, smooth srart min/default
		if (ui8_coaster_brake_enabled) {
			if (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT) {
				ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
			}
		}
		ui8_smooth_start_counter_set_temp = ui8_smooth_start_counter_set;
		
		// coast brake threshold
		//ui8_coaster_brake_torque_threshold = ui8_rx_buffer[81];
		// modified by mstrens to allow to change foc calculation
		//ui8_foc_angle_multiplicator = ui8_rx_buffer[81]; // not used anymore with optimised lead angle in systick.c
		// modified by mstrens to select the lead angle to display
		ui8_lead_angle_to_display = ui8_rx_buffer[81]; // select the lead angle to transmit to the display
                                       // 10 = total lead angle, 
									   // 11 =  part of base lead angle depending on rpm
									   // 12 =  part of base lead angle depending on current
									   // 13 = base lead angle (sum of 2 parts)
									   // 14 = correction based on Id 

		

		//ui8_m_adc_lights_current_offset = (uint16_t) ui8_rx_buffer[82];
		// lights configuration
		ui8_lights_configuration = ui8_rx_buffer[82];
	  
		// torque sensor filter value
		//m_config_vars.ui8_torque_sensor_filter = ui8_rx_buffer[83];
		// torque sensor adc step (default 67) calibration disabled
		// torque sensor adc step (default 34) calibration enabled
		ui8_pedal_torque_per_10_bit_ADC_step_x100 = ui8_rx_buffer[83];

		// torque sensor ADC threshold
		if (ui8_assist_without_pedal_rotation_enabled) {
			ui8_assist_without_pedal_rotation_threshold = ui8_rx_buffer[84];
			if (ui8_assist_without_pedal_rotation_threshold > 100)
				{ ui8_assist_without_pedal_rotation_threshold = 100; }
		}
		else {
			ui8_assist_without_pedal_rotation_threshold = 0;
		}
		break;

      // firmware version
      case COMM_FRAME_TYPE_FIRMWARE_VERSION:
#if DIAG_BUILD
		diag_seq_reset(); // the display sends this at every start: its DIAG seq restarts
#endif
		ui8_tx_buffer[3] = ui8_m_system_state;
		ui8_tx_buffer[4] = 0;
		ui8_tx_buffer[5] = 21;
		ui8_tx_buffer[6] = 61; // 0.21.60 = UI v2 contract: tx[24-26] reclaim + rx[13] selector
		                       // (display gates the new byte meanings on patch >= 60);
		                       // 0.21.61 = chain-lube v2 (2026-09-19): rx[8] = 9 understood as the
		                       // lube request (display gates sending it on patch >= 61)
		ui8_len += 4;
		break;

      case COMM_FRAME_TYPE_ALIVE:
		// nothing to add
		break;

      case COMM_FRAME_TYPE_STATUS:
		ui8_tx_buffer[3] = ui8_m_motor_init_status;
		ui8_len += 1;
		break;

#if DIAG_BUILD
      case COMM_FRAME_TYPE_DIAG:
		ui8_len += diag_frame(&ui8_rx_buffer[3], ui8_rx_buffer[1], &ui8_tx_buffer[3]);
		break;
#endif

      default:
		break;
	}

	// --- reply-crc begin --- (tools/diag: the M30 frame test compiles this block verbatim)
	ui8_tx_buffer[1] = ui8_len;

	// prepare crc of the package
	ui16_crc_tx = 0xffff;
	for (ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
		crc16(ui8_tx_buffer[ui8_i], &ui16_crc_tx);
	}
	ui8_tx_buffer[ui8_len] = (uint8_t) (ui16_crc_tx & 0xff);
	ui8_tx_buffer[ui8_len + 1] = (uint8_t) (ui16_crc_tx >> 8) & 0xff;
	// --- reply-crc end ---

	ui8_m_tx_buffer_index = 0;
	// start transmition
	// send the buffer on uart
	if ((30 - XMC_USIC_CH_TXFIFO_GetLevel(CYBSP_DEBUG_UART_HW) ) >= (ui8_len + 2)){ // check if there is enough free space in Txfifo
		for(uint8_t i = 0; i < (ui8_len + 2); i++)  {
			XMC_USIC_CH_TXFIFO_PutData(CYBSP_DEBUG_UART_HW, (uint16_t) ui8_tx_buffer[i]);
			//XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW , ui8_tx_buffer[i]);
		}
	}	 

	// get ready to get next package
	ui8_received_package_flag = 0;
}



/*
// ********************* init  used only in VLCD5 version *****************************
void ebike_app_init(void)
{
	// minimum value for these displays
	if ((m_config.enable_vlcd6) || (m_config.enablec850) ){//#if ENABLE_VLCD6 || ENABLE_850C
		if (ui8_delay_display_function < 70) {
			ui8_delay_display_function = 70;
		}
	}
	
	// set low voltage cutoff (16 bit) ; 39V => 390*100/87= 448adcfor 48V battery
	ui16_adc_voltage_cut_off = ((uint32_t) m_configuration_variables.ui16_battery_low_voltage_cut_off_x10 * 100U) /
		 BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
	
	// check if assist without pedal rotation threshold is valid (safety)
	if (ui8_assist_without_pedal_rotation_threshold > 100) {
		ui8_assist_without_pedal_rotation_threshold = 100;
	}
	// set duty cycle ramp up inverse step default
	ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8((uint8_t) m_config.motor_acceleration, //35
				(uint8_t) 0,
				(uint8_t) 100,
				(uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT, //194
				(uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN); //24
	
	// set duty cycle ramp down inverse step default
	ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8((uint8_t) m_config.motor_deceleration, // 35
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,    // 73
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);       // 9
	
	// Smooth start counter set ; counter is e.g. about 160
	ui8_smooth_start_counter_set = map_ui8((uint8_t) m_config.smooth_start_set_percent, //35
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) 255,
                (uint8_t) SMOOTH_START_RAMP_MIN);                             //30
	
	// set pedal torque per 10_bit DC_step x100 advanced (calibrated) or default(not calibrated)
	ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_DEFAULT] = m_config.pedal_torque_per_10_bit_adc_step_x100; // PEDAL_TORQUE_PER_10_BIT_ADC_STEP_X100; // 67
	if (ui8_torque_sensor_calibrated) {
		ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_ADVANCED] = m_config.pedal_torque_per_10_bit_adc_step_adv_x100;//  PEDAL_TORQUE_PER_10_BIT_ADC_STEP_ADV_X100; //34
	}
	else {
		ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_ADVANCED] = m_config.pedal_torque_per_10_bit_adc_step_x100;//  PEDAL_TORQUE_PER_10_BIT_ADC_STEP_X100;
	}
	
	// parameters status on startup
	// set parameters on startup                         Currently m_configuration_variables are taken from eeprom.c (to be changed later on)
	ui8_display_function_status[0][OFF] = m_configuration_variables.ui8_set_parameter_enabled;
	// auto display data on startup
	ui8_display_function_status[1][OFF] = m_configuration_variables.ui8_auto_display_data_enabled;
	// street mode on startup
	ui8_display_function_status[0][ECO] = m_configuration_variables.ui8_street_mode_enabled;
	// startup boost on startup
	ui8_display_function_status[1][ECO] = m_configuration_variables.ui8_startup_boost_enabled;
	// torque sensor adv on startup
	ui8_display_function_status[2][ECO] = m_configuration_variables.ui8_torque_sensor_adv_enabled;
	// assist without pedal rotation on startup
	ui8_display_function_status[1][TURBO] = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
	// system error enabled on startup
	ui8_display_function_status[2][TURBO] = m_configuration_variables.ui8_assist_with_error_enabled;
	// riding mode on startup
	ui8_display_riding_mode = m_configuration_variables.ui8_riding_mode;
	// lights configuration on startup
	ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
	
	// percentage remaining battery capacity x10 at power on
	ui16_battery_SOC_percentage_x10 = ((uint16_t) m_configuration_variables.ui8_battery_SOC_percentage_8b) << 2;
		 
	// battery SOC checked at power on
	if (ui16_battery_SOC_percentage_x10) {
		// calculate watt-hours x10 at power on
		ui32_wh_x10_offset = ((uint32_t)(1000 - ui16_battery_SOC_percentage_x10) * ui16_actual_battery_capacity) / 100;
		
		ui8_battery_SOC_init_flag = 1;
	}

	// make startup boost array This array start with a high value and decrease gradually
	ui16_startup_boost_factor_array[0] = m_config.startup_boost_torque_factor; //  STARTUP_BOOST_TORQUE_FACTOR; //300
	uint8_t ui8_i;
	for (ui8_i = 1; ui8_i < 120; ui8_i++)
	{
		uint16_t ui16_temp = (ui16_startup_boost_factor_array[ui8_i - 1] * m_config.startup_boost_cadence_step) >> 8;//delta*20/256   Sbased on TARTUP_BOOST_CADENCE_STEP
		ui16_startup_boost_factor_array[ui8_i] = ui16_startup_boost_factor_array[ui8_i - 1] - ui16_temp;
	}
	
	// enable data displayed on startup
	//#if DATA_DISPLAY_ON_STARTUP
	if (m_config.data_display_on_startup) {
		ui8_display_data_enabled = 1;
	}	
	

	// calculate max adc battery current from the received battery current limit // 13*100/16 = 81
	ui8_adc_battery_current_max_temp_1 = (uint8_t)((uint16_t)(m_configuration_variables.ui8_battery_current_max * 100U) 
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100); //16 means 0,16A per adc step (so for TSDZ2 it was 13 * 100 /16 = 81 adc steps)

	// calculate the max adc battery power from the power limit received in offroad mode // 500 *100*1000/16
	ui32_adc_battery_power_max_x1000_array[OFFROAD_MODE] = (uint32_t)((uint32_t) m_config.target_max_battery_power * 100U * 1000U) //   TARGET_MAX_BATTERY_POWER
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100; //16 means 0,16A per adc step
	
	// calculate the max adc battery power from the received power limit in street mode
	ui32_adc_battery_power_max_x1000_array[STREET_MODE] = (uint32_t)((uint32_t) m_config.street_mode_power_limit * 100U * 1000U) //  STREET_MODE_POWER_LIMIT
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100; //16
	
	// set max motor phase current // used in motor.c to perform some checks // 
	uint16_t ui16_temp = ui8_adc_battery_current_max_temp_1 * ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;//187 (if 30A); temp = 81*187 = 15147
	ui8_adc_motor_phase_current_max = (uint8_t)(ui16_temp / ADC_10_BIT_BATTERY_CURRENT_MAX); //112 (if 18A) so 15147/112 = 135 for TSDZ2
	// limit max motor phase current if higher than configured hardware limit (safety)
	if (ui8_adc_motor_phase_current_max > ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX) { //187
		ui8_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;  //187
	}
}
*/

#if DIAG_BUILD
// diagnostics (diag.c): REST / ARM_START / SAVE only at standstill, re-checked before every flash page
uint8_t diag_standstill(void)
{
	return (ui8_motor_enabled == 0u) && (ui16_motor_speed_erps == 0u) && (ui16_wheel_speed_x10 == 0u);
}
#endif

#if TQ_LIM_ON
// M26 (reg-rel): the riding mode for the torque law's gate (systick.c, tq_lim.h: in force in riding modes 1 ... 5 only).
// Read only; the variable stays static here.
uint8_t ebike_app_riding_mode(void)
{
	return ui8_riding_mode;
}
#endif
