// SPDX-License-Identifier: GPL-3.0-only
// rec_signals_host.h - the catalogue's signals for rec_sample.c on the host: the test (rec_card_test.c) defines them
#ifndef REC_SIGNALS_HOST_H_
#define REC_SIGNALS_HOST_H_
#include <stdint.h>
extern uint16_t ui16_motor_speed_erps, ui16_g_duty_cycle, ui16_adc_torque_filtered, ui16_adc_pedal_torque_delta, ui16_wheel_speed_x10,
                ui16_battery_voltage_filtered_x1000, ui16_adc_voltage;      // (ui16_adc_voltage: signal 20, catalogue 3)
// the bytes: each with a neighbour that is not 0, so a byte read as a word is another value
extern uint8_t sig8[16];
#define ui8_controller_adc_battery_current_target sig8[0]
#define ui8_throttle_adc_in sig8[2]
#define ui8_pedal_cadence_RPM sig8[4]
#define ui8_motor_enabled sig8[6]
#define ui8_brake_state sig8[8]
#define ui8_m_system_state sig8[10]
#define ui8_duty_cycle_target sig8[12]
#define ui8_riding_mode_parameter sig8[14]
extern uint16_t motor_isr[8], lead_trim_obs[8];         // (the firmware's structures: the bytes at the catalogue's offsets;
                                                        // motor_isr 6 / 8 / 10 the zero levels, 0 the CORDIC offset: rec_pwm.c)
extern uint16_t pw_host_level;                          // rec_pwm.c's PW_LEVEL() (the firmware: tq_lim.level_used)
extern int32_t fw_lead_offset_q8_8;
extern uint32_t ui32_ms_counter;
extern uint16_t ui16_lead_total_q8_8;                   // rec_pwm.c: the lead (the firmware: systick.c)
uint8_t diag_standstill(void);
#define DIAG_STANDSTILL() diag_standstill()
#endif
