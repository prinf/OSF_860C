// SPDX-License-Identifier: GPL-3.0-only
// rec_signals_host.h - the catalogue's signals for rec_sample.c on the host: the test (rec_card_test.c) defines them
#ifndef REC_SIGNALS_HOST_H_
#define REC_SIGNALS_HOST_H_
#include <stdint.h>
extern uint16_t ui16_motor_speed_erps, ui16_g_duty_cycle, ui16_adc_torque_filtered, ui16_adc_pedal_torque_delta, ui16_wheel_speed_x10,
                ui16_battery_voltage_filtered_x1000;
extern uint8_t ui8_controller_adc_battery_current_target, ui8_throttle_adc_in, ui8_pedal_cadence_RPM, ui8_motor_enabled, ui8_brake_state,
               ui8_m_system_state, ui8_duty_cycle_target, ui8_riding_mode_parameter;
extern uint16_t motor_isr[4], lead_trim_obs[8];         // (the firmware's structures: the bytes at the catalogue's offsets)
extern int32_t fw_lead_offset_q8_8;
extern uint32_t ui32_ms_counter;
uint8_t diag_standstill(void);
#define DIAG_STANDSTILL() diag_standstill()
#endif
