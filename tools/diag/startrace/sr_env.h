// start_race (host only): the names the real clauses and motor.c's real start-path functions read and write, mapped
// onto the harness's storage THROUGH a point. In the main loop's context every access (and every timer call) is a
// preemption point: the harness may run an interrupt right there - or, while the code has masked interrupts, make it
// pending, to run at the unmask. In an interrupt's context the same accesses are plain. No firmware file is changed.
#ifndef SR_ENV_H
#define SR_ENV_H
#include <stdint.h>
#include <stdbool.h>

void *sr_at(volatile void *p, const char *what);
#define SR(v) (*(__typeof__(&(v))) sr_at(&(v), #v))

extern volatile uint8_t  h_motor_enabled, h_brake_state, h_m_system_state, h_adc_battery_current_target, h_phase_trip_hold;
extern volatile uint8_t  h_start_safe_main;
extern volatile uint16_t h_motor_speed_erps, h_g_duty_cycle, h_start_safe_n;
extern volatile bool     h_fault_phase_current_peak, h_fault_idc_fast, h_motor_just_starting;
extern volatile uint32_t h_pwm_ticks, h_adc_battery_current_15b;
extern volatile int16_t  h_phase_trip_sample[2][3];

#define ui8_motor_enabled                    SR(h_motor_enabled)
#define ui8_brake_state                      SR(h_brake_state)
#define ui8_m_system_state                   SR(h_m_system_state)
#define ui8_adc_battery_current_target       SR(h_adc_battery_current_target)
#define phase_trip_hold                      SR(h_phase_trip_hold)
#define ui16_motor_speed_erps                SR(h_motor_speed_erps)
#define ui16_g_duty_cycle                    SR(h_g_duty_cycle)
#define fault_phase_current_peak             SR(h_fault_phase_current_peak)
#define fault_idc_fast                       SR(h_fault_idc_fast)
#define motor_just_starting                  SR(h_motor_just_starting)
#define start_safe_n                         SR(h_start_safe_n)
#define start_safe_main                      SR(h_start_safe_main)
#define ui32_pwm_ticks                       SR(h_pwm_ticks)
#define ui32_adc_battery_current_15b         SR(h_adc_battery_current_15b)
#define phase_trip_sample                    h_phase_trip_sample
#define IDC_FAST_TRIP                        30000u

struct sr_motor_isr { volatile uint32_t m_trip_tick; };
extern struct sr_motor_isr motor_isr;

bool diag_drive_locked(void);

// the mask (CMSIS): PRIMASK
uint32_t sr_get_primask(void);
void sr_set_primask(uint32_t m);
#define __get_PRIMASK()                       sr_get_primask()
#define __set_PRIMASK(m)                      sr_set_primask(m)
#define __disable_irq()                       sr_set_primask(1u)
#define __enable_irq()                        sr_set_primask(0u)

// the PWM timers (XMC stubs; every call is a point)
void sr_trig_high(uint32_t m);
void sr_trig_low(uint32_t m);
bool sr_running(int slice);
void sr_stop(int slice);
#define XMC_SCU_SetCcuTriggerHigh(m)          sr_trig_high(m)
#define XMC_SCU_SetCcuTriggerLow(m)           sr_trig_low(m)
#define XMC_CCU8_SLICE_IsTimerRunning(s)      sr_running(s)
#define XMC_CCU8_SLICE_StopClearTimer(s)      sr_stop(s)
#define PHASE_U_TIMER_HW                      0
#define PHASE_V_TIMER_HW                      1
#define PHASE_W_TIMER_HW                      2
#define SCU_GENERAL_CCUCON_GSC80_Msk          1u

void motor_enable_pwm(void);
void motor_disable_pwm(void);
void start_safe_belt(void);
void VADC0_G0_0_IRQHandler(void);
void sr_isr1_idc(void);
void sr_app_clause(void);
#endif
