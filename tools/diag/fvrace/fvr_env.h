// fv_race (host only): the names the app's real enable / disable clauses, motor.c's real motor_enable_pwm /
// motor_disable_pwm and the sequencer read and write, mapped onto the harness's storage THROUGH a point:
//   - in the main loop's context (the app's clause, and the two motor.c functions it calls) every access is a
//     PREEMPTION point: the harness may run the 1 ms tick (and the 5 ms pass with the sequencer) right there;
//   - in the tick's context every access is an ISR0 point: the harness checks what ISR0 would drive right there.
// No firmware file is changed; nothing here is compiled into an image.
#ifndef FVR_ENV_H
#define FVR_ENV_H
#include <stdint.h>
#include <stdbool.h>

void *fvr_at(volatile void *p, const char *what);
#define FVR(v) (*(__typeof__(&(v))) fvr_at(&(v), #v))

// the storage (fv_race_test.c)
extern volatile uint8_t  h_motor_enabled, h_brake_state, h_m_system_state, h_adc_battery_current_target;
extern volatile uint8_t  h_throttle_adc_in, h_pedal_cadence_RPM, h_adc_battery_current_filtered, h_phase_trip_hold;
extern volatile uint16_t h_motor_speed_erps, h_g_duty_cycle, h_battery_voltage_filtered_x1000;
extern volatile uint16_t h_adc_battery_current_zero_15b, h_diag_reset_reason;
extern volatile bool     h_fault_phase_current_peak, h_fault_idc_fast, h_motor_just_starting;

// the firmware's names (ebike_app.c / motor.h / systick.c / diag.c)
#define ui8_motor_enabled                    FVR(h_motor_enabled)
#define ui8_brake_state                      FVR(h_brake_state)
#define ui8_m_system_state                   FVR(h_m_system_state)
#define ui8_adc_battery_current_target       FVR(h_adc_battery_current_target)
#define ui8_throttle_adc_in                  FVR(h_throttle_adc_in)
#define ui8_pedal_cadence_RPM                FVR(h_pedal_cadence_RPM)
#define ui8_adc_battery_current_filtered     FVR(h_adc_battery_current_filtered)
#define phase_trip_hold                      FVR(h_phase_trip_hold)
#define ui16_motor_speed_erps                FVR(h_motor_speed_erps)
#define ui16_g_duty_cycle                    FVR(h_g_duty_cycle)
#define ui16_battery_voltage_filtered_x1000  FVR(h_battery_voltage_filtered_x1000)
#define ui16_adc_battery_current_zero_15b    FVR(h_adc_battery_current_zero_15b)
#define diag_reset_reason                    FVR(h_diag_reset_reason)
#define fault_phase_current_peak             FVR(h_fault_phase_current_peak)
#define fault_idc_fast                       FVR(h_fault_idc_fast)
#define motor_just_starting                  FVR(h_motor_just_starting)

struct fvr_motor_isr { volatile uint32_t m_trip_level2; };
extern struct fvr_motor_isr motor_isr;              // motor.h: the trip level squared (motor.c:366 writes it)

bool diag_drive_locked(void);                       // diag.c: the display Save's lock
uint8_t diag_save_running(void);                    // diag.c:318: any save phase

// the PWM timers (XMC stubs; every call is a point)
void fvr_trig_high(uint32_t m);
void fvr_trig_low(uint32_t m);
bool fvr_running(int slice);
void fvr_stop(int slice);
#define XMC_SCU_SetCcuTriggerHigh(m)          fvr_trig_high(m)
#define XMC_SCU_SetCcuTriggerLow(m)           fvr_trig_low(m)
#define XMC_CCU8_SLICE_IsTimerRunning(s)      fvr_running(s)
#define XMC_CCU8_SLICE_StopClearTimer(s)      fvr_stop(s)
#define PHASE_U_TIMER_HW                      0
#define PHASE_V_TIMER_HW                      1
#define PHASE_W_TIMER_HW                      2
#define SCU_GENERAL_CCUCON_GSC80_Msk          1u

void motor_enable_pwm(void);
void motor_disable_pwm(void);

// M44 (489, FVR_SS 1): PRIMASK. While it is 1 no interrupt runs: the harness takes no tick, no pass and no ISR1 trip
// at a main-loop point (fv_race_test.c); the first point after the unmask is where a pending one would run
uint32_t fvr_get_primask(void);
void fvr_disable_irq(void);
void fvr_set_primask(uint32_t m);
#define __get_PRIMASK()       fvr_get_primask()
#define __disable_irq()       fvr_disable_irq()
#define __set_PRIMASK(m)      fvr_set_primask(m)

// the sequencer's inputs that the page names only by meaning (the firmware's sequencer maps them at the drop-in):
// the pass's phase mean (counts, along and across the axis), the hall count since the power-on, the last transition's
// direction (+1 forward in the firmware's sector order, -1 backward)
extern volatile uint16_t fvr_in_mean;
extern volatile uint16_t fvr_in_hall_count;
extern volatile int8_t   fvr_in_hall_dir;
extern volatile uint8_t  fvr_in_hall_pat;      // M46 ruling (i): the hall pattern now (1-6 valid; sector = pattern - 1)
extern volatile uint8_t  fvr_in_hall_valid;    // M46: the pattern now is not 0 / 7 (refusal 16)
extern volatile uint16_t fvr_in_hall_bad;     // M46 (safety review C3): records seen with the hall pattern 0 / 7
#endif
