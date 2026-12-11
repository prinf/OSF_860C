// l1w_today.h - the interface between l1w.c (the world) and l1w_today.c (systick.c compiled whole, build 409)
#ifndef L1W_TODAY_H_
#define L1W_TODAY_H_
#include <stdint.h>
typedef struct {
    uint8_t batt_target;      // ui8_controller_adc_battery_current_target (0.16 A steps)
    uint8_t duty_target;      // ui8_controller_duty_cycle_target
    uint8_t ramp_up_inv, ramp_down_inv;
    uint8_t lever;            // 1: the lever set the battery target (tq_lim_thr_cmd bit 0)
    uint16_t ped_dem;         // the pedals' demand, counts (0: not in Power mode)
    uint8_t riding_mode;
    uint8_t brake;
    uint16_t adc_voltage;     // ui16_adc_voltage (10 bit, 87 mV a step)
    uint16_t vbat_x1000;
    uint8_t enabled;          // ui8_motor_enabled
} l1w_app_t;
void l1w_power_on(void);                    // diag_boot()'s reset reason and tq_lim_boot()
void l1w_today_ms(const l1w_app_t *a);      // one SysTick_Handler()
uint16_t l1w_duty(void);
void l1w_set_duty(uint16_t d);
uint16_t l1w_lead(void);
uint16_t l1w_lead_rpm(void);
void l1w_set_lead(uint16_t l);
void l1w_ebike_speed_tick(void);            // ebike_app.c:404 (every 25 ms)
void l1w_set_battery_15b(uint32_t reading);
void l1w_set_battery(uint8_t filtered);     // ISR1's reading (motor.c:1119-1121)
int16_t l1w_r(void);
int16_t l1w_reg(void);
unsigned l1w_reg_state(void);               // mode | state << 8 | why << 16 | start << 24
int32_t l1w_fw(void);
void l1w_set_fw(int32_t v);
uint8_t l1w_tq_mode(void);
uint8_t l1w_tq_flags(void);
// ISR1's Id / Iq averaging (motor.c:1208-1219): the world writes these exactly as ISR1 does
extern volatile int32_t i32_id_sum, i32_iq_sum;
extern volatile uint8_t ui8_id_iq_counter;
#endif
