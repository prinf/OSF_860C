// SPDX-License-Identifier: GPL-3.0-only
/*
 * "Modes 0, 1 and 2 of the lead trim are unchanged, bit for bit" - a check across commits
 * (hub task M9, 2026-12-04). One random ride per mode through the real systick.c
 * (update_lead_angle); prints a checksum of the correction and of the total lead over all
 * passes, and the last values. This file uses only what every commit since the lead-trim
 * modes has (lead_trim_mode, lead_trim_obs), so it can be compiled against an older
 * systick.c: build it in a worktree of that commit and compare the printed lines.
 *   usage: mode_trace           (make mode_trace && ./mode_trace)
 *          mode_trace edge      M13: the passes around the low-speed edge, per mode 0-2: the correction
 *                               wound to its stop at 60 erps, then the speed reading set to 0
 */
#define main lead_sim_main
#include "harness.c"
#undef main
#include "lead_trim.h"

extern int32_t fw_lead_offset_q8_8;
extern volatile uint8_t ui8_brake_state;
extern volatile uint16_t ui16_adc_voltage, ui16_adc_voltage_cut_off;

static uint32_t rs;
static uint32_t rnd(void) { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

static void edge(void)
{
    for (int mode = 0; mode <= 2; mode++) {
        ui8_motor_enabled = 0; g_erps = 0; ui8_controller_adc_battery_current_target = 0;
        lead_trim_mode = 1;
        for (int k = 0; k < 2000; k++) { ui8_id_iq_counter = 1; update_lead_angle(); }
        fw_lead_offset_q8_8 = 0;
        lead_trim_mode = (uint8_t) (mode == 1 ? 0 : mode);      // mode 1 holds no correction of its own: wound up in mode 0 first
        ui8_motor_enabled = 1; ui8_controller_adc_battery_current_target = 100; ui8_adc_battery_current_filtered = 25;
        ui16_g_duty_cycle = 120 << 8; ui8_brake_state = 0; ui8_field_weakening_enabled = 0;
        ui16_adc_voltage = (uint16_t) (ui16_adc_voltage_cut_off + 50);
        double erps = 60, a = (90.0 - 20.0 + 33.0 + 0.5 * 52.5e-6 * 360.0 * erps) * M_PI / 180.0;
        int id = (int) lround(2400 * cos(a)), iq = (int) lround(2400 * sin(a));
        printf("mode %d, passes of 5 ms, correction in units of 360/65536 deg (1274 = 7 deg); speed reading 60 erps, then 0 from pass 0:\n ", mode);
        for (int n = -2600; n < 120; n++) {
            if (n == -100) lead_trim_mode = (uint8_t) mode;
            g_erps = (n < 0) ? erps : 0;
            for (int k = 0; k < 5; k++) { i32_id_sum = id * 64; i32_iq_sum = iq * 64; ui8_id_iq_counter = 0; update_lead_angle(); }
            if (n >= -2 && (n < 40 || n % 10 == 0)) printf(" %d:%d", n, (int16_t) ui16_lead_corr_q8_8);
        }
        printf("\n");
    }
}

int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "edge")) { edge(); return 0; }
    for (int mode = 0; mode <= 2; mode++) {
        // drive off long enough for the trim to forget, then the ride
        ui8_motor_enabled = 0; g_erps = 0; ui8_controller_adc_battery_current_target = 0;
        lead_trim_mode = 1;
        for (int k = 0; k < 2000; k++) { ui8_id_iq_counter = 1; update_lead_angle(); }
        fw_lead_offset_q8_8 = 0;
        lead_trim_mode = (uint8_t) mode;
        rs = 4711u;
        double erps = 100, amp = 2400, ang = 0;
        int fresh = 1, duty = 120, ibat = 25, target = 100, brake = 0, enabled = 1, vlow = 0, fw_on = 0;
        uint32_t sum = 2166136261u;
        long moved = 0;
        int last = 0;
        for (long n = 0; n < 400000; n++) {
            if (rnd() % 200 == 0) erps = (double) (rnd() % 330);
            if (rnd() % 60 == 0) { amp = 300.0 + (double) (rnd() % 6000); ang = (double) (rnd() % 141) - 70.0; }
            if (rnd() % 2000 == 0) ang = 180.0;
            if (rnd() % 25 == 0) fresh = (rnd() % 5) != 0;
            if (rnd() % 300 == 0) duty = (int) (40 + rnd() % 215);
            if (rnd() % 300 == 0) ibat = (int) (rnd() % 100);
            if (rnd() % 1500 == 0) target = (rnd() % 3) ? 100 : 0;
            if (rnd() % 3000 == 0) brake = (int) (rnd() & 1);
            if (rnd() % 4000 == 0) enabled = (rnd() % 4) != 0;
            if (rnd() % 6000 == 0) vlow = (rnd() % 3) == 0;
            if (rnd() % 1000 == 0) fw_on = (int) (rnd() & 1);
            if (rnd() % 40000 == 0) hall_pattern_error_counter++;
            double a = (90.0 + ang + 33.0 + 0.5 * 52.5e-6 * 360.0 * erps) * M_PI / 180.0;
            int id = (int) lround(amp * cos(a)), iq = (int) lround(amp * sin(a));
            g_erps = erps;
            ui16_g_duty_cycle = (uint16_t) (duty << 8);
            ui8_adc_battery_current_filtered = (uint8_t) ibat;
            ui8_controller_adc_battery_current_target = (uint8_t) target;
            ui8_brake_state = (uint8_t) brake;
            ui8_motor_enabled = (uint8_t) enabled;
            ui16_adc_voltage = vlow ? (uint16_t) (ui16_adc_voltage_cut_off - 1) : (uint16_t) (ui16_adc_voltage_cut_off + 50);
            ui8_field_weakening_enabled = (uint8_t) fw_on;
            for (int k = 0; k < 5; k++) {
                if (fresh) { i32_id_sum = id * 64; i32_iq_sum = iq * 64; ui8_id_iq_counter = 0; }
                else ui8_id_iq_counter = 1;
                update_lead_angle();
            }
            int corr = (int16_t) ui16_lead_corr_q8_8;
            moved += corr != last;
            last = corr;
            sum = (sum ^ (uint16_t) corr) * 16777619u;
            sum = (sum ^ ui16_lead_total_q8_8) * 16777619u;
            sum = (sum ^ lead_trim_obs.why) * 16777619u;
        }
        printf("mode %d: 400000 passes, checksum %08x, correction moved in %ld passes, last correction %d, last total lead %u\n",
               mode, (unsigned) sum, moved, last, ui16_lead_total_q8_8);
    }
    return 0;
}
