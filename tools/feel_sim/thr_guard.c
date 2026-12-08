// SPDX-License-Identifier: GPL-3.0-only
// thr_guard — the throttle min / max guard in apply_throttle() (min >= max 2026-11-13, minimum span 2026-11-14; ebike-docs
// active/motor/tasks.md "Throttle guard: min >= max means no throttle").
//
// REAL firmware code: apply_throttle() of ebike_app.c, extracted verbatim (throttle_extract.inc),
// with map_ui8() from common.c; the world and globals are slip_sim's (slip_harness.c, harness.c).
// The lever is swept over every 8-bit ADC reading (0-255) at each min / max pair, with the pin in
// throttle mode, the throttle feature on, assist level >= 1, 15 km/h, cap 143 ADC (22.9 A).
//
//   thr_guard            summary: invalid pairs must give ADC throttle 0 and target 0 for every
//                        reading; the virtual throttle must still drive with an invalid pair
//   thr_guard table      every (pair, virtual, reading) row, for a byte diff against another build
#define SLIP_SIM_NO_MAIN
#include "slip_harness.c"

typedef struct { uint8_t adc_in, target, duty_target; } thr_out_t;
#ifdef THROTTLE_MIN_SPAN_ADC
#define VALID(mn, mx) ((unsigned)(mn) + THROTTLE_MIN_SPAN_ADC <= (unsigned)(mx))
#else
#define VALID(mn, mx) ((mn) < (mx))   // built against firmware before the 2026-11-14 span
#endif

static uint8_t g_fn = THROTTLE_CONTROL;   // pin function (rx[10])

static thr_out_t throttle_once(uint8_t min, uint8_t max, uint8_t virt, uint8_t reading) {
    ui8_throttle_min = min; ui8_throttle_max = max; ui8_throttle_virtual = virt;
    ui8_throttle_feature_enabled = 1; ui8_optional_ADC_function = g_fn; ui8_throttle_legal = 0;
    ui8_adc_battery_current_max = 143; ui16_wheel_speed_x10 = 150;
    ui8_adc_battery_current_target = 0; ui8_duty_cycle_target = 0; ui8_throttle_adc_in = 0;
    sim_throttle_adc12 = (uint16_t)reading << 4;   // apply_throttle(): 12-bit >> 2 >> 2 = this reading
    apply_throttle();
    return (thr_out_t){ ui8_throttle_adc_in, ui8_adc_battery_current_target, ui8_duty_cycle_target };
}

int main(int argc, char **argv) {
    // rejected (span < THROTTLE_MIN_SPAN_ADC): min >= max, temperature leftovers, tiny pairs; then accepted ones
    static const uint8_t pairs[][2] = { {0, 0}, {50, 50}, {60, 50}, {255, 0}, {65, 85}, {125, 135}, {1, 2}, {0, 49},
                                        {0, 50}, {47, 176}, {0, 255} };
    static const uint8_t virts[] = { 0, 100, 255 };
    const int table = argc > 1 && !strcmp(argv[1], "table");
    int bad = 0;

    if (!table) printf("== thr_guard: apply_throttle() with throttle min / max pairs, lever over all 256 readings ==\n");
    for (int f = 0; f < 2; f++) {
    g_fn = f ? TEMPERATURE_CONTROL : THROTTLE_CONTROL;   // temperature: the limits are temperatures, only virtual may drive
    if (!table) printf("%s\n  min/max | virtual | ADC throttle (min..max) | target ADC (min..max) | expect\n",
                       f ? "pin function TEMPERATURE (apply_throttle() runs for the virtual throttle)" : "pin function THROTTLE");
    for (unsigned p = 0; p < sizeof pairs / sizeof pairs[0]; p++)
    for (unsigned v = 0; v < sizeof virts; v++) {
        uint8_t mn = pairs[p][0], mx = pairs[p][1], vt = virts[v];
        int lo_in = 255, hi_in = 0, lo_t = 255, hi_t = 0, map_diff = 0;
        for (int r = 0; r < 256; r++) {
            thr_out_t o = throttle_once(mn, mx, vt, (uint8_t)r);
            if (VALID(mn, mx) && o.adc_in != map_ui8((uint8_t)r, mn, mx, 0, 255)) map_diff++;   // valid pair: mapping untouched
            if (table) printf("%d %u %u %u %d -> %u %u %u\n", f, mn, mx, vt, r, o.adc_in, o.target, o.duty_target);
            if (o.adc_in < lo_in) lo_in = o.adc_in;
            if (o.adc_in > hi_in) hi_in = o.adc_in;
            if (o.target < lo_t) lo_t = o.target;
            if (o.target > hi_t) hi_t = o.target;
        }
        if (table) continue;
        const char *expect;
        int ok;
        if (!VALID(mn, mx) && vt == 0) { expect = "no throttle"; ok = hi_in == 0 && hi_t == 0; }
        else if (!VALID(mn, mx)) { expect = "virtual drives, ADC 0"; ok = hi_in == 0 && lo_t > 0 && lo_t == hi_t; }
        else if (f && vt == 0) { expect = "mapped, never drives"; ok = map_diff == 0 && hi_t == 0; }
        else if (vt) { expect = "mapped, virtual drives"; ok = map_diff == 0 && lo_t > 0 && lo_t == hi_t; }
        else { expect = "normal mapping"; ok = map_diff == 0; }
        if (!ok) bad++;
        printf("  %3u/%-3u | %5u   | %3d .. %3d              | %3d .. %3d            | %-22s %s\n",
               mn, mx, vt, lo_in, hi_in, lo_t, hi_t, expect, ok ? "ok" : "FAIL");
    }
    }
    if (!table) printf("\nthr_guard: %d case(s) failed\n", bad);
    return bad != 0;
}
