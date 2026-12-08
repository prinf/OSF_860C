// SPDX-License-Identifier: GPL-3.0-only
// M23 item 1: the startup-boost factor computed on demand (ebike_app.c startup_boost_factor(), extracted by the Makefile
// into boost_extract.inc) equals the 120-entry table the config frame filled up to 2b61a75 (reference below, the old
// loop re-typed verbatim), for every start byte rx[10] (0-255), every step rx[11] (0-255) and every index (0-119);
// the reader's index is min(cadence, 119) for every cadence 0-255. Also: before any config frame (start value 0) the
// factor is 0 at every index, as the zero-initialised table was.
#include <stdint.h>
#include <stdio.h>

static uint16_t ui16_startup_boost_factor_0 = 0;
static uint8_t ui8_startup_boost_cadence_step = 0;
#include "boost_extract.inc"

static uint8_t ui8_min(uint8_t a, uint8_t b) { return (a < b) ? a : b; }   // as ebike_app.c's helper

int main(void)
{
    unsigned long checked = 0, bad = 0;
    for (uint32_t idx = 0; idx < STARTUP_BOOST_FACTORS; idx++)
        if (startup_boost_factor((uint8_t) idx) != 0u) bad++;               // before the first config frame
    for (uint32_t rx10 = 0; rx10 < 256u; rx10++) {
        for (uint32_t step = 0; step < 256u; step++) {
            // reference: the config frame's fill at 2b61a75 (ebike_app.c:3294-3302)
            uint16_t ui16_startup_boost_factor_array[120];
            uint8_t ui8_i;
            ui16_startup_boost_factor_array[0] = (uint16_t) rx10 << 1;
            uint8_t ui8_step = (uint8_t) step;
            for (ui8_i = 1; ui8_i < 120; ui8_i++) {
                uint32_t ui32_temp = (((uint32_t) ui16_startup_boost_factor_array[ui8_i - 1]) << 8)
                    - ((uint32_t)(ui16_startup_boost_factor_array[ui8_i - 1]) * (uint32_t)ui8_step);
                ui16_startup_boost_factor_array[ui8_i] = ui32_temp >> 8;
            }
            // the new code's state after the same frame
            ui16_startup_boost_factor_0 = (uint16_t) rx10 << 1;
            ui8_startup_boost_cadence_step = ui8_step;
            for (uint32_t cad = 0; cad < 256u; cad++) {
                uint8_t i_old = ui8_min((uint8_t) cad, (sizeof(ui16_startup_boost_factor_array) / sizeof(ui16_startup_boost_factor_array[0])) - 1U);
                uint8_t i_new = ui8_min((uint8_t) cad, STARTUP_BOOST_FACTORS - 1U);
                checked++;
                if ((i_old != i_new) || (ui16_startup_boost_factor_array[i_old] != startup_boost_factor(i_new))) {
                    if (bad++ < 5) printf("DIFF rx10 %u step %u cadence %u: table %u, on demand %u\n", (unsigned) rx10,
                                          (unsigned) step, (unsigned) cad, ui16_startup_boost_factor_array[i_old],
                                          startup_boost_factor(i_new));
                }
            }
        }
    }
    printf("boost_test: %lu cases (start byte x step x cadence), %lu differ\n", checked, bad);
    return bad ? 1 : 0;
}
