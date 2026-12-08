// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host check for hub task M6 item 2 (2026-12-04): the lead tables of systick.c as
 * constants equal what init_lead_tables() computed at run time.
 *   old: the code of init_lead_tables() as it was up to commit 061a21f, typed in below
 *        and run here with the inputs volatile, so that it is computed at run time in
 *        single precision (the controller did the same with the soft-float library;
 *        both are IEEE 754 single precision, round to nearest).
 *   new: the constant tables, extracted verbatim from systick.c by the Makefile.
 * usage: lead_tables_check     exit 0 = every value equal; prints the values
 */
#include <stdio.h>
#include <stdint.h>

#include "lead_tables_extract.inc"      // the defines and the three constant tables of systick.c

// ---- old code (systick.c at 061a21f), unchanged except for the names and "volatile"
static volatile uint16_t old_speed_tab[] = {0,     500,  1000, 2000, 3000, 4000, 4700, 5500};
#define OLD_SIZE (sizeof(old_speed_tab) / sizeof(old_speed_tab[0]))
static volatile float old_lead_base_deg[] = {0.0f, 4.0f, 8.0f, 14.0f, 19.0f, 23.0f, 25.0f, 27.0f};
static uint16_t old_velocity_tab[OLD_SIZE];
static uint16_t old_lead_base_q8_8[OLD_SIZE];
static uint32_t old_inv_delta_velocity_q30[OLD_SIZE - 1];
static uint32_t old_hall_low_speed_threshold = 0;
static volatile float old_ratio = HALL_VELOCITY_RATIO;
static volatile int old_low_speed_rpm = LOW_SPEED_RPM;

static void old_init_lead_tables(void)
{
    for (uint8_t i = 0; i < OLD_SIZE; i++) {
        old_velocity_tab[i] = (uint16_t)(old_speed_tab[i] * old_ratio + 0.5f);
        old_lead_base_q8_8[i] = DEG_TO_Q8_8(old_lead_base_deg[i]);
    }
    for (uint8_t i = 0; i < OLD_SIZE - 1; i++) {
        uint32_t delta = (uint32_t)(old_velocity_tab[i + 1] - old_velocity_tab[i]);
        if (delta == 0) delta = 1;
        old_inv_delta_velocity_q30[i] = Q30_SCALE / delta;
    }
    old_hall_low_speed_threshold = (uint32_t)(old_low_speed_rpm * old_ratio + 0.5f);
}

int main(void)
{
    int bad = 0;
    old_init_lead_tables();
    if (OLD_SIZE != SPEED_TAB_SIZE) { printf("table size differs\n"); return 1; }
    printf("velocity_tab          :");
    for (unsigned i = 0; i < OLD_SIZE; i++) { printf(" %u", velocity_tab[i]); bad += velocity_tab[i] != old_velocity_tab[i]; }
    printf("\nlead_base_q8_8        :");
    for (unsigned i = 0; i < OLD_SIZE; i++) { printf(" %u", lead_base_q8_8[i]); bad += lead_base_q8_8[i] != old_lead_base_q8_8[i]; }
    printf("\ninv_delta_velocity_q30:");
    for (unsigned i = 0; i < OLD_SIZE - 1; i++) { printf(" %u", (unsigned) inv_delta_velocity_q30[i]); bad += inv_delta_velocity_q30[i] != old_inv_delta_velocity_q30[i]; }
    printf("\nhall_low_speed_threshold: %u\n", (unsigned) hall_low_speed_threshold);
    bad += hall_low_speed_threshold != old_hall_low_speed_threshold;
    printf("lead tables as constants: %s the values init_lead_tables() computed (%d differ)\n", bad ? "NOT" : "equal to", bad);
    return bad ? 1 : 0;
}
