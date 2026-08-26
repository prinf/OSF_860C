// Host-simulation wrapper for the REAL field-weakening arm gate from
// ebike_app.c (tools/lead_sim). The gate body is NOT re-typed here: the
// Makefile extracts it verbatim into fw_gate_extract.inc at build time
// (starting at the "// field weakening enable" marker, ending at the close
// of its else branch). If the block in ebike_app.c changes shape, the build
// breaks instead of silently simulating stale logic.
//
// The variables the block touches are mirrors of the ebike_app.c statics.
// Since option C (34c2581) the gate reads exactly TWO inputs: the feature
// toggle and the throttle latch — the erps/hall-offset logic moved into
// update_lead_angle() as the taper allowance. The other mirrors below are
// kept only because the harness still assigns them (plant bookkeeping).
#include <stdint.h>
#include "main.h"

uint8_t ui8_field_weakening_feature_enabled = 1; // display FW toggle (config bit) — gate input
uint8_t ui8_throttle_assist_latched = 0;         // cross-cycle latch (2026-08-26 fix E) — gate input
uint16_t ui16_motor_speed_erps = 0;              // set from the plant each 25 ms; NOT read
                                                 // by the gate since option C
uint8_t ui8_adc_throttle_assist = 0;             // raw throttle (zeroed each pass in fw); not
                                                 // read by the gate (it reads the latch)

extern volatile uint8_t ui8_field_weakening_enabled;    // defined in systick.c

void fw_gate_run(void)
{
#include "fw_gate_extract.inc"
}
