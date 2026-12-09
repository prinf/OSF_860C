// SPDX-License-Identifier: GPL-3.0-only
// notinit_test.c - M48 (the display contract's D1): how long the motor answers "not ready" after a configuration frame.
// ebike_app.c's own lines run on the host (notinit.inc, extracted by the Makefile): the configuration frame's case of
// communications_process_packages and ebike_control_motor's init switch; main.c's controller cadence (a pass when
// more than CTRL_GT ms have passed since the last) from main.c. The configuration frame is handled in a pass's
// communications_controller (cycles 0 and 2 of 4), before ebike_control_motor in the same pass.
// While ERROR_NOT_INIT is set, diag_seq_check answers a new command 2 (busy) without running it (diag_store.c).
// Asserted: the window is exactly NOTINIT_PASSES controller passes, NOTINIT_PASSES x (CTRL_GT + 1) ms, from every
// phase of the 4-cycle counter (and NOTINIT_MS, the contract's figure) and for a second configuration frame inside the window (it restarts the window).
#include <stdio.h>
#include <stdint.h>
#include "notinit.inc"

#define NOTINIT_PASSES 40u          // ebike_app.c: m_ui8_got_configurations_timer = 40, then one pass to clear
#define NOTINIT_MS 1040u            // the contract's D1 figure: 40 passes of main.c's 26 ms

static uint8_t ui8_m_system_state, ui8_m_motor_init_state, ui8_m_motor_init_status, m_ui8_got_configurations_timer;
static uint8_t ui8_motor_enabled;
static void motor_disable_pwm(void) { }
static void configuration_frame(void)
{
    switch (COMM_FRAME_TYPE_CONFIGURATIONS) {
#include "notinit_config.inc"
    }
}
static void control_motor_init(void)
{
#include "notinit_switch.inc"
}

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL notinit_test.c:%d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// the main loop from reset (ERROR_NOT_INIT set, as ebike_app.c's initializer) with configuration frames waiting from
// cfg_ms (and again from cfg2_ms, 0 = none); returns the ms at which ERROR_NOT_INIT clears after the last one handled
static uint32_t run(uint32_t phase, uint32_t cfg_ms, uint32_t cfg2_ms, uint32_t *handled, uint32_t *passes)
{
    ui8_m_system_state = ERROR_NOT_INIT;
    ui8_m_motor_init_state = MOTOR_INIT_STATE_RESET;
    ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
    m_ui8_got_configurations_timer = 0;
    uint32_t last = 0, cyc = phase, t_cfg = 0, n_cfg = 0, clear = 0, p = 0;
    for (uint32_t ms = 1; ms < 10000u; ms++) {
        if ((ms - last) > CTRL_GT) {
            last = ms;
            uint32_t want = (n_cfg == 0u && ms >= cfg_ms) || (n_cfg == 1u && cfg2_ms && ms >= cfg2_ms);
            if (want && (((cyc & 3u) == 0u) || ((cyc & 3u) == 2u))) { configuration_frame(); t_cfg = ms; n_cfg++; p = 0; clear = 0; }
            control_motor_init();
            cyc++;
            if (n_cfg) p++;
            if (n_cfg && !clear && !(ui8_m_system_state & ERROR_NOT_INIT)) { clear = ms; *passes = p - 1u; }
            if (clear && (n_cfg == 2u || !cfg2_ms) && ms > clear + 100u) break;
        }
    }
    *handled = t_cfg;
    return clear;
}

int main(void)
{
    uint32_t want_ms = NOTINIT_PASSES * (CTRL_GT + 1u);
    printf("notinit_test: ebike_app.c's configuration case and init switch, main.c's pass every %u ms\n", (unsigned) (CTRL_GT + 1u));
    CHECK(want_ms == NOTINIT_MS, "main.c's pass every %u ms: the window %u ms, not the contract's %u", (unsigned) (CTRL_GT + 1u), want_ms, NOTINIT_MS);
    for (uint32_t phase = 0; phase < 4u; phase++) {
        uint32_t h = 0, n = 0, c = run(phase, 100u, 0, &h, &n);
        CHECK(c && (n == NOTINIT_PASSES) && (c - h == want_ms), "phase %u: the configuration at %u ms, ready at %u ms (%u passes)", phase, h, c, n);
        if (phase == 0u)
            printf("  a configuration frame handled at %u ms: ERROR_NOT_INIT clear at %u ms, %u ms later (%u passes of %u ms);"
                   " %u DIAG frames at 200 ms fall inside\n", h, c, c - h, n, (unsigned) (CTRL_GT + 1u), (c - h) / 200u);
    }
    // a second configuration frame 500 ms into the window restarts it from that frame
    uint32_t h = 0, n = 0, c = run(0, 100u, 600u, &h, &n);
    CHECK(c && (n == NOTINIT_PASSES) && (c - h == want_ms), "a second configuration at %u ms: ready at %u ms (%u passes)", h, c, n);
    printf("  a second configuration frame inside the window (at %u ms) restarts it: ready at %u ms\n", h, c);
    if (fails) printf("notinit_test: FAIL\n");
    else printf("notinit_test: ALL OK (the not-ready window: %u passes, %u ms)\n", NOTINIT_PASSES, want_ms);
    return fails ? 1 : 0;
}
