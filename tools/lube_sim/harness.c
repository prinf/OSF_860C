// SPDX-License-Identifier: GPL-3.0-only
// Host-side plausibility check of the chain-lubrication mode (2026-09-13; v2 trigger
// 2026-09-19: explicit rx[8] = 9 request from the display).
//
// REAL firmware code under test (compiled, not re-typed): the chain-lube block of
// ebike_app.c — walk_assist_regulate_duty(), apply_chain_lube(), chain_lube_latch(),
// chain_lube_stop(), chain_lube_frame_update(), chain_lube_control_update() — pulled
// in verbatim through chain_lube_extract.inc (see Makefile), with the CHAIN_LUBE_* and
// WALK_ASSIST_* constants from main.h / common.h.
//
// MODELED here (deliberately crude — this checks the LOGIC of the lock/unlock and
// auto-stop rules, not the motor physics; bench truth comes from the wheel-lifted
// checklist in the 2026-09-13 log entry):
//   - motor speed: first-order response (tau 0.15 s) toward a no-load speed that is
//     linear in duty (erps_ss = K_ERPS_PER_DUTY * (duty - DUTY_OFFSET)), minus a load
//     term; a hard "hand on the wheel" stalls it. Gain chosen so that 30 erps needs
//     duty ~28 (BEMF estimate, see main.h). The PLL reads 0 under 20 erps (motor.c
//     RPM_LOW_SPEED) — modeled. Optional +-3 erps measurement jitter (hall placement).
//   - |Iq|: no-load friction 1.0 A plus 2.5 A per unit of load torque, x5 on the wire.
//   - battery-current cap: not modeled as a limiter (the load cases are meant to be
//     stopped by the rules long before the cap binds; the cap is a backstop).
//   - the 100 ms periodic frame supplies the walk bit and the lube request (rx[8] = 9
//     while the display's request is latched, else the normal riding mode); the 25 ms
//     tick runs chain_lube_control_update() and apply_chain_lube() exactly as
//     ebike_control_motor() would, plus a minimal apply_walk_assist stand-in for the
//     pre-latch walk phase (regulate toward the walk erps target).

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "common.h"
#include "ebike_app.h"

// ---------------------------------------------------------------------------
// firmware globals referenced by the extracted block (owned by ebike_app.c /
// systick.c / motor.c in the real build)
// ---------------------------------------------------------------------------
uint16_t ui16_motor_speed_erps = 0;
volatile uint8_t ui8_brake_state = 0;
uint8_t ui8_m_system_state = 0;
volatile uint8_t ui8_motor_enabled = 1;   // volatile like ebike_app.c (2026-11-04)
// the riding modes a frame may ask for: all five, or (DIAG_PAIR_ONLY, G2) Power and eMTB
#if DIAG_PAIR_ONLY
#define MODE_OK(v)  ((v) == POWER_ASSIST_MODE || (v) == eMTB_ASSIST_MODE)
#define MODES_KEPT  "1 and 4"
#else
#define MODE_OK(v)  ((v) >= POWER_ASSIST_MODE && (v) <= HYBRID_ASSIST_MODE)
#define MODES_KEPT  "1 ... 5"
#endif
static uint8_t ui8_riding_mode = OFF_MODE;
static uint8_t ui8_pedal_cadence_RPM = 0;
static uint8_t ui8_throttle_virtual = 0;
static uint8_t ui8_throttle_assist_latched = 0;
static uint8_t ui8_throttle_adc_in = 0;
static uint8_t ui8_optional_ADC_function = 0;
static uint8_t ui8_motor_iq_current_x5 = 0;
static uint8_t ui8_walk_assist_parameter = 0;
static uint8_t ui8_walk_assist_duty_cycle_counter = 0;
static uint8_t ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint16_t ui16_walk_assist_erps_target = 0;
static uint16_t ui16_walk_assist_erps_min = 0;
static uint16_t ui16_walk_assist_erps_max = 0;
static uint8_t ui8_adc_battery_current_target = 0;
uint8_t ui8_adc_battery_current_max = 143;   // not static: ebike_app.h declares it extern (systick.c overshoot cutback)
static uint8_t ui8_duty_cycle_target = 0;
static uint8_t ui8_duty_cycle_ramp_up_inverse_step = 0;
static uint8_t ui8_duty_cycle_ramp_down_inverse_step = 0;
volatile uint8_t ui8_rx_buffer[88]; // UART_NUMBER_DATA_BYTES_TO_RECEIVE (ebike_app.c)

static uint8_t ui8_chain_lube_latched = 0;
static uint8_t ui8_chain_lube_request_prev = 0;
static uint8_t ui8_riding_mode_normal = OFF_MODE;
static uint8_t ui8_chain_lube_walk_prev = 0;
static uint8_t ui8_chain_lube_walk_running_prev = 0;
static uint16_t ui16_chain_lube_ticks = 0;
static uint16_t ui16_wheel_speed_x10 = 0;
uint8_t ui8_test_mode_flag = NORMAL_RUNNING_MODE;
static uint8_t ui8_chain_lube_settled = 0;
static uint8_t ui8_chain_lube_settle_cnt = 0;
static uint8_t ui8_chain_lube_stall_cnt = 0;
static uint8_t ui8_chain_lube_sag_cnt = 0;
static uint8_t ui8_chain_lube_iq_cnt = 0;
static uint8_t ui8_chain_lube_duty_stop = 0;
static uint8_t ui8_chain_lube_iq_stop_x5 = 0;

uint8_t ui8_min(uint8_t a, uint8_t b) { return a < b ? a : b; }
uint8_t ui8_max(uint8_t a, uint8_t b) { return a > b ? a : b; }

// prototypes the extracted block relies on (declared before use in ebike_app.c)
static void walk_assist_regulate_duty(uint8_t ui8_duty_min, uint8_t ui8_duty_max);
static void chain_lube_latch(void);
static void chain_lube_stop(void);

#include "chain_lube_extract.inc"

// ---------------------------------------------------------------------------
// plant
// ---------------------------------------------------------------------------
#define TICK_S            0.025
static double g_k = 1.07;         // erps per duty: 30 erps at duty 28 (BEMF estimate, main.h comment)
#define DUTY_OFFSET       0.0
#define TAU_S             0.15
#define PLL_ZERO_UNDER    20.0   // motor.c RPM_LOW_SPEED: erps reads 0 below this
#define IQ_NOLOAD_A       1.0
#define IQ_PER_LOAD_A     2.5

static double g_erps = 0;         // true motor electrical speed
static double g_load = 0;         // 0 = free wheel; 1 = the regulator must add ~10 duty to hold speed
static int    g_stalled = 0;      // hand on the wheel: speed pinned at 0
static int    g_jitter = 0;
static uint8_t g_walk_factor = 40;

static double frand(void) { return (double) rand() / RAND_MAX; }

static void plant_step(void)
{
    double duty = ui8_duty_cycle_target;
    double erps_ss = g_k * (duty - DUTY_OFFSET) - 10.0 * g_load;
    if (ui8_adc_battery_current_target == 0 || ui8_riding_mode == OFF_MODE) erps_ss = 0;
    if (g_stalled) erps_ss = 0;
    if (erps_ss < 0) erps_ss = 0;
    double a = TICK_S / (TAU_S + TICK_S);
    g_erps += a * (erps_ss - g_erps);
    if (g_stalled) g_erps = 0;

    double meas = g_erps + (g_jitter ? (frand() * 6.0 - 3.0) : 0.0);
    if (meas < PLL_ZERO_UNDER) meas = 0;
    ui16_motor_speed_erps = (uint16_t) (meas + 0.5);

    double iq = IQ_NOLOAD_A + IQ_PER_LOAD_A * g_load + (g_stalled ? 8.0 : 0.0);
    if (ui8_adc_battery_current_target == 0 || ui8_riding_mode == OFF_MODE) iq = 0;
    ui8_motor_iq_current_x5 = (uint8_t) (iq * 5.0 + 0.5);
}

// minimal stand-in for apply_walk_assist() (pre-latch): regulate toward the walk
// target the way the real one does once the motor turns (ratio fixed at the default)
static void walk_stand_in(void)
{
    if (ui16_motor_speed_erps == 0) {
        ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_STARTUP;
        ui8_walk_assist_duty_cycle_counter = 0;
    } else {
        ui16_walk_assist_erps_target = (uint16_t) ((((uint32_t) g_walk_factor) << 8) / WALK_ASSIST_ERPS_SPEED_RATIO_DEFAULT);
        uint16_t db = ui16_walk_assist_erps_target >> 2;
        if (db < WALK_ASSIST_ERPS_DEADBAND_MIN) db = WALK_ASSIST_ERPS_DEADBAND_MIN;
        ui16_walk_assist_erps_min = ui16_walk_assist_erps_target > db ? ui16_walk_assist_erps_target - db : 0;
        ui16_walk_assist_erps_max = ui16_walk_assist_erps_target + db;
        walk_assist_regulate_duty(WALK_ASSIST_DUTY_CYCLE_MIN, WALK_ASSIST_DUTY_CYCLE_MAX);
    }
    ui8_adc_battery_current_target = ui8_min(WALK_ASSIST_ADC_BATTERY_CURRENT_MAX, ui8_adc_battery_current_max);
    ui8_duty_cycle_target = ui8_walk_assist_duty_cycle_target;
}

// ---------------------------------------------------------------------------
// display stand-in: periodic frame every 4 ticks
// ---------------------------------------------------------------------------
static uint8_t g_walk_bit = 0;
static uint8_t g_request = 0;       // display's latched lube request: rx[8] = 9 while set (v2)

static void frame(void)
{
    ui8_rx_buffer[7] = g_walk_factor;
    ui8_rx_buffer[8] = g_request ? CHAIN_LUBE_MODE : POWER_ASSIST_MODE;
    // parsed the way the periodic case does, before the riding-mode decision
    ui8_walk_assist_parameter = ui8_rx_buffer[7];
    // riding-mode decision (ebike_app.c periodic case), wheel speed ~0 so walk runs on the bit
    uint8_t ui8_walk_running = g_walk_bit;
    chain_lube_frame_update(ui8_rx_buffer[8], g_walk_bit, ui8_walk_running);
    if (ui8_chain_lube_latched) ui8_riding_mode = CHAIN_LUBE_MODE;
    else if (ui8_walk_running) ui8_riding_mode = WALK_ASSIST_MODE;
    else ui8_riding_mode = ui8_riding_mode_normal;
}

static void tick(void)
{
    // ebike_control_motor() order: lube update, mode dispatch; then the plant
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;
    chain_lube_control_update();
    switch (ui8_riding_mode) {
        case WALK_ASSIST_MODE: walk_stand_in(); break;
        case CHAIN_LUBE_MODE: if (ui8_chain_lube_latched) apply_chain_lube(); break;
        default: break;
    }
    plant_step();
}

// ---------------------------------------------------------------------------
// scenarios
// ---------------------------------------------------------------------------
static FILE *g_trace = NULL;
static double g_t = 0;
static int g_tick = 0;
static int g_fail = 0;

static void run_ticks(int n, const char *name)
{
    for (int i = 0; i < n; i++) {
        if ((g_tick & 3) == 0) frame();
        tick();
        g_tick++; g_t += TICK_S;
        fprintf(g_trace, "%s,%.3f,%d,%d,%u,%u,%u,%u,%u,%u\n", name, g_t, g_walk_bit, g_request,
                    ui8_riding_mode, ui8_chain_lube_latched, ui8_chain_lube_settled,
                    ui16_motor_speed_erps, ui8_duty_cycle_target, ui8_motor_iq_current_x5);
    }
}

static void reset_all(void)
{
    g_erps = 0; g_load = 0; g_stalled = 0; g_t = 0; g_tick = 0; g_k = 1.07;
    g_walk_bit = 0; g_request = 0;
    ui8_brake_state = 0; ui8_m_system_state = 0; ui8_motor_enabled = 1;
    ui8_pedal_cadence_RPM = 0; ui8_throttle_virtual = 0; ui8_throttle_assist_latched = 0;
    ui8_throttle_adc_in = 0; ui8_optional_ADC_function = 0;
    ui8_riding_mode = OFF_MODE;
    ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MIN;
    ui8_walk_assist_duty_cycle_counter = 0;
    ui8_chain_lube_latched = 0; ui8_chain_lube_settled = 0;
    ui8_chain_lube_walk_prev = 0; ui8_chain_lube_walk_running_prev = 0;
    ui8_chain_lube_request_prev = 0; ui8_riding_mode_normal = OFF_MODE;
    ui16_wheel_speed_x10 = 0; ui8_test_mode_flag = NORMAL_RUNNING_MODE;
    ui16_chain_lube_ticks = 0;
    ui8_chain_lube_settle_cnt = ui8_chain_lube_stall_cnt = ui8_chain_lube_sag_cnt = ui8_chain_lube_iq_cnt = 0;
    ui8_chain_lube_duty_stop = 0; ui8_chain_lube_iq_stop_x5 = 0;
    srand(1);
}

// M30 (review m30a m4): the periodic frame's riding-mode decision, compiled verbatim from ebike_app.c
static void real_decision(uint8_t ui8_walk_assist, uint8_t ui8_cruise_enabled, uint8_t ui8_cruise_legal)
{
#include "decision_extract.inc"
    (void) ui8_walk_running;
}

// the gesture: hold "-" (walk runs for `walk_s` seconds), click "+", release "-"
static void gesture(const char *name, double walk_s)
{
    g_walk_bit = 1;
    run_ticks((int) (walk_s / TICK_S), name);
    g_request = 1;                               // UP click while "-" held: display latches the request
    run_ticks(8, name);                          // 0.2 s: two frames carry rx[8] = 9
    g_walk_bit = 0;                              // release; display drops the bit ~0.4 s later (folded in)
}

static void expect(int cond, const char *what)
{
    printf("  %-58s %s\n", what, cond ? "ok" : "FAIL");
    if (!cond) g_fail++;
}

// wait until unlatched or timeout; return seconds waited
static double wait_stop(double max_s, const char *name)
{
    double t0 = g_t;
    while (ui8_chain_lube_latched && (g_t - t0) < max_s) run_ticks(1, name);
    return g_t - t0;
}

int main(int argc, char **argv)
{
    const char *out = argc > 1 ? argv[1] : "out";
    char path[512];
    snprintf(path, sizeof path, "%s/traces.csv", out);
    g_trace = fopen(path, "w");
    if (!g_trace) { perror(path); return 2; }
    fprintf(g_trace, "scenario,t,walk_bit,request,mode,latched,settled,erps,duty,iq_x5\n");

    printf("chain-lube host check — constants: target %d erps, band +-%d/+-%d, duty %d..%d, "
           "timeout %d s, settle %d s\n", CHAIN_LUBE_ERPS_TARGET, CHAIN_LUBE_ERPS_DEADBAND,
           CHAIN_LUBE_ERPS_SETTLE_BAND, CHAIN_LUBE_DUTY_CYCLE_MIN, CHAIN_LUBE_DUTY_CYCLE_MAX,
           CHAIN_LUBE_TIMEOUT_TICKS / 40, CHAIN_LUBE_SETTLE_TIMEOUT_TICKS / 40);

    // 0. M30 (M24 item 1): the rx[8] range check - every value 0 ... 255 through the firmware's own frame half, unlatched
    printf("\n[0] M30 rx[8] range check — every value 0 ... 255\n");
    {
        int bad = 0, nine = 0;
        for (int v = 0; v < 256; v++) {
            reset_all();
            ui8_riding_mode_normal = TORQUE_ASSIST_MODE;    // the last accepted mode before this frame
            chain_lube_frame_update((uint8_t) v, 0, 0);
            uint8_t want = MODE_OK(v) ? (uint8_t) v : (v == CHAIN_LUBE_MODE) ? TORQUE_ASSIST_MODE : OFF_MODE;
            if (ui8_riding_mode_normal != want) { bad++; printf("  rx[8] = %d: normal mode %d, want %d\n", v, ui8_riding_mode_normal, want); }
            if (v == CHAIN_LUBE_MODE && ui8_riding_mode_normal == TORQUE_ASSIST_MODE) nine = 1;
        }
        expect(bad == 0, MODES_KEPT " kept, 9 the lube request (mode kept), all else OFF");
        expect(nine, "9 does not overwrite the last normal mode");
        // the whole decision (review m30a m4): every rx[8] x walk bit x cruise on / legal x speed under / over both
        // thresholds x pedals: never calibration (8); 6 / 7 only from the cruise / walk arms; else 1 ... 5 or OFF
        int bad2 = 0, n = 0;
        for (int v = 0; v < 256; v++) for (int w = 0; w < 2; w++) for (int c = 0; c < 2; c++) for (int l = 0; l < 2; l++)
        for (int sp = 0; sp < 2; sp++) for (int pd = 0; pd < 2; pd++) {
            reset_all();
            ui8_riding_mode_normal = TORQUE_ASSIST_MODE;
            ui16_wheel_speed_x10 = sp ? 200 : 30;
            ui8_pedal_cadence_RPM = pd ? 50 : 0;
            ui8_rx_buffer[8] = (uint8_t) v;
            real_decision((uint8_t) w, (uint8_t) c, (uint8_t) l);
            n++;
            uint8_t normal = MODE_OK(v) ? (uint8_t) v : (v == CHAIN_LUBE_MODE ? TORQUE_ASSIST_MODE : OFF_MODE);
            uint8_t want;
            if (ui8_chain_lube_latched) want = CHAIN_LUBE_MODE;
            else if (w && !sp) want = WALK_ASSIST_MODE;
            else if (c && sp) want = (!l || pd) ? CRUISE_MODE : normal;
            else want = normal;
            if (ui8_riding_mode != want || ui8_riding_mode == TORQUE_SENSOR_CALIBRATION_MODE) {
                if (bad2++ < 5) printf("  rx[8] %d walk %d cruise %d legal %d speed %d pedals %d: mode %d, want %d\n", v, w, c, l, sp, pd, ui8_riding_mode, want);
            }
        }
        printf("  (%d cases of the real decision)\n", n);
        expect(bad2 == 0, "the decision: never 8; 6 / 7 only by cruise / walk; else " MODES_KEPT " or OFF");
    }

    // 1. nominal: latch from a 4 km/h walk, settle, run to the hard timeout, no false stop
    printf("\n[1] nominal — latch from walk, free wheel, run to the %d s timeout\n", CHAIN_LUBE_TIMEOUT_TICKS / 40);
    reset_all(); g_jitter = 1;
    gesture("nominal", 3.0);
    expect(ui8_chain_lube_latched && ui8_riding_mode == CHAIN_LUBE_MODE, "latched on the request's rising edge while walk ran");
    double t_s = wait_stop(250.0, "nominal");
    expect(!ui8_chain_lube_latched, "stopped by itself");
    printf("  ran %.1f s after latch (hard timeout is %d s); settled=%d duty_stop=%u iq_stop=%u erps_at_end=%u\n",
           t_s, CHAIN_LUBE_TIMEOUT_TICKS / 40, ui8_chain_lube_settled, ui8_chain_lube_duty_stop,
           ui8_chain_lube_iq_stop_x5, ui16_motor_speed_erps);
    expect(fabs(t_s - CHAIN_LUBE_TIMEOUT_TICKS / 40.0) < 0.2, "the stop was the hard timeout (no false load trip)");
    expect(ui8_chain_lube_settled, "reached and dwelt in the erps band");

    // 2. no latch without the request (plain walk, release)
    printf("\n[2] plain walk — hold, release, no click: must not latch\n");
    reset_all(); g_jitter = 0;
    g_walk_bit = 1; run_ticks(120, "plainwalk"); g_walk_bit = 0; run_ticks(40, "plainwalk");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == POWER_ASSIST_MODE, "not latched, back to the frame's riding mode");

    // 3. a 9 on the wire with no walk (standing / mid-ride): inert, normal riding mode kept;
    //    and engaging walk while that 9 is still held must not latch either (no rising edge)
    printf("\n[3] unexpected rx[8]=9 with no walk — inert; walk under a held 9 does not latch\n");
    reset_all(); run_ticks(40, "stray9"); g_request = 1; run_ticks(40, "stray9");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == POWER_ASSIST_MODE, "not latched, riding mode stays the last normal rx[8]");
    g_walk_bit = 1; run_ticks(120, "stray9");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "walk runs normally under the held 9, no latch");
    g_walk_bit = 0; run_ticks(8, "stray9");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == POWER_ASSIST_MODE, "back to the normal riding mode after walk");
    // a 9 from the very first frame after boot: nothing to fall back on but OFF
    reset_all(); g_request = 1; run_ticks(40, "boot9");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == OFF_MODE, "9 since boot: OFF, never mode 9");
    // the request rising on the same frame that engages walk: walk has not run a full frame
    reset_all(); run_ticks(40, "sameframe"); g_walk_bit = 1; g_request = 1; run_ticks(120, "sameframe");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "request rising with the walk bit: no latch");

    // 4. unlocks
    printf("\n[4] unlock triggers (each from a settled lube state)\n");
    #define UNLOCK_CASE(label, stmt) do { \
        reset_all(); g_jitter = 1; gesture(label, 3.0); run_ticks(400, label); \
        expect(ui8_chain_lube_latched && ui8_chain_lube_settled, label ": settled before the trigger"); \
        stmt; uint8_t sys0 = ui8_m_system_state; double tw = wait_stop(2.0, label); \
        expect(!ui8_chain_lube_latched && tw <= 0.2, label ": unlocked within 200 ms"); \
        expect(ui8_riding_mode != CHAIN_LUBE_MODE, label ": riding mode back to normal with the stop itself"); \
        run_ticks(4, label); \
        expect(ui8_riding_mode != CHAIN_LUBE_MODE, label ": riding mode re-decided by the next frame"); \
        expect(ui8_m_system_state == sys0, label ": no error bit set by the stop"); \
    } while (0)
    UNLOCK_CASE("brake",     ui8_brake_state = 1);
    UNLOCK_CASE("cadence",   ui8_pedal_cadence_RPM = 6);
    UNLOCK_CASE("vthrottle", ui8_throttle_virtual = 30);
    UNLOCK_CASE("adcthrottle", (ui8_optional_ADC_function = THROTTLE_CONTROL, ui8_throttle_adc_in = 12));
    UNLOCK_CASE("error",     ui8_m_system_state = ERROR_MOTOR_BLOCKED);
    UNLOCK_CASE("pwmoff",    ui8_motor_enabled = 0);
    UNLOCK_CASE("reqdrop",   g_request = 0);
    UNLOCK_CASE("walkagain", g_walk_bit = 1);
    UNLOCK_CASE("rolling",   ui16_wheel_speed_x10 = WALK_ASSIST_THRESHOLD_SPEED_X10);
    UNLOCK_CASE("testmode",  ui8_test_mode_flag = TESTING_MODE);

    // 4b. held request after a motor-side stop: never re-latches, normal riding returns;
    //     a fresh gesture (request dropped, then a new rising edge during walk) latches again
    printf("\n[4b] held 9 after a motor-side stop: no re-latch, normal mode; fresh gesture latches\n");
    reset_all(); gesture("held9", 3.0); run_ticks(400, "held9");
    ui8_brake_state = 1; run_ticks(8, "held9"); ui8_brake_state = 0;
    expect(!ui8_chain_lube_latched, "brake stopped it");
    run_ticks(400, "held9");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == POWER_ASSIST_MODE, "10 s of held 9: no re-latch, normal riding mode");
    g_walk_bit = 1; run_ticks(120, "held9");     // (a real display drops the request on this DOWN long click)
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "walk under the still-held 9: walk runs, no re-latch");
    expect(ui8_duty_cycle_target >= WALK_ASSIST_DUTY_CYCLE_STARTUP, "walk restarted from its startup duty, not the lube duty");
    g_request = 0; run_ticks(8, "held9"); g_request = 1; run_ticks(8, "held9");
    expect(ui8_chain_lube_latched, "request dropped and risen again while walk runs: latches");

    // 4c. request-drop unlock timing, measured from the display clearing the request
    printf("\n[4c] request-drop unlock timing\n");
    reset_all(); g_jitter = 1; gesture("droptime", 3.0); run_ticks(401, "droptime"); // off the frame grid: worst case
    g_request = 0; double tq = wait_stop(2.0, "droptime");
    printf("  unlatched %.3f s after the display cleared the request\n", tq);
    expect(!ui8_chain_lube_latched && tq <= 0.1 + 1e-9, "within one frame period (100 ms)");
    run_ticks(1, "droptime");
    expect(ui8_riding_mode == POWER_ASSIST_MODE, "the same frame hands back the normal riding mode");

    // 5. hard load after settle: hand grabs the wheel (stall)
    printf("\n[5] auto-stop: hand grabs the wheel after settle (stall)\n");
    reset_all(); g_jitter = 1; gesture("grab", 3.0); run_ticks(400, "grab");
    expect(ui8_chain_lube_settled, "settled");
    g_stalled = 1; double tg = wait_stop(5.0, "grab");
    expect(!ui8_chain_lube_latched, "stopped");
    printf("  stopped %.2f s after the grab\n", tg);
    expect(tg <= 0.5, "within 0.5 s");

    // 6. moderate load after settle: wheel touches the ground (regulator compensates)
    printf("\n[6] auto-stop: wheel touches the ground after settle (partial load)\n");
    reset_all(); g_jitter = 1; gesture("ground", 3.0); run_ticks(400, "ground");
    g_load = 1.0; double tl = wait_stop(10.0, "ground");
    expect(!ui8_chain_lube_latched, "stopped");
    printf("  stopped %.2f s after the load step (stop thresholds: duty %u, iq %u)\n", tl,
           ui8_chain_lube_duty_stop, ui8_chain_lube_iq_stop_x5);
    expect(tl <= 2.0, "within 2 s");

    // 6b. light load: only the current rises (duty barely moves)
    printf("\n[6b] auto-stop: light drag, current rises 3.5 A, speed hardly moves\n");
    reset_all(); g_jitter = 1; gesture("drag", 3.0); run_ticks(400, "drag");
    g_load = 1.4; double td = wait_stop(10.0, "drag");
    expect(!ui8_chain_lube_latched, "stopped");
    printf("  stopped %.2f s after the load step\n", td);

    // 7. grab DURING the approach (before settle)
    printf("\n[7] auto-stop: hand grabs the wheel during the descent from walk speed\n");
    reset_all(); g_jitter = 1; gesture("grabearly", 3.0); run_ticks(20, "grabearly");
    expect(ui8_chain_lube_latched && !ui8_chain_lube_settled, "latched, still approaching");
    g_stalled = 1; double te = wait_stop(5.0, "grabearly");
    expect(!ui8_chain_lube_latched, "stopped");
    printf("  stopped %.2f s after the grab\n", te);
    expect(te <= 0.5, "within 0.5 s");

    // 8. partial load during the approach: settle timeout is the backstop
    printf("\n[8] wheel already loaded at latch: no-load reference rejected\n");
    reset_all(); g_jitter = 1; g_load = 3.0; gesture("loadearly", 3.0);
    double tb = wait_stop(20.0, "loadearly");
    expect(!ui8_chain_lube_latched, "stopped");
    printf("  stopped %.2f s after latch (settle timeout %d s)\n", tb, CHAIN_LUBE_SETTLE_TIMEOUT_TICKS / 40);
    expect(tb <= CHAIN_LUBE_SETTLE_TIMEOUT_TICKS / 40.0 + 0.3, "by the settle timeout at the latest (here: the settle-time |Iq| backstop)");

    // 8b. request rising while cadence is still decaying: the edge is consumed, nothing stays
    //     pending; a second gesture (display: "+" again clears, "+" again sets) latches
    printf("\n[8b] request while cadence still nonzero: refused for good, a fresh edge latches\n");
    reset_all(); g_jitter = 1; ui8_pedal_cadence_RPM = 4;
    g_walk_bit = 1; run_ticks(120, "cadpend"); g_request = 1; run_ticks(40, "cadpend");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "no latch while cadence > 0, walk keeps running");
    ui8_pedal_cadence_RPM = 0; run_ticks(200, "cadpend");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "cadence cleared, 5 s later: still no latch (nothing pending)");
    g_request = 0; run_ticks(8, "cadpend"); g_request = 1; run_ticks(8, "cadpend");
    expect(ui8_chain_lube_latched, "fresh rising edge with cadence clear: latches");
    g_walk_bit = 0; run_ticks(400, "cadpend");
    expect(ui8_chain_lube_latched && ui8_chain_lube_settled, "runs and settles");

    // 8d. click while braking, brake released later with "-" still held: walk restarts from
    //     standstill and must NOT turn into lube mid spin-up (review finding 2026-09-19)
    printf("\n[8d] click under brake, brake released later: walk restarts, no late latch\n");
    reset_all(); g_walk_bit = 1; run_ticks(120, "brakeclick");
    ui8_brake_state = 1; g_stalled = 1; g_request = 1; run_ticks(80, "brakeclick");
    ui8_brake_state = 0; g_stalled = 0; run_ticks(200, "brakeclick");
    expect(!ui8_chain_lube_latched && ui8_riding_mode == WALK_ASSIST_MODE, "walk runs again under the held 9, no latch");

    // 8c. latch during the walk start-up ramp: a real approach from BELOW the band
    printf("\n[8c] latch during walk start-up (erps still climbing): approach from below\n");
    reset_all(); g_jitter = 1; gesture("startup", 0.35);
    expect(ui8_chain_lube_latched, "latched during the start-up ramp");
    printf("  erps at latch %u\n", ui16_motor_speed_erps);
    double tsb = g_t; while (ui8_chain_lube_latched && !ui8_chain_lube_settled && g_t - tsb < 20) run_ticks(1, "startup");
    expect(ui8_chain_lube_latched && ui8_chain_lube_settled, "settled without a false trip");
    run_ticks(400, "startup");
    expect(ui8_chain_lube_latched, "still running 10 s after settle (no false load trip)");

    // 9. weaker motor gain + tiny walk factor: walk sits at its duty floor BELOW 30 erps,
    //    so lube has to climb into the band (approach from below, regulator pushing up)
    printf("\n[9] approach from below (gain 0.55 erps/duty: walk floor-bound ~22 erps, lube needs duty ~55)\n");
    reset_all(); g_jitter = 1; g_walk_factor = 10; g_k = 0.55; gesture("frombelow", 3.0);
    printf("  erps at latch %u, duty %u\n", ui16_motor_speed_erps, ui8_duty_cycle_target);
    expect(ui8_chain_lube_latched && ui16_motor_speed_erps < CHAIN_LUBE_ERPS_TARGET - CHAIN_LUBE_ERPS_DEADBAND, "latched below the band");
    run_ticks(400, "frombelow");
    expect(ui8_chain_lube_latched && ui8_chain_lube_settled, "latched and settled without a false trip");
    run_ticks(400, "frombelow");
    expect(ui8_chain_lube_latched, "still running 10 s later");
    g_walk_factor = 40;

    // 10. no-jitter descent: how long from walk speed to the band?
    printf("\n[10] descent time from walk speed to the lube band\n");
    reset_all(); g_jitter = 0; gesture("descent", 3.0);
    double t0 = g_t; while (ui8_chain_lube_latched && !ui8_chain_lube_settled && g_t - t0 < 20) run_ticks(1, "descent");
    printf("  settled (band + 1 s dwell) %.1f s after latch; duty %u, erps %u\n", g_t - t0, ui8_duty_cycle_target, ui16_motor_speed_erps);
    expect(ui8_chain_lube_settled, "settled");

    fclose(g_trace);
    printf("\n%s (%d failures)\n", g_fail ? "FAILURES" : "all checks passed", g_fail);
    return g_fail ? 1 : 0;
}
