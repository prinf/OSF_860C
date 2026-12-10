// SPDX-License-Identifier: GPL-3.0-only
// tqbench_gen.c - the replay bench's MODELLED rides (MODEL, NOT HIS LEGS): Part A's wave (ebike-docs
// research/foc/pedal-torque-wave-part-a-2026-12-09.md section 3; glue_m47w.h's m47w_shape / m47w_raw, the same constants)
// pedalled through TODAY'S torque code (tqbench_ref.h, verbatim) and recorded by the REAL recorder (tq_rec.c, DIAG_HOST),
// so that the bench reads it exactly as it will read a block from the bike.
//   tqbench_gen KIND SCEN OUT.img TRUTH.txt
//   KIND  strokes | edges
//   SCEN  steady:RPM:NM[:TH0] | step:RPM:NM[:TH0] | root:RPM:NM | stoppush:RPM:NM | stop:RPM:NM | ramp:RPM0:RPM1:NM
//         (NM = the mean push over a crank turn; TH0 the crank's angle at the start, 45 default (160: into the bottom
//         dead spot); the event at 12 s of pedalling; ramp: RPM0 -> RPM1 over 16 s)
// OUT.img: the region with ONE block (as tqrec_test's); TRUTH.txt: what the block cannot hold -
//   "M ms raw10 nm flags"      every ms (flags 1 a reference edge = a ring sample, 2 a 0x80 reset)
//   "C ms live noexpo delta"   every get_pedal_torque call: the firmware's own live norm and outputs
//   "R ms tsum n"              after every ring sample: the ring's sum and count (ui16_TSum, ui8_TSamplesNum)
//   "E name ms"                the scenario's marks (push: the first ms with force; ev: the event; end: its end; stop:
//                              the cranks stop at the end of the run)
// THE MS, as the firmware runs it: SysTick (the PAS edges, then the ADC filter, then tqrec_tick), then the main loop
// (new_torque_sample on a transition; ebike_app_controller when (ms - last) > 25, i.e. every 26 ms (main.c); the
// recorder's tqrec_main). The main loop is modelled as running every ms with no queue delay.
// The model [estimates]: the crank angle from the cadence; the push a rectified sine twice a turn, zero within +-20
// degrees of the dead centres; Nm -> the ADC by the inverse of the linear map, his offsets (offset_set 205, range 280,
// boot zero 233, range_adj 20); 20 reference edges a turn at 9 + 18k degrees, a forward edge every 4.5 degrees (the
// stop timeout's refresh); the first reference edge after a stop only initialises; the stop timeout from the wheel
// speed (km/h = rpm / 5) by ebike_app.c's map; no back-pedalling; the crank starts at TH0 (45: the push on at once)
// and the cadence rises from 0 to RPM over the first 2 s (the start from rest; ramp: RPM0 at once).
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "diag_store.h"
#include "tqbench_ref.h"
#include "crc16_extract.inc"
#include "diag_crc_extract.inc"

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START] __attribute__((aligned(256)));
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE] __attribute__((aligned(256)));
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) return false;
    uint8_t *p = &diag_host_flash[addr - DIAG_FLASH_START];
    if (src) memcpy(p, src, 256); else memset(p, 0xFF, 256);
    return true;
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }
uint32_t tqrec_status_vals(void) { return 0; }

#define OFFSET_SET 205u
#define RANGE      280u
#define BOOT       233.0
#define DEAD       20.0
#define EV_MS      12000u           // the event, ms after the first push
#define PEDAL_MS   20000u           // the pedalling's length (ramp: 17 s)
#define START_MS   2000u            // the start from rest: the cadence 0 -> its value over 2 s (ramp: from RPM0 at once)

static FILE *tf;
static uint32_t now, last_ctrl;
static double mean_f;

static double shape(double th)          // glue_m47w.h m47w_shape
{
    double s0 = sin(DEAD * M_PI / 180.0), s = fabs(sin(th * M_PI / 180.0));
    return (s > s0) ? (s - s0) / (1.0 - s0) : 0.0;
}
static uint16_t raw_of(double nm)       // glue_m47w.h m47w_raw
{
    static const double dl[] = { 0, 9, 25, 45, 69, 137, 213, 224, 225 }, nl[] = { 0, 5, 12, 20, 27, 45, 80, 132, 160 };
    double lin = nm / (9.81 * 0.17) * 167.0 / 67.0, d = 226.0;
    if (lin <= 0.0) d = 0.0;
    else for (int i = 1; i < 9; i++) if (lin <= nl[i]) { d = dl[i - 1] + (lin - nl[i - 1]) * (dl[i] - dl[i - 1]) / (nl[i] - nl[i - 1]); break; }
    return (uint16_t) (BOOT + d + 0.5);
}

// the crank and the PAS
static double theta = 45.0, q_next;
static uint32_t edges, last_fwd;

static void pas_reset_state(void) { edges = 0; last_fwd = 0; }

// one ms: rpm and nm given; still = the bike stands (diag_standstill)
static void one_ms(double rpm, double nm, double kmh, int still, int log_ms)
{
    uint32_t fl = 0;
    uint8_t ev = 0;
    while (q_next <= theta) {                       // forward edges every 4.5 degrees; reference ones every 18
        int ref = fabs(fmod(q_next - 9.0, 18.0)) < 1e-6;
        if (ref) {
            if (edges == 0) edges = 1;              // the first after a stop: initialises only (systick.c)
            else { edges++; ui8_pas_new_transition = 1; ev |= TQREC_EV_EDGE; fl |= 1; }
        }
        last_fwd = now + 1u;
        q_next += 4.5;
    }
    uint16_t to = map_ui16((uint16_t) (kmh * 10.0), 40, 400, CADENCE_SENSOR_CALC_COUNTER_MIN / 19, CADENCE_SENSOR_TICKS_COUNTER_MIN_AT_SPEED / 19);
    if (last_fwd && (now + 1u - last_fwd) > to) {    // the stop timeout: the reset
        pas_reset_state(); ui8_pas_new_transition = 0x80; ev |= TQREC_EV_RESET; fl |= 2;
    }
    uint16_t raw10 = raw_of(nm);
    tqb_adc_ms(raw10);
    if (rpm > 0.0) ev |= TQREC_EV_CAD;
    tqrec_tick((uint16_t) (raw10 << 2), ev);
    // the main loop
    if (ui8_pas_new_transition) {
        uint8_t was = ui8_pas_new_transition;
        uint8_t pos = ui8_TSamplesPos;
        new_torque_sample();
        // 473 stages the edge's sample for EDGES inside new_torque_sample (the call left the firmware with G1-0): the
        // bench's recorder is 473's (tqrec473/), so the sample just stored is handed to it here
        if (!(was & 0x80u)) tqrec_stage_sample(ui16_TSamples[pos]);
        if ((was == 1u) && log_ms) fprintf(tf, "R %u %u %u\n", now, (unsigned) ui16_TSum, (unsigned) ui8_TSamplesNum);
    }
    if ((now - last_ctrl) > 25u) {
        last_ctrl = now;
        get_pedal_torque();
        if (log_ms) fprintf(tf, "C %u %u %u %u\n", now, (unsigned) tqb_norm(ui16_adc_torque_filtered),
                            (unsigned) ui16_adc_pedal_torque_filtered_noExpo, (unsigned) ui16_adc_pedal_torque_delta);
    }
    tqrec_main((uint8_t) still);
    if (log_ms) fprintf(tf, "M %u %u %.3f %u\n", now, (unsigned) raw10, nm, fl);
    now++;
}

static int save(void)
{
    if (!tqrec_unsaved() || !tqrec_fits()) return 0;
    tqrec_save_start(now, 0x1234u);
    for (uint32_t i = 0; i < 100000u; i++) {
        now++;
        uint8_t r = tqrec_save_step(now, 1);
        if (r != TQREC_RUNNING) return r == TQREC_DONE_OK;
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 5) { printf("usage: tqbench_gen strokes|edges SCEN OUT.img TRUTH.txt\n"); return 2; }
    int kind = !strcmp(argv[1], "strokes") ? TQREC_STROKES : !strcmp(argv[1], "edges") ? TQREC_EDGES : 0;
    char sc[16] = "";
    double r0 = 0, r1 = 0, nmm = 0;
    double th0 = 45.0;
    int n = sscanf(argv[2], "%15[a-z]:%lf:%lf:%lf", sc, &r0, &r1, &nmm);
    if (!kind || (n < 3) || (!strcmp(sc, "ramp") && (n != 4))) { printf("tqbench_gen: bad arguments\n"); return 2; }
    if (strcmp(sc, "ramp")) { if (n == 4) th0 = nmm; nmm = r1; r1 = r0; }
    theta = th0;
    if (strcmp(sc, "steady") && strcmp(sc, "step") && strcmp(sc, "root") && strcmp(sc, "stoppush") && strcmp(sc, "stop") && strcmp(sc, "ramp")) {
        printf("tqbench_gen: bad scenario %s\n", sc); return 2;
    }
    tf = fopen(argv[4], "w");
    if (!tf) { printf("cannot write %s\n", argv[4]); return 2; }
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    double sum = 0.0; for (int i = 0; i < 3600; i++) sum += shape(i / 10.0); mean_f = sum / 3600.0;
    ui16_adc_pedal_torque_offset_set = OFFSET_SET; ui16_adc_pedal_torque_range = RANGE; ui8_adc_pedal_torque_range_adj = 20;
    ui8_torque_sensor_calibration_enabled = 0;
    tqrec_boot();
    if (kind != TQREC_STROKES) tqrec_arm((uint8_t) kind);
    now = 1000; last_ctrl = 0;
    q_next = theta - fmod(theta, 4.5) + 4.5;
    for (uint32_t i = 0; i < 4200u; i++) one_ms(0.0, 0.0, 0.0, 1, 0);    // the boot (3 s) and 1.2 s at rest
    if (!tqrec.go) { printf("tqbench_gen: the recorder did not start\n"); return 1; }
    fprintf(tf, "S %s %s %.1f %.1f %.1f %u %u %u %.0f\n", argv[1], sc, r0, r1, nmm, OFFSET_SET, RANGE, (unsigned) ui16_adc_pedal_torque_offset_init, th0);
    for (uint32_t i = 0; i < 1500u; i++) one_ms(0.0, 0.0, 0.0, 1, 1);    // at rest, recorded (the ring's pause window)
    double peak = nmm / mean_f, th_ev = -1.0;
    int ev_on = 0;
    uint32_t len = strcmp(sc, "ramp") ? PEDAL_MS : 17000u, t_ev = 0, ended = 0;
    int pushed = 0;
    for (uint32_t t = 0; t < len; t++) {
        double rpm = r0, k = 1.0;
        if (!strcmp(sc, "ramp")) rpm = r0 + (r1 - r0) * ((t < 500u) ? 0.0 : (t > 16500u) ? 1.0 : (t - 500u) / 16000.0);
        else if (t < START_MS) rpm = r0 * (t + 1u) / (double) START_MS;     // the start from rest: 0 -> rpm
        if (!ev_on && strcmp(sc, "steady") && strcmp(sc, "ramp") && t >= EV_MS && fmod(theta, 180.0) < rpm * 0.006 + 1e-9) {
            ev_on = 1; t_ev = now; th_ev = theta; fprintf(tf, "E ev %u\n", now);
        }
        if (ev_on) {
            double d = theta - th_ev;
            if (!strcmp(sc, "step")) k = 2.0;
            else if (!strcmp(sc, "root")) {
                if (d < 180.0) k = 2.0; else if (!ended) { ended = 1; fprintf(tf, "E end %u\n", now); }
            } else if (!strcmp(sc, "stoppush")) k = 0.0;
            else if (!strcmp(sc, "stop")) { k = 0.0; rpm = 0.0; }
            if (!strcmp(sc, "stop") || !strcmp(sc, "stoppush")) if (now - t_ev > 4000u) break;
        }
        theta += rpm * 0.006;                       // rpm -> degrees a ms
        double nm = peak * k * shape(theta);
        if (!pushed && nm > 0.0) { pushed = 1; fprintf(tf, "E push %u\n", now); }     // the first ms with force
        one_ms(rpm, nm, (!strcmp(sc, "stop") && ev_on) ? r0 / 5.0 : rpm / 5.0, 0, 1);
    }
    fprintf(tf, "E stop %u\n", now);
    for (uint32_t i = 0; i < 400u; i++) one_ms(0.0, 0.0, 0.0, 0, 1);      // cranks still, rolling to a stop
    for (uint32_t i = 0; i < 300u; i++) one_ms(0.0, 0.0, 0.0, 1, 1);
    if (!save()) { printf("tqbench_gen: the Save failed\n"); return 1; }
    fclose(tf);
    FILE *f = fopen(argv[3], "wb");
    if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", argv[3]); return 2; }
    fclose(f);
    printf("tqbench_gen: %s %s: one block into %s, the truth in %s\n", argv[1], argv[2], argv[3], argv[4]);
    return 0;
}
