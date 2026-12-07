// M34: what ebike_app.c's Power mode reads and writes (ped_tu.c, ped_test.c)
#ifndef PED_WORLD_H_
#define PED_WORLD_H_
#include <stdint.h>
typedef struct {
    uint8_t  param, awpr, awpr_thr, cadence, boost, per_step, batt_max, sa_flag, sa_target, duty_max;
    uint16_t delta, v_x1000;
    uint8_t  setting, mode, flags, latch, rel;     // M34 commit 2: the raise's gate inputs
    // out
    uint8_t  o_target, o_duty, o_sa_target, o_cadence, o_target_pa, o_raised, o_duty_pa;
    uint16_t o_delta, o_ped;            // o_ped 0xBEEF = tq_ped_dem not written
    int      o_ramp, o_boost;
} ped_world_t;
void ref_run(ped_world_t *w);
// M34 commit 2: a following cycle in which Power mode does not run (another riding mode, the testing mode):
// ebike_control_motor has set the demand to 0, the raised target of the last Power-mode cycle is still in RAM;
// returns the battery target after apply_ped_raise, from target t with the gate's inputs of w open
uint8_t new_other(ped_world_t *w, uint8_t t);
void new_run(ped_world_t *w);
#endif
