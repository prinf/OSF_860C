// M34: what ebike_app.c's Power mode reads and writes (ped_tu.c, ped_test.c)
#ifndef PED_WORLD_H_
#define PED_WORLD_H_
#include <stdint.h>
typedef struct {
    uint8_t  param, awpr, awpr_thr, cadence, boost, per_step, batt_max, sa_flag, sa_target, duty_max;
    uint16_t delta, v_x1000;
    // out
    uint8_t  o_target, o_duty, o_sa_target, o_cadence;
    uint16_t o_delta, o_ped;            // o_ped 0xBEEF = tq_ped_dem not written
    int      o_ramp, o_boost;
} ped_world_t;
void ref_run(ped_world_t *w);
void new_run(ped_world_t *w);
#endif
