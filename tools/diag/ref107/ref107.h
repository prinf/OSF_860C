/* Build 107's acting step for act_test.c (ref107.c). Abort numbers of build 107: 1 integrator at its
 * limit, 2 Id above Iq, 3 hall, 4 phase sample above 650, 5 heartbeat. */
#ifndef REF107_H_
#define REF107_H_
#include <stdint.h>

typedef struct {
    int16_t  id, iq;
    uint16_t erps, hall_errors;
    uint8_t  fresh, trim_why, battery, duty, fw, trip_ready, hot;
} ref107_in_t;
typedef struct {
    int16_t  delta, wanted;
    uint8_t  state, why, abort, hold_trim;
    uint16_t entries, exits;
} ref107_out_t;

void ref107_reset(void);
void ref107_mode(uint8_t mode);
void ref107_heartbeat(uint8_t passes);
void ref107_step(const ref107_in_t *in, ref107_out_t *out);

#endif
