/*
 * Build 131's regulator pass (foc_act.h / foc_act.c of commit fdd2882, kept verbatim in this directory) behind a
 * small interface, so that act_test.c can run it beside the present regulator: the two headers define the same
 * names and cannot share a translation unit.
 */
#include <string.h>
#include "foc_act.h"            // this directory's: build 131
#include "ref131.h"

typedef char ref131_state_check[(sizeof(foc_act_t) == REF131_STATE_BYTES) ? 1 : -1];
typedef char ref131_in_check[(sizeof(foc_act_in_t) == REF131_IN_BYTES) ? 1 : -1];
static foc_act_t a;

void ref131_reset(void) { memset(&a, 0, sizeof(a)); }
void ref131_settings(const uint8_t *b) { memcpy((uint8_t *) &a + 4, b, 16); }
void ref131_step(const void *in)
{
    foc_act_in_t i;
    memcpy(&i, in, sizeof(i));
    foc_act_step(&a, &i);
}
void ref131_load(const uint8_t *s) { memcpy(&a, s, sizeof(a)); }
const uint8_t *ref131_state(void) { return (const uint8_t *) &a; }
