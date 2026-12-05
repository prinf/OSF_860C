/*
 * The regulator pass of M18 task 1 (foc_act.h / foc_act.c of commit 11037c9, kept verbatim in this directory)
 * behind a small interface, so that act_test.c can run it beside the present regulator (stand variant): the
 * hunting counter and the ride variant's latches of task 2 must not change what the stand variant does.
 */
#include <string.h>
#include "foc_act.h"            // this directory's: build 135
#include "ref135.h"

typedef char ref135_state_check[(sizeof(foc_act_t) == REF135_STATE_BYTES) ? 1 : -1];
typedef char ref135_in_check[(sizeof(foc_act_in_t) == REF135_IN_BYTES) ? 1 : -1];
static foc_act_t a;

void ref135_reset(void) { memset(&a, 0, sizeof(a)); }
void ref135_settings(const uint8_t *s) { memcpy((uint8_t *) &a + 4, s + 4, 16); memcpy((uint8_t *) &a + 52, s + 52, 4); }
void ref135_step(const void *in)
{
    foc_act_in_t i;
    memcpy(&i, in, sizeof(i));
    foc_act_step(&a, &i);
}
void ref135_load(const uint8_t *s) { memcpy(&a, s, sizeof(a)); }
const uint8_t *ref135_state(void) { return (const uint8_t *) &a; }
