/* The regulator pass of M18 task 1 (build 135) for act_test.c (ref135.c): foc_act.h / foc_act.c of commit 11037c9,
 * kept verbatim in this directory. Its state struct is 60 bytes, the first 60 of the present one; its input struct
 * is the present one. */
#ifndef REF135_H_
#define REF135_H_
#include <stdint.h>

#define REF135_STATE_BYTES  60
#define REF135_IN_BYTES     26
void ref135_reset(void);
void ref135_settings(const uint8_t *state);             // the setting bytes (offsets 4 ... 19 and 52 ... 55) out of the present struct
void ref135_step(const void *in);
void ref135_load(const uint8_t *state);                  // its whole state from the first REF135_STATE_BYTES of the present one (act_test.c: after a
                                                        // pass in which the two deliberately differ, so that the next passes are compared again)
const uint8_t *ref135_state(void);                      // REF135_STATE_BYTES

#endif
