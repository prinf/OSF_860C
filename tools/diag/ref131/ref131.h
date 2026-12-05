/* Build 131's regulator pass for act_test.c (ref131.c): foc_act.h / foc_act.c of commit fdd2882, kept verbatim in
 * this directory. Its state struct is 52 bytes, the first 52 of the present one; its input struct is the first
 * 22 bytes of the present one. */
#ifndef REF131_H_
#define REF131_H_
#include <stdint.h>

#define REF131_STATE_BYTES  52
#define REF131_IN_BYTES     22
void ref131_reset(void);
void ref131_settings(const uint8_t *bytes4to19);        // the 16 setting bytes (offsets 4 ... 19), as the hub writes them
void ref131_step(const void *in);                       // the first REF131_IN_BYTES of the present input struct
void ref131_load(const uint8_t *state);                  // its whole state from the first REF131_STATE_BYTES of the present one (act_test.c: after a
                                                        // pass in which the two deliberately differ, so that the next passes are compared again)
const uint8_t *ref131_state(void);                      // REF131_STATE_BYTES

#endif
