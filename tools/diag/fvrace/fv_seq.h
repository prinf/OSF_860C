// fv_race: what the harness needs from a sequencer. The stand-in (fv_standin.c) implements the page
// (hub research/foc/fixed-vector-step-design-2026-12-09.md, 077c321); the firmware's sequencer, when the go comes,
// provides the same names and must pass the same harness unchanged.
#ifndef FV_SEQ_H
#define FV_SEQ_H
#include <stdint.h>

enum { FV_IDLE = 0, FV_ARMING, FV_RAMP, FV_ALIGN, FV_LEVELS, FV_PULSES, FV_REST, FV_DONE, FV_ABORTED };
enum { FV_RUN_A = 1, FV_RUN_D, FV_RUN_Q, FV_RUN_KA, FV_RUN_KB, FV_RUN_KC };
#define FV_KEY              0xA5u
#define FV_TRIP_LOW_LEVEL2  160000u           // 400 counts, squared
#define FV_CAP_COMPILED     37u

typedef struct {
    volatile uint8_t  state, abort, refused, ended, stop, trip_low, run;
    volatile uint16_t token;                  // the hub's one aligned 16-bit write: FV_KEY << 8 | run
    // read by ISR0 under fv_drive only
    volatile uint16_t hold_duty, pulse_duty, ceiling;
    volatile uint8_t  pulse_n;                // cycles left in a pulse; ISR0 counts it down
} fv_pub_t;

extern volatile uint8_t fv_drive;            // the one switch (X5)
extern fv_pub_t fv;

void fv_pass(void);                           // every 5 ms, in the tick
uint8_t fv_app_duty_held(void);               // read FIRST in update_duty_cycle: 1 -> it writes 0 and returns (X1, as
                                              // fv_race found it must be: a zero written after it leaves ISR0 a window)
void fv_tick(void);                           // every 1 ms, in the tick after update_duty_cycle: the app's duty 0 (a belt)
uint8_t fv_trip_low(void);                    // read by the 1 ms trip service (motor.c:366): min(level, 400)
#endif
