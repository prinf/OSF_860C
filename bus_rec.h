/*
 * bus_rec.h - the bus record (image 2, record (b); the hub's rulings of 2026-12-11 21:35 and 21:55): the highest raw
 * pack-voltage reading with its time and state, the ms at or over 57 V and 60 V with the first time of each, the signed
 * battery current - its most negative value and the ms below the zero - and the lowest battery reading before the zero.
 * OBSERVE ONLY: nothing reads it but the save.
 *
 * Taken by the main loop (diag_task), once in each ms it sees: every ms while the main loop is quicker than a ms; the ms
 * inside a flash page operation (7-10 ms, interrupts masked) and inside a save's hold are not seen. Not in SysTick: with
 * it there the recorder's worst ms added 272 cycles against the bound of 200 (tqrec_cost.py, 2026-12-11) [sim].
 * The counts are therefore ms seen, not 5 ms passes.
 * In the ride record where the shadow's cells were, behind the hall counters (DIAG_BUS_REC; diag_ride.h).
 *
 * The voltage reading: ui16_adc_voltage, the last ms's 10-bit reading (systick.c), no filter. The steps: 57 V = 669 and
 * 60 V = 704 as the hub gave them (85.2 mV a step; main.h's BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000 says 87).
 * The signed current: the battery reading's moving average before the zero is taken off (ui8_adc_battery_current_raw,
 * whole steps) x 32 minus the zero in use (ui16_adc_battery_current_zero_15b, 32 = one step): 15-bit units. Today's
 * readings stop at 0 (motor.c); this one does not. "Below the zero" is under -32 (a whole step under): the reading is
 * whole steps and the zero is not, so up to 31 under is the rounding of a current of 0.
 */
#ifndef BUS_REC_H_
#define BUS_REC_H_

#include <stdint.h>

// THE scale (the review of 767fabb, B7), here, in S and in decode.py (V_PER_STEP): 85.2 mV a step of the 10-bit reading,
// from the record of 2026-12-04 (554-559 steps at rest while the BMS showed 47.39 V; ebike-docs
// research/foc/ride-home-build78-2026-12-04). main.h's BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000 (87, "a cheap power meter")
// and the display (87 too, by the review of 767fabb) read 2.1 % higher: the line 669 is 57.0 V here and 58.2 V there
#define BUS_REC_UV_PER_STEP 85200u
#define BUS_REC_V57         669u        // 10-bit steps (57 V)
#define BUS_REC_V60         704u        // (60 V)
#define BUS_REC_NEG         (-32)       // 15-bit units: one step under the zero

// the state bits of vmax_state / imin_state
#define BUS_REC_S_ENABLED   0x01u       // the drive on
#define BUS_REC_S_BRAKE     0x02u
#define BUS_REC_S_TARGET    0x04u       // the battery target over 0 (help asked)
#define BUS_REC_S_STILL     0x08u       // diag_standstill()

typedef struct {
    uint32_t vmax_ms;           // 0: ui32_ms_counter at the highest reading; its first time
    uint32_t n57;               // 4: ms seen with the reading at or over BUS_REC_V57 ...
    uint32_t n60;               // 8: ... and BUS_REC_V60
    uint32_t first57_ms;        // 12: ui32_ms_counter at the first of them (0: none)
    uint32_t first60_ms;        // 16
    uint32_t neg_ms;            // 20: ms seen with the signed current under BUS_REC_NEG
    uint32_t imin_ms;           // 24: the ms of the most negative; its first time
    uint16_t vmax;              // 28: the highest reading, 10-bit steps (0: none yet)
    uint16_t vmax_erps;         // 30
    int16_t  imin;              // 32: the most negative signed current, 15-bit units (0: none under 0 yet)
    uint16_t imin_erps;         // 34
    uint8_t  vmax_duty;         // 36: duty step
    uint8_t  vmax_state;        // 37: BUS_REC_S_*
    uint8_t  imin_duty;         // 38
    uint8_t  imin_state;        // 39
    uint8_t  raw_low;           // 40: the lowest battery reading before the zero, whole steps, + 1 (0: none yet; 255 also
                                //     stands for 254): does the reading reach under the zero at all, or stop at 0
                                //     (the review's finding 3, research/code-review-overvoltage-design-2026-12-11.md)
    uint8_t  stops;             // 41: S's stops in this power-on (bus_stop below), at most 255 (0 when S is not in the image)
    uint16_t line;              // 42: S's line, 10-bit steps (0: not taken: no enable yet, or S not in the image)
} bus_rec_t;                    // 44 bytes
typedef char bus_rec_size_check[(sizeof(bus_rec_t) == 44u) ? 1 : -1];

typedef struct {
    uint32_t ms;
    uint16_t volt;              // ui16_adc_voltage
    uint16_t erps;
    uint16_t zero_15b;          // the battery zero in use
    uint8_t  batt_raw;          // ui8_adc_battery_current_raw
    uint8_t  duty;
    uint8_t  state;             // BUS_REC_S_*
    uint8_t  stops;             // S's count and line, copied as they are
    uint16_t line;
} bus_rec_in_t;

static inline void bus_rec_step(bus_rec_t *b, const bus_rec_in_t *in)
{
    uint32_t v = in->volt;
    b->stops = in->stops;
    b->line = in->line;
    if (v > b->vmax) {
        b->vmax = (uint16_t) v;
        b->vmax_ms = in->ms;
        b->vmax_erps = in->erps;
        b->vmax_duty = in->duty;
        b->vmax_state = in->state;
    }
    if (v >= BUS_REC_V57) {
        if (b->n57 == 0u) b->first57_ms = in->ms;
        if (b->n57 != 0xFFFFFFFFu) b->n57++;
        if (v >= BUS_REC_V60) {
            if (b->n60 == 0u) b->first60_ms = in->ms;
            if (b->n60 != 0xFFFFFFFFu) b->n60++;
        }
    }
    uint32_t low = (in->batt_raw < 254u) ? in->batt_raw + 1u : 255u;
    if ((b->raw_low == 0u) || (low < b->raw_low)) b->raw_low = (uint8_t) low;
    int32_t i = ((int32_t) in->batt_raw << 5) - (int32_t) in->zero_15b;
    if (i < BUS_REC_NEG) {
        if (b->neg_ms != 0xFFFFFFFFu) b->neg_ms++;
        if (i < b->imin) {
            b->imin = (int16_t) i;      // at least -192: a zero over 6 steps is rejected (battery_zero.h)
            b->imin_ms = in->ms;
            b->imin_erps = in->erps;
            b->imin_duty = in->duty;
            b->imin_state = in->state;
        }
    }
}

/*
 * S, the bus stop (the hub's rulings of 2026-12-11 22:26 / 22:50 / 22:52; research/overvoltage-design-2026-12-11.md 6c-6e):
 * with the controller's battery target 0 OR the brake pulled (the review of 767fabb, B1: the duty falls from the brake's own
 * ms, the target only at the main loop's next pass, up to 25 ms later) and the drive on, ONE raw bus reading over the line
 * stops the drive as the phase
 * trip's cut does (motor_disable_pwm, ui8_motor_enabled 0); the restart is today's. The line: the filtered bus reading at
 * the FIRST enable of the power-on (the pack at rest) + 18 steps (1.5 V at 85.2 mV), at most BUS_REC_V57; 0 until then.
 */
#define BUS_STOP_ADD        18u         // 1.5 V
typedef char bus_rec_scale_check[((BUS_REC_V57 == 57000000u / BUS_REC_UV_PER_STEP) && (BUS_REC_V60 == 60000000u / BUS_REC_UV_PER_STEP)
                                  && (BUS_STOP_ADD == (1500000u + BUS_REC_UV_PER_STEP / 2u) / BUS_REC_UV_PER_STEP)) ? 1 : -1];
static inline uint16_t bus_stop_line(uint32_t filtered)
{
    uint32_t l = filtered + BUS_STOP_ADD;
    return (uint16_t) ((l > BUS_REC_V57) ? BUS_REC_V57 : l);
}
static inline uint32_t bus_stop_fires(uint32_t line, uint32_t enabled, uint32_t target, uint32_t brake, uint32_t volt)
{
    return (line != 0u) && (enabled != 0u) && ((target == 0u) || (brake != 0u)) && (volt > line);
}

#endif /* BUS_REC_H_ */
