// recipe 8's frame copy candidates, compiled as the firmware is (GCC 11.3.1 -Os, cortex-m0), timed on m0emu
#include <stdint.h>

// the signals recipe 5 reads (stand-ins of the same widths; the code reaches them through literal-pool addresses as the
// firmware does)
volatile uint16_t ui16_motor_speed_erps, ui16_g_duty_cycle, ui16_adc_torque_filtered;
uint8_t motor_isr[76], lead_trim_obs[32];
uint8_t ui8_controller_adc_battery_current_target, ui8_pedal_cadence_RPM, ui8_motor_enabled, ui8_brake_state;

// section 10.1's struct, 30 B
typedef struct {
    int16_t id, iq, rd, rq, vd, vq, pll;
    uint16_t six, gref, gfac, cap, bus, floor, sum;
    uint8_t duty, stop;
} loop_obs_t;
volatile loop_obs_t loop_obs;
typedef char loop_obs_size[(sizeof(loop_obs_t) == 30) ? 1 : -1];

#define W(o, p) do { x = *(const volatile uint16_t *) (p); f[o] = (uint8_t) x; f[(o) + 1] = (uint8_t) (x >> 8); } while (0)
#define B(o, p) f[o] = *(const volatile uint8_t *) (p)

// the calibration: recipe 5's copy as rec_catalogue.h has it (the common prefix, then the case)
__attribute__((noinline)) void copy_r5(uint8_t *f)
{
    uint32_t x;
    W(0, &ui16_motor_speed_erps); W(2, &ui16_g_duty_cycle);
    B(4, motor_isr + 2); B(5, &ui8_controller_adc_battery_current_target);
    W(6, &ui16_adc_torque_filtered); W(8, lead_trim_obs + 6); W(10, lead_trim_obs + 4);
    B(12, &ui8_pedal_cadence_RPM); B(13, &ui8_motor_enabled); B(14, &ui8_brake_state);
}

// recipe 8, the generator's way: a signal at a time, bytes stored
__attribute__((noinline)) void copy8_gen(uint8_t *f)
{
    uint32_t x;
    const volatile uint8_t *s = (const volatile uint8_t *) &loop_obs;
    W(0, s + 0); W(2, s + 2); W(4, s + 4); W(6, s + 6); W(8, s + 8); W(10, s + 10); W(12, s + 12); W(14, s + 14);
    W(16, s + 16); W(18, s + 18); W(20, s + 20); W(22, s + 22); W(24, s + 24); W(26, s + 26); B(28, s + 28); B(29, s + 29);
}

// recipe 8 as one block: the struct's 15 halfwords to the slot (a slot is at a multiple of 30 B from an 8-aligned ring:
// always even)
__attribute__((noinline)) void copy8_block(uint8_t *f)
{
    const volatile uint16_t *s = (const volatile uint16_t *) &loop_obs;
    uint16_t *d = (uint16_t *) f;
    for (uint32_t i = 0; i < 15u; i++) d[i] = s[i];
}

// the same, unrolled
__attribute__((noinline)) void copy8_block_u(uint8_t *f)
{
    const volatile uint16_t *s = (const volatile uint16_t *) &loop_obs;
    uint16_t *d = (uint16_t *) f;
    d[0] = s[0]; d[1] = s[1]; d[2] = s[2]; d[3] = s[3]; d[4] = s[4]; d[5] = s[5]; d[6] = s[6]; d[7] = s[7];
    d[8] = s[8]; d[9] = s[9]; d[10] = s[10]; d[11] = s[11]; d[12] = s[12]; d[13] = s[13]; d[14] = s[14];
}

// recipe 8 over two ms, the generator's way: the first 16 B, then the last 14 B
__attribute__((noinline)) void copy8_half_a(uint8_t *f)
{
    uint32_t x;
    const volatile uint8_t *s = (const volatile uint8_t *) &loop_obs;
    W(0, s + 0); W(2, s + 2); W(4, s + 4); W(6, s + 6); W(8, s + 8); W(10, s + 10); W(12, s + 12); W(14, s + 14);
}
__attribute__((noinline)) void copy8_half_b(uint8_t *f)
{
    uint32_t x;
    const volatile uint8_t *s = (const volatile uint8_t *) &loop_obs;
    W(16, s + 16); W(18, s + 18); W(20, s + 20); W(22, s + 22); W(24, s + 24); W(26, s + 26); B(28, s + 28); B(29, s + 29);
}

// the second calibration: recipe 2's copy as rec_catalogue.h has it
volatile uint8_t ui8_throttle_adc_in; volatile uint16_t ui16_wheel_speed_x10;
__attribute__((noinline)) void copy_r2(uint8_t *f)
{
    uint32_t x;
    W(0, &ui16_motor_speed_erps); W(2, &ui16_g_duty_cycle);
    B(4, motor_isr + 2); B(5, &ui8_controller_adc_battery_current_target);
    W(6, &ui16_adc_torque_filtered); B(8, &ui8_throttle_adc_in); B(9, &ui8_pedal_cadence_RPM);
    W(10, &ui16_wheel_speed_x10); B(12, &ui8_motor_enabled);
}

// the publish (10.1): ISR1's and the rules' accumulators taken in a critical section and cleared, then the means into
// loop_obs. The divides are XMCLib's __aeabi_idiv in the firmware; here a stub (its measured cost is added by r8cost.py)
typedef struct { int32_t s[7]; uint32_t n; uint16_t sum_max; uint8_t duty_at; } loop_acc_t;
volatile loop_acc_t loop_acc;
volatile uint16_t lr_six, lr_gref, lr_gfac_min, lr_cap, lr_bus, lr_floor_max; volatile uint8_t lr_stop;
int __aeabi_idiv(int a, int b) { return a; }
__attribute__((noinline)) void loop_publish(void)
{
    int32_t s[7]; uint32_t n, sm, du;
    __asm volatile ("cpsid i" ::: "memory");
    for (uint32_t i = 0; i < 7u; i++) { s[i] = loop_acc.s[i]; loop_acc.s[i] = 0; }
    n = loop_acc.n; loop_acc.n = 0; sm = loop_acc.sum_max; loop_acc.sum_max = 0; du = loop_acc.duty_at;
    __asm volatile ("cpsie i" ::: "memory");
    if (n) { loop_obs.id = (int16_t) (s[0] / (int32_t) n); loop_obs.iq = (int16_t) (s[1] / (int32_t) n);
             loop_obs.rd = (int16_t) (s[2] / (int32_t) n); loop_obs.rq = (int16_t) (s[3] / (int32_t) n);
             loop_obs.vd = (int16_t) (s[4] / (int32_t) n); loop_obs.vq = (int16_t) (s[5] / (int32_t) n);
             loop_obs.pll = (int16_t) (s[6] / (int32_t) n); }
    loop_obs.six = lr_six; loop_obs.gref = lr_gref; loop_obs.gfac = lr_gfac_min; lr_gfac_min = 0xFFFFu;
    loop_obs.cap = lr_cap; loop_obs.bus = lr_bus; loop_obs.floor = lr_floor_max; lr_floor_max = 0;
    loop_obs.sum = (uint16_t) sm; loop_obs.duty = (uint8_t) du; loop_obs.stop = lr_stop;
}

uint8_t slot[64] __attribute__((aligned(8)));

void _start(void) { for (;;) { } }
