// SPDX-License-Identifier: GPL-3.0-only
/*
 * FOC shadow, stage 1: the arithmetic (foc_shadow.h has the description and every
 * constant). Observe only. No hardware access and no globals; tools/diag compiles this
 * file on the host.
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include "foc_shadow.h"
#include "lead_trim.h"          // the frame: delta and the half-step term
#include "diag_analysis.h"      // diag_park(): the firmware's Park transform, re-typed there

static int32_t clamp16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return v;
}

// firmware frame -> rotor frame: (d + j q) * exp(-j (delta + eps)), as lead_trim_prepare() (systick.c)
static void to_rotor(int32_t d, int32_t q, int32_t eps, int16_t *rd, int16_t *rq)
{
    int32_t d1 = ((d * LEAD_TRIM_COS_DELTA_Q15) >> 15) + ((q * LEAD_TRIM_SIN_DELTA_Q15) >> 15);
    int32_t q1 = ((q * LEAD_TRIM_COS_DELTA_Q15) >> 15) - ((d * LEAD_TRIM_SIN_DELTA_Q15) >> 15);
    *rd = (int16_t) clamp16(d1 + ((q1 * eps) >> 15));
    *rq = (int16_t) clamp16(q1 - ((d1 * eps) >> 15));
}

// Clarke as motor.c (alpha = (2a - b - c) / 3, beta = (b - c) / sqrt 3), Q14 constants as there
static void clarke(int32_t a, int32_t b, int32_t c, int16_t *al, int16_t *be)
{
    *al = (int16_t) ((((a << 1) - (b + c)) * 5461) >> 14);
    *be = (int16_t) (((b - c) * 9459) >> 14);
}

void foc_shadow_sample(const foc_shadow_in_t *in, const int16_t *lut, foc_shadow_out_t *out)
{
    int32_t vel = in->velocity;
    uint16_t theta = (uint16_t) (in->angle + ((uint16_t) in->cordic_offset << 8));
    int32_t eps = (vel * LEAD_TRIM_EPS_MUL) >> LEAD_TRIM_EPS_SHIFT;
    int16_t al, be, d, q;

    // ---- current: the firmware's Id / Iq (15b), then the rotor frame
    clarke(((int32_t) in->raw[0] - in->bias[0]) << 3, ((int32_t) in->raw[1] - in->bias[1]) << 3,
           ((int32_t) in->raw[2] - in->bias[2]) << 3, &al, &be);
    diag_park(al, be, theta, &d, &q);
    to_rotor(d, q, eps, &out->id, &out->iq);

    // ---- the daily vector: compare offsets as ISR0 wrote them one cycle earlier, c16
    uint16_t step = (uint16_t) ((vel * FOC_SH_STEP_MUL) >> FOC_SH_STEP_SHIFT);
    uint32_t idx = (uint16_t) (in->angle - step + in->lead) >> 8;
    int32_t duty = in->duty;
    int32_t cu = (lut[(idx + FOC_SH_IDX_U) & 255u] * duty) >> 8;
    int32_t cv = (lut[(idx + FOC_SH_IDX_V) & 255u] * duty) >> 8;
    int32_t cw = (lut[(idx + FOC_SH_IDX_W) & 255u] * duty) >> 8;
    // assignment B: channel 1 sees leg W, 2 leg V, 3 leg U; the shunt readings have the sign -
    clarke(-(cw << 4), -(cv << 4), -(cu << 4), &al, &be);
    diag_park(al, be, theta, &d, &q);
    to_rotor(d, q, eps, &out->vd, &out->vq);

    // ---- feed-forward, c16
    int32_t f_q4 = FOC_SH_FQ4_NUM / (int32_t) (in->vbat_mv ? in->vbat_mv : 1u);
    if (f_q4 > 32767) f_q4 = 32767;                         // pack below 13 V: not a running drive
    int32_t f = f_q4 >> 4;
    int32_t w_psi = (((vel * f_q4) >> 10) * FOC_SH_PSI_MUL) >> 10;
    int32_t w_lq_iq = (((((vel * out->iq) >> 10) * f) >> 8) * FOC_SH_LQ_MUL) >> 12;
    int32_t w_ld_id = (((((vel * out->id) >> 10) * f) >> 8) * FOC_SH_LD_MUL) >> 12;
    // resistance of the loop (M14 item 3): R id on d, R iq on q
    int32_t r_id = (((out->id * f) >> 8) * FOC_SH_R_MUL) >> 12;
    int32_t r_iq = (((out->iq * f) >> 8) * FOC_SH_R_MUL) >> 12;
    int32_t ffd = clamp16(r_id - w_lq_iq);
    int32_t ffq = clamp16(r_iq + w_ld_id + w_psi);
    out->ffd = (int16_t) ffd;
    out->ffq = (int16_t) ffq;

    // ---- forced integrator: I_f = V - feed-forward - Kp e, with e_d = -id, e_q = iq_mean - iq
    int32_t kpe_d = (FOC_SH_KP_D * -(int32_t) out->id) >> FOC_SH_KP_SHIFT;
    int32_t kpe_q = (FOC_SH_KP_Q * ((int32_t) in->iq_mean - out->iq)) >> FOC_SH_KP_SHIFT;
    out->ifd = (int16_t) clamp16(out->vd - ffd - kpe_d);
    out->ifq = (int16_t) clamp16(out->vq - ffq - kpe_q);
}

// the cell's mean so far. While the sum fits 32 bits: sum / n as in format 0. Beyond that
// (n is 65 000 at least then) both are taken / 256 first, so that the division stays a
// 32-bit one: the mean is then right to 0.4 % of itself - it is used for the deviation and
// the limit test only; the record's mean is computed from the full sum.
static int32_t cell_mean(uint32_t lo, int8_t hi, uint32_t n)
{
    if ((n < 0x80000000u) && (((hi == 0) && (lo < 0x80000000u)) || ((hi == -1) && (lo >= 0x80000000u)))) {
        return (int32_t) lo / (int32_t) n;
    }
    int32_t sum_256 = (int32_t) (((uint32_t) (int32_t) hi << 24) | (lo >> 8));
    return sum_256 / (int32_t) (n >> 8);
}

static void cell_sum_add(uint32_t *lo, int8_t *hi, int32_t x)
{
    int64_t v = (int64_t) *hi * 4294967296LL + (int64_t) *lo;
    v += x;
    *lo = (uint32_t) v;
    *hi = (int8_t) (v >> 32);
}

uint8_t foc_shadow_cell_add(foc_shadow_cell_t *c, const foc_shadow_out_t *o)
{
    // At its end (foc_shadow.h): one more sample could carry a sum past its width. The high
    // byte moves by 1 at most per sample, a deviation is 4096 units at most.
    if ((c->n == 0xFFFFFFFFu) || (c->ifd_hi == 127) || (c->ifd_hi == -128) || (c->ifq_hi == 127) || (c->ifq_hi == -128)
            || (c->dev_d_sum > (0xFFFFFFFFu - 4097u)) || (c->dev_q_sum > (0xFFFFFFFFu - 4097u))) {
        return 1;
    }
    int32_t mean_d = 0, mean_q = 0;
    if (c->n) {
        mean_d = cell_mean(c->ifd_lo, c->ifd_hi, c->n);
        mean_q = cell_mean(c->ifq_lo, c->ifq_hi, c->n);
    }
    // the output of a regulator whose integrator sits at the cell's mean:
    // feed-forward + Kp e + mean = V - I_f + mean
    int32_t dd = clamp16(o->vd - o->ifd + mean_d), dq = clamp16(o->vq - o->ifq + mean_q);
    if (c->n && (((uint32_t) (dd * dd) + (uint32_t) (dq * dq)) > (uint32_t) (FOC_SH_LIMIT_C16 * FOC_SH_LIMIT_C16)) && (c->limit_hits != 0xFFFFu)) {
        c->limit_hits++;
    }
    int32_t ed = o->ifd - mean_d, eq = o->ifq - mean_q;
    if (c->n) {
        const uint32_t half = 1u << (FOC_SH_DEV_SHIFT - 1);
        c->dev_d_sum += ((uint32_t) ((ed < 0) ? -ed : ed) + half) >> FOC_SH_DEV_SHIFT;
        c->dev_q_sum += ((uint32_t) ((eq < 0) ? -eq : eq) + half) >> FOC_SH_DEV_SHIFT;
    }
    cell_sum_add(&c->ifd_lo, &c->ifd_hi, o->ifd);
    cell_sum_add(&c->ifq_lo, &c->ifq_hi, o->ifq);
    c->n++;
    return 0;
}

void foc_shadow_window_add(foc_shadow_t *s, const foc_shadow_in_t *in, const foc_shadow_out_t *o)
{
    const int16_t *v = &o->id;
    s->seq++;                                   // odd: being written
    s->last_in = *in;
    s->last_out = *o;
    s->samples++;
    if (s->run_n == 0u) {
        s->run_min[0] = s->run_max[0] = o->ifd;
        s->run_min[1] = s->run_max[1] = o->ifq;
    }
    for (uint32_t i = 0; i < 8u; i++) s->acc[i] += v[i];
    if (o->ifd < s->run_min[0]) s->run_min[0] = o->ifd;
    if (o->ifd > s->run_max[0]) s->run_max[0] = o->ifd;
    if (o->ifq < s->run_min[1]) s->run_min[1] = o->ifq;
    if (o->ifq > s->run_max[1]) s->run_max[1] = o->ifq;
    if (++s->run_n >= FOC_SH_WINDOW) {
        for (uint32_t i = 0; i < 8u; i++) {
            s->mean[i] = (int16_t) (s->acc[i] / (int32_t) FOC_SH_WINDOW);
            s->acc[i] = 0;
        }
        s->if_min[0] = s->run_min[0]; s->if_min[1] = s->run_min[1];
        s->if_max[0] = s->run_max[0]; s->if_max[1] = s->run_max[1];
        s->run_n = 0;
        s->windows++;
    }
    s->seq++;                                   // even: consistent
}
typedef char foc_shadow_out_check[(sizeof(foc_shadow_out_t) == 16) ? 1 : -1];
typedef char foc_shadow_in_check[(sizeof(foc_shadow_in_t) == 28) ? 1 : -1];
typedef char foc_shadow_cell_check[(sizeof(foc_shadow_cell_t) == 24) ? 1 : -1];
typedef char foc_shadow_check[(sizeof(foc_shadow_t) == 132) ? 1 : -1];
#endif /* DIAG_HOST || DIAG_BUILD */
