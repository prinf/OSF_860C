#!/usr/bin/env python3
"""fv_free.py - the fixed-vector step (half 1) after critique round 9: the axis table and the sequence on a FREE rotor
(research/foc/fixed-vector-step-design-2026-12-09.md in ebike-docs; round 9 = fast-loop-critique-2026-12-08.md).

  fv_free.py axes MOTOR_C        the six hall sectors: the firmware's standstill angle, the chosen axes (A: phase,
                                 D: line-to-line), and where the model's true d lies against each (round 9, 12.2)
  fv_free.py run MOTOR_C         the revised arms A, D and Q on a free rotor (round 9, 12.1)

Frames (all angles in the firmware's index frame, 256 = one electrical turn, which is the LUT index of ISR0):
  - the voltage vector at LUT index x points along x (h1_model's legs with perm 1; the alpha-beta angle of index x is
    x - 120 deg, constant to 0.3 deg: checked at the start of `run`);
  - the firmware's q at standstill = the hall sector's base + HALL_OFFSET (30 deg) + hall_reference_angle (60 steps)
    (motor.c:1498 / 1618 / 1638, :914; main.c:283); the base table is 417's (DIAG_BUILD, motor.c:238, read back
    from the 0302 elf);
  - the rotor's true q = the firmware's q + 33 deg (lead_trim.h:24-26: "Rotor q axis = firmware q axis + delta"),
    so its true d = the firmware's q - 57 deg; the rotor itself anywhere inside its hall sector;
  - forward rotation = the index increasing (the PLL's phase accumulates forward).

Plant: h1_model's (R 68 mOhm at 20 C, Vdt 1.84 V a leg, I0 0.39 A, psi1 15.0 mWb), Ld 180 / Lq 265 uH in the rotor
frame, 4 pole pairs, torque 1.5 pp (psi iq + (Ld - Lq) id iq). The rotor's mechanics: inertia J (kg m2, at the motor
shaft) and a Coulomb friction / stiction Ts (N m): it does not start until |T| > Ts. No cogging.
"""
import cmath
import math
import sys

import numpy as np

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import h1_model as M  # noqa: E402

PP = 4
PSI = 0.0150
VDT, I0 = 1.84, 0.39
S = 25.0
T = M.T
SUB = 4
BASE = [6144, 17576, 28135, 39258, 50363, 60576]          # 417's ui16_base_sector_q8_8 (q8.8)
WIDTH = [11432, 10559, 11123, 11105, 10213, 11104]        # 417's ui16_sector_angle_q8_8
HALL_OFFSET = 30.0
REF_STEPS = 60
DELTA = 33.0
PHASE_AXES = [0, 43, 85, 128, 171, 213]                    # +V, -W, +U, -V, +W, -U (index terms)
DB_COUNTS, SKIP_ABOVE, ABORT = 20, 270, 300
RAMP0 = 8
CAP_VOLTS = 3.75
AB_OFF = math.radians(-120.0)


def deg(steps):
    return steps * 360.0 / 256.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def nearest(axes, x):
    return min(axes, key=lambda a: abs(wrap(deg(a) - x)))


def sector_table():
    rows = []
    for s in range(6):
        b = BASE[s] / 256.0                       # steps
        w = WIDTH[s] / 256.0
        q_fw = deg(b) + HALL_OFFSET + deg(REF_STEPS)   # the firmware's q at standstill, degrees
        axis_a = nearest(PHASE_AXES, q_fw - 90.0)
        # the rotor anywhere in its sector: the firmware's angle from base to base + width
        lo = deg(b) + deg(REF_STEPS) + DELTA - 90.0   # true d at the sector's start
        hi = lo + deg(w)
        off_lo, off_hi = wrap(lo - deg(axis_a)), wrap(hi - deg(axis_a))
        # D: the line-to-line axis on the side of the true d (phase axis + 30 deg = + 21.33 steps)
        axis_d = int(round(axis_a + 256 / 12.0)) & 0xFF
        dlo, dhi = wrap(lo - deg(axis_d)), wrap(hi - deg(axis_d))
        rows.append(dict(s=s, q_fw=q_fw % 360, target=(q_fw - 90) % 360, axis_a=axis_a, a_lo=off_lo, a_hi=off_hi,
                         axis_d=axis_d, d_lo=dlo, d_hi=dhi))
    return rows


def axes(argv):
    print("fv_free axes: 417's sector table, HALL_OFFSET 30 deg, reference 60 steps, delta 33 deg (true q = fw q + 33)")
    print("  the rotor's true d against the chosen axis: from the sector's start to its end (degrees electrical;")
    print("  positive = ahead of the axis, so the alignment turns the rotor BACKWARD)")
    print("  %-6s %8s %10s %-14s %-18s %-14s %-18s" % ("sector", "fw q", "q - 90", "A axis (idx)", "true d - A", "D axis (idx)", "true d - D"))
    for r in sector_table():
        print("  %-6d %7.1f  %9.1f  %-14s %+6.1f ... %+6.1f    %-14s %+6.1f ... %+6.1f" % (
            r["s"], r["q_fw"], r["target"], "%d (%.1f)" % (r["axis_a"], deg(r["axis_a"])), r["a_lo"], r["a_hi"],
            "%d (%.1f)" % (r["axis_d"], deg(r["axis_d"])), r["d_lo"], r["d_hi"]))
    print("  a wrong sign of delta (true q = fw q - 33): true d - A = -63 ... -3 (the rotor turns FORWARD into the")
    print("  axis); a wrong sign of the 90 (d = q + 90): the vector 180 deg from d - the swing of a half turn")


# ---- the free-rotor plant --------------------------------------------------------------------------------------

class Plant:
    def __init__(self, lut, R, Ld, Lq, J, Ts, vdc, th0_deg):
        self.lut, self.R, self.Ld, self.Lq, self.J, self.Ts, self.vdc = lut, R, Ld, Lq, J, Ts, vdc
        self.th = math.radians(th0_deg)          # rotor d, index frame, radians
        self.th0 = self.th
        self.w = 0.0                             # electrical rad/s
        self.id = self.iq = 0.0
        self.cache = {}
        self.travel_min = self.travel_max = 0.0
        self.tq_max = 0.0

    def volts(self, idx, duty):
        """The leg voltages (U, V, W channels) about the mid-point for LUT index idx and duty step."""
        k = (idx, duty)
        if k not in self.cache:
            cap = dict(ang=[idx << 8], lead=[0], duty=[duty], vdc=self.vdc)
            self.cache[k] = M.phase_voltages(cap, self.lut, 0, 1)
        return self.cache[k]

    def i_ab(self):
        return complex(self.id, self.iq) * cmath.exp(1j * (self.th + AB_OFF))

    def cycle(self, idx, duty):
        """One PWM period; returns the current vector (index frame, amps) at ISR1's instant."""
        vu, vv, vw = self.volts(idx, duty)
        dt = T / SUB
        a1, a2 = M.A, M.A * M.A
        out = None
        for j in range(SUB):
            i = self.i_ab()
            gu = max(-1.0, min(1.0, i.real / I0))
            gv = max(-1.0, min(1.0, (i * a2).real / I0))
            gw = max(-1.0, min(1.0, (i * a1).real / I0))
            v = (2.0 / 3.0) * ((vu - VDT * gu) + (vv - VDT * gv) * a1 + (vw - VDT * gw) * a2)
            vdq = v * cmath.exp(-1j * (self.th + AB_OFF))
            vd, vq = vdq.real, vdq.imag
            did = (vd - self.R * self.id + self.w * self.Lq * self.iq) / self.Ld
            diq = (vq - self.R * self.iq - self.w * self.Ld * self.id - self.w * PSI) / self.Lq
            self.id += dt * did
            self.iq += dt * diq
            tq = 1.5 * PP * (PSI * self.iq + (self.Ld - self.Lq) * self.id * self.iq)
            self.tq_max = max(self.tq_max, abs(tq))
            wm = self.w / PP
            if abs(wm) < 1e-3 and abs(tq) <= self.Ts:
                wm = 0.0
            else:
                fr = self.Ts * (1.0 if (wm > 0 or (wm == 0 and tq > 0)) else -1.0)
                wm_new = wm + dt * (tq - fr) / self.J
                if wm != 0 and (wm_new > 0) != (wm > 0):
                    wm_new = 0.0
                wm = wm_new
            self.w = wm * PP
            self.th += self.w * dt
            tr = math.degrees(self.th - self.th0)
            self.travel_min, self.travel_max = min(self.travel_min, tr), max(self.travel_max, tr)
            if j == SUB // 2 - 1:
                out = self.i_ab() * cmath.exp(-1j * AB_OFF)      # back into the index frame
        return out


def along(i_idx, idx):
    """counts along / across the vector at LUT index idx (the firmware's Iq_filt / Id_filt at the test angle)"""
    u = cmath.exp(1j * math.radians(deg(idx)))
    z = i_idx * u.conjugate() * S
    return z.real, z.imag


class Seq:
    """The revised sequence, one arm, with the 300 abort on every 5 ms pass from the first."""

    def __init__(self, plant):
        self.p = plant
        self.hist = []          # (state, idx, duty, along)
        self.abort = None
        self.peak5 = 0.0
        self.peak1 = 0.0
        self.acc = []

    def run(self, idx, duty, n, state):
        for _ in range(n):
            if self.abort:
                return
            i = self.p.cycle(idx, duty)
            a, x = along(i, idx)
            self.hist.append((state, idx, duty, a))
            self.peak1 = max(self.peak1, abs(i) * S)
            self.acc.append(a)
            if len(self.acc) >= 95:                       # the 5 ms pass's mean (95 cycles)
                m = sum(self.acc) / len(self.acc)
                self.acc = []
                self.peak5 = max(self.peak5, abs(m))
                if abs(m) > ABORT:
                    self.abort = "5 (mean %.0f in %s)" % (m, state)

    def mean64(self):
        return sum(h[3] for h in self.hist[-64:]) / 64.0


def ms(x):
    return int(round(x * M.PWM_HZ / 1000.0))


def cap_steps(vdc):
    return min(48, int(CAP_VOLTS / (0.55 * vdc / 256.0)))


def ramp(sq, idx, vdc):
    cap = cap_steps(vdc)
    d = RAMP0
    while d <= cap:
        sq.run(idx, d, ms(20), "ramp")
        if sq.abort:
            return None
        if sq.mean64() > DB_COUNTS:
            return d
        d += 1
    sq.abort = "8 (no dead band under %d)" % cap
    return None


def arm_a(lut, R, J, Ts, vdc, off_deg, align_step=1, levels=(1, 2, 3, 4)):
    axis = 0
    p = Plant(lut, R, 180e-6, 265e-6, J, Ts, vdc, deg(axis) + off_deg)
    sq = Seq(p)
    db = ramp(sq, axis, vdc)
    res = dict(db=db, levels=[], abort=None)
    if db is None:
        res["abort"] = sq.abort
        return res, p, sq
    t_al = len(sq.hist)
    sq.run(axis, db + align_step, ms(500), "align")
    res["align_mean"] = sq.mean64()
    res["travel_ramp_align"] = (p.travel_min, p.travel_max)
    res["off_after_align"] = math.degrees(p.th) - deg(axis)
    last = None
    for n in levels:
        if last and last[1] * (n / float(last[0])) > SKIP_ABOVE:
            res["levels"].append((n, None))
            continue
        sq.run(axis, db + n, ms(100), "level+%d" % n)
        if sq.abort:
            break
        m = sq.mean64()
        res["levels"].append((n, m))
        last = (n, m)
        sq.run(axis, db, ms(100), "db")
    res["abort"] = sq.abort
    res["peak5"], res["peak1"] = sq.peak5, sq.peak1
    res["travel"] = (p.travel_min, p.travel_max)
    res["tq_max"] = p.tq_max
    return res, p, sq


def arm_q(lut, R, J, Ts, vdc, off_deg, Lq=265e-6, step=5, qms=3.0, dir_sign=-1, db_err=0):
    """Arm Q revised (round 9, point 7, with its geometry corrected): 90 deg from a LINE-TO-LINE axis is a PHASE
    axis, so the d reference and the q step can both lie on line-to-line axes only with two alignments:
      1. the D axis (line-to-line, A + 21 steps): ramp to db_D, align at db_D + 1 for 0.5 s; 0 for 20 ms;
         the d reference: an unramped step at db_D + step along D for qms; 0 for 50 ms;
      2. the A axis (phase, D - 21: the rotor turns 30 deg backward): db_D + 1 for 0.5 s (the alignment); 0 for 20 ms;
         the q step: the same duty at A - 64 steps (a line-to-line axis, backward torque) for qms; 0 for 20 ms.
    Lq = Ld x (the d step's current / the q step's) at 0.25 / 0.5 / 1 ms. db_err: both steps' db one step off."""
    ax_a, ax_d = 0, 21
    p = Plant(lut, R, 180e-6, Lq, J, Ts, vdc, deg(ax_a) + off_deg)
    sq = Seq(p)
    db = ramp(sq, ax_d, vdc)
    if db is None:
        return dict(abort=sq.abort)
    sq.run(ax_d, db + 1, ms(500), "align D")
    sq.run(ax_d, 0, ms(20), "zero")
    k0 = len(sq.hist)
    sq.run(ax_d, db + db_err + step, ms(qms), "d-step")
    d_trace = [h[3] for h in sq.hist[k0:]]
    sq.run(ax_d, 0, ms(50), "zero")
    sq.run(ax_a, db + 1, ms(500), "align A")
    sq.run(ax_a, 0, ms(20), "zero")
    qidx = (ax_a + dir_sign * 64) & 0xFF
    tr0 = p.th
    k1 = len(sq.hist)
    sq.run(qidx, db + db_err + step, ms(qms), "q-step")
    q_trace = [h[3] for h in sq.hist[k1:]]
    tr_q_end = math.degrees(p.th - tr0)
    sq.run(qidx, 0, ms(20), "zero")
    tr_q_after = math.degrees(p.th - tr0)
    est = [180e-6 * d_trace[ms(t)] / q_trace[ms(t)] for t in (0.25, 0.5, 1.0)]
    return dict(db=db, d_end=d_trace[-1], q_end=q_trace[-1], q_peak=max(abs(x) for x in q_trace),
                lq_est=est[2], lq_ests=est, travel_q=tr_q_end, travel_q_after=tr_q_after, abort=sq.abort,
                peak5=sq.peak5, tq_max=p.tq_max)


def run(argv):
    lut = M.load_lut(argv[0])
    # the frame check: the alpha-beta angle of index x is x - 120 deg
    for x in (0, 21, 43, 64, 85, 128, 171, 213):
        cap = dict(ang=[x << 8], lead=[0], duty=[100], vdc=1.0)
        vu, vv, vw = M.phase_voltages(cap, lut, 0, 1)
        v = vu + vv * M.A + vw * M.A * M.A
        assert abs(wrap(math.degrees(cmath.phase(v)) - deg(x) + 120.0)) < 1.0, x
    R20 = 0.068
    print("fv_free run: free rotor, pp 4, psi1 15.0 mWb, Ld 180 / Lq 265 uH, Vdt 1.84 V, I0 0.39 A, s 25; no cogging")
    print("  the revised arm A: ramp from %d (1 step / 20 ms, cap %.2f V) to 20 counts = db; ALIGNMENT db + 1 for 0.5 s;"
          % (RAMP0, CAP_VOLTS))
    print("  levels db + 1 ... + 4 (100 ms, db between, skip above 270); the 300 abort on every 5 ms pass")
    print("\n== arm A: true d ahead of the axis by OFF (3 ... 63 deg, round 9); J, Ts the rotor's inertia and stiction")
    print("  %-5s %-14s %-11s %3s %-24s %6s %8s %-26s %s" % ("OFF", "J / Ts", "batt / R", "db", "travel ramp+align (deg el)",
                                                        "left", "peak 5ms", "levels +1..+4 (counts)", "abort"))
    print("  (then: the whole arm's travel, deg el, and the largest torque at the motor shaft, N m)")
    for off in (3, 18, 33, 48, 63):
        for J, Ts in ((0.5e-4, 0.02), (1e-4, 0.06), (2e-4, 0.15)):
            for vdc, R in ((54.6, R20 * (1 - 0.00393 * 15)), (42.0, R20 * (1 + 0.00393 * 40))):
                r, p, sq = arm_a(lut, R, J, Ts, vdc, off)
                if r["db"] is None:
                    print("  %+4d  %-14s %-11s  --  %s" % (off, "%.1e/%.2f" % (J, Ts), "%.0f/%.0f" % (vdc, R * 1e3), r["abort"]))
                    continue
                lv = " ".join("-" if m is None else "%.0f" % m for n, m in r["levels"])
                print("  %+4d  %-14s %-11s %3d  %+7.1f ... %+6.1f        %+6.1f %8.0f  %-26s %-6s arm %+6.1f ... %+5.1f  T %.2f" % (
                    off, "%.1e/%.2f" % (J, Ts), "%.0f/%.0f" % (vdc, R * 1e3), r["db"], r["travel_ramp_align"][0],
                    r["travel_ramp_align"][1], r["off_after_align"], r["peak5"], lv, r["abort"] or "",
                    r["travel"][0], r["travel"][1], r["tq_max"]))
    print("\n  the torque in the alignment: at most 1.5 pp psi I sin(OFF); in 'counts worth' (q current) at most")
    print("  the alignment's mean x sin(63 deg) = 0.89 x mean")
    # a wrong frame: the vector 180 deg from the rotor's d (+ OFF)
    print("\n== arm A with a WRONG frame (the vector at d + 180 + OFF): the swing")
    for off in (3, 33, 63):
        for J, Ts in ((1e-4, 0.06),):
            r, p, sq = arm_a(lut, R20, J, Ts, 54.6, 180 + off)
            print("  OFF %+4d: db %s, travel %+.0f ... %+.0f deg el (%.1f hall sectors), peak 5 ms mean %.0f, peak cycle %.0f counts, abort %s"
                  % (off, r["db"], r["travel"][0], r["travel"][1], (r["travel"][1] - r["travel"][0]) / 60.0,
                     r["peak5"], r["peak1"], r["abort"]))
    # arm Q revised
    print("\n== arm Q revised: on the D axis (line-to-line); align db+1; an unramped step along d, then the same step at")
    print("   the A axis - 90 deg (backward, line-to-line) after re-aligning on A, each db_D + 5 for 3 ms; Lq from the ratio at 0.25 ms x Ld (180 uH)")
    print("  %-5s %-14s %-11s %-6s %3s %8s %8s %8s %-22s %s" % ("OFF", "J / Ts", "batt / R", "Lq", "db", "d end", "q end",
                                                            "Lq est", "q travel (end/+20ms)", "abort"))
    for off in (-27, 3, 33):
        for J, Ts in ((0.5e-4, 0.02), (1e-4, 0.06)):
            for vdc, R in ((54.6, R20), (42.0, R20 * (1 + 0.00393 * 40))):
                for Lq in (180e-6, 265e-6, 350e-6):
                    q = arm_q(lut, R, J, Ts, vdc, off, Lq=Lq)
                    if "db" not in q:
                        print("  %+4d  -- %s" % (off, q["abort"]))
                        continue
                    print("  %+4d  %-14s %-11s %-6.0f %3d %8.0f %8.0f %8.0f   %+6.1f / %+6.1f        %s  T %.2f" % (
                        off, "%.1e/%.2f" % (J, Ts), "%.0f/%.0f" % (vdc, R * 1e3), Lq * 1e6, q["db"], q["d_end"],
                        q["q_end"], q["lq_ests"][0] * 1e6, q["travel_q"], q["travel_q_after"], q["abort"] or "", q["tq_max"]))
    print("\n  the dead band's error cancels: the same arm with the step's db taken one step high / low (Lq 265):")
    for e in (-1, 0, 1):
        q = arm_q(lut, R20, 1e-4, 0.06, 54.6, 3, db_err=e)
        print("    db %+d: Lq est %s uH (0.25 / 0.5 / 1 ms), d end %.0f, q end %.0f counts" % (e, " / ".join("%.0f" % (x * 1e6) for x in q["lq_ests"]), q["d_end"], q["q_end"]))
    print("\n  the old arm Q for comparison (db_A + 2, 20 ms, 90 deg from the phase axis, free rotor, OFF 3, J 1e-4 / Ts 0.06):")
    p = Plant(lut, R20, 180e-6, 265e-6, 1e-4, 0.06, 54.6, 3.0)
    sq = Seq(p)
    db = ramp(sq, 0, 54.6)
    sq.run(0, db + 1, ms(500), "align")
    sq.run(0, 0, ms(20), "zero")
    t0 = p.th
    k = len(sq.hist)
    sq.run(0 - 64 & 0xFF, db + 2, ms(20), "q-old")
    tr = [h[3] for h in sq.hist[k:]]
    print("    end %.0f counts, peak %.0f, travel %+.0f deg el in 20 ms" % (tr[-1], max(abs(x) for x in tr),
                                                                       math.degrees(p.th - t0)))


def main(argv):
    if len(argv) < 3 or argv[1] not in ("axes", "run"):
        sys.exit(__doc__)
    (axes if argv[1] == "axes" else run)(argv[2:])


if __name__ == "__main__":
    main(sys.argv)
