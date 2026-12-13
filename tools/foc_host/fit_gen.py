#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fit_gen.py - Currents cards (recipe 6) from a motor whose R, L, flux, dead time, frame and channels are KNOWN, for
fit_stop.py's test and the hub's rehearsal (the hub's request of 2026-12-13 01:01). The cycles go through 553's own
recipe-6 code (rec_card_test --feed: pw_isr0 / pw_isr1 / pw_pass and the engine's Save), never through a writer of ours.

THE MOTOR [calc]: a surface-magnet dq motor (Ld = Lq = L), the speed given (constant, or a ramp), integrated with RK4
at 8 steps a PWM cycle. Each phase loses the dead time's voltage, -Vdt x sign(i), the common mode removed.
THE FIRMWARE'S FRAME, as replay.c reads it (validated against the drive's model by replay_test.py lines 1 and 3):
  - record n's angle is the rotor's d axis at the cycle's start (n T) less the frame offset `delta` (the nominal 33 deg;
    the true one may differ: that is the frame's error);
  - its readings are sampled at (n + 0.5) T: reading_k = zero_k - 25 x gain_k x i_k (+ noise), 12 bits;
  - its duty and the lead in force act over [(n + 1) T, (n + 2) T]: the stator vector at 2 pi ((angle + lead) / 65536
    + 1/3), duty x bus x 0.0021477 V (the firmware's table: l1w.c frames_init gives 0.105237 V a step at 49 V and the
    1/3 turn).
THE DRIVE: open loop. The card's lead is fixed; the duty is the voltage the target current needs at the moment's
speed (R, L, flux, the dead time's fundamental 4/pi Vdt along the current), sigma-delta dithered to whole steps, so
the motor settles near the target and the records hold the duty that acted. 30 ms of settling before the feed starts.

    fit_gen.py SPEC.json FEED       the feed for rec_card_test --feed (one card a SPEC entry)
SPEC: {"motor": {"R":, "L":, "psi":, "vdt":, "delta_deg":, "gains": [3], "zeros": [3], "noise": counts, "vbus":, "seed":},
       "cards": [{"erps":, "id":, "iq":, "erps_per_s": 0, "label":, "swap_vw": false, "angle_sign": 1, "bus_scale": 1,
                  "m2": {"id":, "iq":, "dvbus": 0}, "switch_at": 480}]}
  m2's dvbus: the bus that many volts away from the card's from the switch on (the motor driven at it, the records saying it)
  m2: the card's second moment at another load (the session's runs 2-8: light then medium brake): from cycle switch_at
  on, the target and the lead are m2's (the current set to it at once: the stand's change takes seconds, the host's
  card 20 ms). rec_card_test --feed's windows hold the feed's cycles 156-175 to 431 and 537-556 on (found by matching
  the records to the feed, 2026-12-13): 480 lies between them.
  swap_vw: the v and w readings written swapped (a control); angle_sign -1: the angle written negated (a control);
  bus_scale: the bus the window's state takes, times this (a control: a wrong bus scale). The motor is driven as it
  should be in every case: only the record is wrong.
"""
import cmath
import json
import math
import random
import sys

PWM_T = 1.0 / 19047.6
SAMPLE_FRAC = 0.5
V_PER_DUTY_PER_V = 0.105236922 / 49.0       # l1w.c frames_init on the firmware's table
IDX_TO_V = 1.0 / 3.0
COUNTS_PER_A = 25.0
V_PER_STEP = 0.0852                         # decode.py: the window state's bus, volts a step
A1 = cmath.exp(-2j * math.pi / 3)
SUBSTEPS = 8
CYCLES = 4000                               # 210 ms a card: rec_card_test used about 840 (it says how many; past the end fails)


def sgn(x):
    return (x > 0) - (x < 0)


class Motor:
    def __init__(self, m):
        self.R, self.L, self.psi, self.vdt = m["R"], m["L"], m["psi"], m["vdt"]
        self.i = 0j                         # dq, the true rotor frame

    def deriv(self, i, v_ab, th, w):
        ia = i * cmath.exp(1j * th)         # the stator's (amplitude-invariant)
        ph = (ia.real, (ia * A1).real, (ia * A1.conjugate()).real)          # u, v at -120 deg, w at +120 (replay.c's Clarke)
        e = [-self.vdt * sgn(x) for x in ph]
        m = sum(e) / 3.0
        e = [x - m for x in e]
        dt_ab = (2.0 / 3.0) * (e[0] + e[1] * A1.conjugate() + e[2] * A1)
        v = (v_ab + dt_ab) * cmath.exp(-1j * th)
        return (v - self.R * i - 1j * w * self.L * i - 1j * w * self.psi) / self.L

    def step(self, v_ab, th0, w0, acc, dt):
        """dt of the stator voltage v_ab, the rotor from th0 at w0 with acc (rad/s2)"""
        def at(t):
            return th0 + w0 * t + 0.5 * acc * t * t, w0 + acc * t
        h = dt / SUBSTEPS
        t = 0.0
        for _ in range(SUBSTEPS):
            i = self.i
            a, wa = at(t)
            b, wb = at(t + h / 2)
            c, wc = at(t + h)
            k1 = self.deriv(i, v_ab, a, wa)
            k2 = self.deriv(i + h / 2 * k1, v_ab, b, wb)
            k3 = self.deriv(i + h / 2 * k2, v_ab, b, wb)
            k4 = self.deriv(i + h * k3, v_ab, c, wc)
            self.i = i + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            t += h


def card(mot, m, c, rnd, n_cycles):
    """(the card's line, its records): the records start after 30 ms of settling"""
    vbus_steps = round(m["vbus"] / V_PER_STEP)
    vbus = vbus_steps * V_PER_STEP
    vpd = V_PER_DUTY_PER_V * vbus
    delta = math.radians(m["delta_deg"])
    w0 = 2 * math.pi * c["erps"]
    acc = 2 * math.pi * c.get("erps_per_s", 0.0)
    targets = [complex(c["id"], c["iq"])]
    if c.get("m2"):
        targets.append(complex(c["m2"]["id"], c["m2"]["iq"]))
    switch_at = c.get("switch_at", 480)
    D = 4.0 / math.pi * m["vdt"]

    def v_need(w, target):
        u = target / abs(target) if abs(target) > 1e-9 else 1j
        return (m["R"] + 1j * w * m["L"]) * target + 1j * w * m["psi"] + D * u
    # the lead, fixed for a moment: the voltage's angle at the card's mean speed (the records' middle)
    w_mid = w0 + acc * (0.03 + 0.5 * n_cycles * PWM_T)
    leads = [round(((delta + w_mid * 1.5 * PWM_T + cmath.phase(v_need(w_mid, tg))) / (2 * math.pi) - IDX_TO_V) * 65536) % 65536
             for tg in targets]
    target, lead = targets[0], leads[0]
    vbus2 = round((m["vbus"] + (c.get("m2") or {}).get("dvbus", 0.0)) / V_PER_STEP) * V_PER_STEP     # the second moment's bus
    settle = int(0.03 / PWM_T)
    mot.i = target
    th = rnd.uniform(0, 2 * math.pi)        # the rotor's d axis at the first cycle's start
    sd = 0.0                                # the dither's error, duty steps
    pending = 0j                            # the voltage the cycle before decided (acts in this one)
    recs = []
    for n in range(-settle, n_cycles):
        if n == switch_at and len(targets) > 1:
            target, lead = targets[1], leads[1]
            mot.i = target
            vbus_steps, vpd = round(vbus2 / V_PER_STEP), V_PER_DUTY_PER_V * vbus2
        t_rel = (n + settle) * PWM_T
        w = w0 + acc * t_rel
        ang_true = th - delta               # the angle the firmware holds for this cycle
        ang = round(ang_true / (2 * math.pi) * 65536) % 65536
        # the readings at (n + 0.5) T: the first half of the cycle, under the voltage decided the cycle before
        mot.step(pending, th, w, acc, SAMPLE_FRAC * PWM_T)
        th_s, w_s = th + w * SAMPLE_FRAC * PWM_T + 0.5 * acc * (SAMPLE_FRAC * PWM_T) ** 2, w + acc * SAMPLE_FRAC * PWM_T
        ia = mot.i * cmath.exp(1j * th_s)
        ph = (ia.real, (ia * A1).real, (ia * A1.conjugate()).real)          # u, v at -120 deg, w at +120 (replay.c's Clarke)
        rd = [min(4095, max(0, round(m["zeros"][k] - COUNTS_PER_A * m["gains"][k] * ph[k] + rnd.gauss(0, m["noise"]))))
              for k in range(3)]
        mot.step(pending, th_s, w_s, acc, (1 - SAMPLE_FRAC) * PWM_T)
        # this cycle's duty: the need at the speed it will act at (1.5 cycles on), dithered to whole steps
        want = abs(v_need(w + acc * 1.5 * PWM_T, target)) / vpd
        duty = max(0, min(255, int(math.floor(want + sd + 0.5))))
        sd += want - duty
        chi = 2 * math.pi * ((ang + lead) / 65536.0 + IDX_TO_V)
        pending = duty * vpd * cmath.exp(1j * chi)
        th = th + w * PWM_T + 0.5 * acc * PWM_T * PWM_T
        if n >= 0:
            if c.get("swap_vw"):
                rd[1], rd[2] = rd[2], rd[1]
            a_rec = ang if c.get("angle_sign", 1) == 1 else (-ang) % 65536
            recs.append((rd[0], rd[1], rd[2], a_rec, duty, lead, round(vbus_steps * c.get("bus_scale", 1.0))))
    st = recs[0][6]
    head = "S %d %d %d %d %d %d %d" % (leads[0], round(c["erps"]), m["zeros"][0], m["zeros"][1], m["zeros"][2], st, len(recs))
    return head, recs


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    spec = json.load(open(argv[1]))
    m = spec["motor"]
    rnd = random.Random(m.get("seed", 1))
    with open(argv[2], "w") as f:
        for c in spec["cards"]:
            mot = Motor(m)
            head, recs = card(mot, m, c, rnd, c.get("cycles", CYCLES))
            f.write(head + "\n")
            f.write("".join("%d %d %d %d %d %d %d\n" % r for r in recs))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
