#!/usr/bin/env python3
"""A signal capture on build 313 (reg-rel-limit-off, 8ea7567) started over the probe link instead of the display.

Why: the display on the bike (952e9ce5) has no capture command, and on 313 a capture command is the only way the
firmware itself starts one. This uses the firmware's own delayed-start trigger (trigger 2 with a delay,
diag_isr.h / diag.c diag_isr_transient), which runs on ISR1-side state alone:
  - every write is made AT STANDSTILL WITH THE DRIVE OFF (the check refuses otherwise): nothing is written while
    the motor runs;
  - the mode byte is written last; while it reads OFF, ISR1 returns at its first test and reads nothing else;
  - after the next drive start ISR1 counts DELAY PWM cycles, records 1024 records (decimation 1: 54 ms) into
    diag_buf exactly as a display capture would, and switches itself OFF;
  - a stop before the window is full sends it back to waiting for the next start (the firmware's own rule).
The main loop's capture state stays "no data": no analysis, no Save of the capture, no slot written. The header the
display path would have built is synthesized here from the same RAM values (diag.c diag_snapshot_start), so
h1_harmonics.py / h3_ripple.py read the result unchanged as HEADER+BUFFER.

Subcommands (MAP = the build's .map; the hub runs the J-Link files, this tool never touches the probe):
  plan MAP DELAY_MS DEC OUTDIR   write check.jlink, arm.jlink, read.jlink for this build's addresses
  check MAP RAM.bin IDENT.bin    GO / NO-GO for arming: the image is 313, the drive is off, no capture running
  extract MAP RAM.bin PREFIX     after the window: PREFIX_hdr.bin + PREFIX_buf.bin, and the checks on them
  selftest MAP HDR BUF           round trip of an existing capture through a fake RAM image
"""
import math
import os
import re
import struct
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import h3_ripple as H  # noqa: E402

RAM_BASE, RAM_LEN = 0x20000000, 0x4000
SAMPLES, PWM_HZ = 1024, 19048
MODE_OFF, MODE_WAIT_START = 0, 1
EXPECT_BUILD = 313
# motor_isr_t (motor.h at 8ea7567): byte offsets of the members used here
MI_CORDIC, MI_BATT_FILT, MI_BIAS_U, MI_BIAS_V, MI_BIAS_W = 0, 2, 6, 8, 10

SYMS = ["diag_isr_mode", "diag_isr_decimation", "diag_isr_dec_cnt", "diag_isr_idx", "diag_isr_delay_cycles",
        "diag_isr_delay_cnt", "diag_isr_duty_start", "diag_isr_duty_end", "diag_isr_lead", "diag_buf", "diag_state",
        "diag_sv", "motor_isr", "ui8_motor_enabled", "ui16_motor_speed_erps", "ui16_battery_voltage_filtered_x1000",
        "hall_reference_angle", "hall_calib_state", "ui16_lead_total_q8_8", "diag_ident"]
SIZES = {"diag_isr_mode": 1, "diag_isr_decimation": 1, "diag_isr_dec_cnt": 1, "diag_isr_idx": 2,
         "diag_isr_delay_cycles": 4, "diag_buf": 0x2000, "diag_isr_lead": 0x20}


def read_map(path):
    """symbol -> (address, size) for the symbols above, from a GNU ld map."""
    lines = open(path, encoding="utf-8", errors="replace").read().splitlines()
    out = {}
    for i, ln in enumerate(lines):
        m = re.match(r"^\s+(0x[0-9a-f]{8,16})\s+(\w+)\s*$", ln)
        if not m or m.group(2) not in SYMS:
            continue
        addr = int(m.group(1), 16)
        size = None
        for back in (lines[i - 1], lines[i - 2] if i >= 2 else ""):
            s = re.search(r"(0x[0-9a-f]{8,16})\s+(0x[0-9a-f]+)\s", back + " ")
            if s and int(s.group(1), 16) == addr:
                size = int(s.group(2), 16)
                break
        out.setdefault(m.group(2), (addr, size))
    # file-local (static) objects have no symbol line, only their input section: " .bss.NAME  ADDR  SIZE  file"
    # (a long section name puts ADDR and SIZE on the next line)
    for i, ln in enumerate(lines):
        m = re.match(r"^\s+\.(?:bss|data|sdata|rodata)\.(\w+)(.*)$", ln)
        if not m or m.group(1) not in SYMS or m.group(1) in out:
            continue
        rest = m.group(2) if m.group(2).strip() else (lines[i + 1] if i + 1 < len(lines) else "")
        s = re.match(r"^\s+(0x[0-9a-f]{8,16})\s+(0x[0-9a-f]+)\s", rest)
        if s:
            out[m.group(1)] = (int(s.group(1), 16), int(s.group(2), 16))
    missing = [s for s in SYMS if s not in out]
    if missing:
        raise SystemExit("map %s: symbols not found: %s" % (path, ", ".join(missing)))
    for s, n in SIZES.items():
        if out[s][1] not in (None, n):
            raise SystemExit("map %s: %s has size %s, expected %d: not the layout this tool knows"
                             % (path, s, out[s][1], n))
    return out


class Ram:
    def __init__(self, data):
        if len(data) != RAM_LEN:
            raise SystemExit("RAM image is %d bytes, expected %d (savebin ... 0x%08X 0x%X)"
                             % (len(data), RAM_LEN, RAM_BASE, RAM_LEN))
        self.d = data

    def u8(self, a):
        return self.d[a - RAM_BASE]

    def u16(self, a):
        return struct.unpack_from("<H", self.d, a - RAM_BASE)[0]

    def u32(self, a):
        return struct.unpack_from("<I", self.d, a - RAM_BASE)[0]

    def raw(self, a, n):
        return self.d[a - RAM_BASE:a - RAM_BASE + n]


def plan(mp, delay_ms, dec, outdir):
    a = {k: v[0] for k, v in mp.items()}
    cycles = (delay_ms * PWM_HZ) // 1000
    if dec not in (1, 2, 4, 8, 16):
        raise SystemExit("decimation must be 1, 2, 4, 8 or 16")
    os.makedirs(outdir, exist_ok=True)
    ident = a["diag_ident"]
    files = {
        "check.jlink": ["savebin %s/check_ram.bin 0x%08X 0x%X" % (outdir, RAM_BASE, RAM_LEN),
                        "savebin %s/check_ident.bin 0x%08X 0x40" % (outdir, ident),
                        "IsHalted", "exit"],
        # the mode byte last: until it is written ISR1 reads none of the others
        "arm.jlink": ["w4 0x%08X 0x%08X" % (a["diag_isr_delay_cycles"], cycles),
                      "w1 0x%08X 0x%02X" % (a["diag_isr_decimation"], dec),
                      "w1 0x%08X 0x00" % a["diag_isr_dec_cnt"],
                      "w2 0x%08X 0x0000" % a["diag_isr_idx"],
                      "w1 0x%08X 0x%02X" % (a["diag_isr_mode"], MODE_WAIT_START),
                      "mem8 0x%08X 1" % a["diag_isr_mode"],
                      "IsHalted", "exit"],
        "read.jlink": ["savebin %s/read_ram.bin 0x%08X 0x%X" % (outdir, RAM_BASE, RAM_LEN),
                       "IsHalted", "exit"],
        "disarm.jlink": ["w1 0x%08X 0x%02X" % (a["diag_isr_mode"], MODE_OFF),
                         "mem8 0x%08X 1" % a["diag_isr_mode"], "IsHalted", "exit"],
    }
    for name, body in files.items():
        with open(os.path.join(outdir, name), "w") as f:
            f.write("\n".join(body) + "\n")
    print("delay %d ms = %d PWM cycles after the drive starts; decimation %d = a window of %.0f ms"
          % (delay_ms, cycles, dec, 1000.0 * SAMPLES * dec / PWM_HZ))
    for name in files:
        print("  %s/%s" % (outdir, name))
    return 0


def check(mp, ram_path, ident_path):
    a = {k: v[0] for k, v in mp.items()}
    r = Ram(open(ram_path, "rb").read())
    ident = open(ident_path, "rb").read().split(b"\0")[0].decode("ascii", "replace")
    bad = []
    m = re.search(r"build=(\d+)", ident)
    if not m or int(m.group(1)) != EXPECT_BUILD:
        bad.append("the image is not build %d (ident: %r)" % (EXPECT_BUILD, ident[:60]))
    mode, en, erps = r.u8(a["diag_isr_mode"]), r.u8(a["ui8_motor_enabled"]), r.u16(a["ui16_motor_speed_erps"])
    state, sv_phase = r.u8(a["diag_state"]), r.u8(a["diag_sv"])
    if en:
        bad.append("the drive is enabled: arm only at standstill with the drive off")
    if erps:
        bad.append("erps reads %d: the motor turns" % erps)
    if mode not in (MODE_OFF, MODE_WAIT_START):
        bad.append("a capture is running or a transient trigger is armed (mode %d)" % mode)
    if state in (1, 2, 3, 5):
        bad.append("the display path's capture state is busy (diag_state %d)" % state)
    print("ident %r; mode %d, drive %s, erps %d, diag_state %d, save phase %d, idx %d"
          % (ident[:48], mode, "on" if en else "off", erps, state, sv_phase, r.u16(a["diag_isr_idx"])))
    if mode == MODE_WAIT_START:
        print("note: a capture is still armed from before; arming again replaces it")
    print("NO-GO: " + "; ".join(bad) if bad else "GO: run arm.jlink")
    return 1 if bad else 0


def angle_erps(recs, lo, hi):
    """erps from the advance of the recorded angle over records lo..hi (decimation 1)."""
    adv, prev = 0, recs[lo][5]
    for rec in recs[lo + 1:hi]:
        d = (rec[5] - prev) & 0xFFFF
        adv += d - 0x10000 if d >= 0x8000 else d
        prev = rec[5]
    return abs(adv) / 65536.0 * PWM_HZ / (hi - lo - 1)


def extract(mp, ram_path, prefix):
    a = {k: v[0] for k, v in mp.items()}
    r = Ram(open(ram_path, "rb").read())
    mode, idx = r.u8(a["diag_isr_mode"]), r.u16(a["diag_isr_idx"])
    if mode != MODE_OFF or idx != SAMPLES:
        print("NOT COMPLETE: mode %d, idx %d (complete = mode 0, idx %d). Still waiting for a start, or stopped "
              "inside the delay: read again after the next hold" % (mode, idx, SAMPLES))
        return 1
    dec = r.u8(a["diag_isr_decimation"])
    buf = r.raw(a["diag_buf"], 0x2000)
    mi = a["motor_isr"]
    lead = struct.unpack_from("<16H", r.raw(a["diag_isr_lead"], 0x20))
    recs = []
    for k in range(SAMPLES):
        w0, w1, w2, w3 = struct.unpack_from("<4H", buf, 8 * k)
        recs.append((w0 & 0xFFF, w1 & 0xFFF, w2 & 0xFFF, (w0 >> 12) & 7, (w1 >> 12) & 1, w3))
    e0 = angle_erps(recs, 0, 128) / dec if dec else 0
    e1 = angle_erps(recs, SAMPLES - 128, SAMPLES) / dec if dec else 0
    fields = dict(magic=H.MAGIC, version=2, build_id=EXPECT_BUILD, trigger=2, decimation=dec, slot=0xFF,
                  result_gen=0, samples=SAMPLES, pwm_hz=PWM_HZ, bias_u=r.u16(mi + MI_BIAS_U),
                  bias_v=r.u16(mi + MI_BIAS_V), bias_w=r.u16(mi + MI_BIAS_W), cordic_offset=r.u8(mi + MI_CORDIC),
                  hall_reference_angle=r.u8(a["hall_reference_angle"]),
                  duty_start=r.u16(a["diag_isr_duty_start"]), duty_end=r.u16(a["diag_isr_duty_end"]),
                  erps_start=int(round(e0)), erps_end=int(round(e1)), lead_start_q8_8=lead[0],
                  lead_end_q8_8=lead[15], battery_voltage_x1000=r.u16(a["ui16_battery_voltage_filtered_x1000"]),
                  adc_battery_current=r.u8(mi + MI_BATT_FILT), hall_calib_state=r.u8(a["hall_calib_state"]))
    hdr = bytearray(H.PAGE)
    struct.pack_into(H.HDR_FMT, hdr, 0, *[fields[k] for k in H.HDR_FIELDS])
    # header version 2 (diag_analysis.h at 8ea7567, bytes 160..199): the lead at records 0, 64 ... 960, then the
    # end values; trig_aux 0
    struct.pack_into("<16HHHBxH", hdr, 160, *lead, fields["battery_voltage_x1000"], 0, fields["adc_battery_current"], 0)
    open(prefix + "_hdr.bin", "wb").write(bytes(hdr))
    open(prefix + "_buf.bin", "wb").write(buf)
    # the checks: drive on in every record, no gap (a flash page masks interrupts for 7-10 ms: a step of the
    # angle far over the median), the three readings summing to about 0
    off = sum(1 for x in recs if not x[4])
    steps = sorted(((recs[k][5] - recs[k - 1][5]) & 0xFFFF) for k in range(1, SAMPLES))
    med = steps[len(steps) // 2]
    gaps = sum(1 for s in steps if med and 3 * med < s < 0x8000)
    sums = [abs((x[0] - fields["bias_u"]) + (x[1] - fields["bias_v"]) + (x[2] - fields["bias_w"])) for x in recs]
    print("%s_hdr.bin + %s_buf.bin: decimation %d, erps %.1f -> %.1f (from the angle), duty %d -> %d, bias %d / %d / "
          "%d, cordic offset %d" % (prefix, prefix, dec, e0, e1, (fields["duty_start"] + 0x80) >> 8,
                                    (fields["duty_end"] + 0x80) >> 8, fields["bias_u"], fields["bias_v"],
                                    fields["bias_w"], fields["cordic_offset"]))
    print("checks: drive off in %d records; %d angle gaps (median step %d); phase sum mean %.1f, max %d counts"
          % (off, gaps, med, sum(sums) / len(sums), max(sums)))
    ok = off == 0 and gaps == 0
    print("OK" if ok else "USE WITH CARE: " + ("drive off in part of the window; " if off else "")
          + ("a gap in the window (a flash page?)" if gaps else ""))
    return 0 if ok else 1


def selftest(mp, hdr_path, buf_path):
    """An existing HEADER+BUFFER capture placed into a fake RAM image at this map's addresses, extracted again:
    the harmonics must come out the same."""
    import h1_harmonics as F
    a = {k: v[0] for k, v in mp.items()}
    h, recs = H.load(hdr_path + "+" + buf_path)
    ram = bytearray(RAM_LEN)

    def put(addr, fmt, *v):
        struct.pack_into(fmt, ram, addr - RAM_BASE, *v)

    ram[a["diag_buf"] - RAM_BASE:a["diag_buf"] - RAM_BASE + 0x2000] = open(buf_path, "rb").read()[:0x2000]
    put(a["diag_isr_mode"], "<B", 0)
    put(a["diag_isr_idx"], "<H", SAMPLES)
    put(a["diag_isr_decimation"], "<B", 1)
    mi = a["motor_isr"]
    put(mi + MI_CORDIC, "<B", h["cordic_offset"])
    put(mi + MI_BIAS_U, "<HHH", h["bias_u"], h["bias_v"], h["bias_w"])
    put(a["diag_isr_duty_start"], "<H", h["duty_start"])
    put(a["diag_isr_duty_end"], "<H", h["duty_end"])
    put(a["hall_reference_angle"], "<B", h["hall_reference_angle"])
    tmp = tempfile.mkdtemp(prefix="probe_selftest_")
    ram_path = os.path.join(tmp, "_selftest_ram.bin")
    open(ram_path, "wb").write(bytes(ram))
    prefix = os.path.join(tmp, "_selftest")
    extract(mp, ram_path, prefix)
    r0 = F.harmonics(F.space_vectors(h, recs))
    h2, recs2 = H.load(prefix + "_hdr.bin+" + prefix + "_buf.bin")
    r1 = F.harmonics(F.space_vectors(h2, recs2))
    for f in (ram_path, prefix + "_hdr.bin", prefix + "_buf.bin"):
        os.unlink(f)
    os.rmdir(tmp)
    same = all(abs(r0[k] - r1[k]) < 1e-9 for k in ("fund", "h5", "h7", "id", "iq"))
    print("selftest: original fund %.1f h5 %.1f h7 %.1f; through RAM fund %.1f h5 %.1f h7 %.1f; erps header %d, "
          "from the angle %d: %s" % (r0["fund"], r0["h5"], r0["h7"], r1["fund"], r1["h5"], r1["h7"],
                                     h["erps_start"], h2["erps_start"], "PASS" if same else "FAIL"))
    return 0 if same else 1


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    cmd, mp = argv[1], read_map(argv[2])
    if cmd == "plan" and len(argv) == 6:
        return plan(mp, int(argv[3]), int(argv[4]), argv[5])
    if cmd == "check" and len(argv) == 5:
        return check(mp, argv[3], argv[4])
    if cmd == "extract" and len(argv) == 5:
        return extract(mp, argv[3], argv[4])
    if cmd == "selftest" and len(argv) == 5:
        return selftest(mp, argv[3], argv[4])
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
