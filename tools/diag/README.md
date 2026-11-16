# tools/diag — diagnostics round 1 (branch `diag_round1`)

Host tools for the measurement build (`DIAG_BUILD` in `main.h`). Not part of the
firmware image (`.cyignore` excludes `tools/`). Hub task and contract: ebike-docs
`active/motor/tasks.md` ("Diagnostics round 1") and `specs/display-motor-contract.md`
("DIAG frame, type 5").

| file | what |
|---|---|
| `harness.c` | compiles the firmware's `diag_analysis.c` unchanged (`-DDIAG_HOST`), feeds it synthetic three-phase currents and checks: right frame \|mean\| well above ripple, mirrored frame mean ≈ 0, for both senses of the current vector, both rotation directions, 40–250 erps, decimation 1–16, amplitude 25–1500 raw counts (+ a clipping case), with noise; integer results = a double recomputation (no overflow); slice size does not change results; a dead channel shows in P4 / P1.9; quality flags. Writes a region image. |
| `decode.py` | a flash dump of the capture region → per slot: header, validity (magic + CRC), CSV of the samples, the page values recomputed from the samples with the firmware's integer arithmetic and compared with the stored (photographed) ones. Plain Python 3. |
| `Makefile` | `make test` = harness + region image + `decode.py --check` (fails unless both slots are valid and every page matches). `sin_table` (motor.c) and `crc16` (common.c) are extracted verbatim. |

## Reading the dump at the laptop

Battery disconnected, J-Link powering the controller as for flashing. Device name to be
confirmed in J-Link's list (log it):

```
JLinkExe -device XMC1302-0064 -if SWD -speed 400 -autoconnect 1
halt
savebin full_flash.bin 0x10001000 0x10000
savebin capture.bin 0x1000A000 0x4200
exit
```

Always dump before reflashing anything: whether the flashing tool erases the capture
region (0x1000A000–0x1000E1FF) is unverified.

```
python3 tools/diag/decode.py capture.bin --out decoded
```

Region layout: two slots of 33 pages × 256 bytes. Page 0 of a slot is the header
(`diag_header_fields_t` in `diag_analysis.h`; CRC16 of `common.c` over header bytes
0..253 and the 8192 data bytes, stored in bytes 254..255), pages 1..32 are 1024
records of 8 bytes: raw I1 (Iu) + hall pattern in bits 12–14, raw I2 (Iv) + drive
enabled in bit 12, raw I3 (Iw), angle `ui16_angle_for_id_prev_q8_8` (no lead, no
`cordic_offset`). The stored angle is one PWM step newer than the voltage behind the
sampled current.
