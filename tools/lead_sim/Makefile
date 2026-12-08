# SPDX-License-Identifier: GPL-3.0-only
# Host-side simulation of the lead-angle / field-weakening control loop
# (2026-08-26 investigation: "lead angle still capped at ~10-15 deg").
#
# The code under test is the REAL firmware, not a re-type:
#   - systick.c is compiled whole against stub hardware headers, so
#     update_lead_angle() and update_duty_cycle() (and every constant, table
#     and filter they use via main.h/common.h) are the flashed logic.
#   - the FW arm gate is extracted verbatim from ebike_app.c at build time
#     into fw_gate_extract.inc; the build fails if the block changes shape.
# Only the plant (motor + battery + rider) and the 25 ms scheduling live in
# harness.c.

REPO := ../..
CC   := gcc
CFLAGS := -O1 -g -Wall -Wno-unused-variable -Wno-unused-but-set-variable \
          -Wno-unused-function -I stubs -I $(REPO)
OUT := out

all: lead_sim trim_proof

fw_gate_extract.inc: $(REPO)/ebike_app.c
	awk '/\/\/ field weakening enable/{f=1} f{print} f && /ui8_field_weakening_enabled = 0;/{getline; print; exit}' $< > $@
	@grep -q "ui8_field_weakening_enabled = 1;" $@ || \
	  (echo "ERROR: FW gate extraction from ebike_app.c failed - block moved?"; rm -f $@; exit 1)
	@grep -q "ui8_field_weakening_feature_enabled" $@ || \
	  (echo "ERROR: FW gate extraction incomplete"; rm -f $@; exit 1)

lead_sim: harness.c fw_gate.c fw_gate_extract.inc $(REPO)/systick.c $(REPO)/main.h $(REPO)/systick.h
	$(CC) $(CFLAGS) -o $@ harness.c fw_gate.c $(REPO)/systick.c -lm

# Host proof for the corrected lead trim (hub task M5, 2026-12-04; lead_trim.h): the real
# systick.c again, driven with worst-case and random inputs in every trim mode.
trim_proof: trim_proof.c harness.c fw_gate.c fw_gate_extract.inc $(REPO)/systick.c $(REPO)/lead_trim.h $(REPO)/main.h $(REPO)/systick.h
	$(CC) $(CFLAGS) -o $@ trim_proof.c fw_gate.c $(REPO)/systick.c -lm

# modes 0, 1, 2 across commits: prints checksums of one random ride per mode; build the same
# file in a worktree of an older commit and compare the lines (mode_trace.c says how)
mode_trace: mode_trace.c harness.c fw_gate.c fw_gate_extract.inc $(REPO)/systick.c $(REPO)/lead_trim.h $(REPO)/main.h $(REPO)/systick.h
	$(CC) $(CFLAGS) -o $@ mode_trace.c fw_gate.c $(REPO)/systick.c -lm

run: lead_sim
	@mkdir -p $(OUT)
	./lead_sim $(OUT)

clean:
	rm -f lead_sim trim_proof fw_gate_extract.inc
	rm -rf $(OUT)

.PHONY: all run clean
