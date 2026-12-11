# SPDX-License-Identifier: GPL-3.0-only
# Host-side plausibility check of the chain-lubrication mode (2026-09-13; v2 trigger
# 2026-09-19, the display's explicit rx[8] = 9 request).
#
# The code under test is the REAL firmware block from ebike_app.c, extracted
# verbatim at build time between the "// --- chain-lube begin ---" and
# "// --- chain-lube end ---" markers into chain_lube_extract.inc (the build
# fails if the markers move). Only the plant (a very simple motor + load
# model), the frame/tick scheduling and the reporting live in harness.c.
# Stub hardware headers are shared with ../lead_sim/stubs.

REPO := ../..
CC   := gcc
CFLAGS := -O1 -g -Wall -Wno-unused-variable -Wno-unused-but-set-variable \
          -Wno-unused-function -I ../lead_sim/stubs -I $(REPO)
OUT := out

all: lube_sim

chain_lube_extract.inc: $(REPO)/ebike_app.c
	awk '/\/\/ --- chain-lube begin ---/{f=1} f{print} /\/\/ --- chain-lube end ---/{if(f){exit}}' $< > $@
	@grep -q "static void chain_lube_control_update(void)" $@ || \
	  (echo "ERROR: chain-lube extraction from ebike_app.c failed - markers moved?"; rm -f $@; exit 1)
	@grep -q "chain-lube end" $@ || \
	  (echo "ERROR: chain-lube extraction incomplete (end marker missing)"; rm -f $@; exit 1)

# M30 (review m30a m4): the periodic frame's riding-mode decision, verbatim
decision_extract.inc: $(REPO)/ebike_app.c
	awk '/\/\/ --- riding-mode decision begin ---/{f=1} f{print} /\/\/ --- riding-mode decision end ---/{if(f){exit}}' $< > $@
	@grep -q "riding-mode decision end" $@ && grep -q "chain_lube_frame_update(ui8_rx_buffer\[8\]" $@ || \
	  (echo "ERROR: the riding-mode decision's extraction from ebike_app.c failed - markers moved?"; rm -f $@; exit 1)

lube_sim lube_sim_pair: harness.c chain_lube_extract.inc decision_extract.inc $(REPO)/main.h $(REPO)/common.h $(REPO)/ebike_app.h ../lead_sim/stubs/*.h
	$(CC) $(CFLAGS) $(if $(filter %_pair,$@),-DDIAG_PAIR_ONLY=1) -o $@ harness.c -lm

run: lube_sim
	@mkdir -p $(OUT)
	./lube_sim $(OUT)

clean:
	rm -f lube_sim lube_sim_pair chain_lube_extract.inc decision_extract.inc
	rm -rf $(OUT)

.PHONY: all run clean
