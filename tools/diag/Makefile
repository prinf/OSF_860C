# SPDX-License-Identifier: GPL-3.0-only
# tools/diag — host checks for diagnostics round 1 (branch diag_round1).
# Not part of the firmware image (.cyignore excludes tools/).
# The analysis under test is the firmware file diag_analysis.c, compiled unchanged
# with -DDIAG_HOST; sin_table (motor.c) and crc16 (common.c) are extracted verbatim.
#   make        build the harness
#   make test   run it, write region.bin, decode it and check decode.py against the C pages

REPO := ../..
# the folder of the built images the tests read (next base, the hub's ruling of 2026-12-10): m37's Release by default;
# on branch next-base `make test REL=$(abspath ../../build/nextbase)` - the python tools read it as OSF_REL
REL ?= $(REPO)/build/tsdz8_for_GPIO_TEST/Release
export OSF_REL := $(abspath $(REL))
# the newest elf of a variant in $(REL), refused when older than the sources named after it (repo-relative): ONE form
# for every recipe (the review of next-base B1, F5); osftools.py is also what the python tools import
NEWEST_ELF = python3 -I osftools.py elf
CC   := gcc
CFLAGS := -O2 -g -Wall -Wextra -Wno-unused-parameter -DDIAG_HOST -I $(REPO) -I .

all: harness outstage peak_test cruise_ki_check lead_tables_check ride_test store_test store_test_reg zero_test shadow_test scale_test trip_test act_test rec_test glue_test

# ---- M10 (battery-current scale): firmware file battery_scale.h; the lines of ebike_app.c that use it are
# re-typed in the test, and the limits that must NOT move are checked by their text
scale_test: scale_test.c $(REPO)/battery_scale.h $(REPO)/ebike_app.c $(REPO)/main.h $(REPO)/systick.h $(REPO)/systick.c Makefile
	@grep -qF 'uint32_t ui32_adc_battery_current_max_temp_1 = battery_amps_x100_to_steps(ui32_battery_current_limit_x100);' $(REPO)/ebike_app.c && \
	 grep -qF 'uint32_t ui32_adc_battery_current_max_temp_2 = battery_amps_x100_to_steps(ui32_battery_current_max_x100);' $(REPO)/ebike_app.c && \
	 grep -qF 'ui16_temp = (uint16_t)(((ui32_nominal_1 < ui32_nominal_2) ? ui32_nominal_1 : ui32_nominal_2) * ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX);' $(REPO)/ebike_app.c && \
	 grep -qF 'ui16_adc_motor_phase_current_max = (ui16_temp / ADC_10_BIT_BATTERY_CURRENT_MAX);' $(REPO)/ebike_app.c && \
	 grep -qF 'ui8_battery_current_filtered_x5 = (uint8_t) battery_steps_to_amps_x5(ui8_adc_battery_current_filtered);' $(REPO)/ebike_app.c && \
	 grep -qF 'if ((battery_steps_to_amps_x5_nominal(ui8_adc_battery_current_filtered) > MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5)' $(REPO)/ebike_app.c && \
	 grep -qE '^#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10[[:space:]]+30[[:space:]]' $(REPO)/ebike_app.c && \
	 grep -qF 'ui8_adc_battery_overcurrent = (uint8_t) battery_overcurrent_steps(ui8_adc_battery_current_max, ADC_10_BIT_BATTERY_EXTRACURRENT);' $(REPO)/ebike_app.c && \
	 grep -qF 'uint16_t ui16_e07_threshold = (uint16_t) battery_overcurrent_steps(ui8_overshoot_ref_cap, ADC_10_BIT_BATTERY_EXTRACURRENT);' $(REPO)/ebike_app.c || \
	 (echo "ERROR: the battery-limit lines of ebike_app.c changed - update scale_test.c"; exit 1)
	@grep -qE '^#define ADC_10_BIT_BATTERY_EXTRACURRENT[[:space:]]+50[[:space:]]' $(REPO)/main.h && \
	 grep -qE '^#define ADC_10_BIT_BATTERY_CURRENT_MAX[[:space:]]+143[[:space:]]' $(REPO)/main.h && \
	 grep -qE '^#define ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX[[:space:]]+187[[:space:]]' $(REPO)/main.h && \
	 grep -qE '^#define BATTERY_CURRENT_OVERSHOOT_CUT_ADC[[:space:]]+25[[:space:]]' $(REPO)/main.h && \
	 grep -qE '^#define BATTERY_CURRENT_OVERSHOOT_CONFIRM_ADC[[:space:]]+12[[:space:]]' $(REPO)/main.h && \
	 grep -qE '^#define IDC_NOMINAL_AMPERE[[:space:]]+\(13\.0\)' $(REPO)/main.h && \
	 grep -qE '^#define IDC_FAST_TRIP_RATIO[[:space:]]+\(3\.0\)' $(REPO)/main.h && \
	 grep -qE '^#define IDC_SLOW_WARN_RATIO[[:space:]]+\(2\.0\)' $(REPO)/main.h && \
	 grep -qF '#define IDC_FAST_TRIP         (((uint16_t)(IDC_NOMINAL_AMPERE * IDC_FAST_TRIP_RATIO * 100.0 / 16.0)) << 5)' $(REPO)/systick.h && \
	 grep -qF '#define IDC_SLOW_WARN         (((uint16_t)(IDC_NOMINAL_AMPERE * IDC_SLOW_WARN_RATIO * 100.0 / 16.0)) << 5)' $(REPO)/systick.h && \
	 grep -qF 'ui16_adc_motor_phase_current = (uint16_t)((uint16_t)(((uint16_t)ui8_adc_battery_current_raw) << 8)) / (ui16_g_duty_cycle >> 8);' $(REPO)/systick.c || \
	 (echo "ERROR: a limit that M10 must not move is defined differently (main.h / systick.h / systick.c)"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -I $(REPO) -o $@ scale_test.c -lm

# ---- M14 item 5 (first acting regulator step, stand variant only): firmware files foc_act.h / foc_act.c,
# unchanged, on a plant model; the places where systick.c and diag.c use it are checked by their text
# the regulator's record (M17 item 1): firmware files as they are; the stand image only (DIAG_FOC_REC)
rec_test: rec_test.c $(REPO)/foc_rec.h $(REPO)/foc_rec.c $(REPO)/systick.c $(REPO)/diag.c Makefile
	@grep -qF 'foc_rec_pass(&foc_rec, state_before, foc_act.state, foc_act.why,' $(REPO)/systick.c && \
	 grep -qF 'foc_rec_trip(&foc_rec, (uint32_t) foc_cut_half | foc_cut_prev, foc_act.state);' $(REPO)/systick.c && \
	 grep -qF 'foc_rec_sample(&foc_rec, &ri);' $(REPO)/diag.c && \
	 [ $$(cat $(REPO)/motor.c $(REPO)/ebike_app.c $(REPO)/main.c $(REPO)/foc_act.c $(REPO)/foc_act.h | grep -c 'foc_rec') = 0 ] || \
	 (echo "ERROR: the places that fill the regulator's record changed (systick.c / diag.c), or another file names it"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -I $(REPO) -o $@ rec_test.c $(REPO)/foc_rec.c -lm

act_test: act_test.c act_test_e.h act_test_f.h act_test_g.h act_test_h.h act_test_i.h act_test_j.h act_test_k.h act_test_l.h $(wildcard hunt_vectors/*.csv) trace7a.h ref135/ref135.c ref135/ref135.h ref135/foc_act.c ref135/foc_act.h ref107/ref107.c ref107/ref107.h ref107/foc_act.c ref107/foc_act.h ref131/ref131.c ref131/ref131.h ref131/foc_act.c ref131/foc_act.h $(REPO)/foc_act.h $(REPO)/foc_act.c $(REPO)/systick.c $(REPO)/diag.c $(REPO)/diag.h Makefile
	@grep -qF 'i32_lead_total_q8_8 += foc_act.delta_q8_8;' $(REPO)/systick.c && \
	 [ $$(cat $(REPO)/*.c | grep -c 'foc_act\.delta_q8_8') = 4 ] && grep -qF 'fp->delta = foc_act.delta_q8_8;' $(REPO)/systick.c && \
	 grep -qF 'ui8_pedal_cadence_RPM_previous != 0u, foc_act.state, foc_act.delta_q8_8);' $(REPO)/systick.c && \
	 grep -qF 'ri.applied = foc_act.delta_q8_8;' $(REPO)/diag.c && \
	 grep -qF 'if (foc_act.hold_trim || foc_act.latch) mode = LEAD_TRIM_MODE_OFF;' $(REPO)/systick.c && \
	 [ $$(cat $(REPO)/*.c | grep -c 'foc_act\.latch') = 4 ] && grep -qF 'if (foc_act.latch || (start == FOC_ACT_START_RESTART)) b = 3u;' $(REPO)/systick.c && \
	 grep -qF 'act_in.trip_release = (phase_trip.last[0] & PHASE_TRIP_EV_RELEASE_BIT) ? 1u : 0u;' $(REPO)/systick.c && \
	 grep -qF 'act_in.trip_cut = foc_cut_trip;' $(REPO)/systick.c && grep -qF 'foc_cut_trip = foc_cut_half | foc_cut_prev;' $(REPO)/systick.c && \
	 grep -qF 'if ((lead_trim_obs.mode >= LEAD_TRIM_MODE_CORRECTED) || foc_act.hold_trim || foc_act.latch) {' $(REPO)/systick.c && [ $$(cat $(REPO)/*.c | grep -c 'FOC_ACT_START_BRAKE') = 0 ] && \
	 grep -qF 'if ((why != LEAD_TRIM_WHY_OK) || foc_act.hold_trim) {' $(REPO)/systick.c && \
	 [ $$(grep -c 'foc_act\.hold_trim' $(REPO)/systick.c) = 3 ] && \
	 grep -qF '&& !(foc_act.flags & FOC_ACT_F_GIVING)' $(REPO)/systick.c && \
	 [ $$(cat $(REPO)/*.c | grep -c 'foc_act\.flags') = 3 ] && grep -qF 'fp->flags = foc_act.flags;' $(REPO)/systick.c && \
	 grep -qF 'act_in.trip_ready = (phase_trip.state == PHASE_TRIP_READY);' $(REPO)/systick.c && \
	 grep -qF 'act_in.corr_lo = (int16_t) lead_trim_corridor(lead_trim_cfg.lower, pll_velocity_used, FOC_ACT_HARD_LO_DEG, 0);' $(REPO)/systick.c && \
	 grep -qF 'act_in.corr_hi = (int16_t) lead_trim_corridor(lead_trim_cfg.upper, pll_velocity_used, 0, FOC_ACT_HARD_HI_DEG);' $(REPO)/systick.c && \
	 grep -qF 'act_in.corr_lo = (int16_t) lead_trim_corridor(reg_lower, pll_velocity_used, FOC_ACT_HARD_LO_DEG, 0);' $(REPO)/systick.c && \
	 grep -qF 'act_in.corr_hi = (int16_t) lead_trim_corridor(reg_upper, pll_velocity_used, 0, FOC_ACT_HARD_HI_DEG);' $(REPO)/systick.c && \
	 grep -qF 'reg_upper[i] = (u < ride_upper[i]) ? u : ride_upper[i];' $(REPO)/systick.c && grep -qF 'reg_lower[i] = (l > ride_lower[i]) ? l : ride_lower[i];' $(REPO)/systick.c && \
	 grep -qF 'static uint8_t start_passes = 0;' $(REPO)/systick.c && \
	 grep -qF 'act_in.start = (uint8_t) foc_act_start_rule(&start_passes, diag_reset_reason);' $(REPO)/systick.c && \
	 [ $$(cat $(REPO)/*.c | grep -c 'foc_act_start_rule(') = 2 ] && \
	 grep -qF 'diag_reset_reason = (uint16_t) SCU_RESET->RSTSTAT;' $(REPO)/diag.c && [ $$(cat $(REPO)/*.c $(REPO)/*.h | grep -cE 'diag_reset_reason[[:space:]]*([-+|&^]|<<|>>)?=([^=]|$$)') = 2 ] && \
	 grep -qF 'typedef char foc_act_slew_check[(FOC_ACT_SLEW_START == LEAD_STEP_MAX_Q8_8) ? 1 : -1];' $(REPO)/systick.c && \
	 grep -qF 'typedef char foc_act_give_check[(FOC_ACT_GIVE_Q8_8 == FW_LEAD_STEP_Q8_8) ? 1 : -1];' $(REPO)/systick.c && \
	 [ $$(cat $(REPO)/motor.c $(REPO)/ebike_app.c $(REPO)/main.c | grep -c 'foc_act') = 0 ] && \
	 grep -qF '#error "the Id regulator is for the stand and reg variants only"' $(REPO)/diag.h && grep -qF '#define DIAG_FOC_ACT            (DIAG_BUILD && (DIAG_DERIVED_WHEEL_SPEED || DIAG_REG_VARIANT))' $(REPO)/diag.h && grep -qF '#define FOC_ACT_RIDE            DIAG_REG_VARIANT' $(REPO)/diag.h || \
	 (echo "ERROR: the places that use the acting step changed (systick.c / diag.c / diag.h), or another file names it"; exit 1)
	@[ $$(cat $(REPO)/foc_act.h $(REPO)/foc_act.c | grep -cE 'ui16_g_duty_cycle|ui16_lead_total_q8_8|CR1S|GCSS|motor_disable_pwm|ui8_motor_enabled|lead_corr_q8_8|fw_lead_offset') = 0 ] || \
	 (echo "ERROR: the acting step's files name a drive variable"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_107 -c -o ref107_a.o ref107/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_107 -c -o ref107_b.o ref107/ref107.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_131 -c -o ref131_a.o ref131/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_131 -c -o ref131_b.o ref131/ref131.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_135 -c -o ref135_a.o ref135/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -Dfoc_act_step=foc_act_step_135 -c -o ref135_b.o ref135/ref135.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -DFOC_ACT_RIDE=1 -Dfoc_act_step=foc_act_step_ride -Dfoc_act_hunt=foc_act_hunt_ride -Dfoc_act_start_rule=foc_act_start_rule_ride -I $(REPO) -c -o foc_act_ride.o $(REPO)/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -DFOC_ACT_RIDE=1 -DFOC_ACT_RIDE_EDGE=1 -Dfoc_act_step=foc_act_step_edge -Dfoc_act_hunt=foc_act_hunt_edge -Dfoc_act_start_rule=foc_act_start_rule_edge -I $(REPO) -c -o foc_act_edge.o $(REPO)/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -Wno-parentheses -DDIAG_HOST -I $(REPO) -o $@ act_test.c $(REPO)/foc_act.c ref107_a.o ref107_b.o ref131_a.o ref131_b.o ref135_a.o ref135_b.o foc_act_ride.o foc_act_edge.o -lm

# ---- M19f item 6 (review of 2026-12-05, T-3 / T-4 / T-5): systick.c compiled WHOLE on the host with the reg-hold
# image's regulator (as tools/lead_sim compiles it, with its hardware stubs) and foc_act.c's ride objects: the fast-cut
# window of foc_rec_tick, M19a (a session latch puts the lead trim in mode 1), the act_in glue and the start rule's caller,
# executed. No grep guards here: nothing is re-typed, and a mutant this target kills is killed by behaviour.
GLUE_CFLAGS := -O1 -g -Wall -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-function -DDIAG_HOST
glue_test: glue_test.c $(REPO)/systick.c $(REPO)/systick.h $(REPO)/main.h $(REPO)/lead_trim.h $(REPO)/foc_act.h $(REPO)/foc_act.c $(REPO)/foc_rec.h $(REPO)/foc_page.h $(REPO)/phase_trip.h $(REPO)/diag_peak.h $(REPO)/trip_log.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -DFOC_ACT_RIDE=1 -Dfoc_act_step=foc_act_step_ride -Dfoc_act_hunt=foc_act_hunt_ride -Dfoc_act_start_rule=foc_act_start_rule_ride -I $(REPO) -c -o glue_ride.o $(REPO)/foc_act.c
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -DFOC_ACT_RIDE=1 -DFOC_ACT_RIDE_EDGE=1 -Dfoc_act_step=foc_act_step_edge -Dfoc_act_hunt=foc_act_hunt_edge -Dfoc_act_start_rule=foc_act_start_rule_edge -I $(REPO) -c -o glue_edge.o $(REPO)/foc_act.c
	$(CC) $(GLUE_CFLAGS) -I ../lead_sim/stubs -I $(REPO) -o $@ glue_test.c glue_ride.o glue_edge.o -lm

# ---- M14 item 1 (phase-current trip): firmware files phase_trip.h / phase_trip.c, unchanged; ISR1's lines and
# the service's glue (motor.c) and the re-enable gate (ebike_app.c) are re-typed in the test / checked by their text
# M25: the trip page's image (diag.c is not compiled on the host - its wiring is checked by text): the store gets the
# 256-byte page image (systick.c trip_page_ram, as store_test_regp.h), and no code calls the ROM's block routine (0x114,
# which on this controller refuses every odd 16-byte block)
rom_guard.ok: $(REPO)/diag.c $(REPO)/systick.c $(REPO)/trip_log.h Makefile
	@grep -qF 'diag_sv.trip = trip_page_ram.w;' $(REPO)/diag.c \
	  && [ $$(grep -c 'diag_sv\.trip = ' $(REPO)/diag.c) = 1 ] \
	  && grep -qF 'extern trip_log_t trip_log __attribute__((alias("trip_page_ram")));' $(REPO)/systick.c \
	  && [ $$(cat $(REPO)/*.c $(REPO)/*.h | grep -c 'XMC1000_NvmProgVerifyBlock') = 0 ] && touch $@ \
	  || (echo 'ERROR: the trip page image in diag_boot() / systick.c changed, or a place calls the ROM block routine'; exit 1)

# M33 (stage 1 of the capture retirement): the type-5 frame of diag.c with DIAG_CAPTURE_RETIRED 0 (313's text) and 1
# (reg-rel from 321), compared frame by frame; ISR1's hook with reg-rel's count of 1 and the main loop's re-arm. All of
# it is diag.c / diag_isr.h / diag.h / diag_store.c verbatim (diag.c is not compiled on the host): extracted here
CAPRET_FNS := 'static bool diag_busy(uint8_t st)' 'static uint8_t diag_execute(uint8_t cmd, uint8_t arg)' \
	'static void diag_page_p2(int16_t v[DIAG_PAGE_VALUES])' 'static void diag_page(uint8_t page, int16_t v[DIAG_PAGE_VALUES])' \
	'uint8_t diag_frame(const volatile uint8_t *rx, uint8_t rx_len, volatile uint8_t *tx)'
capret_frame.inc: $(REPO)/diag.c Makefile
	grep -E '^#define (ST|ANS|CMD)_[A-Z_]+ +[0-9]+u' $(REPO)/diag.c > $@
	(echo '#if DIAG_CAPTURE_RETIRED'; awk '$$0 == "static uint8_t diag_gen_byte(void)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c; \
	 grep -E '^#define diag_gen +diag_gen_byte\(\)$$' $(REPO)/diag.c; echo '#endif') >> $@
	for f in $(CAPRET_FNS); do awk -v h="$$f" '$$0 == h {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c >> $@; done
	@test $$(grep -c '^}' $@) -eq 6 && grep -q '^#define diag_gen ' $@ && grep -q 'ANS_UNKNOWN' $@ && grep -q 'tx\[3\] = diag_gen;' $@ && grep -q 'const uint8_t do_cap' $@ \
	  || (echo "ERROR: extraction of the type-5 frame from diag.c failed"; rm -f $@; exit 1)
capret_consts.inc: $(REPO)/motor.h $(REPO)/ebike_app.h $(REPO)/diag.h Makefile
	grep -E '^#define HALL_CALIBRATED ' $(REPO)/motor.h > $@
	grep -E '^#define ERROR_NOT_INIT ' $(REPO)/ebike_app.h >> $@
	grep -E '^#define DIAG_REPLY_PAYLOAD ' $(REPO)/diag.h >> $@
	@test $$(wc -l < $@) -eq 3 || (echo "ERROR: the frame's constants not found"; rm -f $@; exit 1)
capret_seq.inc: $(REPO)/diag_store.c Makefile
	awk '/^uint8_t diag_seq_check\(diag_seq_t \*q, uint8_t is_command, uint8_t seq, uint8_t ready\)$$/{f=1} f{print} f && /^\}/{exit}' $(REPO)/diag_store.c > $@
	@grep -q 'DIAG_SEQ_EXECUTE' $@ || (echo "ERROR: extraction of diag_seq_check failed"; rm -f $@; exit 1)
capret_hook_defs.inc: $(REPO)/diag.h Makefile
	grep -E '^#define DIAG_ISR_[A-Z_]+ +[0-9]+u' $(REPO)/diag.h | grep -v 'SAMPLES' > $@
	awk '/^#if DIAG_CAPTURE_RETIRED$$/{f=1; next} f && /^#else/{exit} f' $(REPO)/diag.h >> $@
	@grep -q '^#define DIAG_ISR_SAMPLES ' $@ && grep -q '^#define DIAG_ISR_LEAD_SAMPLES ' $@ && grep -q 'DIAG_ISR_START_DELAY' $@ \
	  || (echo "ERROR: extraction of the hook's numbers from diag.h failed"; rm -f $@; exit 1)
capret_hook.inc: $(REPO)/diag.c $(REPO)/diag_isr.h Makefile
	awk '/^void diag_isr_transient\(uint8_t mode, uint16_t I1, uint16_t I2, uint16_t I3\)$$/{n++} n == 2 {f=1} f{print} f && /^\}/{exit}' $(REPO)/diag.c > $@
	awk '/^static void diag_isr_rearm\(void\)$$/{f=1} f{print} f && /^\}/{exit}' $(REPO)/diag.c >> $@
	awk '/^__attribute__\(\(always_inline\)\) static inline void diag_isr_store\(uint16_t I1, uint16_t I2, uint16_t I3\)$$/{f=1} f{print} f && /^\}/{exit}' $(REPO)/diag_isr.h >> $@
	@test $$(grep -c '^}' $@) -eq 3 && grep -q 'diag_isr_rearm' $@ && grep -q 'DIAG_ISR_SAMPLES' $@ \
	  || (echo "ERROR: extraction of the hook (diag_isr.h) or of reg-rel's transient / re-arm (diag.c) failed"; rm -f $@; exit 1)
CAPRET_DEPS := capret_frame_tu.c capret_world.h capret_frame.inc capret_consts.inc capret_hook_defs.inc $(REPO)/diag_store.h $(REPO)/diag_analysis.h Makefile $(REPO)/diag_variant.h     # (written by the firmware build; a clean copy gets it from its rule below)
capret_ref.o: $(CAPRET_DEPS)
	$(CC) $(CFLAGS) -Wno-unused-function -DTAG=ref -DDIAG_CAPTURE_RETIRED=0 -c -o $@ capret_frame_tu.c
capret_new.o: $(CAPRET_DEPS)
	$(CC) $(CFLAGS) -Wno-unused-function -DTAG=new -DDIAG_CAPTURE_RETIRED=1 -c -o $@ capret_frame_tu.c
capret_test: capret_test.c capret_world.h capret_seq.inc capret_hook_defs.inc capret_hook.inc capret_ref.o capret_new.o $(REPO)/diag_analysis.c $(REPO)/diag_store.h Makefile
	$(CC) $(CFLAGS) -o $@ capret_test.c capret_ref.o capret_new.o $(REPO)/diag_analysis.c -lm
# M33: reg-rel's Save passes no capture header and no buffer (diag.c diag_save_poll): store_test_rel again with NULL in
# their place in every save that does not write a capture - a save that touched them would crash here - and its output
# and the flash images it writes compared byte for byte with store_test_rel's (run in rel_m33/)
store_test_rel_m33: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DSTORE_M33_NO_CAPTURE_PTRS -o $@ store_test.c $(REPO)/diag_store.c -lm
store_m33_diff: store_test_rel store_test_rel_m33
	rm -rf rel_m33_a rel_m33_b; mkdir -p rel_m33_a rel_m33_b
	(cd rel_m33_a && ../store_test_rel > out.txt 2>&1); (cd rel_m33_b && ../store_test_rel_m33 > out.txt 2>&1)
	@grep -q 'ALL OK' rel_m33_b/out.txt && diff -r rel_m33_a rel_m33_b > /dev/null \
	  && echo "store_m33_diff: store_test_rel with no capture header / buffer in its summary-only saves: output and $$(ls rel_m33_b | grep -c bin) flash images byte for byte the same" \
	  || (echo "ERROR: store_test_rel differs or fails with no capture header / buffer"; diff -r rel_m33_a rel_m33_b | head; exit 1)
.PHONY: store_m33_diff
# M33: the wiring capret_test can not see (diag.c is not compiled on the host), checked by its text: reg-rel's main loop
# re-arms the hook in every pass, and its Save passes no header / buffer. A test (exit 1), not a build step
capret_wiring:
	@awk '/^void diag_task\(void\)$$/{f=1} f && /^#if DIAG_CAPTURE_RETIRED$$/{r=1; next} f && r && /^#else/{exit} f && r && /^    diag_isr_rearm\(\);$$/{ok=1} END{exit !ok}' $(REPO)/diag.c \
	  && grep -A2 -F '#if DIAG_CAPTURE_RETIRED' $(REPO)/diag.c | grep -qF 'uint8_t r = diag_save_run(&diag_sv, ui32_ms_counter, diag_standstill(), &diag_ride, 0, 0);' \
	  && echo 'capret_wiring: reg-rel re-arms the hook in every main-loop pass; its Save passes no capture header / buffer' \
	  || (echo 'ERROR: diag.c: the re-arm in diag_task or the Save call of reg-rel is not as reviewed (M33)'; exit 1)
.PHONY: capret_wiring
# M34: ebike_app.c's Power mode, the working tree's against the commit before M34, both on the host (ped_tu.c); and its
# wiring in ebike_control_motor, checked by the text. M38: the reference is vendored (ped_2923f95.ref: apply_power_assist,
# apply_temperature_limiting, apply_speed_limit of commit 2923f95 - in the rebuilt repository the tag was-2923f95), so
# the comparison runs without git history, in an export too
ped_ref.inc: ped_2923f95.ref Makefile
	cp ped_2923f95.ref $@
	@grep -q 'ui32_power_assist_x100' $@ && grep -q 'apply_temperature_limiting' $@ && grep -q 'apply_speed_limit' $@ || (echo "ERROR: Power mode / the limiters not found in ped_2923f95.ref"; rm -f $@; exit 1)
# M34 (review M1): map_ui16 (common.c, unchanged since before M34), the same in both copies
ped_map.inc: $(REPO)/common.c Makefile
	awk '/^uint16_t map_ui16\(/ {f=1} f {print} f && /^\}/ {exit}' $< > $@
	@grep -q 'in_range' $@ || (echo "ERROR: map_ui16 not found in common.c"; rm -f $@; exit 1)
ped_new.inc: $(REPO)/ebike_app.c Makefile
	awk '$$0 == "static void apply_power_assist(void)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/ebike_app.c > $@
	awk '$$0 == "static void apply_ped_raise(void)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/ebike_app.c >> $@
	awk '$$0 == "static void apply_temperature_limiting(void)" || $$0 == "static void apply_speed_limit(void)" {f=1} f {print} f && /^\}/ {f=0}' $(REPO)/ebike_app.c >> $@
	@grep -q 'z_tq_up_target = (uint8_t) map_ui16' $@ || (echo "ERROR: the temperature limit does not scale the raised target (M34 review M1)"; rm -f $@; exit 1)
	@grep -q 'tq_ped_dem = (uint16_t) ui32_ped_dem;' $@ && grep -q 'tq_lim_raise_ok' $@ || (echo "ERROR: Power mode's demand / raise not found in ebike_app.c"; rm -f $@; exit 1)
ped_ref.o: ped_tu.c ped_world.h ped_ref.inc ped_map.inc $(REPO)/tq_lim.h
	$(CC) $(CFLAGS) -w -DTAG=ref -DPED_REF -DPED_SRC='"ped_ref.inc"' -c -o $@ ped_tu.c
ped_new.o: ped_tu.c ped_world.h ped_new.inc ped_map.inc $(REPO)/tq_lim.h
	$(CC) $(CFLAGS) -w -DTAG=new -DPED_SRC='"ped_new.inc"' -c -o $@ ped_tu.c
# M35 part 3: the MATH unit's self-check (diag_math.c, unchanged) against a model of the unit (math_test.c); the table
# Park and the isqrt are the firmware's (diag_analysis.c, sin_table from motor.c)
math_test: math_test.c math_variant.h $(REPO)/diag.c $(REPO)/diag_math.c $(REPO)/diag_math.h $(REPO)/diag_analysis.c sin_table_extract.inc Makefile
	printf '#include <stdint.h>\n#include "sin_table_extract.inc"\n' > math_sin.c
	$(CC) $(CFLAGS) -include math_variant.h -o $@ math_test.c $(REPO)/diag_math.c $(REPO)/diag_analysis.c math_sin.c -lm
	@awk '/^void diag_task\(void\)/ {f=1} f && /diag_math_page_ok\(\)\) return;/ {g=NR} f && /diag_save_poll\(\);/ {p=NR} f && /^\}/ {exit} END {exit !(g && p && g < p)}' $(REPO)/diag.c \
	  || (echo "ERROR: diag_task's self-check gate (review M35 M1) is missing or not before the Save"; rm -f $@; exit 1)
	@grep -q 'diag_math_page_ok\|diag_save_running' $(REPO)/diag.c || (echo "ERROR: diag.c has no self-check gate"; rm -f $@; exit 1)
ped_test: ped_test.c ped_world.h ped_ref.o ped_new.o Makefile
	$(CC) $(CFLAGS) -o $@ ped_test.c ped_ref.o ped_new.o
	@awk '/^static void ebike_control_motor\(void\)[^;]*$$/{f=1} f && /case CHAIN_LUBE_MODE:/{c=1} f && c && /if \(ui8_riding_mode != POWER_ASSIST_MODE\) tq_ped_dem = 0;/{a=1} f && /DEFAULT_RAMP_DOWN_INVERSE_TESTING;/{t=1} f && t && /^\t\ttq_ped_dem = 0;/{b=1} f && /^}/{exit} END{exit !(a && b)}' $(REPO)/ebike_app.c \
	  || (echo "ERROR: ebike_control_motor does not clear the pedals' demand outside Power mode / in the testing mode (M34)"; rm -f $@; exit 1)
	@# M34 commit 2 (2b): the raise after the lever's comparison and its bit's commit, before the speed fade; the lever's
	@# comparison itself as before (against the unraised target apply_power_assist left)
	@awk '/^static void ebike_control_motor\(void\)[^;]*$$/{f=1} f && /case POWER_ASSIST_MODE: apply_power_assist\(\);/{p=NR} f && /^\t\t\tapply_temperature_limiting\(\);/{t=NR; nt++} f && /tq_lim_thr_cmd = \(uint8_t\) \(tq_lim_thr_cmd >> 1\);/{c=NR} f && /^#if !DIAG_PAIR_ONLY$$/{if (c && !g) g=NR} f && /^\tapply_ped_raise\(\);/{r=NR} f && /^    apply_speed_limit\(\);/{l=NR} f && /if \(ui8_adc_battery_current_target > ui8_adc_battery_current_max\) \{/{m=NR} f && /^}/{exit} END{exit !(p && t > p && nt == 1 && c > t && g == c + 1 && r == c + 2 && l > r && m > l)}' $(REPO)/ebike_app.c \
	  && grep -qF 'if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_target) {' $(REPO)/ebike_app.c \
	  || (echo "ERROR: the raise is not right after the lever's commit and before the speed fade (M34, 2b)"; rm -f $@; exit 1)

# M22: every mutation of the release regime and its hooks killed by rel_test / glue_rel_test (on a copy of the sources)
mutate_rel:
	python3 mutate_rel.py
.PHONY: mutate_rel
# the mutation RECORD (the hub, 2026-12-10): EVERY mutation tool, one table - tiers 2 and 3; tier 1: mut_all.py touched REF
mut_all:
	python3 -I mut_all.py all
.PHONY: mut_all

# M35 review r1: CI-style - HEAD exported (git archive, no untracked or generated file) to a directory on disk and
# `make test` run there, with this repo's history for the differentials (GITREPO). Run it after the commit and before
# every review request. The copy is removed after a pass and kept (its path printed) after a failure. Review M36 o1: it
# FAILS, loudly, if any differential fell back for lack of history (ped_test against itself, M32 skipped, the vendored
# foc_v2 references) - a pass means every comparison ran against its real base commit. The check reads the tests'
# OUTPUT lines (they begin "NOTE: no git" or "...: SKIPPED"; review b55d9eb s1: not the echoed recipes, so the inner make
# runs with -s). It needs this clone to hold a local branch foc_v2 (git fetch origin foc_v2:foc_v2 if missing); the
# references of M32 and M34 are vendored (M38).
TEST_CLEAN_DIR := $(HOME)/.cache/osf-test-clean/$(shell date +%Y%m%d-%H%M%S)-$(shell git -C $(REPO) rev-parse --short HEAD)
test-clean:
	mkdir -p $(TEST_CLEAN_DIR)
	git -C $(REPO) archive HEAD | tar -x -C $(TEST_CLEAN_DIR)
	if nice -n 10 $(MAKE) -s -C $(TEST_CLEAN_DIR)/tools/diag test GITREPO=$(abspath $(REPO)) > $(TEST_CLEAN_DIR).log 2>&1 \
	   && ! grep -q '^NOTE: no git\|^glue_rel_305: SKIPPED\|^glue_rel_test: .*SKIPPED' $(TEST_CLEAN_DIR).log; then \
	  echo "test-clean: HEAD $$(git -C $(REPO) rev-parse --short HEAD) passes make test in a clean copy ($$(grep -c 'ALL OK' $(TEST_CLEAN_DIR).log) ALL OK lines)"; \
	  rm -rf $(TEST_CLEAN_DIR); \
	else echo "test-clean: FAILED (a test failed, or a differential fell back for lack of history) - copy kept in $(TEST_CLEAN_DIR), log $(TEST_CLEAN_DIR).log"; \
	  grep '^NOTE: no git\|^glue_rel_305: SKIPPED\|^glue_rel_test: .*SKIPPED' $(TEST_CLEAN_DIR).log | head -5; tail -15 $(TEST_CLEAN_DIR).log; exit 1; fi
.PHONY: test-clean

# M22: proof (d) - update_duty_cycle of reg-rel executed (systick.c whole, FOC_REL_ON)
# M30 (review m30a m3): the periodic reply's block, its checksum and crc16() of common.c, verbatim, for glue_rel_test's frame test
frame_extract.inc: $(REPO)/ebike_app.c
	awk '/\/\/ --- reply-frame begin ---/{f=1} f{print} /\/\/ --- reply-frame end ---/{if(f){exit}}' $< > $@
	@grep -q "reply-frame end" $@ && grep -q "foc_tx_status()" $@ || (echo "ERROR: the reply frame's extraction failed - markers moved?"; rm -f $@; exit 1)
crc_extract.inc: $(REPO)/ebike_app.c
	awk '/\/\/ --- reply-crc begin ---/{f=1} f{print} /\/\/ --- reply-crc end ---/{if(f){exit}}' $< > $@
	@grep -q "reply-crc end" $@ && grep -q "crc16(ui8_tx_buffer" $@ || (echo "ERROR: the reply checksum's extraction failed - markers moved?"; rm -f $@; exit 1)
glue_rel_test: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/foc_rel.h $(REPO)/foc_act.h $(REPO)/tq_lim.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# 2026-12-09: the headers systick.c pulls in on the host (gcc -MM) that glue_test does not already bring, and the linked
# object. diag_variant.h is not among them: on the host lead_trim.h and systick.c include it (and diag.h) only under __arm__,
# so -DDIAG_TQ_BOOT=N is the only source of the boot state here
GLUE_REL_BOOT_HDRS := $(REPO)/foc_rel.h $(REPO)/foc_act.h $(REPO)/motor.h $(REPO)/common.h $(REPO)/adc.h $(REPO)/ebike_app.h \
	$(REPO)/systick.h $(wildcard ../lead_sim/stubs/*.h) glue_ride.o
# M30 (T3): the same glue with the ride image's power-on state (DIAG_TQ_BOOT 2) and with the stand image's (0), whatever
# the last firmware build wrote into diag_variant.h: the start values and the latch only
glue_rel_boot2: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=2 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M36: reg-rel-limit-rec's power-on state (mode 1, recording); its rides against mode 0's are glue_rel_test's T3
glue_rel_boot1: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=1 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_boot0: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=0 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M37: reg-rel-limit-650's power-on state (mode 2, path 2, level 650 instead of 900)
glue_rel_boot3: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=3 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M41: reg-rel-limit-ped's power-on state (mode 3, start3 18) and its lever (TQ_LIM_THR_FIXED from diag.h: the plain ceiling)
glue_rel_boot4: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M41 fallback: reg-rel-limit-ped0's power-on state (as boot 4, start3 0)
glue_rel_boot5: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=5 -DGLUE_TQ_BOOT_ONLY -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M47 step 1 (cure 3 of the hub's pedal-start-delay-433 page: TQ_LIM_EXCESS, "the law limits only the excess"; glue_m47.h):
# 433's power-on state (DIAG_TQ_BOOT 4) with the switch on, closed loop, against 369 (mode 0) and 373 (mode 2 at 900) from
# the same state - = 369 ms by ms below the demand, = 373 until 373's own law limits, the start value 30 in every assist
# run, no throw-back after a ramp-down, the excess cut at a held wheel, all equal above the edge. glue_rel_m47_433 (the
# switch off = 433) is the CONTROL: the same differential must fail there; its numbers (m47_433.txt) are the table's 433
# rows (`./glue_rel_m47 m47_cure3.txt m47_433.txt table`). Round 15: the ceiling = the demand + TQ_LIM_EXCESS_MARGIN (40;
# a host build may set it), checked by 30 s of steady first-level pedalling with no ramp-down or feed-forward pass;
# `./glue_rel_m47 steady [NOISE]` / `floor` / `over` print the margin's numbers. The switch's mutants: glue_rel_m47_mut (not
# in test, as the other *_mut suites)
glue_rel_m47: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DTQ_LIM_EXCESS=1 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M47 F4 (the review of 461): glue_rel_test with the switch on - the lever's rows unchanged, the pedals alone start at 30
# (glue_rel_test.c, T7 M47); _ex373 with the composition too
glue_rel_test_ex: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/foc_rel.h $(REPO)/foc_act.h $(REPO)/tq_lim.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DTQ_LIM_EXCESS=1 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_test_ex373: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/foc_rel.h $(REPO)/foc_act.h $(REPO)/tq_lim.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_373=1 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M47 F1 (the review of 461, the hub's ruling of 2026-12-09; build 469): the composition TQ_LIM_EXCESS_373 - D1 = 373 under
# the ceiling (the old D1 retired for this build), the 373-step per pass, 373's band arming the feed-forward, no rise in a ms
# above the 373-step, the peaks never more than +10 above 373's up to the level setting, the kerb at demand 900 equal
glue_rel_m47_373: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_373=1 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# M49 (469's delta review G1 and D4 (c); build 477): DIAG_LATCH373 - the latched law = 373's ms by ms, the latch's path writes
# mode 2, the kept 373-step = 373's own with passes that are not fresh; then 469's whole sweep unchanged (glue_m47.h,
# GLUE_M49). glue_rel_m49_469 (469's code) is the CONTROL: each M49 check must break there
glue_rel_m49: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DGLUE_M49 -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_373=1 -DDIAG_LATCH373=1 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_m49_469: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DGLUE_M49 -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_373=1 -DDIAG_LATCH373=0 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
# The review of 477 (2026-12-10, 3.5): L1 across compiles - 477's code latched from power-on against 437's OWN compile
# (DIAG_TQ_BOOT 2, no excess, no latch switch: 373 + M43's law) running mode 2, every ms of L1's sweep (glue_m47.h l1_dump)
glue_rel_l1x_437: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=2 -DGLUE_M47 -DGLUE_L1X -DTQ_LIM_EXCESS=0 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
.PHONY: glue_rel_l1x
glue_rel_l1x: glue_rel_m49 glue_rel_l1x_437 l1x_compare.py
	python3 -I l1x_compare.py ./glue_rel_m49 ./glue_rel_l1x_437
glue_rel_m47_433: glue_rel_test.c glue_m47.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DTQ_LIM_EXCESS=0 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_m47_mut: glue_rel_m47 m47_mut.py
	python3 -I m47_mut.py
.PHONY: glue_rel_m47_mut
# M47 Part A (the hub, 2026-12-09: the pedal torque as a wave; glue_m47w.h): 433's own torque code, extracted verbatim,
# in the glue's closed loop - `./glue_rel_m47w wave [VAR [RIPPLE [THETA0]]]` prints one line a crank turn (373 and cure 3
# at margin 60; _m40 at 40; _433 the switch off). Not in test: a measurement, not a check.
m47w_statics_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^\/\/ torque sensor$$/{f=1} f{print} /^static uint8_t ui8_eMTB_based_on_power/{if(f)exit}' $< > $@
	@grep -q "ui16_adc_pedal_torque_delta_no_boost" $@ || (echo "ERROR: the torque statics' extraction failed"; rm -f $@; exit 1)
m47w_torque_extract.inc: $(REPO)/ebike_app.c
	awk '/^unsigned int expou\(/{f=1} f{print} /^#endif \/\/ get_pedal_torque/{if(f)exit}' $< > $@
	@grep -q "^static void get_pedal_torque(void)" $@ && grep -q "^void new_torque_sample()" $@ || (echo "ERROR: the torque code's extraction failed"; rm -f $@; exit 1)
m47w_common_extract.inc: $(REPO)/common.c
	awk '/^uint16_t map_ui16\(/{f=1} /^uint16_t filter\(uint16_t ui16_new_value/{f=1} f{print} f&&/^}/{f=0}' $< > $@
	@test "$$(grep -c '^uint16_t \(map_ui16\|filter\)(' $@)" = 2 || (echo "ERROR: map_ui16 / filter extraction failed"; rm -f $@; exit 1)
m47w_adcf_extract.inc: $(REPO)/systick.c
	awk '/\/\/filter it \(3 X previous \+ 1 X new\)/{f=1} f{print} /ui16_adc_torque_filtered = ui16_adc_torque_new_filtered;/{if(f)exit}' $< > $@
	@grep -q "ui16_adc_torque_filtered = ui16_adc_torque_new_filtered;" $@ || (echo "ERROR: the torque ADC filter's extraction failed"; rm -f $@; exit 1)
M47W_INC = m47w_statics_extract.inc m47w_torque_extract.inc m47w_common_extract.inc m47w_adcf_extract.inc
M47W_DEPS = glue_rel_test.c glue_m47.h glue_m47w.h glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(M47W_INC) $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/diag.h $(GLUE_REL_BOOT_HDRS) Makefile
M47W_CC = $(CC) -O1 -g -w -DDIAG_HOST -DDIAG_TQ_BOOT=4 -DGLUE_M47 -DGLUE_M47W -I . -I ../lead_sim/stubs -I $(REPO)
glue_rel_m47w: $(M47W_DEPS)
	$(M47W_CC) -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_MARGIN=60u -o $@ glue_rel_test.c glue_ride.o -lm
# image 1: both parts in the same loop, the composition of 469 (glue_image1.h)
i1_catch_extract.inc: $(REPO)/ebike_app.c
	awk '/^static uint16_t catch_up_erps\(void\)$$/{f=1} f{print} f&&/^}/{exit}' $< > $@
	@grep -q "ui8_target_cycles" $@ || (echo "ERROR: the catch-up's extraction failed"; rm -f $@; exit 1)
glue_rel_image1: $(M47W_DEPS) glue_image1.h glue_image1_main.h i1_catch_extract.inc
	$(M47W_CC) -O2 -DGLUE_IMAGE1 -DDIAG_EFFORT=1 -DDIAG_CATCH_UP=1 -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_373=1 -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_m47w_m40: $(M47W_DEPS)
	$(M47W_CC) -DTQ_LIM_EXCESS=1 -DTQ_LIM_EXCESS_MARGIN=40u -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_m47w_433: $(M47W_DEPS)
	$(M47W_CC) -DTQ_LIM_EXCESS=0 -o $@ glue_rel_test.c glue_ride.o -lm
# M27: the same glue with systick.c compiled WITHOUT the law (TQ_LIM_ON 0): writes the ride's trace for the mode-0 proof
# M32: this test against build 305's systick.c / tq_lim.h: the traces for the differential. M38: the two files are
# vendored in ref305_src/ (the lost commit 30bff86's, see its README), so the differential runs without git history;
# ref305/ is generated from them (with the repo's other headers COPIED: no links, the rule since 2026-12-08; the copies
# are made again when a repo header changes) and removed by make clean
GITREPO ?= $(REPO)
# (a grouped target, &:, so a parallel make runs the recipe once for both files - review of M41: make test -j8 raced here)
ref305/systick.c ref305/tq_lim.h &: ref305_src/systick.c ref305_src/tq_lim.h $(wildcard $(REPO)/*.h) Makefile
	rm -rf ref305; mkdir -p ref305
	cp $(abspath $(REPO))/*.h ref305/     # (systick.c's own headers first, as from the repo)
	rm -f ref305/tq_lim.h
	cp ref305_src/systick.c ref305_src/tq_lim.h ref305/
glue_rel_305: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc ref305/systick.c ref305/tq_lim.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DGLUE_TRACE_305 -I ref305 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm
glue_rel_off: glue_rel_test.c glue_test frame_extract.inc crc_extract.inc crc16_extract.inc $(REPO)/systick.c $(REPO)/foc_rel.h $(REPO)/foc_act.h $(wildcard ../lead_sim/stubs/*.h) Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -DTQ_LIM_ON=0 -I ../lead_sim/stubs -I $(REPO) -o $@ glue_rel_test.c glue_ride.o -lm

# M41: reg-rel-limit-ped's lever (TQ_LIM_THR_FIXED 1) = 373's law (mode 2) on the same inputs; with the switch 0 the same
# test must fail (it tells M28's torque throttle from the plain ceiling)
tq_thr_fixed_test: tq_thr_fixed_test.c $(REPO)/tq_lim.h Makefile
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -DTQ_LIM_THR_FIXED=1 -I $(REPO) -o $@ tq_thr_fixed_test.c
	$(CC) -O2 -g -w -DDIAG_HOST -DTQ_LIM_THR_FIXED=0 -I $(REPO) -o $@_m28 tq_thr_fixed_test.c
# M26: the torque law's rule (tq_lim.h), every gate row, the settings poked, the edge, the record, random invariants
tq_test: tq_test.c $(REPO)/tq_lim.h $(REPO)/ebike_app.c $(REPO)/systick.c Makefile
	@# M29 (S1): ebike_app.c is not compiled on the host - the stall rule's call is checked by its text: the E04 bit after
	@# the battery rule as its input, the speed test, the 200 Hz mean currents, the setting, the app's target and the motor's
	@# enable as "released" and "off", E04 set / cleared by the result; the battery rule's own lines as before M29
	@grep -A1 -F 'uint32_t r = tq_stall_tick(&z_tq_stall, ui8_m_system_state & ERROR_MOTOR_BLOCKED,' $(REPO)/ebike_app.c | grep -qF '				ui16_motor_speed_erps < MOTOR_BLOCKED_ERPS_THRESHOLD, lead_trim_obs.id_corr, lead_trim_obs.iq_corr,' && \
	 grep -A2 -F 'uint32_t r = tq_stall_tick(&z_tq_stall, ui8_m_system_state & ERROR_MOTOR_BLOCKED,' $(REPO)/ebike_app.c | grep -qF '				tq_lim_stall, (ui8_adc_battery_current_target == 0u) && (ui8_test_mode_flag == NORMAL_RUNNING_MODE),' && \
	 grep -A3 -F 'uint32_t r = tq_stall_tick(&z_tq_stall, ui8_m_system_state & ERROR_MOTOR_BLOCKED,' $(REPO)/ebike_app.c | grep -qxF '				!ui8_motor_enabled);' && \
	 grep -B2 -F '			ui8_adc_battery_current_target = 0;' $(REPO)/ebike_app.c | grep -qF 'if(	ui8_m_system_state )  {' && \
	 grep -qF '		if (r == TQ_STALL_SET) ui8_m_system_state |= ERROR_MOTOR_BLOCKED;' $(REPO)/ebike_app.c && \
	 grep -qF '		else if (r == TQ_STALL_CLEAR) ui8_m_system_state &= (uint8_t) ~ERROR_MOTOR_BLOCKED;' $(REPO)/ebike_app.c && \
	 test $$(grep -c 'ERROR_MOTOR_BLOCKED;' $(REPO)/ebike_app.c) -eq 3 && \
	 grep -B1 -F '		++ui8_motor_blocked_counter;' $(REPO)/ebike_app.c | grep -qF '// increment motor blocked counter with 100 milliseconds' && \
	 grep -qF '		if (ui8_motor_blocked_counter > MOTOR_BLOCKED_COUNTER_THRESHOLD) {' $(REPO)/ebike_app.c && \
	 grep -qF '		ui8_motor_blocked_counter = 0;' $(REPO)/ebike_app.c && \
	 ! grep -q 'tq_lim_blocked' $(REPO)/ebike_app.c && \
	 grep -qE '^#define MOTOR_BLOCKED_ERPS_THRESHOLD[[:space:]]+10[[:space:]]' $(REPO)/ebike_app.c && \
	 grep -qE '^#define MOTOR_BLOCKED_COUNTER_THRESHOLD[[:space:]]+10[[:space:]]' $(REPO)/ebike_app.c && \
	 grep -qF '    tq_lim_stall = TQ_LIM_STALL_DEFAULT;' $(REPO)/systick.c || \
	 (echo "ERROR: ebike_app.c / systick.c: the stall rule's wiring is not as reviewed (M29, S1)"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -I $(REPO) -o $@ tq_test.c -lm

# M22: the release regime's rule (foc_rel.h), every row and random invariants
rel_test: rel_test.c $(REPO)/foc_rel.h Makefile
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -I $(REPO) -o $@ rel_test.c

trip_test: trip_test.c $(REPO)/phase_trip.h $(REPO)/phase_trip.c $(REPO)/motor.c $(REPO)/ebike_app.c $(REPO)/systick.c Makefile
	@grep -qF 'if(__builtin_expect(i32_Iu2 > ui32_trip_level2 || i32_Iv2 > ui32_trip_level2 || i32_Iw2 > ui32_trip_level2, 0)) {' $(REPO)/motor.c && \
	 grep -qF 'phase_trip_above(i32_Iu, i32_Iv, i32_Iw, i_avg);' $(REPO)/motor.c && \
	 grep -qF 'uint32_t ui32_trip_level2 = motor_isr.m_trip_level2;' $(REPO)/motor.c && \
	 grep -qF 'uint32_t gap = tick - motor_isr.m_trip_tick;' $(REPO)/motor.c && \
	 grep -qF 'if ((gap == 1u) && ui8_motor_enabled) {' $(REPO)/motor.c && \
	 grep -qF 'if (phase_trip_hold) return;' $(REPO)/motor.c && \
	 grep -qF 'motor_isr.m_trip_level2 = (uint32_t) t->level * t->level;' $(REPO)/motor.c && \
	 grep -qF 'out = phase_trip_event(t, where, &phase_trip_sample[0][0], &motor_isr.m_bias_u);' $(REPO)/motor.c && \
	 grep -qF 'if (out & PHASE_TRIP_OUT_LATCH) fault_phase_current_peak = true;' $(REPO)/motor.c && \
	 grep -qF 'if (out & PHASE_TRIP_OUT_RELEASE) phase_trip_hold = 0;' $(REPO)/motor.c && \
	 grep -qF '.m_trip_level2 = (uint32_t) PHASE_TRIP_LEVEL_MAX * PHASE_TRIP_LEVEL_MAX,' $(REPO)/motor.c && \
	 grep -qF '.m_trip_tick = 0x80000000u,' $(REPO)/motor.c && \
	 grep -qF 'if (fv_trip_low() && (lvl > FV_TRIP_LOW)) lvl = FV_TRIP_LOW;' $(REPO)/motor.c && \
	 grep -qF '        motor_isr.m_trip_level2 = lvl * lvl;' $(REPO)/motor.c && \
	 [ $$(cat $(REPO)/*.c | grep -c 'm_trip_level2 *=') = 3 ] || \
	 (echo "ERROR: the phase-trip lines of motor.c changed (or the level is written somewhere else) - update trip_test.c"; exit 1)
	@grep -qF '&& (!phase_trip_hold) // phase-current trip' $(REPO)/ebike_app.c && \
	 grep -qF 'phase_trip_service(i32_pll_velocity_filt_q8_8X1024);' $(REPO)/systick.c && \
	 grep -qF 'where |= phase_trip_release(erps, (pll_velocity > 0) ? ((uint32_t) pll_velocity / PHASE_TRIP_VEL_PER_ERPS) : 0u, duty);' $(REPO)/motor.c && \
	 grep -qE '^#define PHASE_TRIP_LEVEL_MAX[[:space:]]+1400u' $(REPO)/phase_trip.h && \
	 grep -qE '^#define PHASE_TRIP_BLOCK_MS[[:space:]]+500u' $(REPO)/phase_trip.h && \
	 grep -qE '^#define PHASE_TRIP_WINDOW_MS[[:space:]]+60000u' $(REPO)/phase_trip.h || \
	 (echo "ERROR: the re-enable gate, the service call or a trip value changed"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -I $(REPO) -o $@ trip_test.c $(REPO)/phase_trip.c

# ---- M2 (FOC shadow): firmware files foc_shadow.h / foc_shadow.c, unchanged, against floating point
shadow_test: shadow_test.c sin_table_extract.inc svm_table_extract.inc $(REPO)/foc_shadow.h $(REPO)/foc_shadow.c $(REPO)/lead_trim.h $(REPO)/diag_analysis.c $(REPO)/diag_analysis.h
	$(CC) $(CFLAGS) -o $@ shadow_test.c $(REPO)/foc_shadow.c $(REPO)/diag_analysis.c -lm
	@! grep -nE 'ui16_g_duty_cycle|ui16_lead_total_q8_8|CR1S|GCSS|motor_disable_pwm|ui8_motor_enabled|fault_|lead_corr_q8_8|fw_lead_offset' $(REPO)/foc_shadow.h $(REPO)/foc_shadow.c || \
	 (echo "ERROR: the shadow files name a drive variable"; rm -f $@; exit 1)

# ---- M8 (battery-current zero): firmware file battery_zero.h; ISR1's two lines are re-typed in the test
zero_test: zero_test.c $(REPO)/battery_zero.h $(REPO)/motor.c Makefile
	@grep -qF '? (ui32_temp_adc_battery_current_15b - ui32_battery_zero_15b) : 0;' $(REPO)/motor.c && \
	 grep -qF '? ((ui32_adc_battery_current_15b_moving_average - ui32_battery_zero_15b) >> 5) : 0;' $(REPO)/motor.c && \
	 grep -qF 'if (ui32_adc_battery_current_15b_moving_average > (255 << 5)) {' $(REPO)/motor.c || \
	 (echo "ERROR: motor.c battery-current lines changed - update zero_test.c"; exit 1)
	@grep -qF 'ui16_adc_motor_phase_current = (uint16_t)((uint16_t)(((uint16_t)ui8_adc_battery_current_raw) << 8)) / (ui16_g_duty_cycle >> 8);' $(REPO)/systick.c && \
	 grep -qF 'ui16_adc_motor_phase_current = (uint16_t)ui8_adc_battery_current_raw;' $(REPO)/systick.c && \
	 ! grep -qE 'ui16_adc_motor_phase_current = .*ui8_adc_battery_current_filtered' $(REPO)/systick.c || \
	 (echo "ERROR: the phase-current estimate of systick.c must use the reading without the zero (ui8_adc_battery_current_raw)"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -I $(REPO) -o $@ zero_test.c

# ---- M7b (flash store): firmware files diag_store.h / diag_store.c, unchanged, on a simulated flash
store_test: store_test.c crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h
	$(CC) $(CFLAGS) -o $@ store_test.c $(REPO)/diag_store.c -lm

# the same test on the store as the reg image has it (M18 task 4): every part that does not depend on the two
# alternating extension places, and the regulator's page (store_test_regp.h)
store_test_reg: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -o $@ store_test.c $(REPO)/diag_store.c -lm

# M22: the same store test with the release regime's 9th block (reg-rel); run in rel/ (its dumps stay apart)
store_test_rel: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
# C5 (its review's K4): the same store test on the sliced save (the START_SAFE images'), whose byte counter (diag_store.c
# DIAG_PASS) ends the run at more than 256 B of checksum or compare in a pass
store_test_slice: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DDIAG_SAVE_SLICE=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
# A3's other half (549): the sliced save as 549 has it, without the regulator's page (DIAG_REGP_SAVE 0); run in noregp/
store_test_noregp: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DDIAG_SAVE_SLICE=1 -DDIAG_REGP_SAVE=0 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_noregp_run: store_test_noregp
	@mkdir -p noregp && cd noregp && ../store_test_noregp > store_test_noregp.log 2>&1 || (cat store_test_noregp.log; exit 1)
	@grep -q 'ALL OK' noregp/store_test_noregp.log && echo 'store_test_noregp: ALL OK'
	@python3 -I decode.py noregp/region_noregp.bin --low noregp/low_noregp.bin > noregp/decode.txt 2>&1 || (cat noregp/decode.txt; exit 1)
	@grep -q "a REG image with NO REGULATOR PAGE IN THIS BUILD" noregp/decode.txt \
	  && [ "$$(grep -c 'no regulator page in this build (A3' noregp/decode.txt)" = 3 ] \
	  && [ "$$(grep -c 'WHICH SAVES NO REGULATOR PAGE' noregp/decode.txt)" = 1 ] \
	  && ! grep -q "NO VALID REGULATOR PAGE" noregp/decode.txt \
	  && echo "store_test_noregp: decode.py on 549's flash over 545's: no regulator page in this build (3 sessions), the old page of a 549 session number not taken as its" \
	  || (echo "ERROR: decode.py on noregp/region_noregp.bin (noregp/decode.txt)"; exit 1)
.PHONY: store_test_noregp_run
store_test_slice_run: store_test_slice
	@mkdir -p slice && cd slice && ../store_test_slice > store_test_slice.log 2>&1 || (cat store_test_slice.log; exit 1)
	@grep -q 'ALL OK' slice/store_test_slice.log && echo 'store_test_slice: ALL OK'
.PHONY: store_test_slice_run
# M37 commit 2: the same store test with the pedal leg's record (reg-rel-limit-rec, build 389): the trip page's form 0x33,
# the record at 203 ... 232 in the checksum; run in ped/, its trip page decoded (store_test_ped_run). M37 review M2 (build
# 405): form 0x36, the record at 203 ... 234 (free_still at 233)
store_test_ped: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_ped_run: store_test_ped decode.py
	@mkdir -p ped && cd ped && ../store_test_ped > store_test_ped.log 2>&1 || (cat store_test_ped.log; exit 1)
	@grep -q 'ALL OK' ped/store_test_ped.log && grep -q 'M37 commit 2: the pedal leg' ped/store_test_ped.log || (echo "ERROR: store_test_ped"; tail -20 ped/store_test_ped.log; exit 1)
	@python3 decode.py ped/region_trip.bin --low ped/low_trip.bin > ped/decoded_trip_ped.txt 2>&1 || (cat ped/decoded_trip_ped.txt; exit 1)
	@for l in '  ped_passes = 360000' '  ped_in = 2000' '  ped_down = 40' '  ped_bind = 300' '  ped_dq_over = 7' '  ped_dq_max_lo = -12' \
	          '  ped_dq_max_hi = 133' '  ped_dem_still = 9' '  ped_dem_cad0 = 4' '  ped_hold_max = 1875' '  ped_free_still = 5000' \
	          '  rel_r_min = -1820' '  tq_latch = 1'; do \
	  grep -qxF "$$l" ped/decoded_trip_ped.txt || { echo "ERROR: decode.py, the 0x36 trip page: no line \"$$l\""; exit 1; }; done
	@grep -qF 'down under 3 % of the pedal passes yes; q at most 100 above the demand outside starts NO; no demand with the cranks still (over 250 ms) NO' ped/decoded_trip_ped.txt \
	  && grep -qF 'PEDAL LEG (build 405 / 409 / 413)' ped/decoded_trip_ped.txt && grep -qF 'cranks still over 250 ms): 5000 passes (25.0 s)' ped/decoded_trip_ped.txt \
	  || (echo "ERROR: decode.py, the pedal gate's verdicts"; grep -F 'gate' ped/decoded_trip_ped.txt; exit 1)
	@# M37 review M2 / m6: the gate's edges (3 % down, 250 ms) and the after-the-cranks items: NOT MEASURED in 0x36 with no
	@# chance, "or not measured" in 389's 0x33
	@python3 -c "import struct, decode; b = bytearray(256); \
	  struct.pack_into('<IIIIIhhHHHH', b, 203, 1000, 1000, 30, 0, 0, 0, 100, 0, 0, 250, 0); decode.decode_ped(bytes(b), 203, True); \
	  struct.pack_into('<IIIIIhhHHHH', b, 203, 1000, 1000, 29, 0, 0, 0, 101, 0, 0, 251, 7); decode.decode_ped(bytes(b), 203, True); \
	  struct.pack_into('<IIIIIhhHHHH', b, 203, 1000, 1000, 29, 0, 0, 0, 0, 0, 0, 250, 7); decode.decode_ped(bytes(b), 203, False)" > ped/decoded_edges.txt 2>&1 \
	  && grep -qF 'down under 3 % of the pedal passes NO; q at most 100 above the demand outside starts yes; no demand with the cranks still (over 250 ms) NOT MEASURED; no demand with the cadence reading 0 NOT MEASURED; a demand never stood over 250 ms after the last crank edge NOT MEASURED' ped/decoded_edges.txt \
	  && grep -qF 'NOT MEASURED: every still-crank moment had the brake held' ped/decoded_edges.txt \
	  && grep -qF 'down under 3 % of the pedal passes yes; q at most 100 above the demand outside starts NO; no demand with the cranks still (over 250 ms) yes; no demand with the cadence reading 0 yes; a demand never stood over 250 ms after the last crank edge NO' ped/decoded_edges.txt \
	  && grep -qF 'PEDAL LEG (build 389)' ped/decoded_edges.txt && grep -qF 'no demand with the cranks still (over 250 ms) yes - or not measured (389 cannot tell: brake held)' ped/decoded_edges.txt \
	  && grep -qF 'a demand never stood over 250 ms after the last crank edge yes - or not measured (389 cannot tell: brake held)' ped/decoded_edges.txt \
	  || (echo "ERROR: decode.py, the pedal gate's edges / not measured"; cat ped/decoded_edges.txt; exit 1)
	@echo "store_test_ped: ALL OK (the 0x36 trip page: the pedal leg's record at 203 ... 234 in the checksum, decoded field by field; the gate's edges; not measured)"
.PHONY: store_test_ped_run
# M37 commit 2: the pedal record's wiring in systick.c, by its text (systick.c is not run on the host with crank edges):
# the forward crank edge's ms kept next to the stop timeout's, the record's pass right after the law's with the ms
# counter, that edge and the cadence period; the object and the edge defined once
ped_wiring: $(REPO)/systick.c
	@grep -A2 -F '            ui32_last_cadence_ms = ui32_ms_counter;' $(REPO)/systick.c | sed -n 2,3p | tr -d '\n' | grep -qF '#if TQ_PED_REC            z_zz_ped_edge = ui32_ms_counter;' \
	  && grep -A2 -F '    tq_lim_step(&tq_lim, &in);' $(REPO)/systick.c | sed -n 2,3p | tr -d '\n' | grep -qF '#if TQ_PED_REC    tq_ped_step(&z_zz_ped, &tq_lim, &in, mode, ui32_ms_counter, z_zz_ped_edge, ui16_cadence_sensor_ticks);' \
	  && [ $$(grep -c 'z_zz_ped_edge = ' $(REPO)/systick.c) = 1 ] && [ $$(grep -c 'tq_ped_step(' $(REPO)/systick.c) = 1 ] \
	  && grep -q '^tq_ped_t z_zz_ped __attribute__((aligned(4)));' $(REPO)/systick.c && grep -q '^uint32_t z_zz_ped_edge;' $(REPO)/systick.c \
	  || (echo "ERROR: M37 - the pedal record's wiring in systick.c changed"; exit 1)
	@echo "ped_wiring (M37 commit 2): the forward crank edge's ms, the record's pass after the law's, its objects defined once"
.PHONY: ped_wiring

# M37 commit 3: the k sums (ksum.h): every gate, the settle rule, the extremes, random passes against a model
# M42: the store as the L2 images (417 / 421) have it: the record's slot write (16 page operations: a page failing, power
# lost or the bike moving at each - the slot never valid unless complete, nothing written after the move), the Save's
# length with and without it, one capture phase per Save, the slot check over 14 / 32 pages (store_test_l2.h)
# M42 image 2 (builds 425 / 429): the hall cure's counters in the trip page - form 0x37 (on 409: behind the pedal leg's
# record, 235 ... 248) and 0x38 (on 373: 203 ... 216), in the checksum; the page written for one count alone; decoded
store_test_l2h: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h $(REPO)/foc_l2h.h $(REPO)/hall_shadow.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=1 -DDIAG_L2H=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_l2h373: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h $(REPO)/foc_l2h.h $(REPO)/hall_shadow.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=0 -DDIAG_L2H=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_l2h_run: store_test_l2h store_test_l2h373 decode.py
	@for t in l2h l2h373; do mkdir -p $$t && (cd $$t && ../store_test_$$t > store_test.log 2>&1) || { cat $$t/store_test.log; exit 1; }; \
	  grep -q 'ALL OK' $$t/store_test.log && grep -q 'M42 image 2: the hall cure' $$t/store_test.log || { echo "ERROR: store_test_$$t"; tail -20 $$t/store_test.log; exit 1; }; \
	  python3 decode.py $$t/region_trip.bin --low $$t/low_trip.bin > $$t/decoded_trip.txt 2>&1 || { cat $$t/decoded_trip.txt; exit 1; }; \
	  grep -qF 'hall cure, would have fired (assist not asked / asked): rule 1 (out of sequence) 100 / 101  rule 2 (early front) 110 / 111  rule 4 (hold expired) 120 / 65535  re-syncs that differed 5' $$t/decoded_trip.txt \
	  || { echo "ERROR: decode.py, the $$t trip page's hall cure counters"; grep -n 'hall cure\|trip_valid' $$t/decoded_trip.txt; exit 1; }; done
	@grep -q 'trip_valid: YES' l2h/decoded_trip.txt && grep -q 'trip_valid: YES' l2h373/decoded_trip.txt && grep -qF 'PEDAL LEG' l2h/decoded_trip.txt \
	  && ! grep -qF 'PEDAL LEG' l2h373/decoded_trip.txt || { echo "ERROR: decode.py, the 0x37 / 0x38 pages' validity or the pedal leg"; exit 1; }
	@echo "store_test_l2h: ALL OK (the 0x37 / 0x38 trip pages: the hall cure's counters at 235 / 203 in the checksum, the page for one count alone, decoded)"
.PHONY: store_test_l2h_run
# M42 (critic round 8): the L2 header's pass means made by the firmware's own lines (l2_pair_fw.h), extracted here
L2PAIR_INCS := l2pair_defs.inc l2pair_clarke.inc l2pair_ab.inc l2pair_sum.inc l2pair_mean.inc l2pair_turn.inc
l2pair_defs.inc: $(REPO)/motor.c $(REPO)/motor.h $(REPO)/lead_trim.h $(REPO)/systick.c Makefile
	grep -hE '^#define (DIV_SQRT3_Q14|SCALE_DIV_3|DIV_3|SIN_TABLE_SIZE|ANGLE_TO_INDEX_SHIFT) ' $(REPO)/motor.c > $@
	grep -hE '^#define ID_IQ_COUNTER ' $(REPO)/motor.h >> $@
	grep -hE '^#define LEAD_TRIM_(COS_DELTA_Q15|SIN_DELTA_Q15|EPS_MUL|EPS_SHIFT) ' $(REPO)/lead_trim.h >> $@
	awk 'index($$0,"static inline int32_t clamp32(int32_t val, int32_t min, int32_t max)")==1{f=1} f{print} f&&/^}/{exit}' $(REPO)/systick.c >> $@
	@[ $$(grep -c '^#define' $@) -eq 10 ] && grep -q 'return val;' $@ || (echo "ERROR: l2pair_defs.inc extraction failed"; rm -f $@; exit 1)
l2pair_clarke.inc: $(REPO)/motor.c Makefile
	awk 'index($$0,"int32_t i32_Iu = (i32_raw_Iu -(int32_t)ADC_Bias_Iu ) << 3;"){f=1} f{print} f&&index($$0,"i32_Iw -= i_avg;"){exit}' $< > $@
	@[ $$(wc -l < $@) -eq 8 ] && [ $$(grep -c '^ *//' $@) -eq 0 ] || (echo "ERROR: ISR1's phase currents extraction from motor.c failed"; rm -f $@; exit 1)
l2pair_ab.inc: $(REPO)/motor.c Makefile
	awk 'index($$0,"I_Alpha_1Q31 = (((i32_Iu << 1) - (i32_Iv + i32_Iw)) * (int32_t) DIV_3) >> SCALE_DIV_3 ;") || index($$0,"I_Beta_1Q31 = ((i32_Iv - i32_Iw) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;")' $< > $@
	@[ $$(grep -c '^ *I_' $@) -eq 2 ] && [ $$(wc -l < $@) -eq 2 ] || (echo "ERROR: ISR1's Clarke extraction from motor.c failed"; rm -f $@; exit 1)
l2pair_sum.inc: $(REPO)/motor.c Makefile
	awk 'index($$0,"uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);"){f=1} f{print} f&&index($$0,"ui8_id_iq_counter--;"){exit}' $< > $@
	@grep -q 'park_transform_q15((int16_t) I_Alpha_1Q31, (int16_t) I_Beta_1Q31, ui16_angle, &i16_id, &i16_iq);' $@ && grep -q 'i32_iq_sum += i16_iq;' $@ \
	  || (echo "ERROR: ISR1's Park sum extraction from motor.c failed"; rm -f $@; exit 1)
l2pair_mean.inc: $(REPO)/systick.c Makefile
	awk 'index($$0,"Id_filt = i32_id_sum >> 6;") || index($$0,"Iq_filt = i32_iq_sum >> 6;")' $< > $@
	@[ $$(wc -l < $@) -eq 2 ] || (echo "ERROR: the pass's mean extraction from systick.c failed"; rm -f $@; exit 1)
l2pair_turn.inc: $(REPO)/systick.c Makefile
	awk 'index($$0,"// turn by delta, then by the small speed term eps"){f=1} f{print} f&&index($$0,"o->iq_corr = "){exit}' $< > $@
	@[ $$(wc -l < $@) -eq 7 ] && grep -q 'o->id_corr = ' $@ || (echo "ERROR: lead_trim_prepare's turn extraction from systick.c failed"; rm -f $@; exit 1)
store_test_l2: store_test.c store_test_regp.h store_test_l2.h crc16_extract.inc l2_pair_fw.h sin_table_extract.inc park_extract.inc $(L2PAIR_INCS) $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h $(REPO)/foc_l2.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=1 -DDIAG_L2_REC=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_l2_run: store_test_l2 decode.py l2_decode_check.py
	mkdir -p l2st && cd l2st && ../store_test_l2 > store_test_l2.log 2>&1 || (cat l2st/store_test_l2.log; exit 1)
	@grep -q 'ALL OK' l2st/store_test_l2.log && grep 'L2 Save timing' -A2 l2st/store_test_l2.log
	python3 decode.py l2st/region_l2.bin --out l2st/dec > l2st/decoded_l2.txt 2>&1 || (cat l2st/decoded_l2.txt; exit 1)
	python3 decode.py l2st/region_l2_shift.bin --out l2st/dec_shift > l2st/decoded_l2_shift.txt 2>&1 || (cat l2st/decoded_l2_shift.txt; exit 1)
	@python3 l2_decode_check.py l2st || (cat l2st/decoded_l2.txt; exit 1)
	@echo 'store_test_l2: ALL OK (and decode.py reads the L2 slot: the event, the counts, the ring in time order, the pairing against the means made by the firmware lines: shift 0, and a one-cycle shift named; the histogram)'
.PHONY: store_test_l2_run
# M42 (L2, the recording image), parts R and A: foc_l2.h against synthetic cycles (l2_test); l2_mut: 71 text mutations of
# the header, each must fail l2_test
l2_test: l2_test.c $(REPO)/foc_l2.h $(REPO)/hall_shadow.h $(REPO)/diag_analysis.h Makefile
	$(CC) -O2 -g -Wall -Wextra -Wno-unused-parameter -DDIAG_HOST -I $(REPO) -I . -o $@ l2_test.c
# M46: the kept record fuzzed on the ring as 457 uses it - foc_fv.c's ring adapter (from the hall scan to the copy)
# extracted verbatim, run on l2_test's guarded record (fv_ring_test.c says what); the extract must hold the five
# functions, so a moved marker stops the build instead of testing less
fv_ring_adapter.inc: $(REPO)/foc_fv.c Makefile
	grep -E '^#define (FV_HALL_OFFSET_Q8_8|FV_FRZ_POST) ' $(REPO)/foc_fv.c > $@.tmp
	sed -n '/^\/\/ the hall transitions, from the ring/,/^#endif \/\* DIAG_BUILD && DIAG_FV \*\//p' $(REPO)/foc_fv.c | sed '$$d' >> $@.tmp
	[ $$(grep -c '^#define FV_' $@.tmp) = 2 ]
	@# the firmware's tables, verbatim: the hall successor (forward), hall -> sector, 457's sector table (DIAG_BUILD's,
	@# one line), the reference's default
	sed -n '/^const uint8_t expected_pattern_table\[8\] = {/,/^};/p' $(REPO)/motor.c > $@.tab
	sed -n '/^const int8_t hall_to_sector\[8\] = {/,/^};/p' $(REPO)/motor.c >> $@.tab
	grep -E '^uint16_t ui16_base_sector_q8_8\[6\] = \{' $(REPO)/motor.c >> $@.tab
	grep -E '^#define DEFAULT_HALL_REFERENCE_ANGLE ' $(REPO)/main.h >> $@.tab
	[ $$(grep -cE 'expected_pattern_table|hall_to_sector|ui16_base_sector_q8_8|DEFAULT_HALL_REFERENCE_ANGLE' $@.tab) = 4 ]
	cat $@.tab $@.tmp > $@.both && rm -f $@.tab $@.tmp && mv $@.both $@.tmp
	[ $$(grep -cE '^static (void fva_hall_poll|uint8_t fva_freeze|uint8_t fva_frozen|uint32_t fva_rec_duty|uint16_t fva_copy)\(' $@.tmp) = 5 ]
	mv $@.tmp $@
fv_ring_test: fv_ring_test.c fv_ring_adapter.inc l2_test.c $(REPO)/foc_l2.h $(REPO)/foc_fv.h Makefile
	$(CC) -O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -DDIAG_HOST -I $(REPO) -I . -o $@ fv_ring_test.c
.PHONY: fv_ring
fv_ring: fv_ring_test
	./fv_ring_test
.PHONY: l2_mut
l2_mut: l2_test l2_mut.py
	python3 l2_mut.py
ksum_test: ksum_test.c $(REPO)/ksum.h Makefile
	$(CC) -O2 -g -Wall -Wextra -DDIAG_HOST -I $(REPO) -o $@ ksum_test.c
# the store with the k sums (reg-rel-limit-k, form 0x34): the sums at 203 ... 250 in the checksum; run in ksum/, its trip
# page decoded, and kfit.py on two power-ons made from known values (store_test_ksum_run)
store_test_ksum: store_test.c store_test_regp.h crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/diag_analysis.h $(REPO)/foc_page.h $(REPO)/foc_act.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h $(REPO)/ksum.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_KSUM=1 -o $@ store_test.c $(REPO)/diag_store.c -lm
store_test_ksum_run: store_test_ksum decode.py kfit.py kfit_test.py
	@mkdir -p ksum && cd ksum && ../store_test_ksum > store_test_ksum.log 2>&1 || (cat store_test_ksum.log; exit 1)
	@grep -q 'ALL OK' ksum/store_test_ksum.log && grep -q 'M37 commit 3: the k sums' ksum/store_test_ksum.log && grep -q 'M37 commit 4: the freeze' ksum/store_test_ksum.log || (echo "ERROR: store_test_ksum"; tail -20 ksum/store_test_ksum.log; exit 1)
	@python3 decode.py ksum/region_trip.bin --low ksum/low_trip.bin > ksum/decoded_trip_ksum.txt 2>&1 || (cat ksum/decoded_trip_ksum.txt; exit 1)
	@for l in '  k_s_in = 1234567890123' '  k_s_em = 98765432101' '  k_s_cu = 5555555555555' '  k_s_rel = -4321' '  k_n = 36000' \
	          '  k_batt_sum = 3600000' '  k_erps_sum = 5400000' '  k_settle = 777' '  k_frozen = 1' '  rel_r_min = -1820' '  tq_latch = 1'; do \
	  grep -qxF "$$l" ksum/decoded_trip_ksum.txt || { echo "ERROR: decode.py, the 0x35 trip page: no line \"$$l\""; exit 1; }; done
	@grep -qF '    -> k SUMS (builds 397 / 401): FROZEN by a display Save' ksum/decoded_trip_ksum.txt && grep -qF '       36000 passes summed (180.0 s), 777 more gated out while settling' ksum/decoded_trip_ksum.txt \
	  && grep -qF 'battery reading 100.0 steps (14.81 A real), 150.0 erps, Iq 18289.9 counts' ksum/decoded_trip_ksum.txt \
	  || (echo "ERROR: decode.py, the k sums' summary"; grep -F -A2 'k SUMS' ksum/decoded_trip_ksum.txt; exit 1)
	@# M37 review m6: s_em and s_rel are signed (a negative s_em decoded as such), and a page not frozen says so
	@python3 -c "import struct, decode; b = bytearray(256); struct.pack_into('<QqQqIIII', b, 203, 10, -98765432101, 5, -3, 6000, 100, 900000, 0); decode.decode_ksum(bytes(b), 203)" > ksum/decoded_neg.txt 2>&1 \
	  && grep -qxF '  k_s_em = -98765432101' ksum/decoded_neg.txt && grep -qxF '  k_s_rel = -3' ksum/decoded_neg.txt && grep -qxF '  k_frozen = 0' ksum/decoded_neg.txt \
	  && grep -qF 'k SUMS (builds 397 / 401): NOT frozen' ksum/decoded_neg.txt && grep -qF 'Iq -109739.4 counts' ksum/decoded_neg.txt \
	  || (echo "ERROR: decode.py, a negative s_em / a page not frozen"; cat ksum/decoded_neg.txt; exit 1)
	@python3 kfit_test.py ksum > ksum/kfit_test.log 2>&1 && grep -qxF 'kfit_test (M37 commits 3 / 4): ALL OK' ksum/kfit_test.log || (cat ksum/kfit_test.log; exit 1)
	@echo "store_test_ksum: ALL OK (the 0x35 trip page: the k sums at 203 ... 250 and the freeze byte at 251 in the checksum, the freeze on the real day, decoded field by field; kfit.py on known power-ons)"
.PHONY: store_test_ksum_run
# M37 commit 3: the k sums' wiring in systick.c, by its text (systick.c's pass is not run on the host with these
# inputs): the step right after the law's pass and the pedal record's place, every input from its global, the object
# defined once
ksum_wiring: $(REPO)/systick.c $(REPO)/diag.c
	@grep -A19 -F '    tq_lim_step(&tq_lim, &in);' $(REPO)/systick.c | tr -d '\n' | grep -qF "#if TQ_KSUM    {   // M37 commit 3: the k sums (ksum.h), after the law's pass (its ACT flag); observe only        ksum_in_t ki;        ki.id = in.id;        ki.iq = in.iq;        ki.erps = in.erps;        ki.volt = ui16_adc_voltage;        ki.batt = ui8_adc_battery_current_filtered;        ki.target = ui8_controller_adc_battery_current_target;        ki.enabled = in.enabled;        ki.fresh = in.fresh;        ki.rel_flags = in.rel_flags;        ki.tq_flags = tq_lim.flags;        ksum_step(&z_zz_ksum, &ki);    }#endif" \
	  && [ $$(grep -c 'ksum_step(' $(REPO)/systick.c) = 1 ] && [ $$(grep -c '^ksum_t z_zz_ksum' $(REPO)/systick.c) = 1 ] \
	  && grep -q '^ksum_t z_zz_ksum __attribute__((aligned(8)));' $(REPO)/systick.c \
	  && grep -qF '    in.id = lead_trim_obs.id_corr;' $(REPO)/systick.c && grep -qF '    in.iq = lead_trim_obs.iq_corr;' $(REPO)/systick.c \
	  && grep -qF '    in.erps = ui16_motor_speed_erps;' $(REPO)/systick.c && grep -qF '    in.enabled = ui8_motor_enabled;' $(REPO)/systick.c \
	  && grep -qF '    in.rel_flags = foc_rel.flags;' $(REPO)/systick.c && grep -qF '    in.fresh = (uint8_t) fresh;' $(REPO)/systick.c \
	  || (echo "ERROR: M37 commit 3 - the k sums' wiring in systick.c changed"; exit 1)
	@# M37 commit 4: the freeze is set by an accepted display Save only - after its standstill check, before the save
	@# starts (manual 1) - and nowhere else (diag.c is not compiled on the host)
	@grep -A5 -F '        if (!diag_standstill()) return ANS_NOT_STILL;' $(REPO)/diag.c | tr -d '\n' | grep -qF '        if (!diag_standstill()) return ANS_NOT_STILL;#if TQ_KSUM        z_zz_ksum.frozen = 1u;          // M37 commit 4 (ksum.h FREEZE): the part ends here - an accepted display Save only#endif        diag_ride_seal();        diag_save_start(&diag_sv, do_sum, do_cap, arg, 1u, ui32_ms_counter);' \
	  && [ $$(cat $(REPO)/*.c $(REPO)/*.h | grep -c '[.>]frozen = ') = 1 ] \
	  || (echo "ERROR: M37 commit 4 - the freeze's wiring in diag.c changed (or the freeze is set elsewhere)"; exit 1)
	@# M37 delta review D2: a display Save ends in state 7 ("Save failed") unless the part is kept - before the state is
	@# chosen; KEPT is set in one place only (diag_store.c, after a verified page with the freeze byte: store_test_ksum)
	@grep -B1 -A6 -F '    if (manual && !z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;' $(REPO)/diag.c | tr -d '\n' | grep -qF '    // verified (ksum.h KEPT); else "Save failed", and the rider presses Save again    if (manual && !z_zz_ksum.kept) r |= DIAG_SAVE_R_SUM_FAIL;#endif    if (manual) {        diag_state = (r & (DIAG_SAVE_R_SUM_FAIL | DIAG_SAVE_R_CAP_FAIL)) ? ST_SAVE_FAILED : ST_SAVED;' \
	  && [ $$(grep -c '^#if TQ_KSUM$$' $(REPO)/diag.c) = 3 ] \
	  && [ $$(cat $(REPO)/*.c $(REPO)/*.h | grep -c '[.>]kept = ') = 1 ] \
	  || (echo "ERROR: M37 delta review D2 - the Save's answer in diag.c changed (or KEPT is set elsewhere)"; exit 1)
	@echo "ksum_wiring (M37 commits 3 / 4, delta review D2): the k sums' step after the law's pass, its inputs, its object defined once; the freeze set by a display Save only; a Save says Saved only for a kept part"
.PHONY: ksum_wiring

# M37 review m6: the chain the hub relies on to know what is on the bike - VARIANT name -> diag_variant.h -> build id,
# TQ_PED_REC / TQ_KSUM (diag.h and diag_store.h's own copies) -> the identity text -> the boot level it names -> the trip
# page form; the pinned table is in variant_chain.py. It runs the top Makefile's variant block and compiles in a
# temporary folder (the repo's diag_variant.h is not touched); its log is removed when it passes
variant_chain: variant_chain.py $(REPO)/Makefile $(REPO)/diag.h $(REPO)/diag.c $(REPO)/diag_store.h $(REPO)/systick.c $(REPO)/tq_lim.h
	@python3 variant_chain.py $(REPO) > variant_chain.log 2>&1 && grep -qxF 'variant_chain (M37 review m6): ALL OK' variant_chain.log \
	  && tail -1 variant_chain.log && rm -f variant_chain.log || (cat variant_chain.log; exit 1)
.PHONY: variant_chain

# M37 review m3: ident.py reads an identity at any length (385's and 397's are over 300 characters) and checks the
# file name's variant for every variant (synthetic images in a temporary folder)
ident_test: ident_test.py ident.py
	@python3 ident_test.py | tail -1 | grep -xF 'ident_test (M37 review m3): ALL OK' || (python3 ident_test.py; exit 1)
.PHONY: ident_test

# M37 delta review E2: the build's flash bounds check (the top Makefile's POSTBUILD) on synthetic images: the linker's
# 0x1000BC00 (read from linker.ld) and pitstop's identity read fail; 0x1000B000 is printed only
flash_bounds_test: flash_bounds.py $(REPO)/bsps/TARGET_tsdz8_for_GPIO_TEST/TOOLCHAIN_GCC_ARM/linker.ld $(REPO)/Makefile
	@python3 flash_bounds.py --self-test | tail -1 | grep -xF 'flash_bounds self-test (M37 delta review E2, review F2 / F3): ALL OK' || (python3 flash_bounds.py --self-test; exit 1)
.PHONY: flash_bounds_test

# the read-out checker (ride_check.py: each ride page's "must show" table as pass / fail lines from a pitstop dump; 385,
# 405, 401 with kfit, and the 373 ride of 2026-12-08) on synthetic dumps decoded by decode.py
ride_check_test: ride_check.py ride_check_test.py decode.py kfit.py store_test_l2_run
	@python3 ride_check_test.py | tail -1 | grep -xF 'ride_check_test: ALL OK' || (python3 ride_check_test.py; exit 1)
.PHONY: ride_check_test

# ---- M7 (ride summary): firmware files diag_ride.h / diag_ride.c, unchanged
ride_test: ride_test.c ride_test_page.h $(REPO)/foc_page.h $(REPO)/foc_page.c $(REPO)/foc_act.h crc16_extract.inc sin_table_extract.inc $(REPO)/diag_ride.h $(REPO)/diag_ride.c $(REPO)/diag_peak.h $(REPO)/foc_shadow.h $(REPO)/foc_shadow.c $(REPO)/phase_trip.h $(REPO)/phase_trip.c
	$(CC) $(CFLAGS) -o $@ ride_test.c $(REPO)/diag_ride.c $(REPO)/foc_shadow.c $(REPO)/diag_analysis.c $(REPO)/phase_trip.c $(REPO)/foc_page.c -lm
	@! grep -nE 'ui16_g_duty_cycle|ui16_lead_total_q8_8|cordic_offset|CR1S|GCSS|motor_disable_pwm|ui8_motor_enabled|fault_' $(REPO)/diag_ride.h $(REPO)/diag_ride.c || \
	 (echo "ERROR: the ride summary files name a drive variable"; rm -f $@; exit 1)

# ---- M6 (flash room): the two edits that removed the float libraries, checked on the host
# cruise_ki_check.c re-types the old and the new line of apply_cruise(): fail if ebike_app.c differs
cruise_ki_check: cruise_ki_check.c $(REPO)/ebike_app.c Makefile
	@grep -qE '^#define CRUISE_PID_KP[[:space:]]+4$$' $(REPO)/ebike_app.c && \
	 grep -qE '^#define CRUISE_PID_KD[[:space:]]+6$$' $(REPO)/ebike_app.c && \
	 grep -qE '^#define CRUISE_PID_KI_NUM[[:space:]]+3$$' $(REPO)/ebike_app.c && \
	 grep -qE '^#define CRUISE_PID_KI_DEN[[:space:]]+5$$' $(REPO)/ebike_app.c && \
	 grep -qF '+ ((CRUISE_PID_KI_NUM * i16_integral) / CRUISE_PID_KI_DEN)' $(REPO)/ebike_app.c && \
	 grep -qE '^#define CRUISE_PID_INTEGRAL_LIMIT[[:space:]]+1000$$' $(REPO)/ebike_app.c && \
	 grep -qE '^#define CRUISE_PID_OUTPUT_LIMIT[[:space:]]+1000$$' $(REPO)/ebike_app.c || \
	 (echo "ERROR: apply_cruise() in ebike_app.c changed - update cruise_ki_check.c"; exit 1)
	$(CC) -O2 -g -Wall -Wextra -o $@ cruise_ki_check.c

# the constant lead tables and the defines they are built from, verbatim from systick.c
lead_tables_extract.inc: $(REPO)/systick.c Makefile
	grep -E '^#define (Q30_SCALE|DEG_TO_Q8_8\(x\)|HALL_VELOCITY_RATIO|LOW_SPEED_RPM) ' $(REPO)/systick.c > $@
	awk '/^#define LEAD_TAB_VEL\(rpm\)/{f=1} f{print} /^#define hall_low_speed_threshold /{exit}' $(REPO)/systick.c >> $@
	@[ $$(grep -c "^#define" $@) -eq 8 ] && grep -q "inv_delta_velocity_q30" $@ || (echo "ERROR: extraction of the lead tables from systick.c failed"; rm -f $@; exit 1)

lead_tables_check: lead_tables_check.c lead_tables_extract.inc
	$(CC) -O2 -g -Wall -Wextra -o $@ lead_tables_check.c

# observe-only logic of the peak-hold (M1) and the transient triggers (M3): firmware files, unchanged
# the interrupt-side code of the transient triggers (diag.c) and the mode numbers (diag.h), verbatim
transient_extract.inc: $(REPO)/diag.c $(REPO)/diag.h Makefile
	grep -E '^#define DIAG_ISR_[A-Z_]+ +[0-9]+u' $(REPO)/diag.h > $@
	awk '/^void diag_isr_transient\(uint8_t mode, uint16_t I1, uint16_t I2, uint16_t I3\)$$/{f=1} f{print} f && /^\}/{exit}' $(REPO)/diag.c >> $@
	@grep -q "DIAG_ISR_RING_POST" $@ && grep -q "diag_isr_after = after;" $@ || (echo "ERROR: extraction of diag_isr_transient from diag.c failed"; rm -f $@; exit 1)

# the peak-hold's ring slot (diag.h) and its update exception (diag.c), verbatim
pendsv_extract.inc: $(REPO)/diag.c $(REPO)/diag.h Makefile
	awk '/^typedef struct \{$$/{buf=""; f=1} f{buf=buf $$0 "\n"} f && /^\} diag_peak_slot_t;$$/{printf "%s", buf; f=0} /^#define DIAG_PEAK_RING /{print}' $(REPO)/diag.h > pendsv_types_extract.inc
	awk '/^void PendSV_Handler\(void\)$$/{f=1} f{print} f && /^\}/{exit}' $(REPO)/diag.c > $@
	@grep -q "diag_peak_slot_t;" pendsv_types_extract.inc && grep -q "DIAG_PEAK_RING" pendsv_types_extract.inc && grep -q "diag_peak_gap(&diag_peak);" $@ || (echo "ERROR: extraction of PendSV_Handler from diag.c failed"; rm -f $@; exit 1)

peak_test: transient_extract.inc pendsv_extract.inc peak_test.c $(REPO)/diag_peak.h $(REPO)/diag_peak.c $(REPO)/diag_trig.h $(REPO)/diag_analysis.c $(REPO)/diag_analysis.h $(REPO)/systick.c
	$(CC) $(CFLAGS) -o $@ peak_test.c $(REPO)/diag_peak.c $(REPO)/diag_analysis.c -lm
	@awk '/^    diag_peak.budget = diag_peak.refill;$$/{f=1; next} f && /^} \/\/ end systick_handler/{ok=1; exit} f && !/^[[:space:]]*(#endif)?[[:space:]]*$$/{exit} END{exit !ok}' $(REPO)/systick.c || \
	 (echo "ERROR: the peak budget's refill is not the last statement of SysTick_Handler (systick.c) - peak_test.c models it there"; rm -f $@; exit 1)
	@! grep -nE 'ui16_g_duty_cycle|ui16_lead_total_q8_8|cordic_offset|CR1S|GCSS|motor_disable_pwm|ui8_motor_enabled|fault_' $(REPO)/diag_peak.h $(REPO)/diag_peak.c $(REPO)/diag_trig.h || \
	 (echo "ERROR: the observe-only files name a drive variable"; rm -f $@; exit 1)

sin_table_extract.inc: $(REPO)/motor.c Makefile
	awk '/^__attribute__.*const int16_t sin_table\[SIN_TABLE_SIZE\] = \{/{f=1; print "const int16_t sin_table[256] = {"; next} f{print} f && /^\};/{exit}' $< > $@
	@[ $$(grep -c "," $@) -ge 16 ] || (echo "ERROR: sin_table extraction from motor.c failed"; rm -f $@; exit 1)

# M23 item 1: startup_boost_factor() and its length, taken from ebike_app.c (boost_test.c compares them with the old table)
boost_extract.inc: $(REPO)/ebike_app.c Makefile
	grep -E '^#define STARTUP_BOOST_FACTORS ' $< > $@ || (echo "ERROR: STARTUP_BOOST_FACTORS not found in ebike_app.c"; rm -f $@; exit 1)
	awk '/^static uint16_t startup_boost_factor\(uint8_t ui8_index\)$$/{f=1} f{print} f && /^\}/{exit}' $< >> $@
	@grep -q "ui8_startup_boost_cadence_step" $@ || (echo "ERROR: startup_boost_factor() extraction from ebike_app.c failed"; rm -f $@; exit 1)

boost_test: boost_test.c boost_extract.inc
	$(CC) -O2 -g -Wall -Wextra -o $@ boost_test.c

crc16_extract.inc: $(REPO)/common.c Makefile
	awk '/^void crc16\(uint8_t ui8_data, uint16_t \*ui16_crc\) \{/{f=1} f{print} f && /^\}/{exit}' $< > $@
	@grep -q "0xA001" $@ || (echo "ERROR: crc16 extraction from common.c failed"; rm -f $@; exit 1)
# G1-0 (the hub's ruling (a) of 2026-12-10): tqrec473/ = the bike's recorder (build 473), FROZEN - for the host tools
# that model the bike (README there). Checked byte for byte against 007f3de (when the history has it) and its sha256;
# no firmware file, the root Makefile or the bsps may name it. Deleted after G1's flash (next-base.md).
TQ473 := tqrec473
.PHONY: tqrec473_check
tqrec473_check: $(TQ473)/tq_rec.c $(TQ473)/tq_rec.h $(TQ473)/README.md
	python3 -I tqrec473_check.py
# M48 (build 465): the torque recorder (tq_rec.c, the real code with DIAG_HOST); its image feeds tqrec_decode_test
diag_crc_extract.inc: $(REPO)/diag_store.c Makefile
	awk '/^uint16_t diag_crc\(uint16_t crc, const uint8_t \*p, uint16_t n\)$$/{f=1} f{print} f && /^\}/{exit}' $< > $@
	@grep -q "^}" $@ || (echo "ERROR: diag_crc extraction from diag_store.c failed"; rm -f $@; exit 1)
# ... and diag_slice (C5), the real one: its includer says what DIAG_PASS(n), a pass's bytes, checks
diag_slice_extract.inc: $(REPO)/diag_store.c Makefile
	awk '/^uint16_t diag_slice\(uint16_t crc, const uint8_t \*p, uint32_t n\)$$/{f=1} f{print} f && /^\}/{exit}' $< > $@
	@grep -q "DIAG_PASS(n)" $@ && grep -q "^}" $@ || (echo "ERROR: diag_slice extraction from diag_store.c failed"; rm -f $@; exit 1)
# diag.c's command code verbatim (diag.c is not compiled on the host), for the answers' order and the arg-0 differential
# against 469's text (tqrec_frame_tu.c built with TQ_WAVE_REC 0 and 1); the recorder's functions inside their #if
# (G1-0: diag_rec_kind is retired - cmd 6 is answered 4 - and page 5 is diag_page's default: ten zeros)
TQREC_FNS := 'static uint8_t diag_rec_poll(void)'
# the reply level (the hub's ten stand-in assumptions, 2026-12-09; Ivan's yes to this change): diag.c's diag_page,
# diag_frame, diag_seq_reset and the answer's start value, and diag_store.c's diag_seq_check, verbatim; diag_task's
# recorder block from the erase mailbox's line
TQREC_REPLY_FNS := 'static void diag_page(uint8_t page, int16_t v[DIAG_PAGE_VALUES])' \
  'uint8_t diag_frame(const volatile uint8_t *rx, uint8_t rx_len, volatile uint8_t *tx)' 'void diag_seq_reset(void)'
tqrec_frame.inc: $(REPO)/diag.c $(REPO)/diag_store.c $(REPO)/ebike_app.h $(REPO)/motor.h Makefile
	grep -E '^#define ((ST|ANS|CMD)_[A-Z_]+|DIAG_REC_PHASE) +[0-9]+u' $(REPO)/diag.c > $@
	awk '$$0 == "static bool diag_busy(uint8_t st)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c >> $@
	echo '#if TQ_WAVE_REC' >> $@
	for f in $(TQREC_FNS); do awk -v h="$$f" '$$0 == h {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c >> $@; done
	(echo 'static void diag_task_rec(void)'; echo '{'; \
	 awk '/^    tqrec_erase_poll\(/ {f=1} f {print} f && /^    if \(diag_rec_poll\(\)\) return;/ {exit}' $(REPO)/diag.c; \
	 echo '    task_reached = 1u;'; echo '}') >> $@
	echo '#endif' >> $@
	awk '$$0 == "static uint8_t diag_execute(uint8_t cmd, uint8_t arg)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c >> $@
	grep -x 'static uint8_t diag_answer = ANS_ACCEPTED;' $(REPO)/diag.c >> $@
	grep -E '^#define ERROR_NOT_INIT ' $(REPO)/ebike_app.h >> $@
	grep -E '^#define HALL_CALIBRATED ' $(REPO)/motor.h >> $@
	awk '$$0 == "uint8_t diag_seq_check(diag_seq_t *q, uint8_t is_command, uint8_t seq, uint8_t ready)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag_store.c >> $@
	for f in $(TQREC_REPLY_FNS); do awk -v h="$$f" '$$0 == h {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c >> $@; done
	@test $$(grep -c '^}' $@) -eq 8 && grep -q '^    if (diag_rec_poll()) return;' $@ && grep -q 'diag_answer = rec_command(' $@ \
	  && ! grep -q 'diag_rec_kind\|tqrec_page5' $@ && grep -q '^#define DIAG_REC_PHASE ' $@ \
	  && grep -q '^    tqrec_erase_poll(' $@ && grep -q 'rec_page6(v, ui32_ms_counter' $@ \
	  && grep -q '^    diag_page(page, v);' $@ && grep -q 'diag_answer = diag_execute(cmd, arg);' $@ \
	  && grep -q '^#define ERROR_NOT_INIT ' $@ && grep -q '^#define HALL_CALIBRATED ' $@ \
	  || (echo "ERROR: extraction of the recorder's command and reply code from diag.c / diag_store.c failed"; rm -f $@; exit 1)
tqrec_frame_ref.o: tqrec_frame_tu.c tqrec_frame.h tqrec_frame.inc $(REPO)/diag_store.h Makefile
	$(CC) $(CFLAGS) -Werror -Wno-unused-function -DTAG=ref -DTQ_WAVE_REC=0 -c -o $@ tqrec_frame_tu.c
tqrec_frame_new.o: tqrec_frame_tu.c tqrec_frame.h tqrec_frame.inc $(REPO)/diag_store.h $(REPO)/rec_engine.h Makefile
	$(CC) $(CFLAGS) -Werror -Wno-unused-function -DTAG=new -DTQ_WAVE_REC=1 -c -o $@ tqrec_frame_tu.c
# the guided recordings on the host (the real code, DIAG_HOST): tqrec_test the ring and the area, rec_card_test the card and the
# wire (diag.c's own command code); tqrec_test's image feeds rec_decode_test
REC_C := $(REPO)/rec_ring.c $(REPO)/rec_store.c
REC_ENGINE := $(REPO)/rec_engine.c $(REPO)/rec_sample.c $(REPO)/rec_pwm.c $(REPO)/rec_engine.h $(REPO)/rec_sample.h $(REPO)/rec_pwm.h rec_signals_host.h
REC_H := $(REPO)/rec_ring.h $(REPO)/rec_store.h $(REPO)/rec_engine.h $(REPO)/rec_catalogue.h
tqrec_test: tqrec_test.c rec_host.h crc16_extract.inc diag_crc_extract.inc diag_slice_extract.inc $(REC_C) $(REC_H) Makefile
	$(CC) -O1 -g -Wall -Wextra -Werror -DDIAG_HOST -I$(REPO) -I. -o $@ tqrec_test.c $(REC_C)
diag_auto_extract.inc: $(REPO)/diag_store.c Makefile
	awk '/^uint8_t diag_auto_due\(/{f=1} f{print} f && /^\}/{exit}' $< > $@
	@grep -q "^}" $@ || (echo "ERROR: diag_auto_due extraction from diag_store.c failed"; rm -f $@; exit 1)
# recmodel/: a copy of the display's stand-in for a card motor (its README names the commit); unchanged, checked. Its
# area (RM_AREA, 57 if not set) is set for BOTH units to this tree's (rec_store.h; image 3: 52); rec_card_test.c holds
# RM_AREA == TQREC_AREA_PAGES at compile time. Its blocks say build 549 (recipes 5 and 7 are catalogue 3's: rec_decode refuses them from 537)
rec_card_test: rec_card_test.c tqrec_frame.h tqrec_frame_ref.o tqrec_frame_new.o crc16_extract.inc diag_crc_extract.inc diag_slice_extract.inc diag_auto_extract.inc recmodel/recmodel.c recmodel/recmodel.h recmodel/sha256 rec_sizing.inc $(REC_ENGINE) $(REC_C) $(REC_H) Makefile
	@sha256sum --quiet -c recmodel/sha256
	@n=$$(python3 -I -c "import re; s=open('$(REPO)/rec_store.h').read(); b=int(re.search(r'#define TQREC_AREA_BASE +(0x[0-9A-Fa-f]+)', s).group(1),16); e=int(re.search(r'#define TQREC_AREA_END +(0x[0-9A-Fa-f]+)u', s).group(1),16); print((e-b)//256)") && \
	  $(CC) -O1 -g -fsanitize=address,undefined -fno-sanitize=alignment -fno-sanitize-recover=all -Wall -Wextra -Werror -DDIAG_HOST -DDIAG_BUILD_ID=553 -DRM_AREA=$$n -I$(REPO) -I. -o $@ rec_card_test.c recmodel/recmodel.c $(filter %.c,$(REC_ENGINE)) $(REC_C) tqrec_frame_ref.o tqrec_frame_new.o
# 473 (the review of 465, F6): diag.c's diag_flash_page verbatim, with the recorder (refuses the code pages) and without
tqrec_fpage.inc: $(REPO)/diag.c Makefile
	awk '$$0 == "bool diag_flash_page(uint32_t addr, const uint32_t *src)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/diag.c > $@
	@grep -q '^bool diag_flash_page' $@ && grep -q 'XMC_FLASH_ProgramVerifyPage' $@ \
	  || (echo "ERROR: extraction of diag_flash_page from diag.c failed"; rm -f $@; exit 1)
tqrec_fpage_test1: tqrec_fpage_test.c tqrec_fpage.inc $(REPO)/diag_store.h $(REPO)/rec_ring.h Makefile
	$(CC) $(CFLAGS) -Werror -Wno-int-to-pointer-cast -DTQ_WAVE_REC=1 -o $@ tqrec_fpage_test.c
tqrec_fpage_test0: tqrec_fpage_test.c tqrec_fpage.inc $(REPO)/diag_store.h Makefile
	$(CC) $(CFLAGS) -Werror -Wno-int-to-pointer-cast -DTQ_WAVE_REC=0 -o $@ tqrec_fpage_test.c
# 473 (the review of 465, F4): outing 1's script through the real tq_rec.c - the session page's "should read" figures
# (not part of make test: a calculator; ./tqrec_outing L_ms M_ms LEVEL_s APPROACH_s CLIMB_s ROLL_ms)
# outing 2 (2026-12-10): ./tqrec_outing outing2 L_ms M_ms CLIMB_s A:D:COAST RAMP_s CLIMB2_s TRANSIT
tqrec_outing: tqrec_outing.c crc16_extract.inc diag_crc_extract.inc $(TQ473)/tq_rec.c $(TQ473)/tq_rec.h Makefile
	$(CC) -O1 -g -Wall -Wextra -Werror -DDIAG_HOST -I$(TQ473) -I$(REPO) -I. -o $@ tqrec_outing.c $(TQ473)/tq_rec.c
# each decoder on its real recorder's image: rec_decode.py (form 3) on tqrec_test's, and tqrec_decode.py on the bike's
# three kinds (tqrec_reply_gen473, tqrec473/: the hub's ruling)
tqrec_run: tqrec_test rec_card_test tqrec_reply_gen tqrec_reply_gen473 tqrec_decode.py tqrec_decode_test.py rec_decode.py rec_decode_test.py rec_catalogue.json tqrec_fpage_test1 tqrec_fpage_test0
	./tqrec_fpage_test1
	./tqrec_fpage_test0
	./tqrec_test tqrec_test.img $(or $(HUB_DIR),$(REPO)/../ebike-docs)/research/m48-tqrec-2026-12-09/mini-kit/test-area-473-4blocks.bin 240000
	./rec_card_test rec_drive.img rec_start.img rec_id.img rec_stop.img rec_pwm.img rec_pwm.cyc
	python3 -I rec_decode_test.py tqrec_test.img ./tqrec_reply_gen rec_drive.img rec_start.img rec_id.img rec_stop.img rec_pwm.img rec_pwm.cyc
	./tqrec_reply_gen473 tqrec473.img kind:1 kind:3 kind:2
	python3 -I tqrec_decode_test.py tqrec473.img:3
# M48 (the road-read catch): tqrec_decode.py --reply on STROKES blocks written by the real tq_rec.c from a scripted
# reply; with its mutants of the decoder's reply code (a few seconds)
# tqrec_reply_gen: the repo's recorder (G1-0, STROKES only; its blocks' area page says 537); tqrec_reply_gen473: the
# bike's (tqrec473/, frozen)
tqrec_reply_gen: tqrec_reply_gen.c crc16_extract.inc diag_crc_extract.inc diag_slice_extract.inc rec_host.h $(REC_C) $(REC_H) Makefile
	$(CC) -O1 -g -Wall -Wextra -Werror -DDIAG_HOST -DDIAG_BUILD_ID=537 -I$(REPO) -I. -o $@ tqrec_reply_gen.c $(REC_C)
tqrec_reply_gen473: tqrec_reply_gen.c crc16_extract.inc diag_crc_extract.inc $(TQ473)/tq_rec.c $(TQ473)/tq_rec.h Makefile
	$(CC) -O1 -g -Wall -Wextra -Werror -DDIAG_HOST -DREC_GEN473 -I$(TQ473) -I$(REPO) -I. -o $@ tqrec_reply_gen.c $(TQ473)/tq_rec.c
# STROKES' data byte for byte as the bike's recorder (473) writes it, below, at and past the ring's size; and 473's area
# met by this recorder (never appended to)
.PHONY: tqrec_continue
tqrec_continue: tqrec_reply_gen tqrec_reply_gen473 tqrec_reply_gen_part tqrec_continue_test.py tqrec_decode.py rec_decode.py safe_rm.py
	python3 -I tqrec_continue_test.py ./tqrec_reply_gen473 ./tqrec_reply_gen ./tqrec_reply_gen_part
# its mutant: the record written into the ring byte by byte, half written ones too (a copy in tqrec_gt_build/, overwritten)
tqrec_reply_gen_part: tqrec_reply_gen.c crc16_extract.inc diag_crc_extract.inc diag_slice_extract.inc rec_host.h $(REC_C) $(REC_H) Makefile
	mkdir -p tqrec_gt_build
	sed 's/    uint8_t \*p = r->rec;/    uint8_t *p = \&tqrec_ring[r->w];/' $(REPO)/rec_ring.c > tqrec_gt_build/rec_ring.c
	test $$(grep -c 'uint8_t \*p = &tqrec_ring\[r->w\];' tqrec_gt_build/rec_ring.c) -eq 1
	$(CC) -O1 -g -Wall -Wextra -Werror -Wno-restrict -DDIAG_HOST -DDIAG_BUILD_ID=537 -I$(REPO) -I. -o $@ tqrec_reply_gen.c tqrec_gt_build/rec_ring.c $(REPO)/rec_store.c
tqrec_reply: tqrec_reply_gen473 tqrec_reply_test.py tqrec_decode.py safe_rm.py
	python3 -I tqrec_reply_test.py ./tqrec_reply_gen473 ./tqrec_reply_gen473 --mutants
.PHONY: tqrec_reply
# the pedal-torque replay bench (hub, 2026-12-09; README-tqbench.md): today's torque code extracted verbatim (Part A's
# m47w_*_extract rules) replayed from a recorder block, the candidates beside it. tqbench_gen: modelled rides recorded
# by the real tq_rec.c; tqbench_replay: the engine; `make tqbench`: the bench's own checks and mutants
tqbench_gen: tqbench_gen.c tqbench_ref.h $(M47W_INC) crc16_extract.inc diag_crc_extract.inc $(TQ473)/tq_rec.c $(TQ473)/tq_rec.h Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -I ../lead_sim/stubs -I$(TQ473) -I$(REPO) -I. -o $@ tqbench_gen.c $(TQ473)/tq_rec.c -lm
tqbench_replay: tqbench_replay.c tqbench_ref.h tqbench_cand.h $(M47W_INC) $(TQ473)/tq_rec.h Makefile
	$(CC) -O1 -g -w -DDIAG_HOST -I ../lead_sim/stubs -I$(TQ473) -I$(REPO) -I. -o $@ tqbench_replay.c -lm
tqbench: tqbench_gen tqbench_replay tqbench.py tqbench_test.py tqrec_decode.py safe_rm.py
	python3 -I tqbench_test.py ./tqbench_gen ./tqbench_replay --mutants
.PHONY: tqbench
# the hub, 2026-12-10: a block read out of the bike goes straight into the bench - the decoder's CLI (--out, --reply) and
# the bench on the same `tqrec dump` file (the area alone), the real recorder's blocks: the same input on the same clock
# (a wrapped block's dropped period 0 included); the mutant (no p0 shift) must fail
tqbench_feed: tqrec_reply_gen473 tqbench_gen tqbench_replay tqbench.py tqbench_feed_test.py tqrec_decode.py safe_rm.py
	python3 -I tqbench_feed_test.py ./tqrec_reply_gen473 ./tqbench_gen ./tqbench_replay --mutants
.PHONY: tqbench_feed
# the recorder's mutants (tq_rec.c, diag.c's command code), each on a copy; not in `test` (about 75 s), as m47_mut
# every tqrec_mut mutant's text found once in the tree (no mutant run; under a second): in `test`
tqrec_mut_stale: tqrec_mut.py
	python3 -I tqrec_mut.py --stale
.PHONY: tqrec_mut_stale
# the image-mutation tools' mutants (rail_latch_mut's runner, seven tools) against the tree, no build: each text found
# once, each class fits its file (the mutation audit of 2026-12-13: bus_stop_mut's in-the-frame-ms lost its text at 561)
mut_stale: mut_stale.py rail_latch_mut.py
	python3 -I mut_stale.py
.PHONY: mut_stale
tqrec_mut: tqrec_mut.py tqrec_run
	python3 -I tqrec_mut.py
	python3 -I tqrec_decode_test.py tqrec473.img:3 --mutants
	python3 -I rec_decode_test.py tqrec_test.img ./tqrec_reply_gen rec_drive.img rec_start.img rec_id.img rec_stop.img rec_pwm.img rec_pwm.cyc --mutants
.PHONY: tqrec_run tqrec_mut

# M48, the display contract's D1 / D2 / boot: the not-ready window (ebike_app.c's own lines, main.c's cadence), the
# automatic save's busy span (the real diag_store.c in 465's flags), the boot walk over a full area (465's elf on
# m0emu). Their mutants: m48_measure_mut.py (not in `test`)
# grouped (&:): one run of the recipe makes all three, so make -j does not run it three times at once (the 553 recheck's N2)
notinit.inc notinit_config.inc notinit_switch.inc &: $(REPO)/ebike_app.c $(REPO)/ebike_app.h $(REPO)/main.c Makefile
	grep -hE '^#define[[:space:]]+(MOTOR_INIT_[A-Z_]+|ERROR_NOT_INIT|COMM_FRAME_TYPE_CONFIGURATIONS)[[:space:]]' $(REPO)/ebike_app.h $(REPO)/ebike_app.c > notinit.inc
	sed -n 's/.*(temp_ticks - ui32_last_controller_ms) *> *\([0-9][0-9]*\)).*/#define CTRL_GT \1u/p' $(REPO)/main.c >> notinit.inc
	awk '/^\t  case COMM_FRAME_TYPE_CONFIGURATIONS:/ {f=1} f {print} f && /ui8_m_motor_init_status = MOTOR_INIT_STATUS_GOT_CONFIG;/ {exit}' $(REPO)/ebike_app.c > notinit_config.inc
	awk '/^\tswitch \(ui8_m_motor_init_state\)\t\{/ {f=1} f {print} f && /^\t\}$$/ {exit}' $(REPO)/ebike_app.c > notinit_switch.inc
	@test "$$(grep -c '^#define CTRL_GT' notinit.inc)" = 1 && test "$$(grep -c '^#define' notinit.inc)" = 11 \
	  && grep -q 'ui8_m_system_state |= ERROR_NOT_INIT;' notinit_config.inc && grep -q 'MOTOR_INIT_STATUS_GOT_CONFIG;' notinit_config.inc \
	  && grep -q 'm_ui8_got_configurations_timer = ' notinit_switch.inc && grep -q 'ui8_m_system_state &= ~ERROR_NOT_INIT;' notinit_switch.inc \
	  || (echo "ERROR: notinit: ebike_app.c / main.c's lines not found as expected"; rm -f notinit.inc notinit_config.inc notinit_switch.inc; exit 1)
notinit_test: notinit_test.c notinit.inc notinit_config.inc notinit_switch.inc
	$(CC) -O1 -g -Wall -Werror -o $@ notinit_test.c
autosave_test: autosave_test.c crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/foc_page.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=1 -o $@ autosave_test.c $(REPO)/diag_store.c -lm
autosave_test_slice: autosave_test.c crc16_extract.inc $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h $(REPO)/foc_page.h $(REPO)/trip_log.h $(REPO)/foc_rel.h $(REPO)/tq_lim.h
	$(CC) $(CFLAGS) -DDIAG_REG_VARIANT=1 -DDIAG_REG_REL=1 -DTQ_PED_REC=1 -DDIAG_SAVE_SLICE=1 -o $@ autosave_test.c $(REPO)/diag_store.c -lm
m48_measure: notinit_test autosave_test autosave_test_slice boot_walk.py isr_cycles.py m0emu.py tqrec_decode.py rec_decode.py rec_catalogue.json
	./notinit_test
	./autosave_test
	./autosave_test_slice
	python3 -I boot_walk.py $(REPO)
	@set -e; h=$(or $(HUB_DIR),$(REPO)/../ebike-docs)/research/m48-tqrec-2026-12-09; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44); \
	  python3 -I flash_session.py $$e $$h/image-473/*.elf $$h/mini-kit/test-area-473-4blocks.bin
# image 3 (549): its boot reading over 537's recordings (the bike's four dumps of 2026-12-11, in the hub) and 545-shaped
# areas: EMPTY or NOT READY, never their blocks (the hub's condition 1 of 2026-12-11 22:56). The frozen 545 elf is the
# control's reader; absent, the check fails by name
.PHONY: border_proof
BORDER_545 ?= $(HOME)/.cache/osf-mutate/image2-545/tsdz8-fw-20261212_0305-reg-rel-tqrec-m44.elf
border_proof: border_proof.py flash_session.py boot_walk.py isr_cycles.py rec_decode.py
	@set -e; h=$(or $(HUB_DIR),$(REPO)/../ebike-docs)/research/guided-rec-2026-12-10/border-537; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44); \
	  test -f $(BORDER_545) || { echo "border_proof: FAIL - no 545 elf at $(BORDER_545)"; exit 1; }; \
	  python3 -I border_proof.py $$e $(BORDER_545) $$h/2026-12-11_200651-flash.bin $$h/2026-12-11_201718-flash.bin \
	    $$h/2026-12-11_203640-flash.bin $$h/2026-12-11_203648-flash.bin
# 485 (the hub's ruling of 2026-12-10): the Save's capture phase and the boot slot checks out (DIAG_CAP_PHASE_OUT); the
# real diag_store.c as 477 and as 485 in the flash model: the boot scan but slot_valid and every ride-record Save equal
.PHONY: capout capout_mut
capout: capout_run.py capout_test.c crc16_extract.inc safe_rm.py $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h
	python3 -I capout_run.py $(REPO)
# C5 (the next-base generation): the save in passes of at most one page's checksum or compare, against the machine before
# it (the same flash in every case); one page's checksum on the three images that save, in cycles
c5: c5_run.py c5_test.c c5_fw.py crc16_extract.inc m0emu.py isr_cycles.py tqrec_cost.py safe_rm.py $(REPO)/diag_store.h $(REPO)/diag_store.c $(REPO)/diag_ride.h
	@python3 -I c5_run.py $(REPO)
	@set -e; l=""; for v in reg-rel-limit-excess373-m44 reg-rel-limit-on-m44 reg-rel-tqrec-m44; do \
	  e=$$($(NEWEST_ELF) $$v); l="$$l $$e"; done; python3 -I c5_fw.py $$l
c5_mut: c5_run.py c5_test.c crc16_extract.inc m0emu.py safe_rm.py $(REPO)/diag_store.h $(REPO)/diag_store.c
	python3 -I c5_run.py $(REPO) --mutants
.PHONY: c5 c5_mut
# E1 (the guided recordings): the committed copy of the recording catalogue is the hub's file, rec_catalogue.h is the
# header it generates, and every signal's symbol is in the recorder's image
rec_catalogue: rec_catalogue.py rec_catalogue.json rec_sizing.inc $(REPO)/rec_catalogue.h
	@python3 -I rec_catalogue.py selftest
	@set -e; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44); l=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop); python3 -I rec_catalogue.py check $$e $$l
.PHONY: rec_catalogue
capout_mut: capout_run.py capout_test.c crc16_extract.inc safe_rm.py $(REPO)/diag_store.h $(REPO)/diag_store.c
	python3 -I capout_run.py $(REPO) --mutants
m48_measure_mut: m48_measure_mut.py m48_measure
	python3 -I m48_measure_mut.py
.PHONY: m48_measure m48_measure_mut

# the derived-wheel-speed factor the firmware is built with (diag.h is not host-includable)
speed_k_extract.inc: $(REPO)/diag.h Makefile
	grep -E '^#define DIAG_WHEEL_SPEED_K_X256 ' $< > $@ || (echo "ERROR: DIAG_WHEEL_SPEED_K_X256 not found in diag.h"; rm -f $@; exit 1)

# diag_analysis.c re-types motor.c's Clarke/Park (they are inlined RAM code of ISR1 and
# cannot be shared without touching the drive build): fail if motor.c's lines change
park_guard.ok: $(REPO)/motor.c Makefile
	@grep -qF '#define DIV_SQRT3_Q14                               (9459U)' $< && \
	 grep -qF '#define SCALE_DIV_3                                 (14U)' $< && \
	 grep -qF '#define DIV_3                                       (5461U)' $< && \
	 grep -qF 'I_Alpha_1Q31 = (((i32_Iu << 1) - (i32_Iv + i32_Iw)) * (int32_t) DIV_3) >> SCALE_DIV_3 ;' $< && \
	 grep -qF 'I_Beta_1Q31 = ((i32_Iv - i32_Iw) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;' $< && \
	 grep -qF 'uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);' $< && \
	 grep -qF 'temp += 0x4000;  // arrondi' $< && \
	 grep -qF 'uint16_t cos_index = (index + (SIN_TABLE_SIZE / 4)) & (SIN_TABLE_SIZE - 1);' $< && \
	 grep -qF 'int16_t Id_tmp = mult_q15(Ialpha, cos_t) + mult_q15(Ibeta, sin_t);' $< && \
	 grep -qF 'int16_t Iq_tmp = mult_q15(Ibeta, cos_t) - mult_q15(Ialpha, sin_t);' $< || \
	 (echo "ERROR: motor.c Clarke/Park changed - update diag_analysis.c, harness.c and decode.py"; exit 1)
	@touch $@

# ---- output-stage host test (outstage.c): the code under test is extracted verbatim.
# mult_q15 / park_transform_q15 come from this branch's motor.c and must be the same text
# on foc_v2; inverse_park_q15 / svpwm_center_clamp exist only on branch foc_v2.
# M19f (review T-9): the two extracts of foc_v2 are also kept here (foc_v2_park.ref, foc_v2_inverse_park.ref, taken
# from foc_v2 at 16a159c, untouched since 2026-07-11), so that `make test` runs where git or the branch is missing
# (a `git archive` export): there the vendored text is used and the run says so. Where the branch exists it is read
# as before, and a vendored copy that no longer matches it is named (refresh it with `make foc_v2_refs`).
FOC_BRANCH := foc_v2
PARK_AWK := '/inline int16_t mult_q15\(int16_t a, int16_t b\)/{f=1} f{print} f&&/^}/{n++} n==2{exit}'
INVPARK_AWK := '/inline void inverse_park_q15\(/{f=1} f{print} f&&/^}/{n++} n==2{exit}'
HAVE_FOC_BRANCH := $(shell git -C $(GITREPO) rev-parse -q --verify $(FOC_BRANCH)^{commit} >/dev/null 2>&1 && echo yes)

svm_table_extract.inc: $(REPO)/motor.c Makefile
	awk '/^static const int16_t i16_LUT_SINUS\[256\] = \{/{f=1} f{print} f && /^\};/{exit}' $< > $@
	@[ $$(grep -c "," $@) -ge 16 ] || (echo "ERROR: i16_LUT_SINUS extraction from motor.c failed"; rm -f $@; exit 1)

ifeq ($(HAVE_FOC_BRANCH),yes)
park_extract.inc: $(REPO)/motor.c foc_v2_park.ref Makefile
	awk $(PARK_AWK) $< > $@
	@grep -q "int16_t Iq_tmp = mult_q15(Ibeta, cos_t) - mult_q15(Ialpha, sin_t);" $@ || (echo "ERROR: Park extraction from motor.c failed"; rm -f $@; exit 1)
	@git -C $(GITREPO) show $(FOC_BRANCH):motor.c | awk $(PARK_AWK) | cmp -s - $@ || (echo "ERROR: mult_q15 / park_transform_q15 differ between this branch and $(FOC_BRANCH)"; rm -f $@; exit 1)
	@cmp -s foc_v2_park.ref $@ || echo "WARNING: foc_v2_park.ref is not $(FOC_BRANCH)'s text any more - refresh it with make foc_v2_refs"

foc_v2_extract.inc: foc_v2_inverse_park.ref Makefile
	git -C $(GITREPO) show $(FOC_BRANCH):motor.c | awk $(INVPARK_AWK) > $@
	@grep -q "svpwm_center_clamp" $@ && grep -q "define SQRT3_OVER_2_Q15" $@ || (echo "ERROR: extraction from $(FOC_BRANCH):motor.c failed"; rm -f $@; exit 1)
	@cmp -s foc_v2_inverse_park.ref $@ || echo "WARNING: foc_v2_inverse_park.ref is not $(FOC_BRANCH)'s text any more - refresh it with make foc_v2_refs"

foc_v2_refs:
	git -C $(GITREPO) show $(FOC_BRANCH):motor.c | awk $(PARK_AWK) > foc_v2_park.ref
	git -C $(GITREPO) show $(FOC_BRANCH):motor.c | awk $(INVPARK_AWK) > foc_v2_inverse_park.ref
else
# no git here, or no branch foc_v2 (a `git archive` export): the vendored extracts of foc_v2
park_extract.inc: $(REPO)/motor.c foc_v2_park.ref Makefile
	awk $(PARK_AWK) $< > $@
	@grep -q "int16_t Iq_tmp = mult_q15(Ibeta, cos_t) - mult_q15(Ialpha, sin_t);" $@ || (echo "ERROR: Park extraction from motor.c failed"; rm -f $@; exit 1)
	@echo "NOTE: no git repository or no branch $(FOC_BRANCH) here (an export?): mult_q15 / park_transform_q15 compared with the vendored foc_v2_park.ref"
	@cmp -s foc_v2_park.ref $@ || (echo "ERROR: mult_q15 / park_transform_q15 differ between this branch and $(FOC_BRANCH) (the vendored foc_v2_park.ref)"; rm -f $@; exit 1)

foc_v2_extract.inc: foc_v2_inverse_park.ref Makefile
	@echo "NOTE: no git repository or no branch $(FOC_BRANCH) here (an export?): outstage uses the vendored foc_v2_inverse_park.ref"
	cp foc_v2_inverse_park.ref $@
	@grep -q "svpwm_center_clamp" $@ && grep -q "define SQRT3_OVER_2_Q15" $@ || (echo "ERROR: the vendored foc_v2_inverse_park.ref is not the extract"; rm -f $@; exit 1)
endif

outstage_defs_extract.inc: $(REPO)/main.h Makefile
	grep -E '^#define (PWM_COUNTER_MAX|MIDDLE_SVM_TABLE)[[:space:]]' $< > $@
	@[ $$(wc -l < $@) -eq 2 ] || (echo "ERROR: PWM_COUNTER_MAX / MIDDLE_SVM_TABLE not found in main.h"; rm -f $@; exit 1)

# the test re-types the three compare-value lines of ISR0: fail if motor.c changes them
outstage_guard.ok: $(REPO)/motor.c Makefile
	@grep -qF 'uint8_t ui8_lut_index = (uint8_t)(ui16_SVM_table_index_q8_8 >> 8);' $< && \
	 grep -qF 'uint8_t ui8_lut_index_A = (ui8_lut_index + 171) & 0xFF;' $< && \
	 grep -qF 'PHASE_U_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_A * temp_duty_cycle)>>8));' $< && \
	 grep -qF 'uint8_t ui8_lut_index_B = ui8_lut_index ;' $< && \
	 grep -qF 'PHASE_V_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_B * temp_duty_cycle)>>8));' $< && \
	 grep -qF 'uint8_t ui8_lut_index_C = (ui8_lut_index + 85) & 0xFF;' $< && \
	 grep -qF 'PHASE_W_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8));' $< && \
	 grep -qF '.m_cordic_offset = 128,' $< || \
	 (echo "ERROR: motor.c compare-value lines or cordic_offset changed - update outstage.c and balance.py"; exit 1)
	@touch $@

outstage: outstage.c sin_table_extract.inc svm_table_extract.inc park_extract.inc foc_v2_extract.inc outstage_defs_extract.inc outstage_guard.ok
	$(CC) -O2 -g -Wall -Wextra -o $@ outstage.c -lm

harness: harness.c sin_table_extract.inc crc16_extract.inc speed_k_extract.inc park_guard.ok $(REPO)/diag_analysis.c $(REPO)/diag_analysis.h
	$(CC) $(CFLAGS) -o $@ harness.c $(REPO)/diag_analysis.c -lm

# both dump formats: the format 2 image (build id 3) and a format 1 image (builds 1, 2)
# must decode with every page matching; the duty column of the format 2 CSV must be
# what the harness packed; the format 2 header extras must come back as written
# M29 (review m29b m6): diag_variant.h is written by the firmware Makefile at its first build, so a clean copy has none.
# The host tests do not depend on its values (they pass after a build of any variant); when it is missing it is written
# here exactly as the firmware Makefile writes it for VARIANT=ride (the next firmware build keeps or rewrites it)
$(REPO)/diag_variant.h:
	printf '%b\n' \
	    '// Generated by the Makefile from VARIANT=ride. Do not edit, do not commit.' \
	    '\043ifndef DIAG_VARIANT_H_' '\043define DIAG_VARIANT_H_' '\043ifdef DIAG_DERIVED_WHEEL_SPEED' \
	    '\043error "choose the variant with VARIANT=ride, stand or trim on the make command line, not with DEFINES"' \
	    '\043endif' '\043define DIAG_DERIVED_WHEEL_SPEED 0' '\043define DIAG_TRIM_MODE_DEFAULT 0' '\043define DIAG_REG_VARIANT 0' \
	    '\043define DIAG_REG_EDGE 0' '\043define DIAG_REG_REL 0' '\043define DIAG_VARIANT_NAME "ride"' '\043endif' > $@

# M39: the firmware build's guard (tools/bsp_guard.sh), on a copy of its inputs: it passes with the committed files, and
# it stops a build for a design.modus newer than cycfg.timestamp (a fresh clone) and for a changed generated file
BSP_C := bsps/TARGET_tsdz8_for_GPIO_TEST/config
BSP_T := bsp_guard_t/$(BSP_C)
bsp_guard_test: $(REPO)/tools/bsp_guard.sh $(REPO)/tools/bsp_generated.sha256
	@rm -rf bsp_guard_t; mkdir -p bsp_guard_t
	@cd $(REPO) && cp -p --parents tools/bsp_guard.sh tools/bsp_generated.sha256 $(BSP_C)/design.modus $(BSP_C)/GeneratedSource/cycfg* $(abspath bsp_guard_t)
	@touch -r $(BSP_T)/GeneratedSource/cycfg.timestamp $(BSP_T)/design.modus
	@sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg0 || (echo "ERROR: bsp_guard.sh stops a build from the committed files"; cat bsp_guard_t/msg0; exit 1)
	@touch -d '+1 hour' $(BSP_T)/design.modus
	@! sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg1 || (echo "ERROR: bsp_guard.sh lets a fresh clone's build regenerate the BSP"; exit 1)
	@grep -q 'design.modus is NEWER' bsp_guard_t/msg1 && grep -q 'git checkout -- $(BSP_C)/GeneratedSource' bsp_guard_t/msg1 && grep -q 'touch -r $(BSP_C)/GeneratedSource/cycfg.timestamp $(BSP_C)/design.modus' bsp_guard_t/msg1 \
	  || (echo "ERROR: bsp_guard.sh's message lacks the cause or the two fix commands"; cat bsp_guard_t/msg1; exit 1)
	@touch -r $(BSP_T)/GeneratedSource/cycfg.timestamp $(BSP_T)/design.modus; echo '/* changed */' >> $(BSP_T)/GeneratedSource/cycfg_pins.c
	@! sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg2 || (echo "ERROR: bsp_guard.sh lets a build use a changed generated file"; exit 1)
	@grep -q 'cycfg_pins.c: FAILED' bsp_guard_t/msg2 && ! grep -q 'design.modus is NEWER' bsp_guard_t/msg2 || (echo "ERROR: bsp_guard.sh names the wrong cause"; cat bsp_guard_t/msg2; exit 1)
	@# fails closed (M39, the hub's second pass): the files restored, then each missing input stops the build too
	@cd $(REPO) && cp -p $(BSP_C)/GeneratedSource/cycfg_pins.c $(abspath $(BSP_T))/GeneratedSource/cycfg_pins.c
	@sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg3 || (echo "ERROR: bsp_guard.sh stops the restored copy"; cat bsp_guard_t/msg3; exit 1)
	@mv bsp_guard_t/tools/bsp_generated.sha256 bsp_guard_t/list.keep
	@! sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg4 || (echo "ERROR: bsp_guard.sh passes without its list"; exit 1)
	@grep -q 'bsp_generated.sha256 is missing' bsp_guard_t/msg4 || (echo "ERROR: bsp_guard.sh does not name the missing list"; cat bsp_guard_t/msg4; exit 1)
	@grep '^#' bsp_guard_t/list.keep > bsp_guard_t/tools/bsp_generated.sha256
	@! sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg5 || (echo "ERROR: bsp_guard.sh passes with an empty list"; exit 1)
	@grep -q 'names no file' bsp_guard_t/msg5 || (echo "ERROR: bsp_guard.sh does not name the empty list"; cat bsp_guard_t/msg5; exit 1)
	@cp -p bsp_guard_t/list.keep bsp_guard_t/tools/bsp_generated.sha256; mkdir -p bsp_guard_t/bin
	@for t in grep sed cat basename; do printf '#!/bin/sh\nexec %s "$$@"\n' "$$(command -v $$t)" > bsp_guard_t/bin/$$t; chmod +x bsp_guard_t/bin/$$t; done
	@! PATH=$(abspath bsp_guard_t/bin) /bin/sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg6 || (echo "ERROR: bsp_guard.sh passes without a hash tool"; exit 1)
	@grep -q 'no sha256 tool' bsp_guard_t/msg6 || (echo "ERROR: bsp_guard.sh does not name the missing hash tool"; cat bsp_guard_t/msg6; exit 1)
	@printf '#!/bin/sh\ncat > /dev/null\n' > bsp_guard_t/bin/sha256sum; chmod +x bsp_guard_t/bin/sha256sum
	@! PATH=$(abspath bsp_guard_t/bin) /bin/sh bsp_guard_t/tools/bsp_guard.sh bsp_guard_t 2> bsp_guard_t/msg7 || (echo "ERROR: bsp_guard.sh passes when the hash tool confirms nothing"; exit 1)
	@grep -q 'confirmed 0 of the 11 listed files' bsp_guard_t/msg7 || (echo "ERROR: bsp_guard.sh does not say the hash tool confirmed nothing"; cat bsp_guard_t/msg7; exit 1)
	@rm -rf bsp_guard_t; echo "bsp_guard_test: ALL OK (passes as committed; stops a fresh clone's build, a changed generated file, a missing or empty list, no hash tool, a hash tool that confirms nothing)"
.PHONY: bsp_guard_test

# M30 (M24 item 1): the rx[8] range check - the chain-lube host check compiles ebike_app.c's frame half verbatim and runs
# every value 0 ... 255 through it (section [0]); and the reply's status bits wired into the frame (by text)
lube_rx8: $(REPO)/ebike_app.c ../lube_sim/harness.c ../lube_sim/Makefile
	$(MAKE) -s -C ../lube_sim lube_sim lube_sim_pair
	mkdir -p ../lube_sim/out && cd ../lube_sim && ./lube_sim out > out/m30_rx8.txt || (cat out/m30_rx8.txt; echo "ERROR: lube_sim (with the M30 rx[8] vectors) failed"; exit 1)
	grep -q '1 ... 5 kept, 9 the lube request (mode kept), all else OFF *ok' ../lube_sim/out/m30_rx8.txt
	grep -q 'the decision: never 8; 6 / 7 only by cruise / walk; else 1 ... 5 or OFF *ok' ../lube_sim/out/m30_rx8.txt
	cd ../lube_sim && ./lube_sim_pair out > out/pair_rx8.txt || (cat out/pair_rx8.txt; echo "ERROR: lube_sim_pair (G2: the two modes) failed"; exit 1)
	grep -q '1 and 4 kept, 9 the lube request (mode kept), all else OFF *ok' ../lube_sim/out/pair_rx8.txt
	grep -qF 'ui8_riding_mode_normal = ((uint8_t) (ui8_rx_riding_mode - POWER_ASSIST_MODE) <= (HYBRID_ASSIST_MODE - POWER_ASSIST_MODE))' $(REPO)/ebike_app.c && \
	 [ $$(grep -c 'ui8_riding_mode_normal = ' $(REPO)/ebike_app.c) = 3 ] && \
	 grep -A3 'uint8_t ui8_st = (uint8_t) foc_tx_status();' $(REPO)/ebike_app.c | grep -qF 'ui8_tx_buffer[4] |= ui8_st & 0x07;' && \
	 grep -A3 'uint8_t ui8_st = (uint8_t) foc_tx_status();' $(REPO)/ebike_app.c | grep -qF 'ui8_tx_buffer[7] |= ui8_st & 0x38;' && \
	 [ $$(cat $(REPO)/*.c | grep -c 'foc_tx_status()') = 1 ] || \
	 (echo "ERROR: M30 - the rx[8] range check or the status bits' wiring changed (ebike_app.c)"; exit 1)
	@echo "lube_rx8 (M30): rx[8] 0 ... 255 - 1 ... 5 kept, 9 the lube request, all else OFF_MODE; the status bits wired into tx[4] / tx[7]"
.PHONY: lube_rx8

# M45 follow-up (2026-12-09): tools/feel_sim built from today's sources and run once, so its extractions cannot rot
# unseen (they broke at M23's boost table and nothing noticed). A smoke run: each program exits 0 and prints its
# closing line; slip_sim's and thr_guard's own verdicts must be clean. Not a check of the physics.
FEEL := ../feel_sim
feel_smoke: $(REPO)/ebike_app.c $(REPO)/motor.c $(REPO)/systick.c
	$(MAKE) -s -C $(FEEL) all
	mkdir -p $(FEEL)/out
	cd $(FEEL) && ./feel_sim out > out/smoke_feel.txt 2>&1 || (tail -20 out/smoke_feel.txt; echo "ERROR: feel_sim failed"; exit 1)
	grep -q 'E) cadence 140 rpm' $(FEEL)/out/smoke_feel.txt || (echo "ERROR: feel_sim did not reach its last case"; exit 1)
	cd $(FEEL) && ./pll_sim > out/smoke_pll.txt 2>&1 || (tail -20 out/smoke_pll.txt; echo "ERROR: pll_sim failed"; exit 1)
	grep -q 'reseeded at start (fix)' $(FEEL)/out/smoke_pll.txt || (echo "ERROR: pll_sim did not reach its fixed-start cases"; exit 1)
	cd $(FEEL) && ./limit_sim > out/smoke_limit.txt 2>&1 || (tail -20 out/smoke_limit.txt; echo "ERROR: limit_sim failed"; exit 1)
	grep -q 'E07 thr <=' $(FEEL)/out/smoke_limit.txt || (echo "ERROR: limit_sim did not print its table"; exit 1)
	cd $(FEEL) && ./slip_sim out > out/smoke_slip.txt 2>&1 || (tail -20 out/smoke_slip.txt; echo "ERROR: slip_sim failed"; exit 1)
	grep -q '^ride summary: 0 ordinary ride case(s) with a cutback action or an E07' $(FEEL)/out/smoke_slip.txt || \
	 (grep 'ride summary' $(FEEL)/out/smoke_slip.txt; echo "ERROR: slip_sim - an ordinary ride case cuts back or latches E07"; exit 1)
	cd $(FEEL) && ./thr_guard > out/smoke_thr.txt 2>&1 || (tail -20 out/smoke_thr.txt; echo "ERROR: thr_guard failed"; exit 1)
	grep -q '^thr_guard: 0 case(s) failed' $(FEEL)/out/smoke_thr.txt || (echo "ERROR: thr_guard did not pass"; exit 1)
	@echo "feel_smoke: ALL OK (tools/feel_sim builds from today's sources; feel_sim, pll_sim, limit_sim run to their end; slip_sim's ride cases clean; thr_guard 0 failed)"
.PHONY: feel_smoke

# The rest of tools/ that is quick (2026-12-09): hall_cure_sim and trim_proof run with their own verdict, lead_sim runs
# to its end into a folder in the build tree (cleared first), mode_trace and foc_host's l1w are built only (a trace and
# a model study, nothing to assert); foc_host's loop_rules_test and loop_fast_test (L1: the loop in integers against doubles) run
# with its verdict. After feel_smoke: l1w's build makes feel_sim's extracts, and two makes writing the
# same .inc files at once would race.
LEAD := ../lead_sim
LEAD_OUT := $(REPO)/build/tools_test/lead_sim
tools_smoke: feel_smoke
	$(MAKE) -s -C $(FEEL) hall_cure_sim
	cd $(FEEL) && ./hall_cure_sim > out/smoke_hall_cure.txt 2>&1 || (tail -30 out/smoke_hall_cure.txt; echo "ERROR: hall_cure_sim failed"; exit 1)
	grep -q '^PASS: 0 failure(s)' $(FEEL)/out/smoke_hall_cure.txt || (echo "ERROR: hall_cure_sim did not pass"; exit 1)
	$(MAKE) -s -C $(LEAD) all mode_trace
	rm -rf -- $(LEAD_OUT) && mkdir -p $(LEAD_OUT)
	cd $(LEAD) && ./trim_proof > $(abspath $(LEAD_OUT))/trim_proof.txt 2>&1 || (tail -30 $(abspath $(LEAD_OUT))/trim_proof.txt; echo "ERROR: trim_proof failed"; exit 1)
	grep -q '^ALL OK (0 failures' $(LEAD_OUT)/trim_proof.txt || (echo "ERROR: trim_proof did not pass"; exit 1)
	cd $(LEAD) && ./lead_sim $(abspath $(LEAD_OUT)) > $(abspath $(LEAD_OUT))/lead_sim.txt 2>&1 || (tail -30 $(abspath $(LEAD_OUT))/lead_sim.txt; echo "ERROR: lead_sim failed"; exit 1)
	[ -s $(LEAD_OUT)/grid_calA.csv ] || (echo "ERROR: lead_sim wrote no grid"; exit 1)
	$(MAKE) -s -C ../foc_host
	$(MAKE) -s -C ../foc_host loop_rules_test > $(abspath $(LEAD_OUT))/loop_rules_test.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/loop_rules_test.txt; echo "ERROR: loop_rules_test failed"; exit 1)
	grep -q '^loop_rules_test: ALL OK' $(LEAD_OUT)/loop_rules_test.txt || (echo "ERROR: loop_rules_test did not pass"; exit 1)
	$(MAKE) -s -C ../foc_host loop_fast_test > $(abspath $(LEAD_OUT))/loop_fast_test.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/loop_fast_test.txt; echo "ERROR: loop_fast_test failed"; exit 1)
	grep -q '^loop_fast_test: ALL OK' $(LEAD_OUT)/loop_fast_test.txt || (echo "ERROR: loop_fast_test did not pass"; exit 1)
	$(MAKE) -s -C ../foc_host loop_act_test > $(abspath $(LEAD_OUT))/loop_act_test.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/loop_act_test.txt; echo "ERROR: loop_act_test failed"; exit 1)
	grep -q '^loop_act_test: ALL OK' $(LEAD_OUT)/loop_act_test.txt || (echo "ERROR: loop_act_test did not pass"; exit 1)
	$(MAKE) -s -C ../foc_host loop_stand_test > $(abspath $(LEAD_OUT))/loop_stand_test.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/loop_stand_test.txt; echo "ERROR: loop_stand_test failed"; exit 1)
	grep -q '^loop_stand_test: ALL OK' $(LEAD_OUT)/loop_stand_test.txt || (echo "ERROR: loop_stand_test did not pass"; exit 1)
	$(MAKE) -s -C ../foc_host loop_guard_test > $(abspath $(LEAD_OUT))/loop_guard_test.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/loop_guard_test.txt; echo "ERROR: loop_guard_test failed"; exit 1)
	grep -q '^loop_guard_test: ALL OK' $(LEAD_OUT)/loop_guard_test.txt || (echo "ERROR: loop_guard_test did not pass"; exit 1)
	$(MAKE) -s -C ../foc_host stand_desk_rows > $(abspath $(LEAD_OUT))/stand_desk_rows.txt 2>&1 || (tail -10 $(abspath $(LEAD_OUT))/stand_desk_rows.txt; echo "ERROR: stand_desk_rows failed"; exit 1)
	grep -q '^stand_desk_rows: ALL OK' $(LEAD_OUT)/stand_desk_rows.txt || (echo "ERROR: stand_desk_rows did not pass"; exit 1)
	@echo "tools_smoke: ALL OK (hall_cure_sim PASS, trim_proof ALL OK, lead_sim ran to its end; mode_trace and l1w built; loop_rules_test, loop_fast_test, loop_act_test, loop_stand_test, loop_guard_test and stand_desk_rows ALL OK)"
.PHONY: tools_smoke

# M42 (hub, 2026-12-09), the standing check: each recording image (417 / 421 / 425 / 429) drives as its base in the
# emulator (isr_cycles.py --check via isr_equal.py: every peripheral write of every handler run, every shared RAM
# variable but irq0_max), and the check fails on a changed duty. Needs the images built (newer than the sources)
isr_equal: isr_equal.py isr_cycles.py m0emu.py
	python3 isr_equal.py $(REPO)
.PHONY: isr_equal

# the rail latch (next base, D2): no sample at a rail is lost to the regulators, on the newest 501 and 505; 469 (no latch)
# the control. Its mutants: rail_latch_mut.py (builds images; not in make test)
rail_latch: rail_quiet rail_latch.py isr_cycles.py tqrec_cost.py m0emu.py ../railmodel/interleaved.py
	@set -e; s="motor.c systick.c diag.h diag_isr.h diag_peak.h"; o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43); \
	  e=$$($(NEWEST_ELF) reg-rel-limit-excess373-m44 $$s); f=$$($(NEWEST_ELF) reg-rel-limit-on-m44 $$s); \
	  t=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I rail_latch.py $$e --old $$o --quick; python3 -I rail_latch.py $$f --quick; python3 -I rail_latch.py $$t --quick --card waiting --card recording --card sampling
.PHONY: rail_latch
# no reading at a rail is ever "quiet"; the controls: the window without its clip at each rail must fail
rail_quiet: rail_quiet_test.c $(REPO)/diag_peak.c $(REPO)/diag_peak.h
	@set -e; $(CC) $(CFLAGS) -o rail_quiet_test rail_quiet_test.c $(REPO)/diag_peak.c; ./rail_quiet_test; \
	for x in 'lo = (int32_t) DIAG_PEAK_RAIL_LOW + 1;' 'hi = (int32_t) DIAG_PEAK_RAIL_HIGH - 1;'; do \
	  [ $$(grep -cF "$$x" $(REPO)/diag_peak.c) = 1 ] || { echo "ERROR: rail_quiet: the control's text is not found once: $$x"; exit 1; }; \
	  python3 -I -c 'import sys; print(open(sys.argv[1]).read().replace(sys.argv[2], ";"))' $(REPO)/diag_peak.c "$$x" > rail_quiet_ctl.c; \
	  $(CC) $(CFLAGS) -Wno-empty-body -o rail_quiet_ctl rail_quiet_test.c rail_quiet_ctl.c; \
	  if ./rail_quiet_ctl >/dev/null; then echo "ERROR: rail_quiet: the control without \"$$x\" passes"; exit 1; fi; done; \
	echo "rail_quiet: both controls fail, as they must"
.PHONY: rail_quiet

# the motor-temperature path is out (next base, B3): the optional input is the throttle or nothing, through the built images'
# own receive path; 469, which has the path, the control. Its mutants: rx_path_mut.py
# DISPLAY_FRAMES: the frames file the display generates for its settings (its tools/frames-2026-12-10/run.sh at the commit
# rx_path.py's FRAMES_OF names; any other file, or none, fails)
DISPLAY_FRAMES ?= $(HOME)/.cache/osf-mutate/disp-13701c23/out/frames.txt
rx_path: rx_path.py isr_cycles.py m0emu.py emtb_test
	@set -e; s="ebike_app.c diag.h"; o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43); l=""; \
	  for v in reg-rel-limit-excess373-m44 reg-rel-limit-on-m44 reg-rel-tqrec-m44 reg-rel-tqrec-m44-loop reg-rel-fv-m44; do e=$$($(NEWEST_ELF) $$v $$s); l="$$l $$e"; done; \
	  python3 -I rx_path.py $$l --old $$o; python3 -I rx_path.py $$l --frames $(DISPLAY_FRAMES)
	./emtb_test
	@if ./emtb_ctl > emtb_ctl.txt 2>&1; then echo 'ERROR: the control of emtb_test is not stopped'; exit 1; fi; \
	  grep -q '255 acts as 254: FAIL' emtb_ctl.txt && grep -q 'the cut-off: FAIL' emtb_ctl.txt && grep -q 'division by zero' emtb_ctl.txt && echo 'emtb_test: the control (no bound) divides by 0, as it must'
.PHONY: rx_path
# image 1: Power mode's effort on the built images, against 469 (the whole turn's mean: the control). Its mutants: image1_mut.py
image1: image1_test.py rx_path.py isr_cycles.py m0emu.py
	@set -e; s="ebike_app.c diag.h"; o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43); l=""; \
	  for v in reg-rel-limit-excess373-m44 reg-rel-tqrec-m44; do e=$$($(NEWEST_ELF) $$v $$s); l="$$l $$e"; done; \
	  python3 -I image1_test.py $$l --old $$o
.PHONY: image1
# the hall counters on the built images (hall_count.h). Its mutants: hall_mut.py
hall: hall_test.py isr_cycles.py m0emu.py decode.py
	@set -e; s="motor.c diag.c diag.h hall_count.h hall_count_ms.h hall_shadow.h"; l=""; \
	  for v in reg-rel-limit-excess373-m44 reg-rel-tqrec-m44; do e=$$($(NEWEST_ELF) $$v $$s); l="$$l $$e"; done; \
	  python3 -I hall_test.py $$l
.PHONY: hall
# the bus record on the built image (bus_rec.h; image 2, record (b)); the control: 529, which has none. Its mutants: bus_mut.py
bus: bus_test.py isr_cycles.py m0emu.py decode.py
	@set -e; s="diag.c diag.h diag_ride.h bus_rec.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m44); \
	  python3 -I bus_test.py $$e --control $$o
.PHONY: bus
# L1 item 1 (the hub's ruling of 2026-12-12 11:08): the loop image (557) without the peak-hold. ISR1 drives as 553's (every
# peripheral write, every shared RAM variable) and keeps the three channels' largest squares, recomputed from the inputs
# with the channels apart (--skew); the seal puts their roots in peak_all and the rail latch's count in peak_rail_count;
# decode.py names the hold as out of the build. The control: 553, which has the hold
peak_keep: peak_keep_test.py isr_cycles.py m0emu.py decode.py
	@set -e; s="motor.c motor.h diag.c systick.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I isr_cycles.py $$o $$e --erps 210 --skew --cycles 3000 --check; \
	  python3 -I peak_keep_test.py $$e --control $$o
.PHONY: peak_keep
# 561 (the hub's rulings of 2026-12-12 20:26 / 20:40; the review of 557, H1): the loop image leaves the drive EXACTLY as 553
# rides it, its Id regulator ARMED: a ride ms by ms with a coast where the turned Iq passes 0, and the display's frames; every
# peripheral write, reply and shared variable. The controls: 561's regulator written off, its R frame written 17, the reply's
# REG with its mode 0. (act_out_side.py, 557's proof against 553 with its regulator off, stays for 557 on loop-image.)
drive_same: drive_same.py isr_cycles.py m0emu.py rx_path.py
	@set -e; s="systick.c diag.c diag.h foc_act.c foc_act.h foc_rel.h lead_trim.h motor.c motor.h ebike_app.c loop_hook.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I drive_same.py $$o $$e --frames $(DISPLAY_FRAMES)
.PHONY: drive_same
# 561 (the hub's list of 2026-12-12 20:40): the rail count in ISR1 (M1) at every value around both rails, the drive on and
# off; the bounded CORDIC wait with the busy bit forced (L4); ISR0 and the hall interrupt instruction for instruction
# against 553 (ISR1 the control: it differs); the handlers' cost with the loop's store in every 16th ISR1 (L10)
# 565 (M4 of 561's review; the hub's conditions of 2026-12-13): against the frozen 561 (built here from 60d289c2, its hex
# checked against that commit's images.ref): (b) the set rebuilt from diag_latch is ISR1's own, bit for bit, with the
# drive on; (c) recipe 8's frames over loop_cards byte for byte 561's; (d) diag_latch referenced by ISR1, SysTick's ms and
# loop_pass only. And the drive with the latch filled in every ISR1: 553's (drive_same --latch-every)
loop_565: loop_565.py loop_set_same.py loop_set.py loop_cards.py isr_cycles.py m0emu.py
	@set -e; s="loop_hook.c loop_hook.h loop_fast.c motor.c systick.c diag.h diag_isr.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); \
	  python3 -I loop_565.py $$e
.PHONY: loop_565
# 565 (the hub's ruling of 2026-12-13 02:52, corrected at 03:53 on the TRUE 553, which never fills its latch): on a fill
# cycle the trip at most 1 cycle and the Idc stop at most 13 later than 553's, on every other cycle no later; the
# control --mutant: 8 NOPs before the trip's test (the review's L15) must fail
trip_latency: trip_latency.py isr_cycles.py m0emu.py
	@set -e; s="motor.c motor.h diag_isr.h diag.h phase_trip.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I trip_latency.py $$o $$e --mutant
.PHONY: trip_latency
# the review of 561, L11: the trip ride (two spikes over the trip's level, the second at the rail; 476 erps; 40 with help)
drive_same_trip: drive_same.py isr_cycles.py m0emu.py rx_path.py
	@set -e; s="systick.c diag.c diag.h foc_act.c foc_act.h foc_rel.h lead_trim.h motor.c motor.h ebike_app.c loop_hook.c phase_trip.h phase_trip.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I drive_same.py $$o $$e --ride trip
.PHONY: drive_same_trip
drive_same_latch: drive_same.py isr_cycles.py m0emu.py rx_path.py
	@set -e; s="systick.c diag.c diag.h foc_act.c foc_act.h foc_rel.h lead_trim.h motor.c motor.h ebike_app.c loop_hook.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I drive_same.py $$o $$e --skip-frames --latch-every
.PHONY: drive_same_latch
loop_561: rail_isr1.py cordic_timeout.py isr0_same.py isr1_store.py isr_cycles.py m0emu.py
	@set -e; s="motor.c systick.c loop_hook.c loop_hook.h diag.h diag_peak.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I rail_isr1.py $$e; python3 -I cordic_timeout.py $$e; python3 -I isr0_same.py $$o $$e; \
	  python3 -I isr1_store.py $$o $$e --erps 210 --cycles 3000 --check
.PHONY: loop_561
# 569: the CORDIC's boot self-test (z_cordic_st.c) on the loop image, and the emulator's vectoring model (isr_cycles.cordic_vec)
cordic_st: cordic_st_test.py cordic_st_gen.py isr_cycles.py m0emu.py
	@set -e; s="z_cordic_st.c cordic_st.h main.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); python3 -I cordic_st_test.py $$e
.PHONY: cordic_st
# L1 (the hub's rulings of 2026-12-12 14:13): the shadow pass in SysTick against the PWM handlers that cut into it: no handler
# writes a CORDIC register (the pass's vectoring is unmasked); ISR0 (dividing) and ISR1 at every unmasked boundary of the
# pass leave both results right. Controls: the count over the pass itself; a cut inside the divide's mask corrupts it
loop_race: loop_race.py isr_cycles.py m0emu.py
	@set -e; s="loop_hook.c loop_hook.h loop_fast.c motor.c systick.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); \
	  python3 -I loop_race.py $$e
.PHONY: loop_race
# L1 (the hub's rulings of 2026-12-12 14:24 / 14:30): 557's SysTick against its true bases: a test-only build of 557 with
# the loop's calls compiled out (never an image id); the loop's own cost against it (MATH writes of loop_* and the loop's
# RAM named). (The recorder's bound on 557 is make tqrec_cost's self-pair.)
# About 25 minutes
loop_base: loop_base.py tqrec_cost.py isr_cycles.py m0emu.py
	@set -e; s="loop_hook.c loop_hook.h motor.c systick.c main.c rec_sample.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); \
	  o=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); python3 -I loop_base.py $$e --lower $$o
.PHONY: loop_base
# decode.py's build-id lists (HALL_IDS, BUS_IDS, RIDE_IDS) against every image's identity in $(REL), and a record sealed by
# each image with all three features decoded with its rail, hall, bus and watchdog-gap lines (the hub 2026-12-12 11:13:
# the lists had stopped at 545). Controls: 553 out of HALL_IDS; the sealed record under the id 529
decode_ids: decode_ids_test.py decode.py ident.py isr_cycles.py m0emu.py
	python3 -I decode_ids_test.py $(OSF_REL)
.PHONY: decode_ids
# S, the bus stop on the built image (bus_rec.h; image 2); the control: 529, which has none. Its mutants: bus_stop_mut.py
bus_stop: bus_stop_test.py isr_cycles.py m0emu.py
	@set -e; s="diag.c diag.h bus_rec.h systick.c ebike_app.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m44); \
	  python3 -I bus_stop_test.py $$e --control $$o
.PHONY: bus_stop
# the recorder's image's SysTick against the base's, ms by ms (the hub's bound: 200 cycles a ms; the review of 767fabb, B4:
# in `test` from image 2 on). A = 529, B = 545. Several minutes
# From L1 (the hub's ruling of 2026-12-12 14:59): the recorder's bound is each recorder image against ITSELF (only one
# side armed: the card's work and nothing else), 553 and 557; the one row allowed more is recipe 6's fire's pass (+249,
# accepted at 257: research/image3-553-post-review-2026-12-12.md L1). The pair against excess373 measured the base's Id
# regulator with it ("200 of 200"); it stays, as tqrec_cost_base, for the writes and RAM against a base only. 561 holds
# recipe 8 alone (no recipe-6 row; the others refused, tqrec_cost.py); its armed card moves the loop's publish (a frame's ms
# skips loop_publish: loop_hook.h), so loop_obs and lr, the loop's own, are named as B's own there; 553 is the control
# that accepts the ARMs 561 refuses; and 561 once more with the loop's pass in every ms (--loop-due: the review of 557, L1)
tqrec_cost: tqrec_cost.py isr_cycles.py m0emu.py rec_catalogue.json rec_catalogue.py
	@set -e; s="diag.c diag.h bus_rec.h systick.c ebike_app.c rec_engine.c rec_sample.c rec_pwm.c rec_pwm.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  l=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s loop_hook.c loop_hook.h); \
	  python3 -I tqrec_cost.py $$e --allow "RECORDING, recipe 6; the pass=257"; \
	  python3 -I tqrec_cost.py $$l --own loop_obs,lr --lower $$e; \
	  python3 -I tqrec_cost.py $$l --own loop_obs,lr --lower $$e --loop-due
.PHONY: tqrec_cost
# 553 against excess373 (no recorder): every peripheral write and RAM variable but the recorder's own the same in every
# ms. Its cycles are not a bound (the base's regulator works in the same ms): printed, not judged
tqrec_cost_base: tqrec_cost.py isr_cycles.py m0emu.py
	@set -e; s="diag.c diag.h bus_rec.h systick.c ebike_app.c rec_engine.c rec_sample.c rec_pwm.c rec_pwm.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m44); python3 -I tqrec_cost.py $$o $$e --bound none
.PHONY: tqrec_cost_base
# L1 (the hub's ruling of 2026-12-12 16:05): the two LOOP cards as they ship, run whole on 557 as a self-pair: every
# frame against its span (the host build of loop_fast.c on each pass's set), 250 frames, 30 pages, the ms cost
loop_cards: loop_cards.py div_paths.py tqrec_cost.py isr_cycles.py m0emu.py
	@set -e; s="loop_hook.c loop_hook.h loop_fast.c loop_rules.c rec_sample.c systick.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop $$s); \
	  python3 -I loop_cards.py $$e
.PHONY: loop_cards
# L2 (573, the hub's rulings of 2026-12-13): recipe 8's two cards whole in 573's 7,504 B ring with the frame filled from the
# acting pass (every frame against its span), the oversized ARMs refused at the ARM, the block decoded with 573's names
# (rec_decode BUILD_SIGNALS); and act_read on dumps 573 makes itself (act_keep across a reset; a changed byte refused)
act_cards: act_cards.py loop_cards.py tqrec_cost.py rec_decode.py isr_cycles.py m0emu.py div_paths.py
	@set -e; s="loop_act_hook.c loop_act_hook.h loop_act.c rec_sample.c rec_engine.c rec_ring.h systick.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-act $$s); \
	  python3 -I act_cards.py $$e
.PHONY: act_cards
act_read: act_read.py act_read_test.py isr_cycles.py m0emu.py div_paths.py
	@set -e; s="loop_act_hook.c loop_act_hook.h loop_act_isr0.h diag.c"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44-act $$s); \
	  python3 -I act_read_test.py $$e
.PHONY: act_read
# L1 (the hub's ruling of 2026-12-12 16:22): the emulator's divider against C (until L1 it divided unsigned always), XMCLib's
# divides on 553 and 557, and the firmware's signed divides that can go negative on a ride against the host's C; controls
div_paths: div_paths.py isr_cycles.py m0emu.py
	@set -e; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 foc_act.c foc_act.h systick.c); \
	  l=$$($(NEWEST_ELF) reg-rel-tqrec-m44-loop loop_hook.c loop_rules.c loop_fast.c systick.c); python3 -I div_paths.py $$e $$l
.PHONY: div_paths
# the 553 recheck's N1: where in the 200 Hz pass the lead is written, against the decoder's spans (rec_decode.py PW_LEAD_START)
lead_at: lead_at.py tqrec_cost.py isr_cycles.py m0emu.py rec_decode.py
	@set -e; s="systick.c rec_pwm.c rec_pwm.h rec_engine.c diag.h"; e=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); python3 -I lead_at.py $$e
.PHONY: lead_at
# their mutants, an image each (about 1.5 minutes; MTB_SHARED): not in `test`
rail_latch_mut: rail_latch_mut.py rail_latch.py
	python3 -I rail_latch_mut.py
rx_path_mut: rx_path_mut.py rail_latch_mut.py rx_path.py
	@o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43) || exit 1; python3 -I rx_path_mut.py $$o
image1_mut: image1_mut.py rail_latch_mut.py image1_test.py
	@o=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43) || exit 1; python3 -I image1_mut.py $$o
hall_mut: hall_mut.py rail_latch_mut.py hall_test.py
	python3 -I hall_mut.py
bus_mut: bus_mut.py rail_latch_mut.py bus_test.py
	python3 -I bus_mut.py
bus_stop_mut: bus_stop_mut.py rail_latch_mut.py bus_stop_test.py
	python3 -I bus_stop_mut.py
tqrec_cost_mut: tqrec_cost_mut.py rail_latch_mut.py tqrec_cost.py
	python3 -I tqrec_cost_mut.py
.PHONY: rail_latch_mut rx_path_mut image1_mut hall_mut bus_mut bus_stop_mut tqrec_cost_mut
emtb.inc: $(REPO)/ebike_app.c Makefile
	awk '$$0 == "static void apply_emtb_assist(void)" {f=1} f {print} f && /^\}/ {exit}' $(REPO)/ebike_app.c > $@
	@grep -q 'eMTB_ASSIST_DENOMINATOR_MIN' $@ || (echo "ERROR: eMTB mode not found in emtb.inc"; rm -f $@; exit 1)
cutoff.inc: $(REPO)/ebike_app.c $(REPO)/main.h Makefile
	grep -hE '^#define[[:space:]]+(BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000|DIFFERENCE_CUT_OFF_SHUTDOWN_10_BIT)[[:space:]]' $(REPO)/main.h > $@
	awk '/\/\/ battery low voltage cut-off x10$$/ {f=1} f {print} f && /ui16_adc_voltage_shutdown =/ {exit}' $(REPO)/ebike_app.c >> $@
	@grep -q 'ui16_adc_voltage_shutdown =' $@ || (echo "ERROR: the cut-off not found for cutoff.inc"; rm -f $@; exit 1)
emtb_test: emtb_test.c emtb.inc cutoff.inc Makefile
	$(CC) $(CFLAGS) -Wno-int-in-bool-context -fsanitize=undefined -fno-sanitize-recover=all -DDIAG_RX_BOUNDS=1 -DDIAG_PAIR_ONLY=1 -o $@ emtb_test.c
	$(CC) $(CFLAGS) -Wno-int-in-bool-context -fsanitize=undefined -fno-sanitize-recover=all -DDIAG_RX_BOUNDS=0 -DDIAG_PAIR_ONLY=0 -o emtb_ctl emtb_test.c

# M46 (the hub, 2026-12-09; safety review C1): build 457 writes no flash - no flash writer linked, no reach to the ROM's flash
# routines or NVMPROG - on the newest 457 elf, with the newest 441 as the control (the scan must find 441's); like isr_equal,
# the elfs must be built and newer than the sources
fv_noflash: fv_noflash.py
	python3 -I fv_noflash.py --repo $(REPO)
	python3 -I fv_noflash.py --repo $(REPO) --variant reg-rel-fv-m44
.PHONY: fv_noflash

# M46 A1 and the ISR cost: 457's real ISR0 / ISR1 on the emulator with the test ON (the duty min(pulse or hold, ceiling,
# 37) and its three compares, the angle, a pulse ending by itself, the exit, the app's drive under the test's leftovers;
# the handlers' maxima summed <= 39 us), then four patched-ISR0 controls that must fail; the newest 457 elf, as above
fv_isr: fv_isr.py isr_cycles.py m0emu.py
	python3 -I fv_isr.py --repo $(REPO)
	python3 -I fv_isr.py --repo $(REPO) --variant reg-rel-fv-m44
.PHONY: fv_isr

# M46: M43's checks on 457 - the handler, main, the mark and the 27 names as in 441 (m43_diff's normalisation; control:
# 441 against 433 passes, a changed handler fails), and fault_off_test --elf on 457; the newest 457 / 441 / 433 elfs
fv_m43: fv_m43.py m43_diff.py fault_off_test.py m0emu.py
	python3 -I fv_m43.py --repo $(REPO)
.PHONY: fv_m43

# M46 items 6 and 8: fv_pass counted - 457's real fv_pass on the emulator through arms A D Q Ka Kb Kc to DONE (every
# pass <= 500 us, and the scan as a pass meets it: 96 records, a transition in each); the stack's worst path per root
# and nested, 457 against 441 (no deeper anywhere; fv_t and the copies are static)
fv_cost: fv_cost.py isr_cycles.py m0emu.py
	python3 -I fv_cost.py --repo $(REPO)
	python3 -I fv_cost.py --repo $(REPO) --variant reg-rel-fv-m44
.PHONY: fv_cost
fv_stack: stack_depth.py
	python3 -I stack_depth.py --repo $(REPO)
.PHONY: fv_stack

# M46 item 5: fv_read.py (the test's read-out from a pitstop RAM dump and 457's map) on synthetic dumps: the session,
# the results table, the ramp, the copies and the frozen ring decoded and checked against the elf's DWARF offsets; then on
# 489's elf with its real map (the addresses the hub's read-out uses)
fv_read: fv_read.py fv_read_test.py
	python3 -I fv_read_test.py
	@set -e; e=$$($(NEWEST_ELF) reg-rel-fv-m44); \
	  python3 -I fv_read_test.py --elf $$e --map $${e%.elf}.map
.PHONY: fv_read

# M43 (433 / 437; 441 / 445 / 449 / 453 against 417 / 421 / 425 / 429, 441 / 445 with exactly the cap_slot clamp): the fault handler on the emulator (every case, and 23 mutations each caught), then each newest M43
# image against its newest base: the normalised diff (main: exactly the LCKEN store, else FAIL - T1; diag_ident, the build id, the handler,
# the mark and the 27 names differ) and the handler and the veneers in the built image
m43_check: fault_off_test.py m43_diff.py m0emu.py $(REPO)/fault_off.S
	@python3 fault_off_test.py $(REPO) | tail -1 | grep -xF 'fault_off_test: ALL OK' || (python3 fault_off_test.py $(REPO); exit 1)
	@python3 m43_diff.py --selftest | tail -1 | grep -xF 'm43_diff --selftest: 21 cases, ALL OK' || (python3 m43_diff.py --selftest; exit 1)
	@set -e; for v in reg-rel-limit-ped reg-rel-limit-on reg-rel-l2-409 reg-rel-l2-373 reg-rel-l2h-409 reg-rel-l2h-373; do \
	  b=$$($(NEWEST_ELF) $$v); i=$$($(NEWEST_ELF) $$v-m43); \
	  case $$v in reg-rel-l2-*) c=--l2-clamp;; *) c=;; esac; \
	  python3 m43_diff.py $$b $$i $$c | tail -1 | grep -xF 'm43_diff: OK' || (python3 m43_diff.py $$b $$i $$c; exit 1); \
	  if [ -n "$$c" ]; then python3 m43_diff.py $$b $$i | tail -1 | grep -xF 'm43_diff: FAIL' >/dev/null \
	    || (echo "ERROR: $$(basename $$i) passes without --l2-clamp: the cap_slot clamp is missing"; exit 1); fi; \
	  python3 fault_off_test.py $(REPO) --elf $$i | tail -1 | grep -xF 'fault_off_test (elf): ALL OK' \
	    || (python3 fault_off_test.py $(REPO) --elf $$i; exit 1); \
	  echo "m43_check: $$(basename $$i) against $$(basename $$b): OK"; done
.PHONY: m43_check

# M43: the mark's read-out (magic AND complement before any field is believed; a cold power-on leaves random RAM)
fault_mark_test: fault_mark.py
	@python3 fault_mark.py --test | tail -1 | grep -xF 'fault_mark --test: ALL OK' || (python3 fault_mark.py --test; exit 1)
.PHONY: fault_mark_test

# M42 image-review item 5 (2026-12-09): the record's glue in diag.c / systick.c has no host test of its own (diag.c needs
# the XMC headers and the ROM's page routine). Until one exists, its lines are pinned by text, each exactly once, and
# no other call of the record's functions may appear: a changed glue line stops make test and is reviewed by hand.
# The functions they call are host-tested in l2_test (K06: the slot from l2_cap_begin).
l2_wiring: $(REPO)/diag.c $(REPO)/systick.c
	@[ $$(grep -cxF '    *slot = l2_ram.cap_slot;' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '    if (!l2_cap_begin(&l2_ram)) return 0u;  // from here no freeze (a trigger is counted as missed)' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        uint8_t do_cap = (l2_save_pick(&l2_ram) != 0u);' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        if (do_cap && !diag_l2_cap_begin(&diag_sv.slot)) diag_sv.want_capture = 0u;' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        if (l2_ram.pending || l2_ram.frz_done) return;' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        l2_ram.cap_ring = l2_ram.best;' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        if (l2_ram.save_busy && (r & DIAG_SAVE_R_CAP_OK)) l2_save_done(&l2_ram);' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        if (!diag_sv.slot_valid[1]) l2_ram.slot1_ok = 0u;  // a slot 1 write cut short: it holds no score any more' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        uint8_t l2_cap = diag_l2_cap_begin(&l2_slot);   // M42: the automatic save also writes the record'\''s slot' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        diag_save_start(&diag_sv, 1u, l2_cap, l2_slot, 0u, ui32_ms_counter);' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        l2_boot(&l2_ram, &cleared);' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '        l2_pass(&l2_ram, &li);' $(REPO)/systick.c) = 1 ] \
	  && [ $$(grep -cxF '    const l2_evt_t *e = l2_cap_evt(&l2_ram);' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF '                              l2_cap_ring(&l2_ram));' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cxF 'static uint8_t diag_l2_cap_begin(uint8_t *slot)' $(REPO)/diag.c) = 1 ] \
	  && [ $$(grep -cE 'l2_(cap_begin|save_pick|save_done|boot|cap_ring|cap_evt)\(' $(REPO)/diag.c) = 9 ] \
	  && [ $$(grep -cE 'l2_pass\(' $(REPO)/systick.c) = 1 ] \
	  || (echo "ERROR: M42 - the L2 record's glue lines in diag.c / systick.c changed: review them, then this list"; exit 1)
	@echo "l2_wiring (M42 review item 5): the record's 15 glue lines in diag.c / systick.c as reviewed"
.PHONY: l2_wiring

# the L2 record's GLUE executed (the image review of M42, m2 / K06; the hub's order of 2026-12-09): diag.c compiled whole as
# each recording image has it (441 445 449 453, and the M42 twins 417 421 425 429), the record's lines of motor.c / systick.c
# and diag_standstill extracted, the flash at its addresses; every slot and trip page the test writes read back by
# decode.py. Then .l2_ram NOLOAD in the elfs (with its selftest). The mutations: make l2_glue_mut (not in test: ~minutes)
L2GLUE_DEPS := l2_glue.py l2_glue_test.c l2glue_stubs/cybsp.h l2glue_stubs/xmc_flash.h crc16_extract.inc sin_table_extract.inc decode.py \
  $(REPO)/diag.c $(REPO)/diag.h $(REPO)/diag_store.c $(REPO)/diag_store.h $(REPO)/foc_l2.h $(REPO)/foc_l2h.h $(REPO)/motor.c $(REPO)/systick.c $(REPO)/ebike_app.c
l2_glue: $(L2GLUE_DEPS)
	python3 -I l2_glue.py run
	python3 -I l2_glue.py elf --selftest
l2_glue_mut: $(L2GLUE_DEPS)
	python3 -I l2_glue.py mut
.PHONY: l2_glue l2_glue_mut

# the fixed-vector sequencer's race harness (the hub, 2026-12-09; host only, no firmware file, no variant): ebike_app.c's real
# enable / disable clauses (in the page's 457 form) and motor.c's real motor_enable_pwm / motor_disable_pwm, every access a
# preemption point; the stand-in sequencer (fvrace/fv_standin.c, the page's) and, since M46, the firmware's (foc_fv.c through
# its host adapter fvrace/fv_fw.c: build 457's own text), each in its own output folder. make fv_race_mut: the mutations
# (not in test)
FVRACE_DEPS := fv_race.py fv_race_test.c fvrace/fvr_env.h fvrace/fv_seq.h fvrace/fv_standin.c $(REPO)/ebike_app.c \
  $(REPO)/ebike_app.h $(REPO)/motor.c $(REPO)/main.h $(REPO)/foc_fv.h
fv_race: $(FVRACE_DEPS)
	FVRACE_OUT=$(CURDIR)/fvrace_build/si python3 -I fv_race.py run
fv_race_fw: $(FVRACE_DEPS) fvrace/fv_fw.c fvrace/fv_fw_body.h $(REPO)/foc_fv.c
	FVRACE_OUT=$(CURDIR)/fvrace_build/fw python3 -I fv_race.py run --seq fvrace/fv_fw.c
fv_race_mut: $(FVRACE_DEPS)
	python3 -I fv_race.py mut
# the same mutants on the FIRMWARE's sequencer (foc_fv.c): the one that judges the image
fv_race_mut_fw: $(FVRACE_DEPS) fvrace/fv_fw.c fvrace/fv_fw_body.h $(REPO)/foc_fv.c
	python3 -I fv_race.py mut --seq fvrace/fv_fw.c
.PHONY: fv_race fv_race_fw fv_race_mut fv_race_mut_fw

# M44 (the hub's dispatch of 2026-12-10; host only): the start path's race harness - ebike_app.c's real enable clause and
# motor.c's real START_SAFE motor_enable_pwm / motor_disable_pwm / start_safe_belt and zero-learning line, the VADC
# overcurrent handler, ISR1's phase-trip cut and fast Idc trip, every access a preemption point (pending while masked).
# start_race: 477's code must show no window, no false belt event, no hang; --base: 469's code must SHOW the window (the
# control). start_race_mut: its mutations (not in test). start_mask: the masked sections measured in the built 477 / 481
# elfs and 485 / 497 (the newest in Release, as isr_equal; build them first)
STARTRACE_DEPS := start_race.py start_race_test.c startrace/sr_env.h $(REPO)/ebike_app.c $(REPO)/motor.c $(REPO)/motor.h \
  $(REPO)/main.h
start_race: $(STARTRACE_DEPS)
	STARTRACE_OUT=$(CURDIR)/startrace_build/m44 python3 -I start_race.py run
	STARTRACE_OUT=$(CURDIR)/startrace_build/base python3 -I start_race.py run --base
start_race_mut: $(STARTRACE_DEPS)
	STARTRACE_OUT=$(CURDIR)/startrace_build/mut python3 -I start_race.py mut
start_mask: start_mask_cycles.py m0emu.py
	@set -e; for v in reg-rel-limit-excess373-m44 reg-rel-limit-on-m44 reg-rel-tqrec-m44 reg-rel-tqrec-m44-loop reg-rel-fv-m44; do \
	  e=$$($(NEWEST_ELF) $$v motor.c motor.h main.c ebike_app.c); \
	  o=$$(python3 -I start_mask_cycles.py $$e) || { echo "$$o"; exit 1; }; echo "$$o" | tail -3; done
.PHONY: start_race start_race_mut start_mask
# M46 on M44 (489, 493, now 497; the hub, 2026-12-10): the belt at the instruction level - SysTick (belt, main-loop marker,
# belt) at every instruction boundary of fv_exit (codes 0-15), fv_pass's X2 idle pass, an abort from the pass and (493)
# the pass that takes the hold's expiry (abort 15), in the newest 497 elf; the call graph (SysTick cannot preempt them today: a guard); a control that must fail
fv_belt_inject: fv_belt_inject.py m0emu.py
	@set -e; e=$$($(NEWEST_ELF) reg-rel-fv-m44 foc_fv.c motor.c systick.c main.c Makefile); \
	  o=$$(python3 -I fv_belt_inject.py $$e) || { echo "$$o"; exit 1; }; echo "$$o" | grep -v '^  exit-'
.PHONY: fv_belt_inject

# 497 (the delta review of 493, D1; the hub, 2026-12-10): ISR0's expiring cycle injected at every instruction boundary
# of fv_pass where it can run (an arm mid-pass, the pass with the hub's stop, the pass with a lever): every copy ends
# the arm in that pass by abort 15, the session ended, every row FV_ROW_HOLE; the newest 497 elf. The control: 493's
# elf (the hold count without the late reads, archived, never flashed) must FAIL
# (493 is m37's archived image, never rebuilt on next-base: the hub's copy. In a worktree that is not beside the hub: HUB_DIR=... - without it this test FAILS)
FV493_ELF = $(or $(HUB_DIR),$(REPO)/../ebike-docs)/research/m46-fv-2026-12-09/image-493/tsdz8-fw-20261210_0808-reg-rel-fv-m44.elf
fv_hold_inject: fv_hold_inject.py fv_belt_inject.py m0emu.py
	@test -f $(FV493_ELF) || { echo "ERROR: fv_hold_inject: its control, 493's elf, is not there: set HUB_DIR to the hub's folder (ebike-docs)"; exit 1; }
	@set -e; e=$$($(NEWEST_ELF) reg-rel-fv-m44 foc_fv.c motor.c systick.c main.c Makefile); \
	  python3 -I fv_hold_inject.py $$e; \
	  o=$$(python3 -I fv_hold_inject.py $(FV493_ELF) --expect-fail) || { echo "$$o"; exit 1; }; echo "$$o" | tail -1
.PHONY: fv_hold_inject

# next base (477-F3; the review of B1, F1 / F2 / F3): the BSS_TAIL members (bss_tail.py's table) are the END of .bss, in
# their numbers' order (ASSERT (f) checks it at link time too), in the newest elf of each START_SAFE variant; in two plain
# images (the newest 469 and 473) the tail is empty; no .bss* output section but .bss. Then linker.ld's .bss statement
# linked on its own around the names the old pattern let escape, with three controls that must fail
# (guided-rec: not 473 - it is the hub's archived image, linked before the tail existed, not built by this linker.ld)
bss_tail: bss_tail.py bss_pattern_test.py osftools.py
	@set -e; l=""; \
	  for v in reg-rel-limit-excess373-m44 reg-rel-limit-on-m44 reg-rel-tqrec-m44 reg-rel-tqrec-m44-loop reg-rel-fv-m44 reg-rel-limit-excess373-m43; do \
	    e=$$($(NEWEST_ELF) $$v motor.c Makefile bsps/TARGET_tsdz8_for_GPIO_TEST/TOOLCHAIN_GCC_ARM/linker.ld); l="$$l $$e"; done; \
	  python3 -I bss_tail.py $$l
	python3 -I bss_pattern_test.py
.PHONY: bss_tail

# next base (the review of C1, P1): images.ref is THIS tree's list - every id equal to the newest image in $(REL), each
# image not older than any firmware source (a commit that changes an id and not the list fails here)
ref_check: ref_check.py osftools.py
	python3 -I ref_check.py
.PHONY: ref_check

# next base (the review of B1, F4): no RAM symbol of a base moves in its next-base image but by the pair's stated shift
# (from data, ram_equal.py --show). 509 / 473 (the hub's archived image): the recorder's RAM is rec_engine.c's, rec_ring.c's,
# rec_sample.c's and rec_store.c's, linked before the objects from at_stop_passes on; the capture phase out; fault_mark
# fixed. 513 / 457: the hold count's byte fv_hold_exp. New symbols: the BSS_TAIL members, and fv_hold_exp in 513
# B3: the temperature path's four variables gone, each shift after one of them 2 B less (and their alignment given back)
# image 1: the FOC shadow gone from the three ride images; the effort's and the catch-up's eight variables
# G2: the modes' variables and the raise's two bytes gone
# D3: E07's delay gone from .data (its 3 neighbours move, all after it 4 B less), the received cut-off kept in a variable
# image 2 (541): the bus record's diag_bus_last_ms is BSS_TAIL 05, the end of .bss; the recorder's ring (.l2_ram, after
# .bss, 8-aligned) moves 8 B with it (128 -> 136 against 473); every other address as in 537
# image 2 (545, A3): the regulator page's pass out: its diag_regp_prev (2 B) gone, diag_reset_reason after it 2 B less (diag_ride, 4-aligned, as before)
# image 3 (549, recipe 6 and A3's other half): against 545 (from data, 545's frozen elf -> 549): .ram_code 72 B longer (ISR0's
# and ISR1's ring writes), so +72 up to diag_regp; diag_regp (256 B) gone, so -184 after it; the ring (.l2_ram, 8-aligned) -176
# (pw_on, BSS_TAIL 09, one byte at the end of .bss); fault_mark fixed. Each shift below is 545's plus these. Then ISR0's
# writer inlined into ISR0 (.ram_code): .ram_code 144 B longer again, every address after it +144 (fault_mark fixed)
ram_equal: ram_equal.py bss_tail.py osftools.py
	@set -e; s="motor.c bsps/TARGET_tsdz8_for_GPIO_TEST/TOOLCHAIN_GCC_ARM/linker.ld"; \
	  g="--gone ui16_adc_motor_temperature_filtered --gone ui16_motor_temperature_filtered_x10"; \
	  g="$$g --gone ui8_motor_temperature_max_value_to_limit --gone ui8_motor_temperature_min_value_to_limit"; \
	  g="$$g --gone ui8_battery_overcurrent_delay --new ui16_battery_low_voltage_cut_off_x10"; \
	  g="$$g --gone ui8_smooth_start_counter_set --gone ui8_smooth_start_counter_set_temp --gone ui8_smooth_start_enabled --gone ui8_smooth_start_counter"; \
	  g="$$g --gone ui8_smooth_start_flag --gone ui16_adc_pedal_torque_delta_temp --gone ui8_coaster_brake_enabled --gone ui8_hybrid_torque_parameter"; \
	  g="$$g --gone z_tq_up --gone z_tq_up_target"; sh="--gone foc_shadow --gone latch_stale"; \
	  for x in catch_up_on last top ui16_catch_up_erps ui16_controller_catch_up_erps ui16_norm_last ui16_push_norm ui8_target_cycles ui8_effort_samples hall_count; do sh="$$sh --new $$x"; done; \
	  g="$$g --shift 0x20000624:2 --shift 0x2000062C:0 --shift 0x20000635:-1 --shift 0x20000645:-4"; \
	  a=$$($(NEWEST_ELF) reg-rel-limit-excess373-m43); b=$$($(NEWEST_ELF) reg-rel-limit-excess373-m44 $$s); \
	  python3 -I ram_equal.py $$a $$b --shift 0x20001078:120 --shift 0x200017E2:62 --shift 0x2000181E:60 --shift 0x20001826:58 --shift 0x20001830:60 --shift 0x2000183E:62 --shift 0x2000184C:60 --shift 0x2000187A:59 --shift 0x20001880:60 --shift 0x20001883:59 --shift 0x2000188E:57 --shift 0x200018F2:55 --shift 0x200018FB:56 --shift 0x20001C00:58 --shift 0x20001C04:56 --shift 0x20001D58:58 --shift 0x20001D6C:56 --shift 0x20003FDC:0 $$g $$sh; \
	  a=$$($(NEWEST_ELF) reg-rel-limit-on-m43); b=$$($(NEWEST_ELF) reg-rel-limit-on-m44 $$s); \
	  python3 -I ram_equal.py $$a $$b --shift 0x20001078:112 --shift 0x200017E2:54 --shift 0x2000181E:52 --shift 0x20001826:50 --shift 0x20001830:52 --shift 0x2000183E:54 --shift 0x2000184C:52 --shift 0x2000187A:51 --shift 0x20001880:52 --shift 0x20001883:51 --shift 0x2000188E:49 --shift 0x200018F2:47 --shift 0x200018FB:48 --shift 0x20001C00:52 --shift 0x20001D54:54 --shift 0x20001D68:52 --shift 0x20003FDC:0 $$g $$sh; \
	  a=$$($(NEWEST_ELF) reg-rel-tqrec-m43); b=$$($(NEWEST_ELF) reg-rel-tqrec-m44 $$s); \
	  python3 -I ram_equal.py $$a $$b --shift 0x20001078:336 --shift 0x200013F2:78 --shift 0x200013F8:80 --gone diag_regp_prev --gone diag_regp --shift 0x20001754:76 --shift 0x200017E2:18 --shift 0x2000181E:16 --shift 0x20001826:14 --shift 0x20001830:16 --shift 0x2000183E:18 --shift 0x2000184C:16 --shift 0x2000187A:15 --shift 0x20001880:16 --shift 0x20001883:15 --shift 0x2000188E:13 --shift 0x200018F2:11 --shift 0x200018FB:12 --shift 0x20001B0C:592 --shift 0x20001C00:594 --shift 0x20001C04:592 --shift 0x20001D58:594 --shift 0x20001D6C:592 --shift 0x20001E00:-692 --shift 0x20001E38:-576 --shift 0x20001E6C:-536 --shift 0x20001F74:-988 --shift 0x20001FD8:104 --shift 0x20003FDC:0 --new rec_card --new rec_gap --new rec_smp --new rec_trig --gone tqrec_qb --gone tqrec_qw --gone tqrec_qr --gone tqrec_qlost --gone z_zz_ped --gone z_zz_ped_edge $$g $$sh; \
	  a=$$($(NEWEST_ELF) reg-rel-fv-m43); b=$$($(NEWEST_ELF) reg-rel-fv-m44 $$s); \
	  python3 -I ram_equal.py $$a $$b --shift 0x20000B00:48 --shift 0x20001180:72 --shift 0x20001914:70 --shift 0x2000191C:68 --shift 0x20001932:66 --shift 0x20001940:68 \
	    --shift 0x2000196E:67 --shift 0x20001977:66 --shift 0x20001982:64 --shift 0x200019E6:62 --shift 0x20001E63:63 --shift 0x20001E68:60 --shift 0x20002380:64 --shift 0x20003FDC:0 $$g --new fv_hold_exp
.PHONY: ram_equal
# next-base C1 (E2): diag_standstill() also asks that slice U is stopped, in the START_SAFE images (the newest elf of each
# that keeps the function; 497' writes no flash and has none); two plain images as controls (the timer ignored)
standstill_c1: standstill_c1.py m0emu.py
	@set -e; l=""; \
	  for v in reg-rel-limit-excess373-m44:new reg-rel-limit-on-m44:new reg-rel-tqrec-m44:new reg-rel-limit-excess373-m43:old reg-rel-tqrec-m43:old; do \
	    e=$$($(NEWEST_ELF) $${v%%:*} ebike_app.c diag.h Makefile); \
	    l="$$l $$e:$${v##*:}"; done; \
	  python3 -I standstill_c1.py $$l
.PHONY: standstill_c1

# tools/images.sh builds the working tree or stops: never HEAD in its place
images_tree: images_tree_test.py safe_rm.py ../images.sh
	@python3 -I images_tree_test.py
.PHONY: images_tree
test: $(REPO)/diag_variant.h images_tree ref_check tqrec473_check isr_equal peak_keep drive_same drive_same_latch drive_same_trip loop_565 trip_latency loop_561 cordic_st loop_race loop_base decode_ids rail_latch rx_path image1 hall bus bus_stop tqrec_cost tqrec_cost_base tqrec_cost_mut loop_cards act_cards act_read div_paths lead_at border_proof tqrec_mut_stale mut_stale start_mask fv_belt_inject fv_hold_inject bss_tail ram_equal standstill_c1 fv_noflash fv_isr fv_ring fv_m43 fv_cost fv_stack fv_read m43_check fault_mark_test l2_wiring l2_glue fv_race fv_race_fw start_race math_test ped_test capret_test store_m33_diff capret_wiring lube_rx8 rom_guard.ok boost_test harness outstage peak_test cruise_ki_check lead_tables_check ride_test store_test store_test_reg zero_test shadow_test scale_test trip_test act_test rec_test glue_test rel_test tq_test store_test_rel glue_rel_off glue_rel_305 glue_rel_test glue_rel_boot2 glue_rel_boot1 glue_rel_boot0 glue_rel_boot3 glue_rel_boot4 glue_rel_boot5 glue_rel_m47_433 glue_rel_m47 glue_rel_m47_373 glue_rel_m49 glue_rel_m49_469 glue_rel_l1x glue_rel_test_ex glue_rel_test_ex373 tq_thr_fixed_test bsp_guard_test store_test_ped_run ped_wiring ksum_test l2_test store_test_ksum_run ksum_wiring variant_chain ident_test flash_bounds_test ride_check_test feel_smoke tools_smoke tqrec_run m48_measure tqrec_reply tqbench tqbench_feed store_test_slice_run store_test_noregp_run capout c5 rec_catalogue tqrec_continue
	./capret_test
	./math_test
	./ped_test
	./rel_test
	./tq_test
	./ksum_test
	./l2_test
	$(MAKE) store_test_l2_run
	$(MAKE) store_test_l2h_run
	./glue_rel_off glue_rel_off.trace
	./glue_rel_305 glue_rel_305.trace
	./glue_rel_test glue_rel_off.trace glue_rel_305.trace
	./glue_rel_test_ex glue_rel_off.trace glue_rel_305.trace
	./glue_rel_test_ex373 glue_rel_off.trace glue_rel_305.trace
	./glue_rel_boot2
	./glue_rel_boot1
	./glue_rel_boot0
	./glue_rel_boot3
	./glue_rel_boot4
	./glue_rel_boot5
	./glue_rel_m47_433 m47_433.txt
	./glue_rel_m47 m47_cure3.txt
	./glue_rel_m47_373 m47_373.txt
	./glue_rel_m49 m49
	./glue_rel_m49_469
	./tq_thr_fixed_test
	@if ./tq_thr_fixed_test_m28 >/dev/null; then echo "tq_thr_fixed_test: FAIL: with TQ_LIM_THR_FIXED 0 (M28's lever) the equivalence holds"; exit 1; fi
	@echo "tq_thr_fixed_test: with TQ_LIM_THR_FIXED 0 (M28's lever) the equivalence fails, as it must"
	mkdir -p rel && cd rel && ../store_test_rel > store_test_rel.log 2>&1 || (cat store_test_rel.log; exit 1)
	@grep -q 'ALL OK' rel/store_test_rel.log && echo 'store_test_rel: ALL OK'
	python3 decode.py rel/region_trip.bin --low rel/low_trip.bin > rel/decoded_trip_rel.txt 2>&1 || (cat rel/decoded_trip_rel.txt; exit 1)
	@grep -qx '  rel_r_min = -1820' rel/decoded_trip_rel.txt && grep -qx '  rel_passes = 400' rel/decoded_trip_rel.txt && grep -qx '  rel_events = 2' rel/decoded_trip_rel.txt \
	  && grep -qx '  rel_gave_up_time = 1' rel/decoded_trip_rel.txt && grep -qx '  rel_left_zone = 1' rel/decoded_trip_rel.txt \
	  && echo 'decode.py: the release record of a reg-rel trip page (byte 128, checksum continued)' \
	  || (echo 'ERROR: decode.py does not read the release record'; exit 1)
	@grep -qx '  tq_in_force = 2400' rel/decoded_trip_rel.txt && grep -qx '  tq_over = 900 - 45' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_thr_on = 333' rel/decoded_trip_rel.txt && grep -qx '  tq_thr_dem = 128' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_thr_rise = 4' rel/decoded_trip_rel.txt && grep -qx '  tq_thr_half = 96' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_start2 = 18' rel/decoded_trip_rel.txt && ! grep -q 'tq_thr_start' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_grade_ms_over = 1234' rel/decoded_trip_rel.txt && grep -qx '  tq_grade_over_max = 37' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_grade_step_max = 540' rel/decoded_trip_rel.txt && grep -qx '  tq_grade_gain = 16' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_q_max = 7616' rel/decoded_trip_rel.txt && grep -qx '  tq_q_max_erps = 87' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_trips_bind = 1' rel/decoded_trip_rel.txt && grep -qx '  tq_level_used = 700' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_acted = 12345' rel/decoded_trip_rel.txt && grep -qx '  tq_ff_taken = 25600' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_ff_passes = 42' rel/decoded_trip_rel.txt && grep -qx '  tq_fall_max = 6' rel/decoded_trip_rel.txt \
	  && grep -qx '  tq_path = 2' rel/decoded_trip_rel.txt && grep -qx '  tq_ff_k = 220' rel/decoded_trip_rel.txt \
	  && echo 'decode.py: the torque law record of a reg-rel trip page (byte 140, 50 bytes from M27, checksum continued)' \
	  || (echo 'ERROR: decode.py does not read the torque law record'; exit 1)
	python3 decode.py rel/low_trip.bin > rel/decoded_trip_low.txt 2>&1 || (cat rel/decoded_trip_low.txt; exit 1)
	@grep -qx '  tq_thr_on = 333' rel/decoded_trip_low.txt && grep -qx '  tq_over = 900 - 45' rel/decoded_trip_low.txt \
	  && ! grep -q 'tq_edge_out\|if 257' rel/decoded_trip_low.txt \
	  && grep -qx '  tq_grade_ms_over = 1234' rel/decoded_trip_low.txt && grep -qx '  tq_latch = 1' rel/decoded_trip_low.txt \
	  && grep -q 'RAMP-DOWN (ACTING at its gain, build 297 on)' rel/decoded_trip_low.txt && ! grep -q 'RAMP-DOWN (DRY' rel/decoded_trip_low.txt \
	  && grep -qx '  tq_grade_ms_above = 321' rel/decoded_trip_low.txt \
	  && echo 'decode.py (M28 ... M31b): the record form told by the page itself (byte 190 = 0x32 in the checksum), records or not; the latch; the graded step acting; ms_above' \
	  || (echo 'ERROR: decode.py does not tell the M31b record form from the page'; exit 1)
	python3 mk_tq245.py --297 rel/low_trip.bin rel/low_trip297.bin && python3 decode.py rel/low_trip297.bin > rel/decoded_trip_297.txt 2>&1
	@grep -qx '  tq_grade_ms_over = 1234' rel/decoded_trip_297.txt && grep -qx '  tq_latch = 1' rel/decoded_trip_297.txt \
	  && grep -q 'RAMP-DOWN (ACTING at its gain, build 297 on)' rel/decoded_trip_297.txt && ! grep -q 'ms_above\|NOT VALID' rel/decoded_trip_297.txt \
	  && echo "decode.py (M31b): a page of 297's form (0x31, checksum to 200) read as 297's - no ms_above" \
	  || (echo "ERROR: decode.py no longer reads 297's trip pages"; exit 1)
	python3 mk_tq245.py --281 rel/low_trip.bin rel/low_trip281.bin && python3 decode.py rel/low_trip281.bin > rel/decoded_trip_281.txt 2>&1
	@grep -qx '  tq_grade_ms_over = 1234' rel/decoded_trip_281.txt && grep -qx '  tq_latch = 1' rel/decoded_trip_281.txt \
	  && grep -q 'RAMP-DOWN (DRY, builds 269 ... 285' rel/decoded_trip_281.txt && ! grep -q 'ACTING\|NOT VALID' rel/decoded_trip_281.txt \
	  && echo "decode.py (M31): a page of 281's form (0x30) read as 281's - the graded step recorded only" \
	  || (echo "ERROR: decode.py no longer reads 281's trip pages as dry"; exit 1)
	python3 mk_tq245.py --269 rel/low_trip.bin rel/low_trip269.bin && python3 decode.py rel/low_trip269.bin > rel/decoded_trip_269.txt 2>&1
	@grep -qx '  tq_grade_ms_over = 1234' rel/decoded_trip_269.txt && grep -qx '  tq_start2 = 18' rel/decoded_trip_269.txt \
	  && ! grep -q 'tq_latch\|NOT VALID' rel/decoded_trip_269.txt \
	  && echo "decode.py (M30): a page of 269's form (0x29, checksum to 199) still read as 269's" \
	  || (echo "ERROR: decode.py no longer reads 269's trip pages"; exit 1)
	python3 mk_tq245.py --257 rel/low_trip.bin rel/low_trip257.bin && python3 decode.py rel/low_trip257.bin > rel/decoded_trip_257.txt 2>&1
	@grep -qx '  tq_thr_start = 18' rel/decoded_trip_257.txt && grep -qx '  tq_over = 900 - 45' rel/decoded_trip_257.txt \
	  && ! grep -q 'tq_start2\|tq_grade\|NOT VALID' rel/decoded_trip_257.txt \
	  && echo "decode.py (M29): a page of 257's form (0x28, checksum to 190) still read as 257's" \
	  || (echo "ERROR: decode.py no longer reads 257's trip pages"; exit 1)
	python3 mk_tq245.py rel/low_trip.bin rel/low_trip245.bin && python3 decode.py rel/low_trip245.bin > rel/decoded_trip_245.txt 2>&1
	@grep -qx '  tq_over = 900 8388941 45' rel/decoded_trip_245.txt && grep -qx '  tq_edge_out = 4704' rel/decoded_trip_245.txt \
	  && ! grep -q 'tq_thr_\|tq_start2\|tq_grade\|NOT VALID' rel/decoded_trip_245.txt \
	  && echo "decode.py (M28): a page of 245's form (no form byte, checksum to 189) still read as 245's" \
	  || (echo "ERROR: decode.py no longer reads 245's trip pages"; exit 1)
	./trip_test
	./act_test
	./glue_test
	./rec_test
	python3 foc_rec.py rec_dump.bin --pack 46.0 > decoded_rec.txt || (cat decoded_rec.txt; exit 1)
	@grep -qF "cell[2][0] = 2000 100 500 2000 548000 -300000 80000 -600000 1600000 18000 -1602000 -1820000" decoded_rec.txt && \
	 grep -qF "260-289 erps, Iq under 100: 2000 samples, mean 274.0 erps, Id -150.0 / Iq 40.0 counts" decoded_rec.txt && \
	 grep -qF "angle applied -4.40 deg, wanted -5.00 deg; at a bound 5.0 %, duty 244+ 25.0 %, acting 100.0 %" decoded_rec.txt && \
	 grep -qF "runs started 1; ended by cause: 4:1" decoded_rec.txt && grep -qF "passes held by cause: 2:1" decoded_rec.txt && \
	 grep -qF "phase-current trips 1; before the last: duty target below the duty, battery reading above target" decoded_rec.txt && \
	 echo "foc_rec.py: prints the record as rec_test wrote it" || (echo "ERROR: foc_rec.py"; cat decoded_rec.txt; exit 1)
	./scale_test
	./shadow_test
	./zero_test
	./store_test
	./store_test_reg
	python3 decode.py region_regp.bin --low low_regp.bin > decoded_regp_region.txt; python3 decode.py region_regp_old.bin > decoded_regp_old.txt; true
	@grep -q "the newest record is of build 193, a REG image" decoded_regp_region.txt && \
	 grep -q "^extension page 0 .*high-speed cells of session 3, saved with record number 9" decoded_regp_region.txt && \
	 grep -q "^regulator page in extension place 1 (flash 0x10010F00): session 1, saved with record number 3" decoded_regp_region.txt && \
	 grep -q "^regulator page place 1 (flash 0x1000BE00): session 2, saved with record number 6" decoded_regp_region.txt && \
	 grep -q "^regulator page place 2 (flash 0x1000BF00): session 3, saved with record number 9" decoded_regp_region.txt && \
	 [ $$(grep -c "regp_valid: YES" decoded_regp_region.txt) = 3 ] && \
	 [ $$(grep -c "NOT VALID\|NO VALID\|NOT THIS BUILD\|NOT A " decoded_regp_region.txt) = 0 ] && \
	 grep -q "an EXTENSION PAGE of session 9 (record number 9) - NOT THIS BUILD'S" decoded_regp_old.txt && \
	 grep -q "NO VALID REGULATOR PAGE" decoded_regp_old.txt && \
	 [ $$(grep -c "regulator page in extension place .*NOT VALID" decoded_regp_old.txt) = 0 ] && \
	 echo "decode.py: the reg image's two pages, and an old extension page in the regulator page's place, OK" || \
	 (echo "ERROR: decode.py does not read the reg image's extension places as store_test_reg left them"; exit 1)
	python3 decode.py region_regp_stale.bin > decoded_regp_stale.txt; true
	@grep -q "THE REGULATOR'S PAGE IS FROM SAVE 1, THE RECORD FROM SAVE 2" decoded_regp_stale.txt && \
	 grep -q "no session latch UP TO SAVE 1; the record is from save 2: a later latch is not in this page" decoded_regp_stale.txt && \
	 [ $$(grep -c -x "    -> no session latch" decoded_regp_stale.txt) = 0 ] && \
	 [ $$(grep -c "THE REGULATOR'S PAGE IS FROM SAVE" decoded_regp_region.txt) = 0 ] && \
	 echo "decode.py: a regulator page older than its session's newest record is named as such, OK" || \
	 (echo "ERROR: decode.py does not name a regulator page that is older than the record"; exit 1)
	python3 decode.py region_trip.bin --low low_trip.bin > decoded_trip.txt || (cat decoded_trip.txt; exit 1)
	python3 decode.py trip_ram.bin > decoded_trip_ram.txt || (cat decoded_trip_ram.txt; exit 1)
	python3 decode.py region_trip.bin --low low_trip0.bin > decoded_trip0.txt || (cat decoded_trip0.txt; exit 1)
	@grep -v "blank (never written" decoded_trip.txt > decoded_trip_nb.txt; grep -v "blank (never written" decoded_trip0.txt > decoded_trip0_nb.txt; \
	 cmp -s decoded_trip_nb.txt decoded_trip0_nb.txt && \
	 [ $$(grep -c "blank (never written" decoded_trip0.txt) = $$(grep -c "blank (never written" decoded_trip.txt) ] && \
	 echo "decode.py: blank pages read as 0x00 (XMC1 erased flash) are blank as 0xFF ones are" || \
	 (echo "ERROR: decode.py reads a 0x00-erased page as something else"; exit 1)
	@grep -q "^trip page place 0 (flash 0x1000BC00): session 1, saved with record number 1" decoded_trip.txt && \
	 grep -q "^trip page place 1 (flash 0x1000BD00): session 2, saved with record number 2" decoded_trip.txt && \
	 [ $$(grep -c "trip_valid: YES" decoded_trip.txt) = 2 ] && \
	 grep -q "phase-current trips in this power-on: 11; the last 8 below, OLDEST FIRST" decoded_trip.txt && \
	 [ $$(grep -c "no trip page for it" decoded_trip.txt) = 0 ] && \
	 grep -qF "  trip_e[3] = 70111 29949 251 103 81 86 60 8 -1 2" decoded_trip.txt && \
	 grep -qF "#11 at 70.370 s" decoded_trip.txt && [ $$(grep -c "^    -> #" decoded_trip.txt) = 13 ] && \
	 grep -qF "TARGET 81 at the trip, 86 129-256 ms before (dropped); THROTTLE reading 60" decoded_trip.txt && \
	 grep -qF "regulator OUT at +1.75 deg; largest phase value 2040 counts or more; cut flags 2-256 ms before it: 0x80 = brake" decoded_trip.txt && \
	 grep -q "a channel at a rail" decoded_trip.txt && \
	 [ $$(grep -c "NOT VALID\|NO VALID\|NOT A " decoded_trip.txt) = 0 ] && \
	 grep -q "trip log (trip_log.h), read from RAM" decoded_trip_ram.txt && grep -qF "  trip_e[3] = 70111 29949 251 103 81 86 60 8 -1 2" decoded_trip_ram.txt && \
	 echo "decode.py: the trip log (M19g) - both trip pages with their sessions, the last 8 of 11 trips oldest first, every field; a RAM read" || \
	 (echo "ERROR: decode.py does not read the trip pages as store_test_reg left them"; exit 1)
	python3 decode.py region_store.bin > decoded_store.txt || (cat decoded_store.txt; exit 1)
	@grep -q "ride summary places in this dump: 4, valid records: 4" decoded_store.txt && \
	 [ $$(grep -c "newest of its session - LATEST POWER-ON THAT SAVED" decoded_store.txt) -eq 1 ] && \
	 echo "decode.py: four ride summary places, the latest session marked" || \
	 (echo "ERROR: decode.py does not list the ride summary places as store_test left them"; grep "place " decoded_store.txt; exit 1)
	python3 decode.py region_moved.bin > decoded_moved.txt || (cat decoded_moved.txt; exit 1)
	@grep -q "newest build in this dump: 112 -> present layout, the region starts at flash 0x1000C000" decoded_moved.txt && \
	 grep -q "^slot 1 (flash 0x1000E100)" decoded_moved.txt && grep -q "place 0 (0x10010200): version 3, session 1, save number 1" decoded_moved.txt && \
	 grep -q "^extension page 0 (flash 0x10010E00)" decoded_moved.txt && \
	 echo "decode.py: a dump of a build from 111 on is shown at the new addresses (region from 0x1000C000)" || \
	 (echo "ERROR: decode.py does not show the moved region at its addresses"; grep "flash\|place " decoded_moved.txt; exit 1)
	./outstage
	./peak_test
	./cruise_ki_check
	./boost_test
	./lead_tables_check
	./ride_test
	python3 decode.py regp_page.bin --check > decoded_regp.txt || (cat decoded_regp.txt; exit 1)
	python3 -c "import sys; sys.argv = ['decode.py']; import decode; bad = [b for b in (149, 185, 193, 197, 201, 205, 209, 213, 217, 221, 225, 229, 233, 237, 241, 245, 249, 253, 257, 261, 265, 269, 273, 277, 281, 285, 289, 293, 297, 301, 305, 309, 313, 317) if not decode.is_reg_build(b)] + [b for b in (191, 192, 194, 220, 222, 282, 283, 284) if decode.is_reg_build(b)]; sys.exit('ERROR: is_reg_build does not know the reg builds: %s (diag.h DIAG_BUILD_ID: reg images 4 k + 1)' % bad if bad else 0)"
	@[ $$(grep -c -F -x -f regp_expected.txt decoded_regp.txt) -eq $$(wc -l < regp_expected.txt) ] && echo "decode.py: regulator page OK" || \
	 (echo "ERROR: decode.py does not print the regulator page as written"; grep -v -F -x -f decoded_regp.txt regp_expected.txt; exit 1)
	@# M19f (review D-1 / D-2): the same page as builds 169 and 153 wrote it - no value of a field those builds do not have
	python3 decode.py regp_page_169.bin --check > decoded_regp_169.txt || (cat decoded_regp_169.txt; exit 1)
	python3 decode.py regp_page_153.bin --check > decoded_regp_153.txt || (cat decoded_regp_153.txt; exit 1)
	@[ $$(grep -c -F -x -f regp_expected_169.txt decoded_regp_169.txt) -eq $$(wc -l < regp_expected_169.txt) ] && \
	 [ $$(grep -c -F -x -f regp_expected_153.txt decoded_regp_153.txt) -eq $$(wc -l < regp_expected_153.txt) ] && \
	 [ $$(grep -c -E 'regp_(trips_counted|trips_release|trip_cut_last|trip_cut_or|ceil_[a-z_]+|top_target_cut) =|AT THE VOLTAGE CEILING|counted toward the session latch|lead trim in mode 1' decoded_regp_169.txt decoded_regp_153.txt | awk -F: '{n += $$2} END {print n}') = 0 ] && \
	 [ $$(grep -c -E 'regp_(mech_reversals|mech_max|start) =|this power-on began|GIVE-BACK TURNS|LATCHING KIND' decoded_regp_153.txt) = 0 ] && \
	 echo "decode.py: regulator pages of builds 169 and 153 (no M19 / mech / start values where the build has none) OK" || \
	 (echo "ERROR: decode.py prints a field of the regulator page for a build that does not have it"; grep -v -F -x -f decoded_regp_169.txt regp_expected_169.txt; grep -v -F -x -f decoded_regp_153.txt regp_expected_153.txt; exit 1)
	python3 decode.py summary_zero.bin --check > decoded_summary_zero.txt || (cat decoded_summary_zero.txt; exit 1)
	python3 decode.py region_sum.bin --check > decoded_summary.txt || (cat decoded_summary.txt; exit 1)
	@[ $$(grep -c -F -x -f summary_expected.txt decoded_summary.txt) -eq $$(wc -l < summary_expected.txt) ] || \
	 (echo "ERROR: decode.py does not print the synthetic ride summary as written"; grep -v -F -x -f decoded_summary.txt summary_expected.txt; exit 1)
	@# M29 item 1: reg-rel's record without the shadow cells (shadow_format 0xFF); the extension page still decoded
	python3 decode.py region_sum_rail.bin > decoded_summary_rail.txt || (cat decoded_summary_rail.txt; exit 1)
	@grep -q "^  rail_samples = 259" decoded_summary_rail.txt && ! grep -q "shadow_full" decoded_summary_rail.txt \
	 && echo "decode.py (next base D2): 501's count of rail samples (bytes 738-739)" || (echo "ERROR: decode.py and the rail latch's count"; exit 1)
	python3 decode.py region_sum_noshadow.bin --check > decoded_summary_noshadow.txt || (cat decoded_summary_noshadow.txt; exit 1)
	@grep -q "^  shadow cells: not in this build" decoded_summary_noshadow.txt && ! grep -q "^  shadow\[" decoded_summary_noshadow.txt \
	 && grep -q "^  shadow_format = 255" decoded_summary_noshadow.txt && grep -q "^  shadow_samples = 2400000" decoded_summary_noshadow.txt \
	 && [ $$(grep -c "^extension page" decoded_summary.txt) -ge 1 ] \
	 && [ $$(grep -c "^extension page" decoded_summary_noshadow.txt) -eq $$(grep -c "^extension page" decoded_summary.txt) ] \
	 && echo "decode.py: a record without the shadow cells (reg-rel from 269) says so; the extension page as before" \
	 || (echo "ERROR: decode.py and a record without the shadow cells"; grep "shadow\|extension" decoded_summary_noshadow.txt; exit 1)
	@# image 1: a record of an image without the shadow's tick (shadow_samples, _skipped and _enable 0)
	python3 decode.py region_sum_shadowout.bin --check > decoded_summary_shadowout.txt || (cat decoded_summary_shadowout.txt; exit 1)
	@grep -q "^  shadow cells: not in this build, nor the shadow: the extension page's high-speed cells and duty times are 0" decoded_summary_shadowout.txt \
	 && ! grep -q "nor the shadow" decoded_summary_noshadow.txt \
	 && echo "decode.py: a record without the shadow (image 1) says what is not measured" \
	 || (echo "ERROR: decode.py and a record without the shadow"; grep shadow decoded_summary_shadowout.txt; exit 1)
	@grep -q "passes = 0" decoded_summary_zero.txt && grep -q "valid: YES" decoded_summary_zero.txt && echo "decode.py: ride summary (all-zero and synthetic) OK"
	./harness region.bin region_v1.bin expected_duty.csv
	python3 decode.py region.bin --out decoded --check > decoded_v2.txt || (cat decoded_v2.txt; exit 1)
	python3 decode.py region_v1.bin --out decoded_v1 --check > decoded_v1.txt || (cat decoded_v1.txt; exit 1)
	@tail -1 decoded_v2.txt; tail -1 decoded_v1.txt
	tail -n +2 decoded/slot0_samples.csv | cut -d, -f1,13 | cmp - expected_duty.csv
	@grep -q "v2: lead at records 0, 64 ... 960 (deg): 6.59 6.81 7.03" decoded_v2.txt && \
	 grep -q "v2: pack 52.19 V  battery 6.88 A (ADC10 43)  lead trim -3.85 deg" decoded_v2.txt || \
	 (echo "ERROR: format 2 header extras not decoded as written"; grep "v2:" decoded_v2.txt; exit 1)
	@! grep -q "v2:" decoded_v1.txt || (echo "ERROR: format 1 image decoded as format 2"; exit 1)
	@head -1 decoded_v1/slot0_samples.csv | grep -qv duty_step || (echo "ERROR: format 1 CSV changed"; exit 1)
	@echo "decode.py: format 1 and format 2 images OK"
	python3 na_pages.py region.bin region_na.bin
	python3 decode.py region_na.bin --check > decoded_na.txt || (cat decoded_na.txt; exit 1)
	@! grep -q MISMATCH decoded_na.txt && grep -q "not computed on board; from the samples:" decoded_na.txt && \
	 echo "decode.py: captures of an image without the on-board analysis (-32768 in P1, P4, P3.0-6): valid, $$(grep -c 'not computed on board' decoded_na.txt) page values computed from the samples" || \
	 (echo "ERROR: decode.py and the pages of an image without the on-board analysis"; exit 1)
	@python3 balance.py synthetic=region.bin:0 > balance_v2.txt || (echo "ERROR: balance.py cannot read a format 2 slot"; cat balance_v2.txt; exit 1)
	@grep -q "format 2, build 3" balance_v2.txt && echo "balance.py: reads a format 2 slot"

clean:
	rm -f emtb_test emtb_ctl emtb_ctl.txt
	rm -rf rel ped ksum ref305 m47mut rel_m33_a rel_m33_b bsp_guard_t; rm -f store_test_ped store_test_ksum ksum_test math_test math_sin.c ped_test ped_ref.o ped_new.o capret_test capret_ref.o capret_new.o store_test_rel_m33 rom_guard.ok boost_test tq_test rel_test store_test_rel glue_rel_test glue_rel_off glue_rel_off.trace glue_rel_305 glue_rel_305.trace glue_rel_boot2 glue_rel_boot0 glue_rel_boot3 glue_rel_boot4 glue_rel_boot5 glue_rel_m47 glue_rel_m47_433 glue_rel_m47w glue_rel_m47w_m40 glue_rel_m47w_433 m47_433.txt m47_cure3.txttq_thr_fixed_test tq_thr_fixed_test_m28 harness outstage peak_test cruise_ki_check lead_tables_check ride_test store_test store_test_reg zero_test shadow_test scale_test trip_test act_test ref107_a.o ref107_b.o ref131_a.o ref131_b.o ref135_a.o ref135_b.o foc_act_ride.o glue_test glue_ride.o glue_edge.o rec_test rec_dump.bin decoded_rec.txt region_store.bin region_moved.bin decoded_store.txt decoded_moved.txt summary_zero.bin region_sum.bin summary_expected.txt decoded_summary.txt decoded_summary_zero.txt regp_page_169.bin regp_page_153.bin regp_expected_169.txt regp_expected_153.txt decoded_regp_169.txt decoded_regp_153.txt outstage_guard.ok balance_v2.txt *.inc region.bin region_v1.bin region_na.bin decoded_na.txt expected_duty.csv decoded_v1.txt decoded_v2.txt park_guard.ok variant_chain.log
	rm -rf decoded decoded_v1

.PHONY: all test clean foc_v2_refs
