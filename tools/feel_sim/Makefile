# SPDX-License-Identifier: GPL-3.0-only
# Host-side checks for the 2026-10-04 rider-feel bug hunt (ebike-docs
# active/motor/log.md, entry of that date). Read-only round: nothing here is
# part of the firmware image (.cyignore excludes tools/).
#
# The code under test is the REAL firmware, not a re-type:
#   - systick.c and common.c are compiled whole against stub hardware headers:
#     SysTick_Handler() (cadence + wheel timeouts, torque ADC filter),
#     update_duty_cycle(), filter(), map_ui16()/map_ui8().
#   - blocks of ebike_app.c are extracted verbatim at build time (feel_sim; limit_sim and
#     slip_sim extract more, see their rules below):
#     the torque chain (expo .. get_pedal_torque, Spider v3 path), the assist
#     modes (set_motor_ramp .. apply_hybrid_assist) and calc_wheel_speed() /
#     calc_cadence().
#   - pll_sim: the hall PLL of motor.c (defines + pll_* functions) and the
#     hall-event block of ISR0 (duplicate drop, sequence check, timestamps)
#     and the hall tables extracted verbatim; only the POSIF capture and the
#     ISR0 lines around the block are re-typed in pll_harness.c (marked there).
# The build fails if a block moves or changes shape.

REPO := ../..
CC   := gcc
CFLAGS := -O1 -g -Wall -Wno-unused-variable -Wno-unused-but-set-variable \
          -Wno-unused-function -I stubs -I $(REPO)
OUT := out
INCS := torque_extract.inc modes_extract.inc speed_extract.inc boost_extract.inc

all: feel_sim pll_sim limit_sim slip_sim thr_guard

torque_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^unsigned int expou\(/{f=1} /^#else \/\/ NORMAL or KATANA logic/{f=0} f{print}' $< > $@
	@echo '#endif // closes the "#if (USE_SPIDER_LOGIC_FOR_TORQUE > (0))" opened inside the extracted block' >> $@
	@grep -q "^static void get_pedal_torque(void)" $@ && grep -q "^void new_torque_sample()" $@ || \
	  (echo "ERROR: torque-chain extraction from ebike_app.c failed"; rm -f $@; exit 1)

# M23 item 1 (the factor table computed on demand): STARTUP_BOOST_FACTORS and startup_boost_factor(), as tools/diag takes them
boost_extract.inc: $(REPO)/ebike_app.c Makefile
	grep -E '^#define STARTUP_BOOST_FACTORS ' $< > $@ || (echo "ERROR: STARTUP_BOOST_FACTORS not found in ebike_app.c"; rm -f $@; exit 1)
	awk '/^static uint16_t startup_boost_factor\(uint8_t ui8_index\)$$/{f=1} f{print} f && /^\}/{exit}' $< >> $@
	@grep -q "ui8_startup_boost_cadence_step" $@ || (echo "ERROR: startup_boost_factor() extraction from ebike_app.c failed"; rm -f $@; exit 1)

modes_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^\/\/ calculate motor ramp depending on speed and cadence/{f=1} /^static void apply_walk_assist\(void\)/{f=0} f{print}' $< > $@
	@grep -q "^static void apply_hybrid_assist(void)" $@ && grep -q "^static void apply_smooth_start(void)" $@ || \
	  (echo "ERROR: assist-mode extraction from ebike_app.c failed"; rm -f $@; exit 1)

speed_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^static void calc_wheel_speed\(void\)$$/{f=1} /^void get_battery_voltage\(void\)/{f=0} f{print}' $< > $@
	@grep -q "^static void calc_cadence(void)" $@ || \
	  (echo "ERROR: speed/cadence extraction from ebike_app.c failed"; rm -f $@; exit 1)

pll_defines_extract.inc: $(REPO)/motor.c Makefile
	awk '/^\/\/ ---------------- DEFINE for PLL ----------------/{f=1} f{print} /^#define FACTOR_INV_DT_US_Q0_16/{exit}' $< > $@
	@grep -q "FACTOR_INV_DT_US_Q0_16" $@ || (echo "ERROR: PLL defines extraction failed"; rm -f $@; exit 1)

pll_extract.inc: $(REPO)/motor.c Makefile
	awk '/^typedef enum \{ PLL_STATE_FREE/{f=1} f{print}' $< > $@
	@grep -q "pll_on_hall_event" $@ && grep -q "pll_get_velocity" $@ || \
	  (echo "ERROR: PLL extraction from motor.c failed"; rm -f $@; exit 1)

feel_sim: harness.c $(INCS) $(REPO)/systick.c $(REPO)/common.c $(REPO)/main.h $(REPO)/systick.h stubs/*.h
	$(CC) $(CFLAGS) -o $@ harness.c $(REPO)/systick.c $(REPO)/common.c -lm

hall_isr_extract.inc: $(REPO)/motor.c Makefile
	awk '/^    \/\/ an event reporting the pattern already processed|^    if \(hall_event_pending_local\) \{/{f=1} f{print} /end of new hall front registerd in hall ISR/{if(f)exit}' $< > $@
	@grep -q "pll_on_hall_event(ui16_us_between_2_hall_fronts" $@ && grep -q "end of new hall front" $@ && \
	  [ $$(wc -l < $@) -lt 120 ] || \
	  (echo "ERROR: ISR0 hall-block extraction from motor.c failed"; rm -f $@; exit 1)

hall_tables_extract.inc: $(REPO)/motor.c Makefile
	awk '/^const uint8_t expected_pattern_table\[8\]/,/^};/' $< > $@
	awk '/^const int8_t hall_to_sector\[8\]/,/^};/' $< >> $@
	awk '/^uint16_t ui16_base_sector_q8_8\[NB_SECTORS\]/,/^};/' $< >> $@
	awk '/^typedef union __attribute__\(\(aligned\(4\)\)\) \{/,/^\} hall_sample_t;/' $< >> $@
	@[ $$(grep -c "^};\|^} hall_sample_t;" $@) -eq 4 ] || \
	  (echo "ERROR: hall-table extraction from motor.c failed"; rm -f $@; exit 1)

pll_sim: pll_harness.c start_extract.inc pll_defines_extract.inc pll_extract.inc hall_isr_extract.inc hall_tables_extract.inc $(REPO)/motor.h
	$(CC) $(CFLAGS) -o $@ pll_harness.c -lm

# hall_cure_sim (A1 / H4 of the fast-loop plan, 2026-12-09): the hall timestamp cure's gate in front of the same
# REAL hall block and PLL as pll_sim. hall_cure_mut builds each mutation into out/ and requires that each fails a case.
HALL_CURE_DEPS := hall_cure_harness.c hall_isr0_world.inc $(REPO)/hall_shadow.h start_extract.inc pll_defines_extract.inc pll_extract.inc hall_isr_extract.inc \
                  hall_tables_extract.inc $(REPO)/motor.h
# Rule 3 is out of the baseline (2026-12-09: rule 4 subsumes it, no case tells them apart; -DWITH_RULE3 builds it).
HALL_CURE_MUTS := MUT_NO_RULE1 MUT_NO_RULE2 MUT_NO_RULE4 MUT_NO_TRACK MUT_K_HALF MUT_K_DOUBLE \
                  MUT_NO_CLEAR MUT_NO_VALID_CLEAR

hall_cure_sim: $(HALL_CURE_DEPS)
	$(CC) $(CFLAGS) -o $@ hall_cure_harness.c -lm

hall_cure_mut: $(HALL_CURE_DEPS)
	@mkdir -p $(OUT); $(CC) $(CFLAGS) -o $(OUT)/hall_cure_control hall_cure_harness.c -lm || exit 1; \
	o=$$($(OUT)/hall_cure_control) || { echo "hall_cure_mut: the unmutated harness fails: no mutant is run"; exit 1; }; \
	if [ -z "$$o" ] || echo "$$o" | grep -q '^    FAIL:'; then echo "hall_cure_mut: the unmutated harness fails: no mutant is run"; exit 1; fi; \
	echo "hall_cure_mut: CONTROL passes: the unmutated harness"; s=0; for m in $(HALL_CURE_MUTS); do \
	  $(CC) $(CFLAGS) -D$$m -o $(OUT)/hall_cure_$$m hall_cure_harness.c -lm || exit 1; \
	  n=$$($(OUT)/hall_cure_$$m | grep -c '^    FAIL:'); \
	  if [ $$n -eq 0 ]; then echo "$$m: SURVIVED"; s=1; else echo "$$m: killed ($$n failing checks)"; fi; \
	done; exit $$s

# hall_shadow_mut (M42 part H): text mutations of the image's hall_shadow.h, each built into hall_cure_sim ahead of the
# real header; each must fail a check (case 11 and the per-cycle comparison with the gate)
hall_shadow_mut: $(HALL_CURE_DEPS) hall_shadow_mut.py
	python3 hall_shadow_mut.py

# limit_sim (pre-flash pass 2026-11-04): get_battery_voltage() and the M-10 power-limit block of
# communications_process_packages(), from the configured test to the E07 threshold and its brace
voltage_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^void get_battery_voltage\(void\)/{f=1} f{print} f&&/^}/{exit}' $< > $@
	@grep -q "ui16_battery_voltage_filtered_x1000 = ui16_adc_battery_voltage_filtered" $@ || \
	  (echo "ERROR: get_battery_voltage() extraction from ebike_app.c failed"; rm -f $@; exit 1)

limit_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^\t\tuint8_t ui8_power_limit_configured = /{f=1} f{print} f&&/ui8_adc_battery_overcurrent = \(uint8_t\) battery_overcurrent_steps\(ui8_adc_battery_current_max, ADC_10_BIT_BATTERY_EXTRACURRENT\);/{g=1;next} g&&/^\t\t}/{exit}' $< > $@
	@grep -q "ui16_battery_voltage_x1000_at_power_max + 1000U" $@ && [ $$(wc -l < $@) -lt 80 ] || \
	  (echo "ERROR: power-limit block extraction from ebike_app.c failed"; rm -f $@; exit 1)

# the motor enable / disable decision of ebike_control_motor() (enable gate, 95f9fb1 + 2026-11-04 trip flags)
gate_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^    \/\/ check if the motor should be enabled or disabled/{f=1} /^\t\/\*  is not in 860C tsdz2 version/{f=0} f{print}' $< > $@
	@# the cap catches a runaway range (no end marker); 70: the gate carries 573's ACT terms (56 lines)
	@grep -q "motor_enable_pwm();" $@ && grep -q "fault_idc_fast" $@ && [ $$(wc -l < $@) -lt 70 ] || \
	  (echo "ERROR: enable-gate extraction from ebike_app.c failed"; rm -f $@; exit 1)

# the motor_just_starting block of CCU80_0_IRQHandler() (PLL anchor at motor enable)
start_extract.inc: $(REPO)/motor.c Makefile
	awk '/^    if \(motor_just_starting\) \{/{f=1} f{print} f&&/^    \}/{exit}' $< > $@
	@grep -q "pll_init();" $@ && [ $$(wc -l < $@) -lt 20 ] || \
	  (echo "ERROR: motor_just_starting extraction from motor.c failed"; rm -f $@; exit 1)

limit_sim: limit_harness.c voltage_extract.inc limit_extract.inc gate_extract.inc $(REPO)/common.c $(REPO)/main.h $(REPO)/ebike_app.h stubs/*.h
	$(CC) $(CFLAGS) -o $@ limit_harness.c $(REPO)/common.c -lm

# slip_sim (2026-11-12, E07 on wheel slip -> regrip): a q-axis electrical + drivetrain plant
# under the real duty controller (systick.c whole, via harness.c), the real 64-sample battery
# current average and the Idc fast trip (motor.c, CCU80_1 ISR), and the real 25 ms app pieces below
throttle_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^static void apply_throttle\(void\)$$/{f=1} f{print} f&&/^}/{exit}' $< > $@
	@grep -q "ui8_adc_battery_current_target_throttle" $@ && [ $$(wc -l < $@) -lt 110 ] || \
	  (echo "ERROR: apply_throttle() extraction from ebike_app.c failed"; rm -f $@; exit 1)

speedlimit_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^static void apply_speed_limit\(void\)$$/{f=1} f{print} f&&/^}/{exit}' $< > $@
	@grep -q "speed_limit_high" $@ && [ $$(wc -l < $@) -lt 30 ] || \
	  (echo "ERROR: apply_speed_limit() extraction from ebike_app.c failed"; rm -f $@; exit 1)

# ebike_control_motor(): the filtered E07 latch + trip-flag fold, then the safety reset / clamp
# block that hands the targets to the 1 kHz controller
e07_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^\tif \(ui8_battery_overcurrent_delay > 0\) \{/{f=1} f{print} f&&/fault_idc_fast\) ui8_m_system_state \|= ERROR_BATTERY_OVERCURRENT/{exit}' $< > $@
	@grep -q "ui8_error_battery_overcurrent_counter >= ui8_battery_overcurrent_delay" $@ && [ $$(wc -l < $@) -lt 20 ] || \
	  (echo "ERROR: E07 latch extraction from ebike_app.c failed"; rm -f $@; exit 1)

ctrl_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^    \/\/ reset control parameters if\.\.\. \(safety\)/{f=1} f{print} f&&/^\t}$$/{exit}' $< > $@
	@grep -q "ui8_controller_duty_cycle_target = ui8_duty_cycle_target;" $@ && [ $$(wc -l < $@) -lt 70 ] || \
	  (echo "ERROR: control hand-over extraction from ebike_app.c failed"; rm -f $@; exit 1)

# battery current (motor.c, CCU80_1 ISR): 64-sample moving average, the filtered ADC10 value, the Idc fast trip
idc_extract.inc: $(REPO)/motor.c Makefile
	awk '/^static __attribute__\(\(always_inline\)\) uint32_t update_moving_average/{f=1} f{print} f&&/^}/{exit}' $< > $@
	@echo 'static void isr0_battery_current(void) {' >> $@
	awk '/^    uint32_t ui32_temp_adc_battery_current_15b = /{f=1} f{print} f&&/ui32_adc_battery_current_15b_moving_average - ui32_battery_zero_15b\) >> 5\) : 0;/{exit}' $< >> $@
	awk '/^    #ifndef DISABLE_IDC_FAST_PROTECTION/{f=1} f{print} f&&/^    #endif/{exit}' $< >> $@
	@echo '}' >> $@
	@grep -q "return (battery_current_moving_avg_sum + 32) >> 6;" $@ && grep -q "ui32_adc_battery_current_15b > IDC_FAST_TRIP" $@ && \
	  [ $$(wc -l < $@) -lt 40 ] || (echo "ERROR: battery-current extraction from motor.c failed"; rm -f $@; exit 1)

SLIP_INCS := throttle_extract.inc speedlimit_extract.inc e07_extract.inc ctrl_extract.inc idc_extract.inc

slip_sim: slip_harness.c harness.c $(INCS) $(SLIP_INCS) $(REPO)/systick.c $(REPO)/common.c $(REPO)/main.h $(REPO)/systick.h stubs/*.h
	$(CC) $(CFLAGS) -o $@ slip_harness.c $(REPO)/systick.c $(REPO)/common.c -lm

# thr_guard (2026-11-13): the throttle min >= max guard in apply_throttle(), on slip_sim's world
thr_guard: thr_guard.c slip_harness.c harness.c $(INCS) $(SLIP_INCS) $(REPO)/systick.c $(REPO)/common.c $(REPO)/main.h $(REPO)/systick.h stubs/*.h
	$(CC) $(CFLAGS) -Wno-unused-function -o $@ thr_guard.c $(REPO)/systick.c $(REPO)/common.c -lm

run: feel_sim pll_sim limit_sim slip_sim thr_guard
	@mkdir -p $(OUT)
	./feel_sim $(OUT)
	./pll_sim
	./limit_sim
	./slip_sim
	./thr_guard

clean:
	rm -f feel_sim pll_sim limit_sim slip_sim thr_guard *_extract.inc
	rm -rf $(OUT)

.PHONY: all run clean hall_shadow_mut
