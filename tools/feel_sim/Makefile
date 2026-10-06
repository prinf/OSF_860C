# Host-side checks for the 2026-10-04 rider-feel bug hunt (ebike-docs
# active/motor/log.md, entry of that date). Read-only round: nothing here is
# part of the firmware image (.cyignore excludes tools/).
#
# The code under test is the REAL firmware, not a re-type:
#   - systick.c and common.c are compiled whole against stub hardware headers:
#     SysTick_Handler() (cadence + wheel timeouts, torque ADC filter),
#     update_duty_cycle(), filter(), map_ui16()/map_ui8().
#   - three blocks of ebike_app.c are extracted verbatim at build time:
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
INCS := torque_extract.inc modes_extract.inc speed_extract.inc

all: feel_sim pll_sim

torque_extract.inc: $(REPO)/ebike_app.c Makefile
	awk '/^unsigned int expou\(/{f=1} /^#else \/\/ NORMAL or KATANA logic/{f=0} f{print}' $< > $@
	@echo '#endif // closes the "#if (USE_SPIDER_LOGIC_FOR_TORQUE > (0))" opened inside the extracted block' >> $@
	@grep -q "^static void get_pedal_torque(void)" $@ && grep -q "^void new_torque_sample()" $@ || \
	  (echo "ERROR: torque-chain extraction from ebike_app.c failed"; rm -f $@; exit 1)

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

pll_sim: pll_harness.c pll_defines_extract.inc pll_extract.inc hall_isr_extract.inc hall_tables_extract.inc $(REPO)/motor.h
	$(CC) $(CFLAGS) -o $@ pll_harness.c -lm

run: feel_sim pll_sim
	@mkdir -p $(OUT)
	./feel_sim $(OUT)
	./pll_sim

clean:
	rm -f feel_sim pll_sim *_extract.inc
	rm -rf $(OUT)

.PHONY: all run clean
