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
#   - pll_sim: the hall PLL of motor.c (defines + pll_* functions) extracted
#     verbatim; only the 10 lines of ISR0 that turn a hall edge into a
#     pll_on_hall_event() call are re-typed in pll_harness.c (marked there).
# The build fails if a block moves or changes shape.

REPO := ../..
CC   := gcc
CFLAGS := -O1 -g -Wall -Wno-unused-variable -Wno-unused-but-set-variable \
          -Wno-unused-function -I stubs -I $(REPO)
OUT := out
INCS := torque_extract.inc modes_extract.inc speed_extract.inc

all: feel_sim pll_sim

torque_extract.inc: $(REPO)/ebike_app.c
	awk '/^unsigned int expou\(/{f=1} /^#else \/\/ NORMAL or KATANA logic/{f=0} f{print}' $< > $@
	@echo '#endif // closes the "#if (USE_SPIDER_LOGIC_FOR_TORQUE > (0))" opened inside the extracted block' >> $@
	@grep -q "^static void get_pedal_torque(void)" $@ && grep -q "^void new_torque_sample()" $@ || \
	  (echo "ERROR: torque-chain extraction from ebike_app.c failed"; rm -f $@; exit 1)

modes_extract.inc: $(REPO)/ebike_app.c
	awk '/^\/\/ calculate motor ramp depending on speed and cadence/{f=1} /^static void apply_walk_assist\(void\)/{f=0} f{print}' $< > $@
	@grep -q "^static void apply_hybrid_assist(void)" $@ && grep -q "^static void apply_smooth_start(void)" $@ || \
	  (echo "ERROR: assist-mode extraction from ebike_app.c failed"; rm -f $@; exit 1)

speed_extract.inc: $(REPO)/ebike_app.c
	awk '/^static void calc_wheel_speed\(void\)$$/{f=1} /^void get_battery_voltage\(void\)/{f=0} f{print}' $< > $@
	@grep -q "^static void calc_cadence(void)" $@ || \
	  (echo "ERROR: speed/cadence extraction from ebike_app.c failed"; rm -f $@; exit 1)

pll_defines_extract.inc: $(REPO)/motor.c
	awk '/^\/\/ ---------------- DEFINE for PLL ----------------/{f=1} f{print} /^#define FACTOR_INV_DT_US_Q0_16/{exit}' $< > $@
	@grep -q "FACTOR_INV_DT_US_Q0_16" $@ || (echo "ERROR: PLL defines extraction failed"; rm -f $@; exit 1)

pll_extract.inc: $(REPO)/motor.c
	awk '/^typedef enum \{ PLL_STATE_FREE/{f=1} f{print}' $< > $@
	@grep -q "pll_on_hall_event" $@ && grep -q "pll_get_velocity" $@ || \
	  (echo "ERROR: PLL extraction from motor.c failed"; rm -f $@; exit 1)

feel_sim: harness.c $(INCS) $(REPO)/systick.c $(REPO)/common.c $(REPO)/main.h $(REPO)/systick.h stubs/*.h
	$(CC) $(CFLAGS) -o $@ harness.c $(REPO)/systick.c $(REPO)/common.c -lm

pll_sim: pll_harness.c pll_defines_extract.inc pll_extract.inc
	$(CC) $(CFLAGS) -o $@ pll_harness.c -lm

run: feel_sim pll_sim
	@mkdir -p $(OUT)
	./feel_sim $(OUT)
	./pll_sim

clean:
	rm -f feel_sim pll_sim *_extract.inc
	rm -rf $(OUT)

.PHONY: all run clean
