# tools/foc_host: L1's world (l1w) - the real PLL and hall block (../feel_sim's extracts), systick.c compiled whole in
# build 409's variant, foc_act.c (the ride variant), the S2 motor model with mechanics. `make`, then `./out/l1w`.
REPO := ../..
FEEL := ../feel_sim
OUT := out
EXTRACTS := $(FEEL)/start_extract.inc $(FEEL)/pll_defines_extract.inc $(FEEL)/pll_extract.inc \
            $(FEEL)/hall_isr_extract.inc $(FEEL)/hall_tables_extract.inc
TODAY_FLAGS := -O1 -w -DDIAG_HOST -include l1w_variant409.h -I l1w_stubs -I $(REPO)

all: $(OUT)/l1w

$(EXTRACTS): $(REPO)/motor.c
	$(MAKE) -C $(FEEL) $(notdir $@)

# motor.c's i16_LUT_SINUS: the first table (the live one; the second is commented out), to its closing brace
l1w_lut.inc: $(REPO)/motor.c l1w_lut.awk Makefile
	awk -f l1w_lut.awk $(REPO)/motor.c > $@
	python3 -c "import re,sys; n=len(re.findall(r'-?[0-9]+', open('$@').read().split('{',1)[1])); sys.exit(0 if n == 256 else 'l1w_lut.inc: %d values' % n)"

$(OUT)/l1w_today.o: l1w_today.c l1w_today.h l1w_variant409.h $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/foc_rel.h \
                    $(REPO)/foc_act.h $(REPO)/lead_trim.h $(wildcard l1w_stubs/*.h) Makefile
	@mkdir -p $(OUT)
	$(CC) $(TODAY_FLAGS) -c -o $@ l1w_today.c

$(OUT)/l1w_focact.o: $(REPO)/foc_act.c $(REPO)/foc_act.h l1w_variant409.h Makefile
	@mkdir -p $(OUT)
	$(CC) $(TODAY_FLAGS) -Dfoc_act_step=foc_act_step_ride -Dfoc_act_hunt=foc_act_hunt_ride \
	      -Dfoc_act_start_rule=foc_act_start_rule_ride -c -o $@ $(REPO)/foc_act.c

$(OUT)/l1w: l1w.c l1w_today.h l1w_lut.inc $(FEEL)/hall_isr0_world.inc $(EXTRACTS) $(OUT)/l1w_today.o $(OUT)/l1w_focact.o
	$(CC) -O2 -Wall -Wno-unused-function -Wno-unused-variable -I l1w_stubs -I $(FEEL) -I $(REPO) -o $@ l1w.c $(OUT)/l1w_today.o \
	      $(OUT)/l1w_focact.o -lm

# the replay of a PWM-RAW block through the loop's own C (replay.c includes l1w.c whole); replay.py feeds it, replay_test.py
# tests it on the model's own records and the engine's block (`make replay_test`)
REPLAY_SRC ?= replay.c
REPLAY_EXE ?= $(OUT)/replay
$(REPLAY_EXE): $(REPLAY_SRC) l1w.c f2.h l1w_today.h l1w_lut.inc $(FEEL)/hall_isr0_world.inc $(EXTRACTS) $(OUT)/l1w_today.o $(OUT)/l1w_focact.o
	$(CC) -O2 -Wall -Wno-unused-function -Wno-unused-variable -I . -I l1w_stubs -I $(FEEL) -I $(REPO) -o $@ $(REPLAY_SRC) \
	      $(OUT)/l1w_today.o $(OUT)/l1w_focact.o -lm
replay_test: $(OUT)/replay $(OUT)/l1w replay.py replay_test.py
	python3 -I replay_test.py
replay_mut: $(OUT)/replay $(OUT)/l1w replay.py replay_test.py
	python3 -I replay_test.py --mutants
.PHONY: replay_test replay_mut

# L1: the loop's 1 kHz rules in integers (loop_rules.c, the firmware's file) against loop_ref.h's doubles, on the same
# inputs, with a control that must fail; part of ../diag's tools_smoke
$(OUT)/loop_rules_test: loop_rules_test.c loop_ref.h $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h
	$(CC) -O2 -Wall -Wextra -I . -I $(REPO) -o $@ loop_rules_test.c $(REPO)/loop_rules.c -lm
loop_rules_test: $(OUT)/loop_rules_test
	./$(OUT)/loop_rules_test
.PHONY: loop_rules_test

# L1: the shadow's fast pass (loop_fast.c) against replay.c's arithmetic in doubles, on motor.c's own tables; in tools_smoke
$(OUT)/motor_tables.inc: $(REPO)/motor.c motor_tables.py | $(OUT)
	python3 -I motor_tables.py $(REPO)/motor.c $@
$(OUT)/loop_fast_test: loop_fast_test.c $(OUT)/motor_tables.inc $(REPO)/loop_fast.c $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h
	$(CC) -O2 -Wall -Wextra -I . -I $(REPO) -o $@ loop_fast_test.c $(REPO)/loop_fast.c $(REPO)/loop_rules.c -lm
loop_fast_test: $(OUT)/loop_fast_test
	./$(OUT)/loop_fast_test
.PHONY: loop_fast_test
# L2 (573): the acting pass (loop_act.c, the firmware's file) against the shadow and its law in doubles, with controls
$(OUT)/loop_act_test: loop_act_test.c $(OUT)/motor_tables.inc $(REPO)/loop_act.c $(REPO)/loop_act.h $(REPO)/loop_fast.c $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h
	$(CC) -O2 -Wall -Wextra -DLOOP_HOST -I . -I $(REPO) -o $@ loop_act_test.c $(REPO)/loop_act.c $(REPO)/loop_fast.c $(REPO)/loop_rules.c -lm
loop_act_test: $(OUT)/loop_act_test
	./$(OUT)/loop_act_test
.PHONY: loop_act_test
# L2 (573): Stand A's run engine (loop_stand.c, the firmware's file), both tables (5 levels; the 3-level fallback)
$(OUT)/loop_stand_test: loop_stand_test.c $(REPO)/loop_stand.c $(REPO)/loop_stand.h
	$(CC) -O2 -Wall -Wextra -Wconversion -Wno-sign-conversion -I $(REPO) -o $@ loop_stand_test.c $(REPO)/loop_stand.c
loop_stand_test: $(OUT)/loop_stand_test
	./$(OUT)/loop_stand_test
.PHONY: loop_stand_test
# L2 (573): the voltage check and the two stages (loop_guard.c, the firmware's file; plan section 14)
$(OUT)/loop_guard_test: loop_guard_test.c $(REPO)/loop_guard.c $(REPO)/loop_guard.h $(REPO)/loop_act.h $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h
	$(CC) -O2 -Wall -Wextra -DLOOP_HOST -I $(REPO) -o $@ loop_guard_test.c $(REPO)/loop_guard.c $(REPO)/loop_rules.c -lm
loop_guard_test: $(OUT)/loop_guard_test
	./$(OUT)/loop_guard_test
.PHONY: loop_guard_test
# L2 (573): the stand desk - Stand A's run table on l1w's plant with the firmware's loop_act.c, loop_stand.c, loop_guard.c
# (stand_desk.c includes l1w.c whole); stand_desk_rows.py runs section 14d's rows and their controls
$(OUT)/stand_desk: stand_desk.c $(REPO)/loop_act.c $(REPO)/loop_act.h $(REPO)/loop_stand.c $(REPO)/loop_stand.h $(REPO)/loop_guard.c $(REPO)/loop_guard.h \
                   $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h $(OUT)/motor_tables.inc l1w.c f2.h l1w_today.h l1w_lut.inc \
                   $(FEEL)/hall_isr0_world.inc $(EXTRACTS) $(OUT)/l1w_today.o $(OUT)/l1w_focact.o
	$(CC) -O2 -w -DLOOP_HOST -I . -I l1w_stubs -I $(FEEL) -I $(REPO) -o $@ stand_desk.c $(REPO)/loop_rules.c $(REPO)/loop_act.c \
	      $(REPO)/loop_stand.c $(REPO)/loop_guard.c $(OUT)/l1w_today.o $(OUT)/l1w_focact.o -lm
stand_desk_rows: $(OUT)/stand_desk stand_desk_rows.py
	python3 -I stand_desk_rows.py ./$(OUT)/stand_desk
.PHONY: stand_desk_rows

# the loop as the only drive with 3-real-foc.md section 3's stops (drive.c includes l1w.c whole); drive_test.py runs its lines
$(OUT)/drive: drive.c loop_ref.h $(REPO)/loop_rules.c $(REPO)/loop.h $(REPO)/loop_motor.h l1w.c f2.h l1w_today.h l1w_lut.inc $(FEEL)/hall_isr0_world.inc $(EXTRACTS) $(OUT)/l1w_today.o $(OUT)/l1w_focact.o
	$(CC) -O2 -Wall -Wno-unused-function -Wno-unused-variable -I . -I l1w_stubs -I $(FEEL) -I $(REPO) -o $@ drive.c $(REPO)/loop_rules.c \
	      $(OUT)/l1w_today.o $(OUT)/l1w_focact.o -lm
drive_test: $(OUT)/drive drive_test.py
	python3 -I drive_test.py
.PHONY: drive_test

# F2: today's drive as 537's (l1w_variant537.h). `./out/f2 f2 FROM TO` (f2.py runs it all)
F2_FLAGS := $(subst l1w_variant409.h,l1w_variant537.h,$(TODAY_FLAGS))
$(OUT)/f2_today.o: l1w_today.c l1w_today.h l1w_variant537.h $(REPO)/systick.c $(REPO)/tq_lim.h $(REPO)/foc_rel.h \
                   $(REPO)/foc_act.h $(REPO)/lead_trim.h $(wildcard l1w_stubs/*.h) Makefile
	@mkdir -p $(OUT)
	$(CC) $(F2_FLAGS) -c -o $@ l1w_today.c
$(OUT)/f2_focact.o: $(REPO)/foc_act.c $(REPO)/foc_act.h l1w_variant537.h Makefile
	@mkdir -p $(OUT)
	$(CC) $(F2_FLAGS) -Dfoc_act_step=foc_act_step_ride -Dfoc_act_hunt=foc_act_hunt_ride \
	      -Dfoc_act_start_rule=foc_act_start_rule_ride -c -o $@ $(REPO)/foc_act.c
$(OUT)/f2: l1w.c f2.h l1w_today.h l1w_lut.inc $(FEEL)/hall_isr0_world.inc $(EXTRACTS) $(OUT)/f2_today.o $(OUT)/f2_focact.o
	$(CC) -O2 -Wall -Wno-unused-function -Wno-unused-variable -I l1w_stubs -I $(FEEL) -I $(REPO) -o $@ l1w.c $(OUT)/f2_today.o \
	      $(OUT)/f2_focact.o -lm

.PHONY: all
