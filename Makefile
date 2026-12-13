################################################################################
# \file Makefile
# \version 1.0
#
# \brief
# Top-level application make file.
#
################################################################################
# \copyright
# Copyright 2018-2022, Cypress Semiconductor Corporation (an Infineon company)
# SPDX-License-Identifier: Apache-2.0
# 
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# 
#     http://www.apache.org/licenses/LICENSE-2.0
# 
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################


################################################################################
# Basic Configuration
################################################################################

MTB_TYPE=COMBINED

# Target board/hardware (BSP).
# To change the target, it is recommended to use the Library manager
# ('make modlibs' from command line), which will also update Eclipse IDE launch
# configurations. If TARGET is manually edited, ensure TARGET_<BSP>.mtb with a
# valid URL exists in the application, run 'make getlibs' to fetch BSP contents
# and update or regenerate launch configurations for your IDE.
TARGET=tsdz8_for_GPIO_TEST

# Name of application (used to derive name of final linked file).
#
# If APPNAME is edited, ensure to update or regenerate launch
# configurations for your IDE.
# Generate timestamp for firmware name
TIMESTAMP := $(shell date +%Y%m%d_%H%M)

# Diagnostic build variant (branch diag_round1):
#   make build CONFIG=Release                  -> ride  (real speed sensor; rideable; present lead trim)
#   make build CONFIG=Release VARIANT=stand    -> stand (wheel speed derived from the motor; STAND ONLY)
#   make build CONFIG=Release VARIANT=trim     -> trim  (as ride, but starts with the CORRECTED lead trim,
#                                                        lead_trim.h: this one changes how the motor is driven)
# The variant is written into the generated header diag_variant.h, which diag.h includes.
# The header is rewritten only when the variant changes, so every object that depends on
# it is rebuilt exactly then: a build can not link objects of the other variant. The
# variant is also in the name of the hex / elf / map and in a string inside the image
# (tools/diag/ident.py prints it from a hex or elf).
#   make build CONFIG=Release VARIANT=reg-hold / VARIANT=reg-edge   (M18e: two reg images, see diag.h; until build 165: VARIANT=reg)
#   make build CONFIG=Release VARIANT=reg-rel-limit-off / VARIANT=reg-rel-limit-on   (M22: reg-hold plus the release regime R,
#                                              foc_rel.h; M30 (T3): the torque law's power-on state - mode 0 in limit-off,
#                                              mode 2 (path 2, level 900) in limit-on; both may be ridden. M31: the names
#                                              were reg-rel-stand / reg-rel-ride, read as "not for the road". Until M29: VARIANT=reg-rel)
#   make build CONFIG=Release VARIANT=reg-rel-limit-rec   (M36: as reg-rel-limit-off, with the torque law in mode 1 -
#                                              recording only, never acting - after a power-on reset; M37 commit 2:
#                                              plus the pedal leg's record in the trip page, build 389; M37 review M2: its count of chances, build 405)
#   make build CONFIG=Release VARIANT=reg-rel-limit-650   (M37: as reg-rel-limit-on, with the law's level 650 counts at
#                                              power-on instead of 900 - the ceiling binds in ordinary pulls)
#   make build CONFIG=Release VARIANT=reg-rel-limit-ped   (M41: as reg-rel-limit-on, with the torque law in MODE 3 at
#                                              power-on - Power mode's pedals act through it (the raise off), the lever
#                                              is 373's plain ceiling at 900 - plus 405's pedal leg's record, build 409)
#   make build CONFIG=Release VARIANT=reg-rel-limit-ped0   (M41 fallback: reg-rel-limit-ped with the pedals' start value
#                                              start3 0 - no start value for a pedalled start - build 413)
#   make build CONFIG=Release VARIANT=reg-rel-l2 [L2_BASE=409|373]   (M42: the RECORDING image for the fast-loop plan -
#                                              the base image (409 = reg-rel-limit-ped, the default; 373 = reg-rel-limit-on)
#                                              plus the L2 record, image 1 of the hub's split (2026-12-09): the raw ring
#                                              around the worst current jump, the rate histogram (foc_l2.h); recording
#                                              only; builds 417 (409) / 421 (373)
#   make build CONFIG=Release VARIANT=reg-rel-l2h [L2_BASE=409|373]   (M42 image 2: the base plus the hall cure's
#                                              would-fire counters alone (foc_l2h.h, hall_shadow.h), saved in the trip
#                                              page (forms 0x37 / 0x38); recording only; builds 425 (409) / 429 (373))
#   make build CONFIG=Release VARIANT=reg-rel-limit-ped FAULT_OFF=1   (M43: the fault handler that releases the six gate
#                                              pins, the mark at 0x20003FDC, the lockup reset; builds 433 = 409 + M43 and,
#                                              with VARIANT=reg-rel-limit-on, 437 = 373 + M43. FAULT_OFF=0, the default,
#                                              builds every earlier image unchanged)
#   make build CONFIG=Release VARIANT=reg-rel-fv FAULT_OFF=1   (M46: the fixed-vector step at standstill, half 1 -
#                                              STAND ONLY, build 457 = 441 (the L2 record on 433) plus foc_fv.c: an
#                                              acting image that gives NO assist (X1); FAULT_OFF=1 required)
#   make build CONFIG=Release VARIANT=reg-rel-limit-excess FAULT_OFF=1   (M47: build 461 = 433 with the torque law
#                                              limiting only the excess over the pedal demand + 60 (TQ_LIM_EXCESS,
#                                              tq_lim.h): the reply as 373's, the start value 30; FAULT_OFF=1 required)
#   make build CONFIG=Release VARIANT=reg-rel-limit-excess373 FAULT_OFF=1   (M47 F1: build 469 = 461 with the drive
#                                              obeying the lower of 373's law at the level setting and the excess
#                                              ceiling (TQ_LIM_EXCESS_373, tq_lim.h); FAULT_OFF=1 required)
#   make build CONFIG=Release VARIANT=reg-rel-limit-excess373 FAULT_OFF=1 START_SAFE=1 LATCH373=1   (M44 + M49: build 477
#                                              = 469 with the safe start path and the latch to 373's law; with
#                                              VARIANT=reg-rel-limit-on: build 481 = 437 with the same)
#   make build CONFIG=Release VARIANT=reg-rel-fv FAULT_OFF=1 START_SAFE=1 LATCH373=1   (build 497 = 457 + M44 + M49 + ISR0's
#       hold count, never silent, STAND ONLY: the hub's rulings of 2026-12-10 - 457 is not offered again without the
#       start path; 489 (no hold count) and 493 (the count, D1's silent window) archived, never flashed)
#   make build CONFIG=Release VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1 LATCH373=1 CAP_PHASE_OUT=1   (build 485 = 477
#                                              plus 473's recorder; the Save's capture phase and the boot slot checks out)
#   make build CONFIG=Release VARIANT=reg-rel-limit-k   (M37 commit 3: as reg-rel-limit-off, plus the k sums - the
#                                              electrical balance over the whole power-on - in the trip page, build 393; M37 commit 4: a display Save freezes the part, build 397; M37 delta review: the kept part, build 401)
#   make build CONFIG=Release VARIANT=reg-rel-math   (M35 / M36: reg-rel-limit-off plus the MATH unit's self-check on
#                                              request - STAND ONLY, never a ridden image)
#                                              -> reg   (M18: as trim at power-on - corrected lead trim, mode 2 -
#                                                        plus the Id regulator of foc_act.h in its ride variant, OFF
#                                                        until its mode byte is written over the debug link)
VARIANT ?= ride
DIAG_VARIANT_TRIM := 0
DIAG_VARIANT_REG := 0
DIAG_VARIANT_REG_EDGE := 0
DIAG_VARIANT_REG_REL := 0
DIAG_VARIANT_TQ_BOOT := 0
DIAG_VARIANT_MATH := 0
DIAG_VARIANT_KSUM := 0
DIAG_VARIANT_L2 := 0
DIAG_VARIANT_L2H := 0
DIAG_VARIANT_FV := 0
DIAG_VARIANT_EXCESS := 0
DIAG_VARIANT_TQREC := 0
ifeq ($(VARIANT),ride)
DIAG_VARIANT_SWITCH := 0
else ifeq ($(VARIANT),stand)
DIAG_VARIANT_SWITCH := 1
else ifeq ($(VARIANT),trim)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
else ifeq ($(VARIANT),reg-hold)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
else ifeq ($(VARIANT),reg-edge)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_EDGE := 1
else ifeq ($(VARIANT),reg-rel-limit-off)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
else ifeq ($(VARIANT),reg-rel-limit-k)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_KSUM := 1
else ifeq ($(VARIANT),reg-rel-math)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_MATH := 1
else ifeq ($(VARIANT),reg-rel-limit-rec)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 1
else ifeq ($(VARIANT),reg-rel-limit-on)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 2
else ifeq ($(VARIANT),reg-rel-limit-650)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 3
else ifeq ($(VARIANT),reg-rel-limit-ped)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 4
else ifeq ($(VARIANT),reg-rel-l2)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_L2 := 1
L2_BASE ?= 409
ifeq ($(L2_BASE),409)
DIAG_VARIANT_TQ_BOOT := 4
else ifeq ($(L2_BASE),373)
DIAG_VARIANT_TQ_BOOT := 2
else
$(error L2_BASE must be 409 or 373, not "$(L2_BASE)")
endif
else ifeq ($(VARIANT),reg-rel-l2h)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_L2H := 1
L2_BASE ?= 409
ifeq ($(L2_BASE),409)
DIAG_VARIANT_TQ_BOOT := 4
else ifeq ($(L2_BASE),373)
DIAG_VARIANT_TQ_BOOT := 2
else
$(error L2_BASE must be 409 or 373, not "$(L2_BASE)")
endif
else ifeq ($(VARIANT),reg-rel-fv)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_L2 := 1
DIAG_VARIANT_FV := 1
L2_BASE := 409
DIAG_VARIANT_TQ_BOOT := 4
ifneq ($(FAULT_OFF),1)
$(error VARIANT=reg-rel-fv (457) is built on 441: FAULT_OFF=1 is required)
endif
else ifeq ($(VARIANT),reg-rel-limit-excess)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 4
DIAG_VARIANT_EXCESS := 1
ifneq ($(FAULT_OFF),1)
$(error VARIANT=reg-rel-limit-excess (461) is built on 433: FAULT_OFF=1 is required)
endif
else ifeq ($(VARIANT),reg-rel-limit-excess373)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 4
DIAG_VARIANT_EXCESS := 2
ifneq ($(FAULT_OFF),1)
$(error VARIANT=reg-rel-limit-excess373 (469) is built on 461: FAULT_OFF=1 is required)
endif
else ifeq ($(VARIANT),reg-rel-tqrec)
# M48: 469's settings (DIAG_EXCESS 2) plus the recorder
DIAG_VARIANT_TQREC := 1
DIAG_VARIANT_EXCESS := 2
DIAG_VARIANT_TQ_BOOT := 4
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_REG := 1
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_SWITCH := 0
ifneq ($(FAULT_OFF),1)
$(error VARIANT=reg-rel-tqrec (537) is built on 529: FAULT_OFF=1 is required)
endif
else ifeq ($(VARIANT),reg-rel-limit-ped0)
DIAG_VARIANT_SWITCH := 0
DIAG_VARIANT_TRIM := 2
DIAG_VARIANT_REG := 1
DIAG_VARIANT_REG_REL := 1
DIAG_VARIANT_TQ_BOOT := 5
else
$(error VARIANT must be "ride", "stand", "trim", "reg-hold", "reg-edge", "reg-rel-limit-off", "reg-rel-limit-rec", "reg-rel-limit-on", "reg-rel-limit-650", "reg-rel-limit-ped", "reg-rel-limit-ped0", "reg-rel-l2", "reg-rel-l2h", "reg-rel-fv", "reg-rel-limit-excess", "reg-rel-limit-excess373", "reg-rel-tqrec", "reg-rel-limit-k" or "reg-rel-math" (M30: no plain "reg-rel"), not "$(VARIANT)")
endif
# M43: FAULT_OFF=1 (the hub's ruling 2026-12-09: every newly numbered image from M43 on; every earlier id rebuilds
# without it). Its own ids, so only for the variants that have one so far; fault_off.S is left out of every other
# image (as diag_math.c below: an empty object would still change the link)
FAULT_OFF ?= 0
ifeq ($(FAULT_OFF),1)
ifneq ($(filter $(VARIANT),reg-rel-limit-ped reg-rel-limit-on reg-rel-l2 reg-rel-l2h reg-rel-fv reg-rel-limit-excess reg-rel-limit-excess373 reg-rel-tqrec),$(VARIANT))
$(error FAULT_OFF=1 has ids for VARIANT=reg-rel-limit-ped (433), reg-rel-limit-on (437), reg-rel-l2 (441 / 445 by L2_BASE), reg-rel-l2h (449 / 453), reg-rel-fv (457), reg-rel-limit-excess (461), reg-rel-limit-excess373 (469) and reg-rel-tqrec (537) only, not "$(VARIANT)")
endif
else ifeq ($(FAULT_OFF),0)
CY_IGNORE += fault_off.S
else
$(error FAULT_OFF must be 0 or 1, not "$(FAULT_OFF)")
endif
# M44 + M49 (the hub's dispatch of 2026-12-10, one generation of bases): START_SAFE=1 = the start path (the flag
# re-tested under a mask in motor_enable_pwm, the counted retry, the zero-learning guard, the 1 ms belt); LATCH373=1 = the
# law's latch falls back to 373's law (mode 2 at the level setting) and the kept 373-step is reset out of force. Both 0
# by default (every earlier id unchanged); for now together, on 469 (477) and 437 (481), FAULT_OFF=1
START_SAFE ?= 0
LATCH373 ?= 0
ifneq ($(START_SAFE)$(LATCH373),00)
ifneq ($(START_SAFE)$(LATCH373),11)
$(error START_SAFE and LATCH373 are one generation (M44 + M49): both 1 or both 0, not $(START_SAFE) / $(LATCH373))
endif
ifneq ($(FAULT_OFF),1)
$(error START_SAFE=1 LATCH373=1 is built on the M43 bases: FAULT_OFF=1 is required)
endif
ifneq ($(filter $(VARIANT),reg-rel-limit-excess373 reg-rel-limit-on reg-rel-tqrec reg-rel-fv),$(VARIANT))
$(error START_SAFE=1 LATCH373=1 has ids for VARIANT=reg-rel-limit-excess373 (next-base: OPEN 529; m37: 477), reg-rel-limit-on (OPEN 533; 481), reg-rel-tqrec (OPEN 537; 485, with CAP_PHASE_OUT=1) and reg-rel-fv (OPEN 513; 497) only, not "$(VARIANT)")
endif
endif
# 485 (the hub's ruling of 2026-12-10): CAP_PHASE_OUT=1 = the Save's capture phase and the two boot slot checks compiled
# out; for VARIANT=reg-rel-tqrec START_SAFE=1 LATCH373=1 alone, and that build needs it
CAP_PHASE_OUT ?= 0
ifeq ($(VARIANT)$(START_SAFE),reg-rel-tqrec1)
ifneq ($(CAP_PHASE_OUT),1)
$(error VARIANT=reg-rel-tqrec START_SAFE=1 LATCH373=1 is build 485: CAP_PHASE_OUT=1 is required)
endif
else ifneq ($(CAP_PHASE_OUT),0)
$(error CAP_PHASE_OUT=1 is build 485 alone: VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1 LATCH373=1)
endif
# G1-0's review, H1: the recorder without START_SAFE was build 473, a closed id of another recorder
ifneq ($(filter reg-rel-tqrec,$(VARIANT)),)
ifneq ($(START_SAFE),1)
$(error VARIANT=reg-rel-tqrec without START_SAFE=1 is the closed build 473: it is built from m37 (007f3de) alone)
endif
endif
# M35 review r2 / M36: the MATH self-check (diag_math.c) is linked into the stand-only reg-rel-math image alone - in any
# other image an empty diag_math.o would still change the link order, and with it the md5 under an unchanged build id
ifneq ($(DIAG_VARIANT_MATH),1)
CY_IGNORE += diag_math.c
endif
# M46: the fixed-vector sequencer (foc_fv.c) is linked into 457 alone (an empty object would change every other link)
ifneq ($(DIAG_VARIANT_FV),1)
CY_IGNORE += foc_fv.c
endif
# the recorder (rec_engine.c, rec_ring.c, rec_sample.c, rec_store.c; rec_pwm.c, image 3) is linked into reg-rel-tqrec alone
ifneq ($(DIAG_VARIANT_TQREC),1)
CY_IGNORE += rec_engine.c rec_ring.c rec_sample.c rec_store.c rec_pwm.c
endif
# L1 (2026-12-12): LOOP=1 is the loop image, OPEN id 557: 553's build (VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1
# LATCH373=1 CAP_PHASE_OUT=1) with the retired observe-only code out (the hub's ruling of 11:08: the peak-hold, then the
# old regulator) and the loop's shadow in. Its name ends -loop. Any other set: an error
LOOP ?= 0
DIAG_VARIANT_LOOP := 0
ifeq ($(LOOP),1)
ifneq ($(VARIANT)$(FAULT_OFF)$(START_SAFE)$(LATCH373)$(CAP_PHASE_OUT),reg-rel-tqrec1111)
$(error LOOP=1 is 553's build plus the loop: VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1 LATCH373=1 CAP_PHASE_OUT=1)
endif
DIAG_VARIANT_LOOP := 1
else ifneq ($(LOOP),0)
$(error LOOP must be 0 or 1)
endif
# L2 (2026-12-13, the hub's NOW block item 3): ACT=1 is the acting image, OPEN id 573, STAND-ONLY: 569's build (LOOP=1)
# with the loop acting (research/foc/l2-acting-plan-2026-12-13.md, sections 10-13). Its name ends -act. Any other set: an error
ACT ?= 0
DIAG_VARIANT_ACT := 0
ifeq ($(ACT),1)
ifneq ($(DIAG_VARIANT_LOOP),1)
$(error ACT=1 is 569's build plus the acting loop: LOOP=1 VARIANT=reg-rel-tqrec FAULT_OFF=1 START_SAFE=1 LATCH373=1 CAP_PHASE_OUT=1)
endif
DIAG_VARIANT_ACT := 1
else ifneq ($(ACT),0)
$(error ACT must be 0 or 1)
endif
# the loop's rules and its fast part (loop_rules.c, loop_fast.c; the desk builds the same files) and the firmware's side
# (loop_hook.c) and the CORDIC's boot self-test (z_cordic_st.c, 569: named to link last, so that no other input section's number moves and ld names and orders the RAM veneers as for 565) are linked into the loop image alone; the peak-hold (diag_peak.c) into every image but it. An empty
# object would change every other link
ifneq ($(DIAG_VARIANT_LOOP),1)
CY_IGNORE += loop_rules.c loop_fast.c loop_hook.c z_cordic_st.c
endif
# L2 (573): the acting pass (loop_act.c), Stand A's run engine (loop_stand.c) and the guards (loop_guard.c) in the acting image alone
ifneq ($(DIAG_VARIANT_ACT),1)
CY_IGNORE += loop_act.c loop_stand.c loop_guard.c loop_act_hook.c
endif
ifeq ($(DIAG_VARIANT_LOOP),1)
CY_IGNORE += diag_peak.c
endif
# M42: the L2 images' names carry their base (reg-rel-l2-409 / -373, reg-rel-l2h-409 / -373); every other image: the variant
# M43 generation: the L2 images on the M43 bases (441 / 445 / 449 / 453) end -m43 as well
ifeq ($(DIAG_VARIANT_FV)$(START_SAFE),11)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m44
else ifeq ($(DIAG_VARIANT_FV),1)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m43
else ifeq ($(DIAG_VARIANT_L2)$(DIAG_VARIANT_L2H)$(FAULT_OFF),101)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-$(L2_BASE)-m43
else ifeq ($(DIAG_VARIANT_L2)$(DIAG_VARIANT_L2H)$(FAULT_OFF),011)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-$(L2_BASE)-m43
else ifeq ($(DIAG_VARIANT_L2)$(DIAG_VARIANT_L2H),10)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-$(L2_BASE)
else ifeq ($(DIAG_VARIANT_L2)$(DIAG_VARIANT_L2H),01)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-$(L2_BASE)
else ifeq ($(START_SAFE)$(DIAG_VARIANT_LOOP)$(DIAG_VARIANT_ACT),111)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m44-act
else ifeq ($(START_SAFE)$(DIAG_VARIANT_LOOP),11)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m44-loop
else ifeq ($(START_SAFE),1)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m44
else ifeq ($(FAULT_OFF),1)
DIAG_VARIANT_NAME_TEXT := $(VARIANT)-m43
else
DIAG_VARIANT_NAME_TEXT := $(VARIANT)
endif
# (\043 is the hash sign: written this way because make versions differ in how they read one here)
DIAG_VARIANT_STAMP := $(shell printf '%b\n' \
    '// Generated by the Makefile from VARIANT=$(VARIANT). Do not edit, do not commit.' \
    '\043ifndef DIAG_VARIANT_H_' \
    '\043define DIAG_VARIANT_H_' \
    '\043ifdef DIAG_DERIVED_WHEEL_SPEED' \
    '\043error "choose the variant with VARIANT=ride, stand or trim on the make command line, not with DEFINES"' \
    '\043endif' \
    '\043define DIAG_DERIVED_WHEEL_SPEED $(DIAG_VARIANT_SWITCH)' \
    '\043define DIAG_TRIM_MODE_DEFAULT $(DIAG_VARIANT_TRIM)' \
    '\043define DIAG_REG_VARIANT $(DIAG_VARIANT_REG)' \
    '\043define DIAG_REG_EDGE $(DIAG_VARIANT_REG_EDGE)' \
    '\043define DIAG_REG_REL $(DIAG_VARIANT_REG_REL)' \
    '\043ifdef DIAG_TQ_BOOT' \
    '\043error "the torque law power-on state comes with VARIANT=reg-rel-limit-off, -rec, -on or -650, not with DEFINES"' \
    '\043endif' \
    '\043define DIAG_TQ_BOOT $(DIAG_VARIANT_TQ_BOOT)' \
    '\043define DIAG_MATH_VARIANT $(DIAG_VARIANT_MATH)' \
    '\043define DIAG_KSUM_VARIANT $(DIAG_VARIANT_KSUM)' \
    '\043define DIAG_L2_REC $(DIAG_VARIANT_L2)' \
    '\043define DIAG_L2H $(DIAG_VARIANT_L2H)' \
    '\043define DIAG_FAULT_OFF $(FAULT_OFF)' \
    '\043define DIAG_FV $(DIAG_VARIANT_FV)' \
    '\043define DIAG_EXCESS $(DIAG_VARIANT_EXCESS)' \
    '\043define TQ_WAVE_REC $(DIAG_VARIANT_TQREC)' \
    '\043define DIAG_START_SAFE $(START_SAFE)' \
    '\043define DIAG_LATCH373 $(LATCH373)' \
    '\043define DIAG_CAP_PHASE_OUT $(CAP_PHASE_OUT)' \
    '\043define DIAG_LOOP $(DIAG_VARIANT_LOOP)' \
    '\043define DIAG_ACT $(DIAG_VARIANT_ACT)' \
    '\043define DIAG_VARIANT_NAME "$(DIAG_VARIANT_NAME_TEXT)"' \
    '\043endif' > diag_variant.h.new; \
    if cmp -s diag_variant.h.new diag_variant.h; then rm -f diag_variant.h.new; echo unchanged; \
    else mv -f diag_variant.h.new diag_variant.h; echo rewritten; fi)
ifeq ($(DIAG_VARIANT_STAMP),)
$(error could not write diag_variant.h)
endif

ifeq ($(DIAG_VARIANT_FV)$(START_SAFE),11)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m44
else ifeq ($(DIAG_VARIANT_FV),1)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m43
else ifneq ($(DIAG_VARIANT_L2)$(DIAG_VARIANT_L2H),00)
ifeq ($(FAULT_OFF),1)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-$(L2_BASE)-m43
else
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-$(L2_BASE)
endif
else ifeq ($(START_SAFE)$(DIAG_VARIANT_LOOP)$(DIAG_VARIANT_ACT),111)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m44-act
else ifeq ($(START_SAFE)$(DIAG_VARIANT_LOOP),11)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m44-loop
else ifeq ($(START_SAFE),1)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m44
else ifeq ($(FAULT_OFF),1)
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)-m43
else
APPNAME=tsdz8-fw-$(TIMESTAMP)-$(VARIANT)
endif

# Name of toolchain to use. Options include:
#
# GCC_ARM -- GCC provided with ModusToolbox IDE
# ARM     -- ARM Compiler (must be installed separately)
# IAR     -- IAR Compiler (must be installed separately)
#
# See also: CY_COMPILER_PATH below
TOOLCHAIN=GCC_ARM

# Default build configuration. Options include:
#
# Debug -- build with minimal optimizations, focus on debugging.
# Release -- build with full optimizations
# Custom -- build with custom configuration, set the optimization flag in CFLAGS
#
# If CONFIG is manually edited, ensure to update or regenerate launch configurations
# for your IDE.
CONFIG=Debug
#CONFIG=Release

# If set to "true" or "1", display full command-lines when building.
VERBOSE=


################################################################################
# Advanced Configuration
################################################################################

# Enable optional code that is ordinarily disabled by default.
#
# Available components depend on the specific targeted hardware and firmware
# in use. In general, if you have
#
#    COMPONENTS=foo bar
#
# ... then code in directories named COMPONENT_foo and COMPONENT_bar will be
# added to the build
#
COMPONENTS=

# Like COMPONENTS, but disable optional code that was enabled by default.
DISABLE_COMPONENTS=

# By default the build system automatically looks in the Makefile's directory
# tree for source code and builds it. The SOURCES variable can be used to
# manually add source code to the build process from a location not searched
# by default, or otherwise not found by the build system.
SOURCES=

# Like SOURCES, but for include directories. Value should be paths to
# directories (without a leading -I).
INCLUDES=

# Add additional defines to the build process (without a leading -D).
DEFINES=

# Select softfp or hardfp floating point. Default is softfp.
VFP_SELECT=

# Additional / custom C compiler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
CFLAGS=-gdwarf-3

# Additional / custom C++ compiler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
CXXFLAGS=

# Additional / custom assembler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
ASFLAGS=

# Additional / custom linker flags.
LDFLAGS=

# Additional / custom libraries to link in to the application.
LDLIBS=

# Path to the linker script to use (if empty, use the default linker script).
LINKER_SCRIPT=

# Custom pre-build commands to run.
PREBUILD=

# Custom post-build commands to run.
# M37 delta review E2: every build prints its flash bounds and FAILS past a real one (tools/diag/flash_bounds.py): the
# linker's 0x1000BC00 (the saved pages above) and the identity inside pitstop.sh's read 0x10008600 ... 0x1000AA00.
# 0x1000B000 is printed, not enforced (only a 4 KB-sector flasher would make it matter; not seen). Reads the ELF only:
# the image's bytes do not change
POSTBUILD=python3 tools/diag/flash_bounds.py build/$(TARGET)/$(CONFIG)/$(APPNAME).elf $(VARIANT)


################################################################################
# Paths
################################################################################

# Relative path to the project directory (default is the Makefile's directory).
#
# This controls where automatic source code discovery looks for code.
CY_APP_PATH=

# Relative path to the shared repo location.
#
# All .mtb files have the format, <URI>#<COMMIT>#<LOCATION>. If the <LOCATION> field
# begins with $$ASSET_REPO$$, then the repo is deposited in the path specified by
# the CY_GETLIBS_SHARED_PATH variable. The default location is one directory level
# above the current app directory.
# This is used with CY_GETLIBS_SHARED_NAME variable, which specifies the directory name.
CY_GETLIBS_SHARED_PATH=../

# Directory name of the shared repo location.
#
CY_GETLIBS_SHARED_NAME=mtb_shared

# Absolute path to the compiler's "bin" directory.
#
# The default depends on the selected TOOLCHAIN (GCC_ARM uses the ModusToolbox
# IDE provided compiler by default).
CY_COMPILER_PATH=


# Locate ModusToolbox IDE helper tools folders in default installation
# locations for Windows, Linux, and macOS.
CY_WIN_HOME=$(subst \,/,$(USERPROFILE))
CY_TOOLS_PATHS ?= $(wildcard \
    $(CY_WIN_HOME)/ModusToolbox/tools_* \
    $(HOME)/ModusToolbox/tools_* \
    /Applications/ModusToolbox/tools_*)

# If you install ModusToolbox IDE in a custom location, add the path to its
# "tools_X.Y" folder (where X and Y are the version number of the tools
# folder). Make sure you use forward slashes.
CY_TOOLS_PATHS+=

# Default to the newest installed tools folder, or the users override (if it's
# found).
CY_TOOLS_DIR=$(lastword $(sort $(wildcard $(CY_TOOLS_PATHS))))

ifeq ($(CY_TOOLS_DIR),)
$(error Unable to find any of the available CY_TOOLS_PATHS -- $(CY_TOOLS_PATHS). On Windows, use forward slashes.)
endif

$(info Tools Directory: $(CY_TOOLS_DIR))

# M39: the build stops when the BSP's generated configuration sources are not the committed ones, or when this build
# would regenerate them (a fresh clone: design.modus newer than cycfg.timestamp) - see tools/bsp_guard.sh. It runs
# before start.mk, so before the configurator. BSP_GUARD=off skips it (after a deliberate change of design.modus).
_BSP_GUARD_GOALS := $(filter build all program qbuild qprogram build_proj qbuild_proj program_proj qprogram_proj,$(or $(MAKECMDGOALS),all))
ifneq ($(_BSP_GUARD_GOALS),)
ifneq ($(BSP_GUARD),off)
ifneq ($(shell sh "$(CURDIR)/tools/bsp_guard.sh" "$(CURDIR)" "$(CY_TOOLS_DIR)" && echo ok),ok)
$(error the BSP configuration sources are not the committed ones - see the message above)
endif
endif
endif

include $(CY_TOOLS_DIR)/make/start.mk
