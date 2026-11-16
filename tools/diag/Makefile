# tools/diag — host checks for diagnostics round 1 (branch diag_round1).
# Not part of the firmware image (.cyignore excludes tools/).
# The analysis under test is the firmware file diag_analysis.c, compiled unchanged
# with -DDIAG_HOST; sin_table (motor.c) and crc16 (common.c) are extracted verbatim.
#   make        build the harness
#   make test   run it, write region.bin, decode it and check decode.py against the C pages

REPO := ../..
CC   := gcc
CFLAGS := -O2 -g -Wall -Wextra -Wno-unused-parameter -DDIAG_HOST -I $(REPO) -I .

all: harness

sin_table_extract.inc: $(REPO)/motor.c Makefile
	awk '/^__attribute__.*const int16_t sin_table\[SIN_TABLE_SIZE\] = \{/{f=1; print "const int16_t sin_table[256] = {"; next} f{print} f && /^\};/{exit}' $< > $@
	@[ $$(grep -c "," $@) -ge 16 ] || (echo "ERROR: sin_table extraction from motor.c failed"; rm -f $@; exit 1)

crc16_extract.inc: $(REPO)/common.c Makefile
	awk '/^void crc16\(uint8_t ui8_data, uint16_t \*ui16_crc\) \{/{f=1} f{print} f && /^\}/{exit}' $< > $@
	@grep -q "0xA001" $@ || (echo "ERROR: crc16 extraction from common.c failed"; rm -f $@; exit 1)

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

harness: harness.c sin_table_extract.inc crc16_extract.inc park_guard.ok $(REPO)/diag_analysis.c $(REPO)/diag_analysis.h
	$(CC) $(CFLAGS) -o $@ harness.c $(REPO)/diag_analysis.c -lm

test: harness
	./harness region.bin
	python3 decode.py region.bin --out decoded --check

clean:
	rm -f harness *.inc region.bin park_guard.ok
	rm -rf decoded

.PHONY: all test clean
