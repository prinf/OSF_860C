#!/bin/sh
# N1 sim: extract the REAL code from the repo working tree (read-only), build, run.
# usage: ./run.sh [runs_per_case]   (default 60)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=${REPO:-$(cd "$HERE/../../.." && pwd)}
cd "$HERE"
M=$REPO/motor.c
awk '/^\/\/ ---------------- DEFINE for PLL ----------------/{f=1} f{print} /^#define FACTOR_INV_DT_US_Q0_16/{exit}' $M > pll_defines_extract.inc
awk '/^typedef enum \{ PLL_STATE_FREE/{f=1} f{print}' $M > pll_extract.inc
awk '/^    \/\/ an event reporting the pattern already processed/{f=1} f{print} /end of new hall front registerd in hall ISR/{if(f)exit}' $M > hall_isr_extract.inc
awk '/^const uint8_t expected_pattern_table\[8\]/,/^};/' $M > hall_tables_extract.inc
awk '/^const int8_t hall_to_sector\[8\]/,/^};/' $M >> hall_tables_extract.inc
awk '/^uint16_t ui16_base_sector_q8_8\[NB_SECTORS\]/,/^};/' $M >> hall_tables_extract.inc
awk '/^typedef union __attribute__\(\(aligned\(4\)\)\) \{/,/^\} hall_sample_t;/' $M >> hall_tables_extract.inc
awk '/^void hall_calibrate\(\)\{/{f=1} f{print} /^\/\/ \+\+\+\+\+\+\+\+\+\+\+\+\+\+ end for calibrate/{exit}' $M > hall_cal_extract.inc
grep -q "hall_cal_total_count = 6\*200" hall_isr_extract.inc
grep -q "if (hall_event_pending_local && (hall_isr_sample_local.pattern == ui8_prev_hall_pattern))" hall_isr_extract.inc
grep -q "int16_t accum_angle = offset" hall_cal_extract.inc
grep -q "pll_get_angle_q8_8" pll_extract.inc
echo "extracted from $(git -C $REPO log -1 --format='%h %s') (working tree)"
gcc -O2 -Wall -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-function \
    -I $REPO/tools/feel_sim/stubs -I $REPO -o n1_calib n1_calib.c -lm
sed 's/(ui16_us_between_2_hall_fronts < DT_US_TO_CALIBRATE)/n1_arm(ui16_us_between_2_hall_fronts)/' hall_isr_extract.inc > hall_isr_variant.inc
grep -q "n1_arm(ui16_us_between_2_hall_fronts)" hall_isr_variant.inc
for v in 1 2; do
  gcc -O2 -w -DVARIANT=$v -I $REPO/tools/feel_sim/stubs -I $REPO -o n1_calib_v$v n1_calib.c -lm
done
./n1_calib "${1:-60}" | tee out.txt
./n1_calib_v1 "${1:-60}" | tee out_v1.txt
./n1_calib_v2 "${1:-60}" | tee out_v2.txt
