#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# N1 sim: extract the REAL code from the repo working tree (read-only), build, run.
# usage: ./run.sh [runs_per_case]   (default 60)
#   out.txt / out_v1.txt / out_v2.txt : Part B (2026-10-06) tables, today's code and fixes (a), (b)
#   out_gates.txt        : gate check (2026-10-07) A / B / C x launch set + slow cases (true table = default)
#   out_gates_pert.txt   : same, true hall spacing != default table (illustrates the never-calibrated trade)
#   out_speed.txt        : Q3 steady-speed effects (timer, ISR jitter, rise/fall asymmetry, cadence ripple)
#   out_sens.txt         : gate C sensitivity to x / y / floor on the cases that matter
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=${REPO:-$(cd "$HERE/../../.." && pwd)}
cd "$HERE"
M=$REPO/motor.c
N=${1:-60}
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
# variant block (gates != A): arm condition -> n1_arm(dt); one hook n1_front() before the calibration if-chain
sed -e 's/(ui16_us_between_2_hall_fronts < DT_US_TO_CALIBRATE)/n1_arm(ui16_us_between_2_hall_fronts)/' \
    -e 's/^\( *\)debug_us_2_fronts = ui16_us_between_2_hall_fronts;/&\n\1n1_front(ui16_us_between_2_hall_fronts, ui8_prev_sector, seq_ok); \/\/ SIM HOOK (gate model)/' \
    hall_isr_extract.inc > hall_isr_variant.inc
grep -q "n1_arm(ui16_us_between_2_hall_fronts)" hall_isr_variant.inc
grep -q "n1_front(ui16_us_between_2_hall_fronts, ui8_prev_sector, seq_ok)" hall_isr_variant.inc
gcc -O2 -Wall -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-function \
    -I $REPO/tools/feel_sim/stubs -I $REPO -o n1_calib n1_calib.c -lm
for v in 1 2; do
  gcc -O2 -w -DVARIANT=$v -I $REPO/tools/feel_sim/stubs -I $REPO -o n1_calib_v$v n1_calib.c -lm
done
./n1_calib "$N" | tee out.txt
./n1_calib_v1 "$N" | tee out_v1.txt
./n1_calib_v2 "$N" | tee out_v2.txt
./n1_calib "$N" gates | tee out_gates.txt
N1_TRUE_PERTURB="0,3,-2,4,-3,2" ./n1_calib "$N" gates | tee out_gates_pert.txt
./n1_calib "$N" speed | tee out_speed.txt
# gate C sensitivity (x = like-for-like tolerance, y = drift abort, floor erps)
NS=$(( N / 3 > 10 ? N / 3 : 10 ))
{
  for xy in "0.01 0.25 25" "0.02 0.25 25" "0.03 0.25 25" "0.05 0.25 25" "1.0 0.25 25" \
            "0.03 0.10 25" "0.03 0.15 25" "0.03 1.0 25" "0.03 0.25 20" "0.03 0.25 33.3" "1.0 1.0 25"; do
    set -- $xy
    echo "=== x=$1 y=$2 floor=$3 erps ==="
    N1_GATES=4 N1_X=$1 N1_Y=$2 N1_FLOOR=$3 ./n1_calib "$NS" gates | grep -E "^(launch low gear 1 m/s2 +boot|launch low 1 m/s2 \+15|heavy: crawl 3|mid 1m/s2, stop@3.5s|slow ride|hop 3s \(->60|crawl 15|crawl 35|chain-lube)"
  done
} | tee out_sens.txt
