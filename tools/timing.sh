#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-only
# tools/timing.sh - the timing inventory: every suite, one after another, its wall time and its last result line, into
# build/timing/LABEL.txt. RUN_JOBS / RUN_CCACHE (tools/runbudget.py) pass through; the make suites get -j$RUN_JOBS and,
# with RUN_CCACHE=1, CC="ccache gcc" on the command line (never in a makefile).
#   tools/timing.sh LABEL [SUITE ...]       (default: all; names below)
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
L=${1:?usage: tools/timing.sh LABEL [SUITE ...]}; shift
J=${RUN_JOBS:-6}; export RUN_JOBS=$J
CCV=gcc; [ "${RUN_CCACHE:-1}" != 0 ] && command -v ccache >/dev/null && CCV="ccache gcc"
OUT=$REPO/build/timing/$L.txt; mkdir -p "$REPO/build/timing"; : > "$OUT"
D=$REPO/tools/diag; F=$REPO/tools/feel_sim
declare -A CMD=(
  [make_test]="make -C $D -j$J test CC='$CCV'"
  [images]="$REPO/tools/images.sh timing-$L --jobs $J --cache ${RUN_CCACHE:-1} --against $REPO/tools/images.ref"
  [isr_equal]="cd $D && python3 -I isr_equal.py $REPO"
  [fv_isr]="cd $D && python3 -I fv_isr.py --repo $REPO"
  [fv_cost]="cd $D && python3 -I fv_cost.py --repo $REPO"
  [fv_race]="cd $D && FVRACE_OUT=$D/fvrace_build/si python3 -I fv_race.py run && FVRACE_OUT=$D/fvrace_build/fw python3 -I fv_race.py run --seq fvrace/fv_fw.c"
  [fv_race_mut]="cd $D && python3 -I fv_race.py mut && python3 -I fv_race.py mut --seq fvrace/fv_fw.c"
  [mutate_rel]="cd $D && python3 mutate_rel.py --jobs $J"
  [l2_mut]="make -C $D l2_mut CC='$CCV'"
  [l2_glue_mut]="make -C $D l2_glue_mut CC='$CCV'"
  [hall_cure_mut]="make -C $F hall_cure_mut CC='$CCV'"
  [hall_shadow_mut]="make -C $F hall_shadow_mut CC='$CCV'"
)
ORDER="make_test images isr_equal fv_isr fv_cost fv_race fv_race_mut mutate_rel l2_mut l2_glue_mut hall_cure_mut hall_shadow_mut"
[ $# -gt 0 ] && ORDER="$*"
for s in $ORDER; do
  t0=$(date +%s)
  bash -c "${CMD[$s]}" > "$REPO/build/timing/$L.$s.log" 2>&1; rc=$?
  t1=$(date +%s)
  printf '%-16s %5d s  rc %d  load %s  %s\n' "$s" $((t1-t0)) $rc "$(cut -d' ' -f1 /proc/loadavg)" \
    "$(grep -v '^\s*$' "$REPO/build/timing/$L.$s.log" | tail -1 | cut -c1-110)" | tee -a "$OUT"
done
echo "timing: $L done, RUN_JOBS $J, ccache ${RUN_CCACHE:-1}" | tee -a "$OUT"
