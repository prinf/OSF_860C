#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-only
# tools/quick.sh - the suites whose inputs the working tree's change touches, FIRST (a failure shows in a minute);
# `make test` stays the commit's gate (run it after). The changed files: against HEAD, staged, unstaged and untracked.
# Through tools/runbudget.py's budget: RUN_JOBS (default by the load), ccache unless RUN_CCACHE=0.
#   tools/quick.sh [--dry]          --dry: print the suites, run nothing
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
cd "$REPO" || exit 1
CHANGED=$( (git diff --name-only HEAD; git ls-files --others --exclude-standard) | sort -u)
[ -z "$CHANGED" ] && { echo "quick: nothing changed against HEAD"; exit 0; }
J=${RUN_JOBS:-$(python3 -I -c "import sys; sys.path.insert(0, 'tools'); import runbudget; print(runbudget.jobs(12))")}
CCV=gcc; [ "${RUN_CCACHE:-1}" != 0 ] && command -v ccache >/dev/null && CCV="ccache gcc"
declare -A T=()
add() { for x in "$@"; do T[$x]=1; done; }
FW=0
for f in $CHANGED; do
  case $f in
    foc_fv.c|foc_fv.h)            add fv_race fv_race_fw fv_ring; FW=1;;
    foc_l2.h|foc_l2h.h)           add l2_test l2_glue fv_ring; FW=1;;
    hall_shadow.h)                add shadow_test l2_glue; FW=1;;
    phase_trip.c|phase_trip.h)    add trip_test; FW=1;;
    ebike_app.c|ebike_app.h)      add fv_race fv_race_fw start_race ped_test rel_test glue_rel_test tq_test l2_glue; FW=1;;
    motor.c|motor.h|main.h)       add fv_race fv_race_fw start_race fv_ring l2_glue trip_test; FW=1;;
    systick.c)                    add glue_rel_test rel_test l2_glue glue_rel_m47 glue_rel_m47_373 glue_rel_m49 glue_rel_m49_469 glue_rel_test_ex glue_rel_test_ex373; FW=1;;
    tq_lim.h)                     add tq_test glue_rel_test glue_rel_m47 glue_rel_m47_373 glue_rel_m49 glue_rel_m49_469 glue_rel_test_ex glue_rel_test_ex373; FW=1;;
    diag.c|diag.h|diag_store.c|diag_store.h|diag_ride.h) add store_test l2_glue ride_test tqrec_run capout; FW=1;;
    rec_ring.c|rec_ring.h|rec_engine.c|rec_engine.h|rec_store.c|rec_store.h|rec_catalogue.h)            add tqrec_run tqrec_continue; FW=1;;
    fault_off.S)                  add m43_check; FW=1;;
    *.c|*.h|*.S|Makefile|bsps/*)  FW=1;;
    tools/diag/fv_race*|tools/diag/fvrace/*) add fv_race fv_race_fw;;
    tools/diag/start_race*|tools/diag/startrace/*) add start_race;;
    tools/diag/glue_m47.h)        add glue_rel_m47 glue_rel_m47_373 glue_rel_m49 glue_rel_m49_469;;
    tools/diag/fv_ring_test.c)    add fv_ring;;
    tools/diag/l2_*)              add l2_test l2_glue;;
    tools/diag/tqrec_mut.py)      ;;
    tools/diag/tqrec_*)           add tqrec_run tqrec_continue;;
    tools/diag/capout_*)          add capout;;
    tools/diag/*) n=$(basename "${f%.*}")   # its own target, if it has one; never a mutation suite (*mut*)
                  case $n in *mut*) ;; *) grep -q "^$n:" tools/diag/Makefile && add "$n";; esac;;
  esac
done
echo "quick: changed: $(echo $CHANGED | tr '\n' ' ')"
echo "quick: suites first: ${!T[*]}$([ $FW = 1 ] && echo ' + the image check (tools/images.sh)')"
[ "${1:-}" = --dry ] && exit 0
t0=$(date +%s); rc=0
if [ ${#T[@]} -gt 0 ]; then
  make -C tools/diag -k -j"$J" CC="$CCV" ${!T[*]} || rc=1
  # a test that its target only builds is run by `test`'s recipe: run the same line here
  for t in ${!T[*]}; do
    line=$(grep -P "^\t\./$t( |$)" tools/diag/Makefile | head -1)
    [ -n "$line" ] && { (cd tools/diag && bash -c "$line") > "build/quick_$t.log" 2>&1 \
      && echo "quick: $t ok" || { echo "quick: $t FAILED (build/quick_$t.log)"; rc=1; }; }
  done
fi
if [ $FW = 1 ]; then
  tools/images.sh "quick-$(date +%H%M%S)" --jobs "$J" --against tools/images.ref || rc=1
fi
echo "quick: $(( $(date +%s) - t0 )) s wall, $J jobs, rc $rc - then: make -C tools/diag test (the commit's gate)"
exit $rc
