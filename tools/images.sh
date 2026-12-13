#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-only
# tools/images.sh - every image id built IN PARALLEL, one fresh tree per image, and their hex md5s compared with a
# stored list: the "every image id rebuilds bit-identical" check (from M45's scratch script, now kept here).
#
#   tools/images.sh LABEL [--against FILE] [--cache 0|1] [--jobs N] [--specs "v[:base[:fault[:m44]]] ..."]
#
# m44 = 1: START_SAFE=1 LATCH373=1 (M44 + M49, with fault 1): the image is named <v>-m44 (next-base: the OPEN ids 529 / 533;
#   m37: 477 / 481); with v = reg-rel-tqrec also CAP_PHASE_OUT=1 (OPEN 537; m37 485: the recorder, the capture phase out);
#   v = reg-rel-fv: OPEN 513 (m37 497: 457 + M44 + M49 + the hold count, never silent). An OPEN id's line in images.ref
#   carries a third word "open": its bytes may change from commit to commit until the generation's freeze
#   (CUT-1, 2026-12-13: on cut-1 only 553 and 569 are built and open; the ids above are archived: osftools.ARCHIVED)
# loop = 1 (L1, 2026-12-12; with m44 and v = reg-rel-tqrec alone): LOOP=1, the loop image (OPEN 557), named <v>-m44-loop
# act = 1 (L2, 2026-12-13; with loop = 1): LOOP=1 ACT=1, the acting image (OPEN 573, STAND-ONLY), named <v>-m44-act
# guided-rec (G1-0, the hub's ruling (a) of 2026-12-10): 473 (reg-rel-tqrec-m43) is NOT built here - its recorder is
#   retired in this tree; it is built from m37 (007f3de) only, and the tools read the hub's archived image (osftools)
#
# Trees: build/images/LABEL/t<i> (git-ignored), each a git archive of the working tree's state (git stash create;
# HEAD when clean: new files must be staged), libs/ included (tracked since 2026-12-10), with mtb_shared made absolute in
# the tree's libs/mtb.mk (no links). In a copy WITHOUT git (a bare `git archive` of a commit: the reproducibility
# proof) the tree's files as they are, build/ left out. Each tree is
# removed when its image is read; the run's folder at the end. Results: build/images/LABEL.md5 ("name hexmd5"), the
# images in build/images/LABEL.keep/.
#
# --cache 1 (the default): every compile through ccache (the machine's shared cache, tools/README-tests.md): the
#   compiler given on the make command line (MTB_TOOLCHAIN_GCC_ARM__CC), never in a makefile; CCACHE_BASEDIR per tree
#   and CCACHE_NOHASHDIR, so the trees' different paths still hit; TIMESTAMP pinned (ModusToolbox puts
#   -DCY_APPNAME_<name with the build minute> on every compile line). The cache changes no byte of the hex: proven
#   2026-12-09 (all 24 ids equal from scratch and cached, cold and warm). The elf differs anyway (paths, debug info):
#   the hex is the id.
# --cache 0: from scratch, CCACHE_DISABLE=1 - for any image that is archived, offered or flashed, and the
#   reproducibility proof.
# --jobs: default by the machine's run budget (hub active/run-budget.md): the 1-minute load above 16 -> wait; above
#   12 -> 6 jobs; else 12.
# The closing line: wall time, jobs, trees alive at the peak, the run's disk at the peak, free disk.
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
# the build libraries (hub docs/build-libraries-mtb-shared.md): MTB_SHARED=/absolute/path gives the real folder; the
# default is the repository's sibling mtb_shared. Never through a link (AGENTS.md "Links and deletions"): a link is
# refused, so a scratch worktree is given the real folder's path instead
SHARED=${MTB_SHARED:-$(cd "$REPO/.." && pwd)/mtb_shared}
case $SHARED in /*) ;; *) echo "images.sh: MTB_SHARED must be an absolute path, not \"$SHARED\""; exit 2;; esac
[ -L "$SHARED" ] && { echo "images.sh: $SHARED is a symbolic link - give the real library folder: MTB_SHARED=/absolute/path tools/images.sh ..."; exit 2; }
[ -d "$SHARED" ] || { echo "images.sh: no library folder at $SHARED (MTB_SHARED=/absolute/path)"; exit 2; }
GCC=/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/arm-none-eabi-gcc
export CY_TOOLS_PATHS=/opt/Tools/ModusToolbox/tools_3.5
L=${1:?usage: tools/images.sh LABEL [--against FILE] [--cache 0|1] [--jobs N] [--specs "..."]}; shift
AGAINST=""; CACHE=1; J=""
SPECS="reg-rel-tqrec::1:1 reg-rel-tqrec::1:1:1 reg-rel-tqrec::1:1:1:1"   # CUT-1 (2026-12-13): 553 and 569 only (act-1: and 573); the 29 closed ids are
# archived (~/backups/osf-860c-images/, tags img-*) and built from their own commits, never from this tree
while [ $# -gt 0 ]; do
  case $1 in
    --against) AGAINST=$2; shift 2;; --cache) CACHE=$2; shift 2;; --jobs) J=$2; shift 2;; --specs) SPECS=$2; SUBSET=1; shift 2;;
    *) echo "images.sh: unknown $1"; exit 2;;
  esac
done
free_gb() { df -BG --output=avail "$REPO" | tail -1 | tr -dc 0-9; }
load1() { cut -d' ' -f1 /proc/loadavg | cut -d. -f1; }
[ "$(free_gb)" -ge 8 ] || { echo "images.sh: STOP: under 8 GB free (the run budget)"; exit 1; }
if [ -z "$J" ]; then
  while [ "$(load1)" -gt 16 ]; do echo "images.sh: the load is $(load1) (> 16): waiting"; sleep 30; done
  if [ "$(load1)" -gt 12 ]; then J=6; else J=12; fi
fi
ROOT=$REPO/build/images/$L
[ -e "$ROOT" ] && { echo "images.sh: STOP: $ROOT exists"; exit 1; }
mkdir -p "$ROOT/res" "$ROOT.keep"
cd "$REPO" || exit 1
if [ -e "$REPO/.git" ]; then
  # the tree to build (tools/diag/images_tree_test.py runs these lines): HEAD only when nothing differs from it. A
  # stash that fails (an intent-to-add file) must never build HEAD and report "every id equal" (2026-12-10)
  C=$(git stash create) || { echo "images.sh: STOP: git stash create failed (a file added with git add -N? stage it): nothing built"; exit 1; }
  [ -n "$C" ] || git diff --quiet HEAD || { echo "images.sh: STOP: the tree differs from HEAD and git stash create gave nothing: nothing built"; exit 1; }
  # (G1-0's review, H4) a source file git does not know would be left out of the build without a word
  U=$(git ls-files --others --exclude-standard -- '*.c' '*.h' '*.S' '*.s' '*.ld' '*.mk' ':(exclude)tools/') || { echo "images.sh: STOP: git ls-files failed: nothing built"; exit 1; }
  [ -z "$U" ] || { echo "images.sh: STOP: sources that are not staged would be left out: $U: nothing built"; exit 1; }
  C=${C:-HEAD}
  git archive --format=tar "$C" > "$ROOT/src.tar"
else
  echo "images.sh: $REPO has no git: the files as they are (build/ left out)"
  C="no-git (files)"
  tar -cf "$ROOT/src.tar" --exclude=./build -C "$REPO" .
fi
tar -tf "$ROOT/src.tar" | grep -qx '\(\./\)\?libs/mtb\.mk' || { echo "images.sh: STOP: the source has no libs/mtb.mk (libs/ is tracked: commit or stage it)"; exit 1; }

one() {   # one spec -> one line in $ROOT/res/<i>
  local spec=$1 i=$2 v b f m lp ac name extra t cc
  IFS=: read -r v b f m lp ac <<< "$spec"
  name=$v; extra=""
  [ -n "$b" ] && { name="$name-$b"; extra="L2_BASE=$b"; }
  if [ "$m" = "1" ]; then name="$name-m44"; extra="$extra FAULT_OFF=1 START_SAFE=1 LATCH373=1"
    [ "$v" = "reg-rel-tqrec" ] && extra="$extra CAP_PHASE_OUT=1"
    if [ "$lp" = "1" ] && [ "$ac" = "1" ]; then name="$name-act"; extra="$extra LOOP=1 ACT=1"
    elif [ "$lp" = "1" ]; then name="$name-loop"; extra="$extra LOOP=1"; fi
  elif [ "$f" = "1" ]; then name="$name-m43"; extra="$extra FAULT_OFF=1"; fi
  t=$ROOT/t$i
  mkdir -p "$t" && tar -xf "$ROOT/src.tar" -C "$t" || { echo "$i $name SETUP_FAILED" > "$ROOT/res/$i"; return; }
  sed -i "s#=\.\./mtb_shared/#=$SHARED/#" "$t/libs/mtb.mk"
  touch "$ROOT/alive.$i"
  if [ "$CACHE" = 1 ]; then
    (cd "$t" && CCACHE_BASEDIR="$t" CCACHE_NOHASHDIR=1 make build CONFIG=Release VARIANT=$v $extra TIMESTAMP=00000000_0000 \
       CY_GETLIBS_SHARED_PATH="$(dirname "$SHARED")/" "MTB_TOOLCHAIN_GCC_ARM__CC=ccache $GCC" > "$ROOT/$name.log" 2>&1)
  else
    (cd "$t" && CCACHE_DISABLE=1 make build CONFIG=Release VARIANT=$v $extra \
       CY_GETLIBS_SHARED_PATH="$(dirname "$SHARED")/" > "$ROOT/$name.log" 2>&1)
  fi
  if [ $? = 0 ]; then
    h=$(ls "$t"/build/tsdz8_for_GPIO_TEST/Release/tsdz8-fw-*-"$name".hex | head -1)
    echo "$i $name $(md5sum < "$h" | cut -c1-32)" > "$ROOT/res/$i"
    # (the hub's ruling of 2026-12-10: no hidden errors on a file copy) a failed copy is a FAILED line: the run exits 1
    cp "${h%.hex}.hex" "${h%.hex}.elf" "${h%.hex}.map" "$ROOT.keep/" || echo "$i $name KEEP_COPY_FAILED" >> "$ROOT/res/$i"
  else
    echo "$i $name BUILD_FAILED (log kept: $ROOT.keep/$name.log)" > "$ROOT/res/$i"; cp "$ROOT/$name.log" "$ROOT.keep/"
  fi
  du -sm "$ROOT" 2>/dev/null | cut -f1 >> "$ROOT/disk"
  ls "$ROOT"/alive.* 2>/dev/null | wc -l >> "$ROOT/trees"
  rm -f "$ROOT/alive.$i"
  if [ -z "$(find "$t" -type l -print -quit)" ]; then rm -rf -- "$t"; else echo "$i LINK_FOUND_TREE_KEPT" >> "$ROOT/res/$i"; fi
}
export -f one; export ROOT REPO SHARED GCC CACHE
t0=$(date +%s)
i=0; for s in $SPECS; do i=$((i+1)); echo "$s $i"; done | xargs -P "$J" -n 2 bash -c 'one "$0" "$1"'
t1=$(date +%s)
OUT=$REPO/build/images/$L.md5
sort -n "$ROOT"/res/* | cut -d' ' -f2- > "$OUT"
peak_disk=$(sort -n "$ROOT/disk" | tail -1); peak_trees=$(sort -n "$ROOT/trees" | tail -1)
rm -f "$ROOT/src.tar" "$ROOT/disk" "$ROOT/trees" "$ROOT"/*.log
rm -r -- "$ROOT/res"; rmdir -- "$ROOT"
rc=0
grep -q "FAILED\|LINK_FOUND" "$OUT" && rc=1
if [ -n "$AGAINST" ]; then
  # --specs: the ids built are compared with their lines in FILE (a name not in FILE differs); else the whole list
  # (FILE's "#" lines are its header: not ids)
  if [ "${SUBSET:-0}" = 1 ]; then ref() { grep -v '^#' "$AGAINST" | cut -d' ' -f1,2 | grep -F -x -f <(cut -d' ' -f1,2 "$OUT") | sort; }
  else ref() { grep -v '^#' "$AGAINST" | cut -d' ' -f1,2 | sort; }; fi
  if diff <(ref) <(cut -d' ' -f1,2 "$OUT" | sort) > "$ROOT.diff"; then
    echo "images.sh: every id equal to $(basename "$AGAINST") ($(wc -l < "$OUT") images)"; rm -f "$ROOT.diff"
  else
    echo "images.sh: IDS DIFFER from $(basename "$AGAINST"):"; cat "$ROOT.diff"; rc=1
  fi
fi
echo "images.sh: $L done: $((t1-t0)) s wall, $J jobs, cache $CACHE, $(wc -l < "$OUT") images, trees alive at the peak ${peak_trees:-0}, the run's disk at the peak ${peak_disk:-0} MB, $(free_gb) GB free; from ${C:0:8}"
exit $rc
