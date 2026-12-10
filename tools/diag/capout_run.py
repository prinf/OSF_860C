#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""capout_run.py - build 485's capture-phase cut (DIAG_CAP_PHASE_OUT), run and mutated (capout_test.c's checks).

  python3 -I capout_run.py REPO [--mutants]

1. capout_test.c with the real diag_store.c, built with CAP_PHASE_OUT 0 (477) and 1 (485); each must exit 0; their
   transcripts must be equal line by line once the lines "slot ..." / "ctrl ..." (477's own) and the head / foot are
   left out: the boot scan (but slot_valid) and every ride-record Save byte-equal in the flash model.
2. --mutants: diag_store.c mutated, 485's build run again; each mutant must make the run fail (an exit not 0, or a
   transcript unequal to 477's unmutated one).
The builds live under ~/.cache/osf-mutate (on disk, never in the repo or /tmp), removed through safe_rm (the one way).
"""
import os, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402

FLAGS = ["-O2", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter", "-DDIAG_HOST", "-DDIAG_REG_VARIANT=1", "-DDIAG_REG_REL=1",
         "-DTQ_PED_REC=1", "-DDIAG_START_SAFE=1"]

MUTANTS = [
    # (name, old, new): old must occur exactly once in diag_store.c
    ("start-phase-2", "    sv->phase = do_summary ? 1u : 0u;                   // 485: never the capture phase",
     "    sv->phase = do_summary ? 1u : (do_capture ? 2u : 0u);"),
    ("start-capture-cancels-summary", "    sv->phase = do_summary ? 1u : 0u;                   // 485: never the capture phase",
     "    sv->phase = (do_summary && !do_capture) ? 1u : 0u;"),
    ("next-enters-phase-2", "#if !DIAG_CAP_PHASE_OUT\n    if ((sv->phase == 1u) && sv->want_capture) {",
     "#if DIAG_CAP_PHASE_OUT\n    if (sv->phase == 1u) {\n        sv->phase = 2;\n        sv->step = 0;\n        return 0;\n    }\n#else\n    if ((sv->phase == 1u) && sv->want_capture) {"),
    # (the cut's own line is reached only at a phase other than 1, never in 485: a write placed there is unreachable;
    # the slot-range check is shown with a write from the summary's path instead)
    ("summary-writes-the-slot-range", "                ok = diag_flash_page(base + off, erase ? 0 : (src + off / 4u));",
     "                ok = diag_flash_page(base + off, erase ? 0 : (src + off / 4u));\n                if (DIAG_CAP_PHASE_OUT && erase) (void) diag_flash_page(DIAG_SLOT_BASE(1), 0);"),
    ("cut-before-the-summary", "    if (sv->phase == 1u) {\n        // ---- ride summary",
     "    if ((sv->phase == 1u) && !DIAG_CAP_PHASE_OUT) {\n        // ---- ride summary"),
    ("scan-skips-a-place", "    for (uint8_t p = 0; p < DIAG_SUM_PLACES; p++) {\n        if (!diag_sum_check(p)) continue;",
     "    for (uint8_t p = DIAG_CAP_PHASE_OUT; p < DIAG_SUM_PLACES; p++) {\n        if (!diag_sum_check(p)) continue;"),
]


def build(root, src_dir, cap, name):
    exe = os.path.join(root, name)
    r = subprocess.run(["gcc"] + FLAGS + ["-DDIAG_CAP_PHASE_OUT=%d" % cap, "-I", src_dir, "-I", REPO, "-I", HERE, "-o", exe,
                        os.path.join(HERE, "capout_test.c"), os.path.join(src_dir, "diag_store.c"), "-lm"],
                       capture_output=True, text=True, timeout=300)
    return exe if r.returncode == 0 else None


def run(exe):
    r = subprocess.run([exe], capture_output=True, text=True, timeout=600)
    return r.returncode, r.stdout


def body(out):
    return [l for l in out.splitlines() if not l.startswith(("slot ", "ctrl ", "capout_test"))]


def main(argv):
    global REPO
    REPO = os.path.abspath(argv[1])
    base = os.path.join(os.path.expanduser("~"), ".cache", "osf-mutate")
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix="capout-%s-" % time.strftime("%Y%m%d-%H%M%S"), dir=base)
    rc = 1
    try:
        e0, e1 = build(root, REPO, 0, "capout_test0"), build(root, REPO, 1, "capout_test1")
        if not (e0 and e1):
            print("capout_run: a build failed")
            return 1
        (r0, o0), (r1, o1) = run(e0), run(e1)
        print(o0.splitlines()[-1] if o0 else "")
        print(o1.splitlines()[-1] if o1 else "")
        b0, b1 = body(o0), body(o1)
        diff = [i for i in range(max(len(b0), len(b1))) if i >= len(b0) or i >= len(b1) or b0[i] != b1[i]]
        scans = sum(1 for l in b0 if l.startswith("scan")); saves = sum(1 for l in b0 if l.startswith("save"))
        states = len(set(l.split()[-1] for l in b0 if l.startswith("save")))
        if r0 or r1 or diff or not saves:
            print("capout_run: FAIL (exit 477 %d, 485 %d; %d lines differ%s)" % (r0, r1, len(diff),
                  (": first 477 '%s' / 485 '%s'" % (b0[diff[0]] if diff[0] < len(b0) else "-", b1[diff[0]] if diff[0] < len(b1) else "-")) if diff else ""))
            return 1
        print("capout_run: 477 and 485 equal: %d boot scans (but slot_valid), %d ride-record Saves (%d distinct flash states)" % (scans, saves, states))
        if "--mutants" in argv:
            src = open(os.path.join(REPO, "diag_store.c")).read()
            alive = []
            print("capout_run: CONTROL passes: the unmutated form, above")
            for i, (name, old, new) in enumerate(MUTANTS):
                if src.count(old) != 1:
                    print("capout_run: mutant '%s': its text is not found exactly once - the list is stale" % name)
                    return 2
                d = os.path.join(root, "m%d" % i)
                os.makedirs(d)
                open(os.path.join(d, "diag_store.c"), "w").write(src.replace(old, new))
                open(os.path.join(d, "diag_store.h"), "w").write(open(os.path.join(REPO, "diag_store.h")).read())
                e = build(root if False else d, d, 1, "t")
                if not e:
                    why = "does not build"
                else:
                    rm, om = run(e)
                    bm = body(om)
                    why = ("exit %d" % rm) if rm else ("transcript unequal to 477's" if bm != b0 else "")
                print("capout_run: mutant %-32s %s" % (name, ("killed (%s)" % why) if why else "ALIVE"))
                if not why:
                    alive.append(name)
            print("capout_run: %d mutants, %d killed" % (len(MUTANTS), len(MUTANTS) - len(alive)))
            if alive:
                return 1
        print("capout_run: ALL OK")
        rc = 0
    finally:
        if not safe_rm.remove_tree(root, base):
            print("capout_run: the removal of %s was REFUSED or failed (above)" % root)
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
