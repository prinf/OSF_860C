#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec473_check.py - G1-0 (the hub's ruling (a) of 2026-12-10): tqrec473/ is the bike's recorder, FROZEN.

    python3 -I tqrec473_check.py

Module border: reads tqrec473/ (its two files and README.md), `git show 007f3de:` and the firmware build's own files
(the root Makefile, *.c / *.h at the root, the bsps' linker scripts); writes nothing.
  1. tq_rec.c and tq_rec.h equal byte for byte the sha256 in README.md, and `git show 007f3de:<file>` when the
     history has that commit (a clone without it: the sha256 alone, said so).
  2. Nothing of the firmware build names the folder (no include, no source path): the copy is never in an image.
  3. The controls (in memory, nothing written): motor.c with an include of tqrec473/tq_rec.h added must fail check 2;
     tq_rec.c with one byte changed must fail check 1.
Prints ALL OK, exit 0.
"""
import hashlib, os, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from osftools import REPO, LINKER_LD    # noqa: E402

DIR = os.path.join(HERE, "tqrec473")
COMMIT = "007f3de"
fails = []


def check(c, msg):
    print(("ok   " if c else "FAIL ") + msg)
    if not c:
        fails.append(msg)


def frozen(f, b, sums, git_bytes):
    """check 1 for one file's bytes: its README sha256 and (when the history has the commit) git show's bytes"""
    return hashlib.sha256(b).hexdigest() == sums.get(f) and (git_bytes is None or git_bytes == b)


def naming(texts):
    """check 2: the firmware files (path -> text) that name the folder"""
    return [p for p, t in texts.items() if "tqrec473" in t]


def main():
    readme = open(os.path.join(DIR, "README.md")).read()
    sums = dict(re.findall(r"^\| (tq_rec\.[ch]) \| ([0-9a-f]{64}) \|$", readme, re.M))
    check(sorted(sums) == ["tq_rec.c", "tq_rec.h"], "README.md names both files' sha256")
    have = subprocess.run(["git", "-C", REPO, "cat-file", "-e", COMMIT + "^{commit}"], capture_output=True).returncode == 0
    gits = {}
    for f in ("tq_rec.c", "tq_rec.h"):
        b = open(os.path.join(DIR, f), "rb").read()
        gits[f] = None
        if have:
            g = subprocess.run(["git", "-C", REPO, "show", "%s:%s" % (COMMIT, f)], capture_output=True)
            gits[f] = g.stdout if g.returncode == 0 else b""
        check(frozen(f, b, sums, gits[f]), "%s: its sha256 as README.md%s" % (f, ", byte for byte as git show %s:%s" % (COMMIT, f) if have else ""))
    if not have:
        print("note: commit %s is not in this clone - the sha256 alone checked" % COMMIT)
    build = [os.path.join(REPO, "Makefile"), LINKER_LD]
    build += [os.path.join(REPO, n) for n in sorted(os.listdir(REPO)) if n.endswith((".c", ".h"))]
    texts = {p: open(p, errors="replace").read() for p in build}
    named = naming(texts)
    check(not named, "no firmware file names tqrec473: %s" % ([os.path.relpath(p, REPO) for p in named] or "none"))
    motor = os.path.join(REPO, "motor.c")
    mut = dict(texts)
    mut[motor] = '#include "tools/diag/tqrec473/tq_rec.h"\n' + texts[motor]
    check(naming(mut) == [motor], "the control: motor.c including tqrec473/tq_rec.h fails check 2")
    b = bytearray(open(os.path.join(DIR, "tq_rec.c"), "rb").read())
    b[len(b) // 2] ^= 1
    check(not frozen("tq_rec.c", bytes(b), sums, gits["tq_rec.c"]), "the control: tq_rec.c with one bit changed fails check 1")
    print("tqrec473_check: %s" % ("ALL OK" if not fails else "%d FAILED" % len(fails)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
