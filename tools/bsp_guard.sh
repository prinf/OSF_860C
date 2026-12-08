#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# bsp_guard.sh REPO_DIR [TOOLS_DIR]: exits 1, with a message on stderr, when the BSP's generated configuration sources
# are not the committed ones, or when the next build would regenerate them; exits 0 otherwise.
#
# Why: ModusToolbox regenerates bsps/.../config/GeneratedSource/ from design.modus during `make build` when
# design.modus is newer than GeneratedSource/cycfg.timestamp. A fresh `git clone` writes design.modus after the
# GeneratedSource files, so the first build regenerates them with whatever configurator is installed. With a newer
# one than the committed files were made with, the image differs from the recorded one (and VARIANT=stand did not
# link) - silently. The Makefile calls this before anything is built, so such a build stops instead.
# The committed files are listed with their sha256 in tools/bsp_generated.sha256 (works without git too).
C=bsps/TARGET_tsdz8_for_GPIO_TEST/config
G=$C/GeneratedSource
L=tools/bsp_generated.sha256
cd "${1:-.}" || exit 1
if command -v sha256sum >/dev/null 2>&1; then SHA="sha256sum"; else SHA="shasum -a 256"; fi

why=""
if [ "$C/design.modus" -nt "$G/cycfg.timestamp" ]; then
    why="$why
  - $C/design.modus is NEWER than $G/cycfg.timestamp (a fresh clone does this),
    so this build would regenerate the files with the installed configurator;"
fi
bad=$(grep -v '^#' "$L" | $SHA -c - 2>/dev/null | grep -v ': OK$')
if [ -n "$bad" ]; then
    why="$why
  - these generated files are not the committed ones (already regenerated?):
$(echo "$bad" | sed 's/^/      /')"
fi
[ -z "$why" ] && exit 0

committed=$(sed -n 's/^# committed with: //p' "$L")
installed="unknown"
if [ -n "${2:-}" ] && [ -f "$2/device-configurator/version.xml" ]; then
    installed="$(basename "$2"), device-configurator $(sed -n 's:.*<version>\(.*\)</version>.*:\1:p' "$2/device-configurator/version.xml")"
fi
cat >&2 <<EOF

==== BUILD STOPPED: the BSP configuration sources are not the committed ones ====
$why

  Committed files: $committed. Installed tools: $installed.
  A build from regenerated files gives a different image from the recorded one.

  Fix (in the repository folder), then build again:
    git checkout -- $G
    touch -r $G/cycfg.timestamp $C/design.modus
  (Without git, take the $G files from the archive again instead of the first command.)

  If you changed design.modus on purpose: regenerate, review the result, update $L
  (and its "committed with" line), commit both - or build once with BSP_GUARD=off.
=================================================================================

EOF
exit 1
