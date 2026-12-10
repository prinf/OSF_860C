# SPDX-License-Identifier: GPL-3.0-only
"""
The shared pieces of tools/diag (the review of next-base B1 + B2, F5): ONE place for

  - where the built images are: rel_dir() = $OSF_REL (the Makefile's REL, exported), else the repo's Release folder;
  - the newest stamped elf of a variant: newest_elf(variant);
  - an elf older than its sources: stale(elf, sources);
  - the linker script: LINKER_LD;
  - the toolchain: tool(name) = the build's own toolchain (the one images.sh links with), else the PATH;
  - a symbol table: nm_syms(elf) -> {name: Sym(addr, size, kind)} (a static's ".N" suffix kept; nm_syms(..., strip=True)
    drops it).

Owns nothing else. Called by the python tools in tools/diag; calls nothing of theirs. Plain Python 3, no package.
"""
import collections
import glob
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
# the build's toolchain (images.sh / the ModusToolbox make): every image is linked by it, so its tools read them
TOOLCHAIN = '/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin'
LINKER_LD = os.path.join(REPO, 'bsps', 'TARGET_tsdz8_for_GPIO_TEST', 'TOOLCHAIN_GCC_ARM', 'linker.ld')     # the one script
Sym = collections.namedtuple('Sym', 'addr size kind')


def rel_dir():
    return os.environ.get('OSF_REL') or os.path.join(REPO, 'build', 'tsdz8_for_GPIO_TEST', 'Release')


def newest_elf(variant, rel=None):
    """the newest stamped elf of the variant (exactly that name: tsdz8-fw-YYYYMMDD_HHMM-<variant>.elf), else None"""
    d = rel or rel_dir()
    pat = re.compile(r'tsdz8-fw-\d{8}_\d{4}-%s\.elf$' % re.escape(variant))
    c = sorted(f for f in glob.glob(os.path.join(d, 'tsdz8-fw-*-%s.elf' % variant)) if pat.search(os.path.basename(f)))
    return c[-1] if c else None


def stale(elf, sources):
    """the sources (paths relative to the repo) newer than the elf"""
    t = os.path.getmtime(elf)
    return [s for s in sources if os.path.getmtime(os.path.join(REPO, s)) > t]


def tool(name):
    """the path of a binutils / gcc program: the build's toolchain first, else the PATH"""
    p = os.path.join(TOOLCHAIN, name)
    if os.access(p, os.X_OK):
        return p
    q = shutil.which(name)
    if q:
        return q
    raise SystemExit('osftools: %s not found (neither in %s nor on the PATH)' % (name, TOOLCHAIN))


def run(name, args):
    return subprocess.run([tool(name)] + list(args), capture_output=True, text=True, check=True).stdout


def nm_syms(elf, strip=False):
    out = {}
    for line in run('arm-none-eabi-nm', ['-S', '-n', elf]).splitlines():
        f = line.split()
        if len(f) == 4:
            addr, size, kind, name = int(f[0], 16), int(f[1], 16), f[2], f[3]
        elif len(f) == 3:
            addr, size, kind, name = int(f[0], 16), 0, f[1], f[2]
        else:
            continue
        if strip:
            name = re.sub(r'\.\d+$', '', name)
        out[name] = Sym(addr, size, kind)
    return out


def main(argv):
    """osftools.py elf VARIANT [SOURCE ...]: print the newest elf of VARIANT in rel_dir(); exit 1 (and say why) when there
    is none or it is older than a SOURCE (repo-relative) - the Makefile's $(NEWEST_ELF), one form for every recipe"""
    if len(argv) < 2 or argv[0] != 'elf':
        print(main.__doc__, file=sys.stderr)
        return 2
    e = newest_elf(argv[1])
    if not e:
        print('osftools: no tsdz8-fw-<stamp>-%s.elf in %s (build it)' % (argv[1], rel_dir()), file=sys.stderr)
        return 1
    old = stale(e, argv[2:])
    if old:
        print('osftools: %s is older than %s (build it again)' % (e, ', '.join(old)), file=sys.stderr)
        return 1
    print(e)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
