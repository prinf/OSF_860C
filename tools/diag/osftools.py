# SPDX-License-Identifier: GPL-3.0-only
"""
The shared pieces of tools/diag (the review of next-base B1 + B2, F5): ONE place for

  - where the built images are: rel_dir() = $OSF_REL (the Makefile's REL, exported), else the repo's Release folder;
  - the newest stamped elf of a variant: newest_elf(variant); for a variant this branch no longer builds (ARCHIVED: 473
    on guided-rec, the hub's ruling of 2026-12-10) the hub's archived image instead, its hex's md5 checked against its
    closed id first - a missing file or a wrong md5 FAILS (SystemExit), never skips;
  - the hub repository: hub_dir() = $HUB_DIR, else ../ebike-docs beside the repo;
  - an elf older than its sources: stale(elf, sources);
  - the linker script: LINKER_LD;
  - the toolchain: tool(name) = the build's own toolchain (the one images.sh links with), else the PATH;
  - a symbol table: nm_syms(elf) -> {name: Sym(addr, size, kind)} (a static's ".N" suffix kept; nm_syms(..., strip=True)
    drops it).

Owns nothing else. Called by the python tools in tools/diag; calls nothing of theirs. Plain Python 3, no package.
"""
import collections
import glob
import hashlib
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
# variant -> (its stamped elf under hub_dir(), its closed id = the hex's md5, the elf's md5). 473: built from m37 (007f3de) only; this
# branch's recorder is STROKES-only (G1-0)
ARCHIVED = {
    'reg-rel-tqrec-m43': ('research/m48-tqrec-2026-12-09/image-473/tsdz8-fw-20261209_2304-reg-rel-tqrec-m43.elf',
                          '39e314861170d67aefd9092b1b5de71d', 'c65b004de7f92a9e0bedd8c0265e3608'),
}
# CUT-1 (2026-12-13): the 29 ids of loop-569 (b46af2ca) this branch no longer builds, from loop-569's own build (each hex
# equal to loop-569's images.ref), in the image archive outside the repo (a path starting with ~ is not under the hub).
# They are the bases and CONTROLS of the tests on 553 / 569 (529 for bus / bus_stop, 469 for rail_latch, ...): archived,
# never rebuilt from this tree, so a change here is never proven against a baseline it changed.
ARCHIVED.update({
    'ride': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-ride.elf', '3ec66a86554fc139f05146851c9f9a89', 'c11d7386a9d80894791e07d61d5c4535'),
    'stand': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-stand.elf', 'c3aa07185869816224f2ca2abd8c76fb', '7d72edd18cc7744d784b05b91e637436'),
    'trim': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-trim.elf', '255284200a8e6ec04f62358e122fc533', 'f73ec144054dac999dff4a050260d960'),
    'reg-hold': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-hold.elf', 'fa8684d5f17bca3fb41b68dca7c05f39', '4ad49ae83fb0d6dc4b731db7720d5052'),
    'reg-edge': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-edge.elf', '5f5aa8578f2f54c59ef5b55d1cb4e466', 'a73cd2b7f549b28675fcf5a09b18ec01'),
    'reg-rel-limit-off': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-off.elf', '56dcafd4327551ac3a90bbea4f1f5393', '3f8aa493be07a954b18cd66c2d0ec6d0'),
    'reg-rel-limit-rec': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-rec.elf', '86c35d1e88167c985936671e1b0fa173', '10047c519726ea868f2759319a6ec64f'),
    'reg-rel-limit-on': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-on.elf', '2cc51f4348f3a5b2c3beaa2a81ef9922', '74e873a077355fa7dc4a7cbdb1db4f3b'),
    'reg-rel-limit-650': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-650.elf', 'dcedd82aad5ee26725afda5ba20ffe6a', '33ffefe55bf7079bdbae939c7f07737d'),
    'reg-rel-limit-ped': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-ped.elf', '66e2e444e0e7b0917e97763038015e5e', 'ee0f6a9c38d7ca5acc6241743f66b5bb'),
    'reg-rel-limit-ped0': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-ped0.elf', 'd11e94ddb322f58d38c0afe073f6402e', '48a3f5571c80cbe2f7fcbba7f493a57f'),
    'reg-rel-limit-k': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-k.elf', 'bcf69db6fb4f544169a0c81c2a2bde08', 'ab803f30e2b0652ea27c72e86da166fe'),
    'reg-rel-math': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-math.elf', 'd888bc4e99a6290d8b26d0f227a36063', '14a83262455ca66e927154a71368e984'),
    'reg-rel-l2-409': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2-409.elf', 'bed0cb3f0328a7349a674a11d2eb3c56', '8478d6626c695ec0ed87c992b44263d0'),
    'reg-rel-l2-373': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2-373.elf', '95bd685a5e8158239b7a78f0f6ed27d2', 'bfcb7272f686e6076b890941b5134dff'),
    'reg-rel-l2h-409': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2h-409.elf', '14d32dbd5fbfba5294fbf1bc583b7ebf', 'bedabbc0e9ee004f051cc8c72634f06d'),
    'reg-rel-l2h-373': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2h-373.elf', 'd2f11b2d6ae3d323e586953ea1b2fa30', '138505ed08eecfe152cc4937c9c3f1f5'),
    'reg-rel-limit-ped-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-ped-m43.elf', 'd817fb947bf8b6d847e6a491af924997', 'aaca746d578955c3fc70430512f70cee'),
    'reg-rel-limit-on-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-on-m43.elf', '63d3fda16e0142e579cbdd532ff3b3d4', 'eff53afaffe0fc2a2eef9caed702dddc'),
    'reg-rel-l2-409-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2-409-m43.elf', 'c424b46d8744109fdac936ee4ebd4fe7', 'a10e4617b113fff71ca28b8f9baf9716'),
    'reg-rel-l2-373-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2-373-m43.elf', '730cee5aad25816a95499b48a09e0ee0', 'fc770e2e5e7ce3184fc69d61b0831931'),
    'reg-rel-l2h-409-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2h-409-m43.elf', '0b2a89b301a98d8c174bcfe8864c9eb5', 'cb342535f49e386803d4ad3480532b67'),
    'reg-rel-l2h-373-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-l2h-373-m43.elf', '557d8ff4d9cfcb294cdaa763c8b04b9c', '1440007dd534824060de7a755b0f3da0'),
    'reg-rel-fv-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-fv-m43.elf', '825d501e0883951ce79e551d7dc2cd6b', 'da8aed174ca19928905559252a74086d'),
    'reg-rel-limit-excess-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-excess-m43.elf', '6bc3b93728b87e0c9f8473c68e860b5a', '915625dd80d4ea9c54f158583cbe150e'),
    'reg-rel-limit-excess373-m43': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-excess373-m43.elf', '021f127b815046fe62225579bbef514f', '232169b53947f96c355a2ca99251ebcc'),
    'reg-rel-limit-excess373-m44': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-excess373-m44.elf', 'd2e303cd0aa3743cc549a04a9a207f82', 'a7d2cc193c83a4be1229f8a0d042d91f'),
    'reg-rel-limit-on-m44': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-limit-on-m44.elf', 'b3425999c1356c9a01ee76d1249fbc7f', '18dc28af8321201ee690753b3d538000'),
    'reg-rel-fv-m44': ('~/backups/osf-860c-images/closed-569/tsdz8-fw-20261213_1356-reg-rel-fv-m44.elf', '418dd68320d7e3bf2428946ebb01e975', 'aba23e180cd4dfe861f53ae791e36640'),
})


def hub_dir():
    return os.environ.get('HUB_DIR') or os.path.normpath(os.path.join(REPO, '..', 'ebike-docs'))


def archived_elf(variant):
    """the archived elf of an ARCHIVED variant, after its hex's and its own md5 are checked; SystemExit when missing or different"""
    rel, md5, emd5 = ARCHIVED[variant]
    e = os.path.expanduser(rel) if rel.startswith('~') else os.path.join(hub_dir(), rel)
    h = e[:-4] + '.hex'
    if not (os.path.isfile(e) and os.path.isfile(h)):
        raise SystemExit('osftools: the archived %s is missing: %s (and its .hex) - HUB_DIR %s' % (variant, e, hub_dir()))
    for f, want in ((h, md5), (e, emd5)):
        got = hashlib.md5(open(f, 'rb').read()).hexdigest()
        if got != want:
            raise SystemExit('osftools: the archived %s is not its closed id: %s md5 %s, expected %s' % (variant, f, got, want))
    return e


def is_archived(elf):
    """True for the path of an ARCHIVED elf: it is not built from this tree's sources, so it is never "older" than them"""
    return any(os.path.abspath(elf) == os.path.abspath(os.path.expanduser(r) if r.startswith('~') else os.path.join(hub_dir(), r))
               for r, _, _ in ARCHIVED.values())


def rel_dir():
    return os.environ.get('OSF_REL') or os.path.join(REPO, 'build', 'tsdz8_for_GPIO_TEST', 'Release')


def newest_elf(variant, rel=None):
    """the newest stamped elf of the variant (exactly that name: tsdz8-fw-YYYYMMDD_HHMM-<variant>.elf), else None; an
    ARCHIVED variant: its archived elf (checked)"""
    if variant in ARCHIVED:
        return archived_elf(variant)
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
    old = [] if argv[1] in ARCHIVED else stale(e, argv[2:])     # (an archived image is not built from these sources)
    if old:
        print('osftools: %s is older than %s (build it again)' % (e, ', '.join(old)), file=sys.stderr)
        return 1
    print(e)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
