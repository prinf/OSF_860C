# SPDX-License-Identifier: GPL-3.0-only
"""runbudget.py - the machine's run budget for the tools' own job pools and compiles (hub active/run-budget.md,
2026-12-09). Host tools only: nothing here is used by an image build.

  jobs(want)   the workers a pool may use: RUN_JOBS if set; else by the 1-minute load: above 16 wait (30 s steps),
               above 12 at most 6, else at most 12 - and never more than `want`
  cc(name)     the host compiler as a command list: ['ccache', name] unless RUN_CCACHE=0 (or no ccache installed)
  closing(label, t0, trees=0, disk_mb=0)
               the closing line of a long run: wall time, jobs, trees at the peak, disk at the peak, free disk
"""
import os
import shutil
import time


def jobs(want=12):
    if os.environ.get('RUN_JOBS'):
        return max(1, min(want, int(os.environ['RUN_JOBS'])))
    while os.getloadavg()[0] > 16:
        print('runbudget: the load is %.0f (> 16): waiting' % os.getloadavg()[0], flush=True)
        time.sleep(30)
    cap = 6 if os.getloadavg()[0] > 12 else 12
    return max(1, min(want, cap))


def cc(name='gcc'):
    if os.environ.get('RUN_CCACHE', '1') != '0' and shutil.which('ccache'):
        return ['ccache', name]
    return [name]


def closing(label, t0, njobs=0, trees=0, disk_mb=0):
    free = shutil.disk_usage(os.path.expanduser('~')).free // (1 << 30)
    print('%s: %.0f s wall, %d jobs, trees at the peak %d, disk at the peak %d MB, %d GB free, ccache %s'
          % (label, time.time() - t0, njobs, trees, disk_mb, free, 'on' if cc()[0] == 'ccache' else 'off'), flush=True)
