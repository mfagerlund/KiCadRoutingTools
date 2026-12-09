#!/usr/bin/env python3
"""A KiCad child that fails to LAUNCH is retried and never memoised.

On Windows a child process can die before running a line with
STATUS_DLL_INIT_FAILED (rc 3221225794 = 0xC0000142) when the desktop heap or
another session resource is momentarily exhausted. The router read that rc as
a verdict on the board: the exact refill was memoised as failed for those
board bytes for the rest of the process, the gate oracle answered nothing, and
the run took the fill-model path instead. The same input then routed
differently from run to run depending on machine load (7 nets differed on a
keyboard board between two runs of one input).

Invariants (no KiCad needed; subprocess.run is stood in):
1. refill_islands_ex whose first child launch fails with 0xC0000142 and whose
   second succeeds returns the islands (status ok) on that same call.
2. When every launch fails, the result is refill_failed but the board is NOT
   in the failure memo: the next call, with launches working again, refills.
3. find_kicad_python does not memoise "no pcbnew python" when the probe could
   not launch; the next call probes again and finds it.
4. kicad_cli_version does not cache None when `kicad-cli version` could not
   launch.
5. A genuine refill failure (the child ran and said no) is still memoised.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PY_ROUTER = os.path.join(REPO, 'py_router')
sys.path.insert(0, PY_ROUTER)

import kicad_exact_fill  # noqa: E402
import kicad_oracle  # noqa: E402

LAUNCH_FAIL = 0xC0000142

_fails = []


def check(ok, what, detail=''):
    print(('PASS: ' if ok else 'FAIL: ') + what + ('' if ok else f' -- {detail}'))
    if not ok:
        _fails.append(what)


BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "GND")
)
'''

FILLED = '''(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "GND")
  (zone (net 1) (net_name "GND") (layer "F.Cu") (uuid "z1")
    (polygon (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10)))
    (filled_polygon (layer "F.Cu") (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10)))
  )
)
'''


class FakeRun:
    """subprocess.run stand-in: the first `n_fail` calls fail to launch, the
    rest succeed. A refill call (argv[2] = staged board, argv[3] = filled
    path) writes the filled board and prints REFILL_OK unless `refuse`."""

    def __init__(self, n_fail, refuse=False):
        self.n_fail = n_fail
        self.refuse = refuse
        self.calls = 0

    def __call__(self, argv, *a, **kw):
        self.calls += 1
        if self.calls <= self.n_fail:
            return subprocess.CompletedProcess(argv, LAUNCH_FAIL, '', '')
        if len(argv) >= 4 and str(argv[3]).endswith('_filled.kicad_pcb'):
            if self.refuse:
                return subprocess.CompletedProcess(argv, 1, '', 'Traceback: no')
            with open(argv[3], 'w', encoding='utf-8') as f:
                f.write(FILLED)
            return subprocess.CompletedProcess(argv, 0, 'REFILL_OK\n', '')
        if len(argv) >= 2 and argv[1] == 'version':
            return subprocess.CompletedProcess(argv, 0, '10.0.7\n', '')
        return subprocess.CompletedProcess(argv, 0, '', '')


def reset():
    kicad_exact_fill._REFILL_MEMO.clear()
    kicad_exact_fill._REFILL_FAILED.clear()
    kicad_exact_fill._KICAD_PYTHON_MEMO.clear()
    kicad_oracle._CLI_VERSION_CACHE.clear()


def make_board(td, name):
    p = os.path.join(td, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(BOARD)
    return p


def main():
    real_run, real_sleep = subprocess.run, time.sleep
    real_find = kicad_exact_fill.find_kicad_python
    td = tempfile.mkdtemp(prefix='tlaunch_')
    time.sleep = lambda s: None
    try:
        kicad_exact_fill.find_kicad_python = lambda: 'fake-kicad-python'

        # 1. one launch failure, then success: islands on the same call
        reset()
        subprocess.run = FakeRun(1)
        isl, st = kicad_exact_fill.refill_islands_ex(make_board(td, 'one'))
        check(st.ok and isl and ('GND', 'F.Cu') in isl,
              '1. a single launch failure is retried within the call',
              f'status={st}')

        # 2. every launch fails: not memoised, next call refills
        reset()
        b2 = make_board(td, 'all')
        subprocess.run = FakeRun(10 ** 6)
        isl, st = kicad_exact_fill.refill_islands_ex(b2)
        check(isl is None and st.reason == 'refill_failed',
              '2a. all launches failing reports refill_failed', f'status={st}')
        check(not kicad_exact_fill._REFILL_FAILED,
              '2b. a launch failure is not memoised as a board failure',
              f'{len(kicad_exact_fill._REFILL_FAILED)} memo entries')
        subprocess.run = FakeRun(0)
        isl, st = kicad_exact_fill.refill_islands_ex(b2)
        check(st.ok and bool(isl),
              '2c. the next call on the same bytes refills', f'status={st}')

        # 5. a genuine refill failure is still memoised
        reset()
        b5 = make_board(td, 'refuse')
        subprocess.run = FakeRun(0, refuse=True)
        kicad_exact_fill.refill_islands_ex(b5)
        _, st = kicad_exact_fill.refill_islands_ex(b5)
        check(st.reason == 'memoised_failure',
              '5. a child that ran and failed is still memoised', f'status={st}')

        # 3. probe that cannot launch is not memoised
        kicad_exact_fill.find_kicad_python = real_find
        reset()
        cand = sys.executable          # any existing file passes the isfile test
        real_cands = kicad_exact_fill.kicad_python_candidates
        kicad_exact_fill.kicad_python_candidates = lambda: [cand]
        try:
            subprocess.run = FakeRun(10 ** 6)
            first = kicad_exact_fill.find_kicad_python()
            subprocess.run = FakeRun(0)
            second = kicad_exact_fill.find_kicad_python()
        finally:
            kicad_exact_fill.kicad_python_candidates = real_cands
        check(first is None and second == cand,
              '3. a probe that could not launch is probed again',
              f'first={first!r} second={second!r}')

        # 4. kicad-cli version that cannot launch is not cached
        reset()
        subprocess.run = FakeRun(10 ** 6)
        v1 = kicad_oracle.kicad_cli_version('fake-kicad-cli')
        subprocess.run = FakeRun(0)
        v2 = kicad_oracle.kicad_cli_version('fake-kicad-cli')
        check(v1 is None and v2 == '10.0.7',
              '4. kicad-cli version that could not launch is asked again',
              f'v1={v1!r} v2={v2!r}')
    finally:
        subprocess.run, time.sleep = real_run, real_sleep
        kicad_exact_fill.find_kicad_python = real_find
        reset()
        shutil.rmtree(td, ignore_errors=True)
    if _fails:
        print(f'FAIL: {len(_fails)}: ' + '; '.join(_fails))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
