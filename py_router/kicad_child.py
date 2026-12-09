"""Run a KiCad child process (pcbnew python, kicad-cli) with launch retries.

On Windows a process can fail to START for reasons that are about the
machine at that instant, not about the board: STATUS_DLL_INIT_FAILED
(0xC0000142) when the desktop heap or another per-session resource is
exhausted, STATUS_NO_MEMORY (0xC0000017) or STATUS_COMMITMENT_LIMIT
(0xC000012D) under memory pressure. The child never ran a line of our
script. Before this, every caller read such an rc as a verdict on the board:
the exact refill was memoised as failed for those board bytes for the rest of
the process, the gate oracle answered "no links", and the router took a
different (fill-model) path -- so the same input routed differently from run
to run depending on what else the machine was doing.

`run_kicad_child` is subprocess.run plus: a launch-class rc is retried a few
times with a short backoff, and `is_launch_failure(rc)` lets callers keep a
launch failure out of their failure memos.
"""
import subprocess
import sys
import time

#: NTSTATUS codes meaning "the process could not start", as unsigned ints
#: (Windows' returncode); the signed form is accepted too.
LAUNCH_FAILURE_CODES = frozenset({
    0xC0000142,   # STATUS_DLL_INIT_FAILED (desktop heap, session resources)
    0xC0000017,   # STATUS_NO_MEMORY
    0xC000012D,   # STATUS_COMMITMENT_LIMIT
})

#: Attempts in total (1 + retries) and the sleep before each retry, seconds.
LAUNCH_ATTEMPTS = 4
LAUNCH_BACKOFF_S = (0.5, 2.0, 5.0)


def is_launch_failure(returncode) -> bool:
    """True when `returncode` says the child never started (see module doc)."""
    if returncode is None:
        return False
    try:
        rc = int(returncode) & 0xFFFFFFFF
    except (TypeError, ValueError):
        return False
    return rc in LAUNCH_FAILURE_CODES


def run_kicad_child(argv, **kwargs):
    """subprocess.run(argv, **kwargs), retried while the child fails to launch.

    Returns the last CompletedProcess (still a launch failure when every
    attempt failed -- callers then see the rc and must not memoise it).
    Exceptions (TimeoutExpired, OSError) propagate unchanged.
    """
    r = None
    for attempt in range(LAUNCH_ATTEMPTS):
        r = subprocess.run(argv, **kwargs)
        if not is_launch_failure(r.returncode):
            return r
        if attempt + 1 < LAUNCH_ATTEMPTS:
            wait = LAUNCH_BACKOFF_S[min(attempt, len(LAUNCH_BACKOFF_S) - 1)]
            print(f"  (KiCad child failed to launch, rc=0x{r.returncode & 0xFFFFFFFF:08X}; "
                  f"retry {attempt + 1}/{LAUNCH_ATTEMPTS - 1} in {wait:g}s)",
                  file=sys.stderr)
            time.sleep(wait)
    print(f"  WARNING: KiCad child could not launch after {LAUNCH_ATTEMPTS} attempts "
          f"(rc=0x{r.returncode & 0xFFFFFFFF:08X}): {argv[0]}", file=sys.stderr)
    return r
