"""Shared-blocker lap: one routed net that several open nets all name.

The rip ladder works per failing net: it ranks that net's blockers and rips
the top few. A net that stands in the way of many others but is never the
worst blocker of any one of them is never ripped. In the final
reconciliation the laps print it as pre-existing copper for target after
target, and no lap may touch it.

The lap here counts blockers ACROSS the open targets. A net named by at
least MIN_SHARERS of them is stripped on a copy of the board, the targets
that named it are routed on the cleared board, and the blocker is routed
again after them. route.py keeps the copy only when the board ends with
fewer open connections than before; otherwise the board is unchanged. Each
blocker is tried once and at most BLOCKER_CAP blockers per run.

Pure functions only (names and counts); route.py does the I/O.
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Tuple

MIN_SHARERS = 3
BLOCKER_CAP = 20


def merge_open(acc: Dict[str, dict], lap_names: Iterable[str],
               targets_left_open: Dict[str, dict]) -> Dict[str, dict]:
    """Fold one lap's verdict into the running record of open targets.

    A lap reports only the targets it was given, so a later lap over a
    subset (the finer-grid rung) would otherwise forget what the earlier
    laps named for the rest. A target the lap was given and did not leave
    open has closed and is dropped. A target left open again keeps the
    blockers of its earlier laps as well as the new ones."""
    left = targets_left_open or {}
    for n in lap_names or []:
        if n not in left:
            acc.pop(n, None)
    for n, rec in left.items():
        old = (acc.get(n) or {}).get('blockers') or []
        new = list(old)
        for b in (rec or {}).get('blockers') or []:
            if b not in new:
                new.append(b)
        acc[n] = {'boxed_in': bool((rec or {}).get('boxed_in')),
                  'blockers': new}
    return acc


def shared_blockers(open_targets: Dict[str, dict],
                    min_sharers: int = MIN_SHARERS
                    ) -> List[Tuple[str, List[str]]]:
    """(blocker, the open targets naming it) for every blocker named by at
    least `min_sharers` open targets, most sharers first, ties by name. A
    target never counts as a sharer of itself."""
    by: Dict[str, List[str]] = {}
    for n in sorted(open_targets or {}):
        for b in ((open_targets.get(n) or {}).get('blockers') or []):
            if b and b != n and n not in by.setdefault(b, []):
                by[b].append(n)
    out = [(b, s) for b, s in by.items() if len(s) >= min_sharers]
    out.sort(key=lambda kv: (-len(kv[1]), kv[0]))
    return out


def open_connections(pad_islands: Iterable[int]) -> int:
    """Open connections of a board from each net's count of islands that
    hold a pad: a net in k such islands lacks k - 1 connections."""
    return sum(max(0, k - 1) for k in pad_islands)
