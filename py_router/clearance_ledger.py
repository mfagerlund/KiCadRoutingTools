"""Process-scoped ledger of the smallest copper clearance any routing step
actually used this run.

Why this exists
---------------
Some routing steps escalate BELOW the nominal ``--clearance`` to fit tight
geometry -- most visibly the fine-pitch plane tap (``plane_pad_tap.py``), which
drops to ~0.15 mm to thread between 0.5 mm-pitch IC pads. If the board is then
graded (``check_drc``) or its KiCad DRC floor (``.kicad_pro``) is set at the
nominal clearance, that legitimately-tight copper reads as a violation -- the
phantom-violation trap that motivated this module.

The fix is to grade at the *minimum clearance actually used in any step*. Each
``main()`` parses its own ``PCBData`` separate from the engine's internal copy,
so a board-attribute accumulator can't bridge engine -> main. This module is
that bridge: deep sub-nominal sites call :func:`record`, and each entrypoint's
``main()`` reads :func:`get_min` once to feed ``fix_project_for_output`` (the
``.kicad_pro`` floor, which the next step and ``check_drc`` read back) and the
``JSON_SUMMARY``.

Scope / lifetime
----------------
Process-scoped and single-threaded: one CLI invocation = one run. Long-lived
callers that route repeatedly in one process (the KiCad GUI plugin) must call
:func:`reset` at the start of each operation so an earlier board's tight
clearance does not leak into a later one. Recording is monotonic (keeps the
minimum), so order does not matter within a run.
"""
from __future__ import annotations

from contextlib import contextmanager
from typing import Optional

_min_clearance: Optional[float] = None


def record(clearance: Optional[float]) -> None:
    """Note that a routing step used ``clearance`` mm of copper clearance.

    Keeps the running minimum. Ignores ``None`` and non-positive values."""
    global _min_clearance
    if clearance is None or clearance <= 0:
        return
    if _min_clearance is None or clearance < _min_clearance:
        _min_clearance = clearance


def get_min() -> Optional[float]:
    """The smallest clearance recorded this run, or ``None`` if nothing was
    recorded (in which case callers should fall back to their nominal clearance)."""
    return _min_clearance


def effective(nominal: float) -> float:
    """``min(nominal, recorded_min)`` -- the clearance the board should be graded
    at: never looser than nominal, lowered to any tighter clearance a step used."""
    m = _min_clearance
    return nominal if m is None else min(nominal, m)


def reset() -> None:
    """Clear the ledger. Call at the start of each independent routing operation
    in a long-lived process (e.g. the GUI plugin)."""
    global _min_clearance
    _min_clearance = None


def undo_from_here(board_info):
    """A function that sets the run's books back to what they say now: the smallest clearance, here and on BOARD_INFO, and the
    narrowings and fab escalations of fab_tiers. For copper that is tried and not laid: it lowers no DRC floor and is named in
    no summary."""
    import fab_tiers
    here, there = _min_clearance, getattr(board_info, 'min_clearance_used', None)
    rows = {k: len(fab_tiers._LEDGER[k]) for k in ('narrowed', 'fab_tier')}

    def undo():
        global _min_clearance
        _min_clearance = here
        board_info.min_clearance_used = there
        for k, n in rows.items():
            del fab_tiers._LEDGER[k][n:]
    return undo


def _record_both(board_info, used, on_board) -> None:
    """The run's smallest clearance lowered to USED and BOARD_INFO's to ON_BOARD (None = nothing used)."""
    record(used)
    there = board_info.min_clearance_used
    if on_board is not None and (there is None or on_board < there):
        board_info.min_clearance_used = on_board


def books_of_call(board_info):
    """Open the run's books for one call. -> a function that closes them and gives what the call wrote there, for `rewrite`: the
    smallest clearance it used, BOARD_INFO's, and its rows of narrowings and fab escalations. For an answer that is kept
    (par.leaf): a call answered from the store, or worked out in another process, wrote nothing here itself."""
    global _min_clearance
    import fab_tiers
    here, there = _min_clearance, getattr(board_info, 'min_clearance_used', None)
    _min_clearance = board_info.min_clearance_used = None
    rows = {k: len(fab_tiers._LEDGER[k]) for k in ('narrowed', 'fab_tier')}

    def wrote():
        global _min_clearance
        used, _min_clearance = _min_clearance, here
        on_board, board_info.min_clearance_used = board_info.min_clearance_used, there
        _record_both(board_info, used, on_board)
        return used, on_board, {k: fab_tiers._LEDGER[k][n:] for k, n in rows.items()}
    return wrote


def rewrite(board_info, wrote) -> None:
    """Write to the run's books what a call wrote there (`books_of_call`)."""
    import fab_tiers
    used, on_board, rows = wrote
    _record_both(board_info, used, on_board)
    for k, new in rows.items():
        fab_tiers._LEDGER[k].extend(new)
    fab_tiers._escalation_warned.update(rows['fab_tier'])


@contextmanager
def fresh_run():
    """Scope one independent routing operation in a long-lived process (#382 E10).

    Resets the ledger on ENTRY so an earlier board's tight clearance can't leak
    into this operation, then leaves the newly-recorded minimum intact on exit
    (it is NOT reset when the block ends) -- callers read :func:`get_min` /
    :func:`effective` after the engine call, so the value must survive the block.

    Replaces the scattered manual ``clearance_ledger.reset()`` calls in the GUI
    actions (planes / diff-pair / route tabs) with one self-documenting guard::

        with clearance_ledger.fresh_run():
            ... run the engine ...
        floor = clearance_ledger.get_min()
    """
    reset()
    yield
