#!/usr/bin/env python3
"""Rescue skip memo: a net whose rescue changed nothing is not retried while
the input it read is unchanged, and is retried as soon as that input (copper
near it, the config, the knobs) changes. Synthetic boards only."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))

import env_knobs

from synth import make_seg

import net_rescue
from net_rescue import rescue_failed_nets
from test_net_rescue import VICTIM, WALL, _board, _cfg, _state


class _Counter:
    def __init__(self):
        self.calls = 0
        self.real = net_rescue._attempt_edge

    def __call__(self, *a, **k):
        self.calls += 1
        return self.real(*a, **k)


def _run(pcb, cfg=None):
    """Rescue VICTIM once; return (summary, state, _attempt_edge calls)."""
    cnt = _Counter()
    net_rescue._attempt_edge = cnt
    try:
        state = _state(pcb, cfg or _cfg())
        summary = rescue_failed_nets(state, [('VICTIM', VICTIM)])
    finally:
        net_rescue._attempt_edge = cnt.real
    return summary, state, cnt.calls


def _impossible():
    return _board(wall_y=0.24)


def test_unchanged_input_is_skipped_on_a_fresh_board_object():
    net_rescue.reset_rescue_skip_memo()
    s1, _, c1 = _run(_impossible())
    assert s1['unchanged'] == ['VICTIM'] and c1 > 0
    # a NEW parse of the same board (each batch_route round has its own)
    pcb = _impossible()
    segs, vias = list(pcb.segments), list(pcb.vias)
    s2, st2, c2 = _run(pcb)
    assert c2 == 0, "identical input must not be rescued again"
    assert s2['unchanged'] == ['VICTIM'] and s2['attempted'] == 1
    assert pcb.segments == segs and pcb.vias == vias
    assert VICTIM not in st2.routed_results


def test_changed_copper_near_the_net_is_retried():
    net_rescue.reset_rescue_skip_memo()
    _run(_impossible())
    pcb = _impossible()
    pcb.segments.append(make_seg(1.0, 0.8, 2.0, 0.8, layer='F.Cu',
                                 net_id=WALL, width=0.2))
    _, _, calls = _run(pcb)
    assert calls > 0, "a new blocker inside the window region must retry"


def test_changed_copper_far_away_is_still_skipped():
    net_rescue.reset_rescue_skip_memo()
    _run(_impossible())
    pcb = _impossible()
    pcb.segments.append(make_seg(80.0, 80.0, 90.0, 80.0, layer='F.Cu',
                                 net_id=WALL, width=0.2))
    _, _, calls = _run(pcb)
    assert calls == 0, "copper far outside the net's region is not its input"


def test_changed_config_is_retried():
    net_rescue.reset_rescue_skip_memo()
    _run(_impossible())
    cfg = _cfg()
    cfg.clearance = 0.12
    _, _, calls = _run(_impossible(), cfg)
    assert calls > 0, "another config is another input"


def test_kill_switch_retries_every_time():
    net_rescue.reset_rescue_skip_memo()
    os.environ['KICAD_RESCUE_SKIP_MEMO'] = '0'
    env_knobs.refresh()
    try:
        _run(_impossible())
        _, _, calls = _run(_impossible())
        assert calls > 0
        assert not net_rescue._SKIP_MEMO
    finally:
        os.environ.pop('KICAD_RESCUE_SKIP_MEMO', None)
        env_knobs.refresh()


def test_a_rescue_that_changes_the_board_is_not_recorded():
    net_rescue.reset_rescue_skip_memo()
    s1, _, _ = _run(_board(wall_y=0.32))
    assert s1['recovered'] == ['VICTIM']
    assert not net_rescue._SKIP_MEMO
    s2, _, calls = _run(_board(wall_y=0.32))
    assert calls > 0 and s2['recovered'] == ['VICTIM']


def main():
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for fn in fns:
        print(f"  {fn.__name__} ...", end=" ")
        fn()
        print("OK")
    print(f"{len(fns)} test(s) passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
