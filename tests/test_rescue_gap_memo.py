"""Gap-rescue failure memo (net_rescue._gap_memo_key): a gap attempt that
failed is skipped while everything it reads is unchanged, and searched again
as soon as anything in its window, its config or its knobs changes.

Board: test_net_rescue's channel -- walls at +/-0.24 leave no room (the
attempt fails), walls at +/-0.32 admit a necked track (it routes)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))

import pytest

import env_knobs
import net_rescue
from net_rescue import _attempt_edge
from synth import make_seg
from test_net_rescue import VICTIM, WALL, _board, _cfg, _gap


@pytest.fixture(autouse=True)
def _fresh_memo(monkeypatch):
    monkeypatch.setattr(env_knobs, 'RESCUE_GAP_MEMO', '1')
    net_rescue.reset_gap_memo()
    yield
    net_rescue.reset_gap_memo()


def _try(pcb, cfg=None):
    stats = {}
    res, used = _attempt_edge(pcb, VICTIM, _gap(pcb), cfg or _cfg(), None,
                              stats=stats)
    return res, stats


def test_repeated_failed_gap_is_skipped_without_a_search():
    pcb = _board(wall_y=0.24)
    res, st = _try(pcb)
    assert res is None and st.get('searches', 0) > 0 and not st.get('memo')
    res, st = _try(pcb)
    assert res is None and st.get('memo') and st.get('searches', 0) == 0
    assert net_rescue._GAP_MEMO_STATS['hits'] == 1


def test_window_copper_change_searches_again_and_routes():
    pcb = _board(wall_y=0.24)
    assert _try(pcb)[0] is None
    # widen the channel: the walls in the window move, so the input changed
    pcb.segments[:] = [make_seg(-1.0, y, 4.0, y, layer=lay, net_id=WALL, width=0.2)
                       for y in (0.32, -0.32) for lay in ('F.Cu', 'B.Cu')]
    res, st = _try(pcb)
    assert res is not None and not st.get('memo')


def test_config_change_searches_again():
    pcb = _board(wall_y=0.24)
    assert _try(pcb)[0] is None
    cfg = _cfg()
    cfg.clearance = 0.14
    res, st = _try(pcb, cfg)
    assert not st.get('memo') and st.get('searches', 0) > 0


def test_success_is_never_recorded():
    pcb = _board(wall_y=0.32)
    assert _try(pcb)[0] is not None
    res, st = _try(pcb)
    assert res is not None and not st.get('memo')
    assert not net_rescue._GAP_MEMO


def test_keep_away_config_keeps_the_memo_off():
    pcb = _board(wall_y=0.24)
    cfg = _cfg()
    cfg.keep_away_cost = 5
    cfg.keep_away = ('GND:0.3',)
    assert net_rescue._gap_memo_key(pcb, pcb, VICTIM, _gap(pcb), cfg, None,
                                    False, None, None) is None


def test_off_and_check_modes(monkeypatch):
    pcb = _board(wall_y=0.24)
    monkeypatch.setattr(env_knobs, 'RESCUE_GAP_MEMO', '0')
    _try(pcb)
    assert not net_rescue._GAP_MEMO
    monkeypatch.setattr(env_knobs, 'RESCUE_GAP_MEMO', 'check')
    _try(pcb)
    res, st = _try(pcb)          # a hit is searched anyway and verified
    assert res is None and st.get('searches', 0) > 0 and not st.get('memo')
    assert st.get('memo_checked')
    assert 'memo hit' in net_rescue._gap_line(1, 1, _gap(pcb), 'no route', st, 0.0)
    s = net_rescue._GAP_MEMO_STATS
    assert s['hits'] == 1 and s['checked'] == 1 and s['mismatches'] == 0


def test_attempt_matches_the_unmemoized_attempt():
    # memo off and memo on produce identical results on a routable gap
    pcb = _board(wall_y=0.32)
    a, _ = _try(pcb)
    net_rescue.reset_gap_memo()
    b, _ = _try(pcb)
    key = lambda r: [(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer)
                     for s in r['new_segments']]
    assert key(a) == key(b)


def test_gap_line_marks_a_memo_skip():
    g = (1.0, 0.0, 0.0, 1.0, 0.0)
    assert 'memo skip' in net_rescue._gap_line(1, 2, g, 'no route', {'memo': True}, 0.0)
    assert 'memo skip' not in net_rescue._gap_line(1, 2, g, 'no route', {}, 0.0)
