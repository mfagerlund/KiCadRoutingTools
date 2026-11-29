import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))
import order_seed  # noqa: E402


def _nets(n):
    return [(f'N{i}', i) for i in range(n)]


def test_unset_is_identity(monkeypatch):
    monkeypatch.delenv('KICAD_ORDER_SEED', raising=False)
    monkeypatch.delenv('KICAD_ORDERING', raising=False)
    nets = _nets(50)
    assert order_seed.jitter_order(nets) is nets
    assert order_seed.ordering_override('mps') == 'mps'


def test_seed_is_deterministic_permutation(monkeypatch):
    monkeypatch.setenv('KICAD_ORDER_SEED', '3')
    nets = _nets(100)
    a = order_seed.jitter_order(nets)
    b = order_seed.jitter_order(nets)
    assert a == b and a != nets and sorted(a) == sorted(nets)
    monkeypatch.setenv('KICAD_ORDER_SEED', '4')
    assert order_seed.jitter_order(nets) != a


def test_window_bounds_moves(monkeypatch):
    monkeypatch.setenv('KICAD_ORDER_SEED', '7')
    monkeypatch.setenv('KICAD_ORDER_SEED_FRAC', '0.1')
    nets = _nets(200)
    out = order_seed.jitter_order(nets)
    assert max(abs(out.index(t) - i) for i, t in enumerate(nets)) <= 20


def test_ordering_override(monkeypatch):
    monkeypatch.setenv('KICAD_ORDERING', 'inside_out')
    assert order_seed.ordering_override('mps') == 'inside_out'
    monkeypatch.setenv('KICAD_ORDERING', 'bogus')
    try:
        order_seed.ordering_override('mps')
    except ValueError:
        return
    raise AssertionError('bogus strategy accepted')
