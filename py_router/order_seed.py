"""Bench knobs for an order portfolio (measurement only, inert when unset).

KICAD_ORDERING=mps|bus|inside_out|original overrides the net ordering
strategy of every routing call, so a pipeline that does not expose
--ordering can still be run with another order.

KICAD_ORDER_SEED=N (N >= 1) jitters the final net order deterministically:
each net's key is its index plus a uniform draw in [0, w), w =
KICAD_ORDER_SEED_FRAC (default 0.2) times the net count, drawn from
random.Random(N). Nets move by up to w places; the order stays close to
the strategy's. Same seed, same nets, same order.
"""
import os
import random

_STRATEGIES = ('mps', 'bus', 'inside_out', 'original')


def ordering_override(strategy):
    v = os.environ.get('KICAD_ORDERING', '').strip()
    if not v:
        return strategy
    if v not in _STRATEGIES:
        raise ValueError(f'KICAD_ORDERING={v!r}: expected one of {_STRATEGIES}')
    print(f'ORDER PORTFOLIO armed: KICAD_ORDERING={v} (was {strategy})')
    return v


def jitter_order(net_ids):
    v = os.environ.get('KICAD_ORDER_SEED', '').strip()
    if not v or v == '0' or not net_ids:
        return net_ids
    seed = int(v)
    frac = float(os.environ.get('KICAD_ORDER_SEED_FRAC', '0.2') or 0.2)
    n = len(net_ids)
    w = max(1.0, frac * n)
    rng = random.Random(seed)
    keyed = [(i + rng.uniform(0.0, w), i, t) for i, t in enumerate(net_ids)]
    keyed.sort(key=lambda k: (k[0], k[1]))
    out = [t for _k, _i, t in keyed]
    moved = sum(1 for a, b in zip(out, net_ids) if a != b)
    print(f'ORDER PORTFOLIO armed: KICAD_ORDER_SEED={seed} frac={frac:g} '
          f'window={w:.1f} nets={n} moved={moved}')
    return out
