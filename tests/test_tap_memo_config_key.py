#!/usr/bin/env python3
"""The tap window-map memo keys config on plane_pad_tap._config_key, a cheap
stand-in for repr(config) (whose text is megabytes on boards with many rule-area
keep-outs). Two configs must get equal keys exactly when their reprs are equal:

  1. equal configs (fresh copies, equal keep-out lists) -> equal keys;
  2. any config field, a rules field, or the keep-out list content differing
     -> different keys, as repr differs;
  3. 0.0 vs -0.0 stays apart (repr tells them apart, == does not);
  4. a rebound keep-out list with new content is seen at once;
  5. a non-GridRouteConfig falls back to repr.

    python3 tests/test_tap_memo_config_key.py
"""
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plane_pad_tap as ppt  # noqa: E402
from design_rules import DesignRules  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def keepouts(n, shift=0.0):
    return [{'net_ids': frozenset({i % 7}), 'layer': 'In1.Cu',
             'poly': [(i + shift, 0.0), (i + 1.0, 0.0), (i + 1.0, 1.0)]}
            for i in range(n)]


def make(**kw):
    rules = DesignRules(net_names={1: 'GND', 2: 'VCC'})
    rules.net_keepouts = keepouts(50)
    cfg = GridRouteConfig(rules=rules, net_clearances={1: 0.2})
    return replace(cfg, **kw) if kw else cfg


def agree(a, b):
    """Key equality must match repr equality."""
    return (ppt._config_key(a) == ppt._config_key(b)) == (repr(a) == repr(b))


def main():
    base = make()
    twin = make()
    check('equal configs, distinct objects: equal keys',
          ppt._config_key(base) == ppt._config_key(twin) and repr(base) == repr(twin))

    variants = {
        'clearance': replace(base, clearance=base.clearance + 0.01),
        'dict field': replace(base, net_clearances={1: 0.25}),
        'rules net_names': replace(base, rules=replace(base.rules, net_names={1: 'GND'})),
        'rules keepouts shifted': replace(base, rules=replace(
            base.rules, net_keepouts=keepouts(50, shift=0.001))),
        'rules keepouts shorter': replace(base, rules=replace(
            base.rules, net_keepouts=keepouts(49))),
        'neg zero': replace(base, clearance=-0.0),
        'pos zero': replace(base, clearance=0.0),
    }
    for name, v in variants.items():
        check(f'{name}: key differs iff repr differs', agree(base, v)
              and ppt._config_key(base) != ppt._config_key(v))
    check('0.0 vs -0.0 apart', ppt._config_key(variants['neg zero'])
          != ppt._config_key(variants['pos zero']))

    # The keep-out repr is held per list object; rebinding to new content
    # (what every writer does) must change the key straight away.
    cfg = make()
    k1 = ppt._config_key(cfg)
    cfg.rules.net_keepouts = keepouts(50, shift=0.5)
    check('rebound keep-out list seen', ppt._config_key(cfg) != k1 and agree(make(), cfg))
    cfg.rules.net_keepouts = keepouts(50)
    check('rebound back to equal content: equal key', ppt._config_key(cfg) == k1)

    class Other:
        def __repr__(self):
            return 'Other()'
    check('non-GridRouteConfig falls back to repr', ppt._config_key(Other()) == 'Other()')

    print('FAIL' if FAILS else 'PASS', len(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
