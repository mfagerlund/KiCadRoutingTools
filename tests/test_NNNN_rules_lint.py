"""No board-rule quantity is read outside the resolver.

`tests/rules_lint.py` finds every read of a geometric limit in `py_router` and
`rust_router/src` and names its source. This test holds two rules over that
list:

1. The stages listed in OWN_STAGES read no `fallback`, `default` or `constant`
   at all, and no config carrier for the quantities a stage has no business
   deriving itself (board edge, hole to hole, copper to hole): those come from
   `board_rules.BoardRules`. ALLOW lists the exceptions, each with its reason.
2. No file reads more non-resolver limits than `tests/rules_lint_baseline.json`
   records. A new read goes through the resolver; a read that is removed
   lowers the baseline (`python tests/rules_lint.py --baseline`).

The baseline freezes what the engine reads today; it does not prove those
reads right. `test_NNNN_hostile_rules.py` grades their copper with KiCad.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rules_lint  # noqa: E402

# Stages that place or check copper outside the engine's obstacle map.
OWN_STAGES = (
    'py_router/escape_reserve.py', 'py_router/fine_escape.py',
    'py_router/fine_net_floor.py', 'py_router/mirror_pads.py',
    'py_router/relax_via.py', 'py_router/via_hole_guard.py',
    'rust_router/src/ref_grid.rs',
)
RESOLVER = 'py_router/board_rules.py'      # the one place that reads carriers
RESOLVER_ONLY = ('edge', 'hole_to_hole', 'hole_clearance')

# (file, text of the read) -> why it is not a board rule read past the resolver.
ALLOW = {
    ('py_router/via_hole_guard.py', 'defaults.HOLE_TO_HOLE_CLEARANCE'):
        'the standalone command: handed to resolve_cli_floor as the value for '
        'a board with no rule; a board that states min_hole_to_hole wins',
    ('rust_router/src/ref_grid.rs', 'GROW_MARGIN = 128'):
        'cells the reference grid grows by when a search leaves it; no limit',
}


def run_test():
    hits = rules_lint.scan()
    errs = []
    seen = set()
    for rel, no, kind, quantity, text in hits:
        if rel not in OWN_STAGES or kind == 'resolver':
            continue
        if (rel, text) in ALLOW:
            seen.add((rel, text))
            continue
        if kind in ('fallback', 'default', 'constant'):
            errs.append(f'{rel}:{no}: {kind} read of {quantity} ({text}); '
                        f'ask board_rules.BoardRules')
        elif quantity in RESOLVER_ONLY:
            errs.append(f'{rel}:{no}: {quantity} read from the config ({text}); '
                        f'ask board_rules.BoardRules')
    for key in set(ALLOW) - seen:
        errs.append(f'ALLOW entry no longer matches a read: {key}')

    with open(rules_lint.BASELINE, encoding='utf-8') as f:
        base = json.load(f)
    for rel, counts in sorted(rules_lint.per_file(hits).items()):
        if rel == RESOLVER:
            continue
        was = base.get(rel, {})
        for kind in ('carrier', 'fallback', 'default', 'constant'):
            if counts[kind] > was.get(kind, 0):
                where = [f'{no}: {t}' for r, no, k, _q, t in hits if r == rel and k == kind]
                errs.append(f'{rel}: {counts[kind]} {kind} reads, the baseline has '
                            f'{was.get(kind, 0)} (lines {"; ".join(where[:12])})')
    for e in errs:
        print('FAIL:', e)
    print('FAILED' if errs else f'PASS ({len(hits)} limit reads checked)')
    return not errs


if __name__ == '__main__':
    sys.exit(0 if run_test() else 1)
