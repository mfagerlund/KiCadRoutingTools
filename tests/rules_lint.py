#!/usr/bin/env python3
"""Where router code gets a geometric limit from.

A board-rule quantity (copper clearance, copper to edge, hole to hole, hole to
copper, via size and drill, annular ring, track width) has one legal source:
the board's rules, through the resolver (`board_rules.BoardRules`, which
stands on `design_rules.DesignRules` and the config `route.py` builds from the
board). This scanner lists every read of such a quantity in `py_router` and
`rust_router` and names its source:

  resolver  a call into the resolver API (per net, per layer, per pair);
  carrier   a scalar field of the run's config (`config.clearance`), which
            `route.py` fills from the board; right for the run's Default
            class, blind to per-net, per-layer and custom rules;
  fallback  a carrier read with a substitute (`a or b`, `getattr(c, f, 0)`,
            `if x > 0 else y`): the value silently becomes another rule's;
  default   a `routing_defaults` constant;
  constant  a numeric literal assigned to a limit-named variable.

    python tests/rules_lint.py                 # per-file table (markdown)
    python tests/rules_lint.py --json OUT      # every hit
    python tests/rules_lint.py --baseline      # rewrite tests/rules_lint_baseline.json

`tests/test_NNNN_rules_lint.py` holds the rules: files listed in OWN_STAGES
read no fallback, default or constant at all, and no carrier for a quantity
the board states per net or per layer; every other file may not add
non-resolver reads over the baseline.
"""
import argparse
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASELINE = os.path.join(ROOT, 'tests', 'rules_lint_baseline.json')

# The board-rule quantities and the config field that carries each.
FIELDS = {
    'clearance': 'clearance',
    'board_edge_clearance': 'edge',
    'edge_extra_clearance': 'edge',
    'hole_to_hole_clearance': 'hole_to_hole',
    'hole_clearance': 'hole_clearance',
    'via_hole_clearance': 'hole_clearance',
    'via_size': 'via',
    'via_drill': 'via',
    'track_width': 'track_width',
    'min_annular_ring': 'annular',
    'diff_pair_gap': 'pair_gap',
    'diff_pair_width': 'track_width',
}
_F = '|'.join(sorted(FIELDS, key=len, reverse=True))
_RECV = r'(?:\b(?:config|cfg|_cfg|conf|args|base_config|route_config|rc)|self\.(?:cfg|config))'

RE_CARRIER = re.compile(rf'{_RECV}\.({_F})\b(?!\s*=[^=])')
RE_GETATTR = re.compile(rf"getattr\(\s*{_RECV}\s*,\s*['\"]({_F})['\"]")
# `x.field or y`, `x.field if x.field > 0 else y`, `x.field > 0 else`.
RE_FALLBACK = re.compile(
    rf'{_RECV}\.({_F})\b\s*(?:or\b|if\b[^\n]*\belse\b|>\s*0\s*else\b)')
RE_GETATTR_FB = re.compile(
    rf"getattr\(\s*{_RECV}\s*,\s*['\"]({_F})['\"]\s*,\s*[^)]*\)\s*or\b")

_D = (r'CLEARANCE|BOARD_EDGE_CLEARANCE|HOLE_TO_HOLE_CLEARANCE|HOLE_CLEARANCE|'
      r'VIA_SIZE|VIA_DRILL|TRACK_WIDTH|NPTH_\w+|MIN_\w*(?:WIDTH|CLEARANCE|DRILL|VIA|ANNULAR)\w*|'
      r'\w*(?:_CLEARANCE|_VIA_SIZE|_VIA_DRILL|_TRACK_WIDTH|_ANNULAR\w*)')
RE_DEFAULT = re.compile(rf'\b(?:defaults|routing_defaults|_defaults|rd)\.({_D})\b')

_L = (r'\w*(?:clearance|edge_clear|hole_to_hole|h2h|annular|via_size|via_drill|via_dia\w*|'
      r'drill|track_width|min_width|neck_width)\w*')
RE_CONST = re.compile(rf'^\s*({_L})\s*(?::\s*\w+\s*)?=\s*(\d+\.\d+)\s*(?:#.*)?$', re.I)

RESOLVER_CALLS = (
    'get_net_clearance', 'pair_clearance', 'get_net_track_width', 'rule_width_bounds',
    'track_floor', 'rule_floors', 'net_via', 'get_net_via', 'clamp_track_width',
    'via_floors', 'board_min_clearance_for', 'board_constraint', 'board_floor',
    'board_grading_clearance', 'laid_copper_edge_clearance',
    'effective_board_edge_clearance', 'resolve_hole_clearance', 'hole_rule_refusal',
    'BoardRules', 'board_rules', 'DesignRules', 'draw_size', '_lay_width', 'edge_gate',
)
RE_RESOLVER = re.compile(r'\b(' + '|'.join(RESOLVER_CALLS) + r')\b')

# Rust: the Python side hands every limit over in grid cells; what the Rust
# side may still own is a literal.
RE_RUST_CONST = re.compile(
    r'\b(?:const|let(?:\s+mut)?)\s+(\w*(?:clear|edge|hole|via|drill|width|margin|radius)\w*)'
    r'\s*(?::\s*[\w<>]+\s*)?=\s*(-?\d+(?:\.\d+)?)(?:_?[fiu]\d+)?\s*;', re.I)

QUANTITY_OF_CALL = {
    'get_net_clearance': 'clearance', 'pair_clearance': 'clearance',
    'board_min_clearance_for': 'clearance', 'board_grading_clearance': 'clearance',
    'get_net_track_width': 'track_width', 'rule_width_bounds': 'track_width',
    'track_floor': 'track_width', 'clamp_track_width': 'track_width',
    'net_via': 'via', 'get_net_via': 'via', 'via_floors': 'via', 'draw_size': 'via',
    'laid_copper_edge_clearance': 'edge', 'effective_board_edge_clearance': 'edge',
    'resolve_hole_clearance': 'hole_clearance', 'hole_rule_refusal': 'hole_clearance',
}


def _strip(line):
    """The code of a line: no trailing comment, no docstring-only text."""
    s = line
    i = s.find('#')
    while i >= 0:
        if s[:i].count("'") % 2 == 0 and s[:i].count('"') % 2 == 0:
            return s[:i]
        i = s.find('#', i + 1)
    return s


def scan_python(path, rel):
    hits = []
    in_doc = None
    with open(path, encoding='utf-8', errors='replace') as f:
        for no, raw in enumerate(f, 1):
            line = raw.rstrip('\n')
            s = line.strip()
            # Skip docstrings (triple-quoted blocks that start a statement).
            if in_doc:
                if in_doc in s:
                    in_doc = None
                continue
            for q in ('"""', "'''"):
                if s.startswith(q) or s.startswith('r' + q):
                    if s.count(q) == 1:
                        in_doc = q
                    s = ''
                    break
            if not s:
                continue
            code = _strip(line)
            fb = {m.start(): m.group(1) for m in RE_FALLBACK.finditer(code)}
            fb.update({m.start(): m.group(1) for m in RE_GETATTR_FB.finditer(code)})
            for m in RE_CARRIER.finditer(code):
                kind = 'fallback' if m.start() in fb else 'carrier'
                hits.append((rel, no, kind, FIELDS[m.group(1)], m.group(0)))
            for m in RE_GETATTR.finditer(code):
                kind = 'fallback' if m.start() in fb else 'carrier'
                hits.append((rel, no, kind, FIELDS[m.group(1)], m.group(0) + ')'))
            for m in RE_DEFAULT.finditer(code):
                hits.append((rel, no, 'default', _quantity(m.group(1)), m.group(0)))
            m = RE_CONST.match(code)
            if m and not m.group(1).isupper():
                hits.append((rel, no, 'constant', _quantity(m.group(1)),
                             f'{m.group(1)} = {m.group(2)}'))
            for m in RE_RESOLVER.finditer(code):
                if code.lstrip().startswith(('def ', 'from ', 'import ')):
                    continue
                hits.append((rel, no, 'resolver',
                             QUANTITY_OF_CALL.get(m.group(1), 'rules'), m.group(1)))
    return hits


def _quantity(name):
    n = name.lower()
    for key, q in (('edge', 'edge'), ('hole_to_hole', 'hole_to_hole'), ('h2h', 'hole_to_hole'),
                   ('npth', 'hole_clearance'), ('hole', 'hole_clearance'),
                   ('annular', 'annular'), ('drill', 'via'), ('via', 'via'),
                   ('width', 'track_width'), ('clear', 'clearance')):
        if key in n:
            return q
    return 'other'


def scan_rust(path, rel):
    hits = []
    with open(path, encoding='utf-8', errors='replace') as f:
        for no, raw in enumerate(f, 1):
            code = raw.split('//')[0]
            m = RE_RUST_CONST.search(code)
            if m:
                hits.append((rel, no, 'constant', _quantity(m.group(1)),
                             f'{m.group(1)} = {m.group(2)}'))
    return hits


def scan(root=ROOT):
    hits = []
    for base, ext, fn in (('py_router', '.py', scan_python), ('rust_router/src', '.rs', scan_rust)):
        top = os.path.join(root, base)
        for d, _dirs, files in os.walk(top):
            for name in sorted(files):
                if name.endswith(ext):
                    p = os.path.join(d, name)
                    hits += fn(p, os.path.relpath(p, root).replace('\\', '/'))
    return hits


KINDS = ('resolver', 'carrier', 'fallback', 'default', 'constant')


def per_file(hits):
    out = {}
    for rel, _no, kind, _q, _t in hits:
        out.setdefault(rel, dict.fromkeys(KINDS, 0))[kind] += 1
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--json')
    ap.add_argument('--baseline', action='store_true')
    ap.add_argument('--by-quantity', action='store_true')
    a = ap.parse_args()
    hits = scan()
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(hits, f, indent=0)
    files = per_file(hits)
    if a.baseline:
        base = {rel: {k: c[k] for k in ('carrier', 'fallback', 'default', 'constant') if c[k]}
                for rel, c in sorted(files.items())}
        with open(BASELINE, 'w', encoding='utf-8', newline='\n') as f:
            json.dump({k: v for k, v in base.items() if v}, f, indent=1, sort_keys=True)
            f.write('\n')
    total = dict.fromkeys(KINDS, 0)
    if a.by_quantity:
        q = {}
        for _rel, _no, kind, qu, _t in hits:
            q.setdefault(qu, dict.fromkeys(KINDS, 0))[kind] += 1
        print('| quantity | ' + ' | '.join(KINDS) + ' |\n|---|' + '---|' * len(KINDS))
        for qu, c in sorted(q.items()):
            print(f'| {qu} | ' + ' | '.join(str(c[k]) for k in KINDS) + ' |')
    else:
        print('| file | ' + ' | '.join(KINDS) + ' |\n|---|' + '---|' * len(KINDS))
        for rel, c in sorted(files.items(), key=lambda kv: -sum(kv[1].values())):
            print(f'| {rel} | ' + ' | '.join(str(c[k]) for k in KINDS) + ' |')
    for c in files.values():
        for k in KINDS:
            total[k] += c[k]
    print(f'\n{len(hits)} limit uses in {len(files)} files: '
          + ', '.join(f'{total[k]} {k}' for k in KINDS), file=sys.stderr)


if __name__ == '__main__':
    main()
