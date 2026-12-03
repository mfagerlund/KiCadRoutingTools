#!/usr/bin/env python3
"""Escape reservation: a dog-bone behind the row for the named pins only.

KICAD_ESCAPE_EACH_PART gives every row pin of a net held at its width its
own dog-bone, behind the row where the front is closed. On a board with
many such pins the vias under the parts wall the inner layers. A first
route shows which pins stay open, and they are few.

KICAD_ESCAPE_PINS names those pins (REF.PAD). Only they get the dog-bone;
every other pin plans as without the knob.

Fixture: the one of test_NNNN_escape_each_part (a two-column part, the
front of the right column closed by a wide pad). Pin 5 is named.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402
from test_NNNN_escape_each_part import board_text, CX, COL, PAD  # noqa: E402

KNOB = 'KICAD_ESCAPE_PINS'


def _plan(d, pins, floored=False):
    """({U1 pad number: via x}, log) of the dog-bones planned with `pins`
    named ('' = knob off). floored: a floor recorded a narrow width for
    every net (the narrowest over the layers), the nets still route at
    0.18 on the pad's layer."""
    import env_knobs
    import escape_reserve as er
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    if pins:
        os.environ[KNOB] = pins
    else:
        os.environ.pop(KNOB, None)
    env_knobs.refresh()
    try:
        p = os.path.join(d, f"pins_{'on' if pins else 'off'}{int(floored)}.kicad_pcb")
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board_text())
        pcb = parse_kicad_pcb(evidence(p))
        cfg = GridRouteConfig(track_width=0.18, clearance=0.1016, via_size=0.6,
                              via_drill=0.3, grid_step=0.1, layers=['F.Cu', 'B.Cu'])
        if floored:
            cfg.fine_floor_from = {nid: 0.05 for nid in pcb.nets if nid}
        log = io.StringIO()
        with contextlib.redirect_stdout(log):
            planned, _ = er.plan(pcb, cfg, [nid for nid in pcb.nets if nid])
    finally:
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    return ({q.pad_number: via[0] for items in planned.values()
             for q, via, *_ in items if q.component_ref == 'U1'}, log.getvalue())


def main():
    d = tempfile.mkdtemp(prefix='t_er_pins_')
    try:
        off, _ = _plan(d, '')
        on, log = _plan(d, 'U1.5,U1.2;X9.1')   # X9.1: a pin the board lacks
        fl, _ = _plan(d, 'U1.5', floored=True)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    errs = []
    inner = CX + COL - PAD[0] / 2   # the right column's inner pad edge
    print(f"  knob off: dog-bones at pins {', '.join(sorted(off)) or '-'}")
    print("  pins on:  " + ', '.join(f"{n} via x {on[n]:.1f}" for n in sorted(on)))
    for line in log.splitlines():
        print(f"  {line}")
    if any(n in off for n in ('4', '5', '6')):
        errs.append(f"fixture: a closed-in pin got a dog-bone without the knob ({sorted(off)})")
    if '5' not in on:
        errs.append("pin 5: named, closed in on its outward side, no dog-bone reserved")
    elif not on['5'] < inner:
        errs.append(f"pin 5: via at x {on['5']:.2f}, not behind the row (x < {inner:.2f})")
    print("  floored:  " + (', '.join(f"{n} via x {fl[n]:.1f}" for n in sorted(fl)) or '-'))
    if '5' not in fl or not fl['5'] < inner:
        errs.append("pin 5: named, its net counted coarse at a floor's recorded width, "
                    f"no dog-bone behind the row ({fl.get('5')})")
    for n in ('4', '6'):
        if n in on:
            errs.append(f"pin {n}: not named, got a dog-bone at x {on[n]:.2f}")
    for n in ('1', '2', '3'):
        if on.get(n) != off.get(n):
            errs.append(f"pin {n}: free row front, its plan changed ({off.get(n)} -> {on.get(n)})")
    if 'Escape pins: 3 pin(s) named' not in log or '2 of them' not in log:
        errs.append("log: the count of named pins and of those held at their width is missing")
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
