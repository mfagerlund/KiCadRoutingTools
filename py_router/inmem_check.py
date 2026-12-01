"""In-memory board vs fresh parse of the written file (KRT_INMEM_CHECK=1).

Measurement aid for handing the writer's in-memory board to the post-write
auditors instead of re-parsing the copper just written. Off by default; it
only prints, never changes a run.
"""
import os
from collections import Counter


def enabled():
    return os.environ.get('KRT_INMEM_CHECK', '0') == '1'


def _q(x):
    return round(round(float(x), 6), 3)


def _name(board, nid):
    n = board.nets.get(nid) if hasattr(board, 'nets') else None
    return n.name if n is not None else f'#{nid}'


def _seg_key(board, s, exact=False):
    f = (lambda v: float(v)) if exact else _q
    a, b = (f(s.start_x), f(s.start_y)), (f(s.end_x), f(s.end_y))
    return (_name(board, s.net_id), s.layer, a, b, f(s.width),
            bool(getattr(s, 'graphic', False)))


def _via_key(board, v, exact=False):
    f = (lambda x: float(x)) if exact else _q
    return (_name(board, v.net_id), f(v.x), f(v.y), f(v.size), f(v.drill),
            tuple(v.layers or ()))


def _pad_key(board, p):
    return (p.net_name or _name(board, p.net_id), p.component_ref,
            p.pad_number, _q(p.global_x), _q(p.global_y))


def _zone_key(board, z):
    return (_name(board, z.net_id), z.layer,
            tuple((_q(x), _q(y)) for x, y in z.polygon),
            tuple(tuple((_q(x), _q(y)) for x, y in h)
                  for h in (getattr(z, 'holes', None) or ())),
            z.priority, bool(getattr(z, 'teardrop', False)))


def _ms(keys):
    return Counter(keys)


def board_diff(mem, disk, scope_names=None):
    """Fields the auditors read that differ between `mem` and `disk`.
    Returns {field: detail}; empty = equal. `scope_names` limits copper to
    those nets (None = all)."""
    out = {}
    nm = {i: n.name for i, n in mem.nets.items()}
    nd = {i: n.name for i, n in disk.nets.items()}
    if set(nm.values()) != set(nd.values()):
        out['net_names'] = (f"mem-only {len(set(nm.values()) - set(nd.values()))}"
                            f" disk-only {len(set(nd.values()) - set(nm.values()))}")
    if nm != nd:
        out['net_ids'] = f"{sum(1 for i in nm if nd.get(i) != nm[i])} id(s) differ"

    def _in(board, o):
        return scope_names is None or _name(board, o.net_id) in scope_names

    for label, attr, key in (('segments', 'segments', _seg_key),
                             ('vias', 'vias', _via_key)):
        km = [key(mem, o) for o in mem.__dict__[attr] if _in(mem, o)]
        kd = [key(disk, o) for o in disk.__dict__[attr] if _in(disk, o)]
        cm, cd = _ms(km), _ms(kd)
        if cm != cd:
            mo, do = cm - cd, cd - cm
            nets = sorted({k[0] for k in list(mo) + list(do)})
            out[label] = (f"mem {len(km)} disk {len(kd)}: mem-only "
                          f"{sum(mo.values())} disk-only {sum(do.values())} "
                          f"nets {len(nets)} e.g. {nets[:4]}")
            gm = sum(v for k, v in mo.items() if label == 'segments' and k[5])
            gd = sum(v for k, v in do.items() if label == 'segments' and k[5])
            out[label] += f" ex mem {list(mo)[:2]} disk {list(do)[:2]}"
            if gm or gd:
                out[label] += f" (graphic mem-only {gm} disk-only {gd})"
        elif km != kd:
            out[label + '_order'] = f"same multiset ({len(km)}), order differs"
        # exact floats (sub-um): the snap question
        em = _ms(key(mem, o, True) for o in mem.__dict__[attr] if _in(mem, o))
        ed = _ms(key(disk, o, True) for o in disk.__dict__[attr] if _in(disk, o))
        if cm == cd and em != ed:
            out[label + '_exact'] = (f"{sum((em - ed).values())} item(s) equal at "
                                     f"1 um but not bit-exact")
    pm = _ms(_pad_key(mem, p) for lst in mem.pads_by_net.values() for p in lst)
    pd = _ms(_pad_key(disk, p) for lst in disk.pads_by_net.values() for p in lst)
    if pm != pd:
        out['pads'] = (f"mem-only {sum((pm - pd).values())} disk-only "
                       f"{sum((pd - pm).values())}")
    zm = _ms(_zone_key(mem, z) for z in mem.zones)
    zd = _ms(_zone_key(disk, z) for z in disk.zones)
    if zm != zd:
        out['zones'] = (f"mem {len(mem.zones)} disk {len(disk.zones)}: mem-only "
                        f"{sum((zm - zd).values())} disk-only "
                        f"{sum((zd - zm).values())}")
    if set(mem.footprints) != set(disk.footprints):
        out['footprints'] = (f"mem {len(mem.footprints)} disk "
                             f"{len(disk.footprints)}")
    return out


def report(site, mem, disk, scope_names=None):
    try:
        d = board_diff(mem, disk, scope_names)
    except Exception as e:                              # noqa: BLE001
        print(f"INMEM-CHECK {site}: ERROR {type(e).__name__}: {e}")
        return None
    if not d:
        print(f"INMEM-CHECK {site}: equal")
    else:
        print(f"INMEM-CHECK {site}: DIFF " +
              "; ".join(f"{k}: {v}" for k, v in sorted(d.items())))
    return d


def board_from(pcb_data, segs_by_net, vias_by_net):
    import copy
    b = copy.copy(pcb_data)
    b.segments = [s for lst in segs_by_net.values() for s in lst]
    b.vias = [v for lst in vias_by_net.values() for v in lst]
    return b


# The late sweeps: each parses the file, mutates that board, then writes its
# change to the file. The in-memory candidate for the NEXT sweep is the board
# the previous sweep mutated.
_LAST = {}


def late_parse(site, output_file, parse):
    fresh = parse(output_file)
    if enabled():
        prev = _LAST.get(os.path.abspath(output_file))
        if prev is not None:
            report(f"late {site} (carried from {prev[0]})", prev[1], fresh)
        _LAST[os.path.abspath(output_file)] = (site, fresh)
    return fresh


def seed(output_file, board):
    if enabled():
        _LAST[os.path.abspath(output_file)] = ('seed', board)


def write_model(orig_seg_by_net, orig_via_by_net, rd):
    """route.py's _gui_write_model, standalone: input copper minus the strip
    lists plus the run's additions."""
    drop_s = {id(x) for x in (rd.get('segments_to_remove') or [])}
    drop_v = {id(x) for x in (rd.get('vias_to_remove') or [])}
    a_s = {n: [x for x in l if id(x) not in drop_s]
           for n, l in orig_seg_by_net.items()}
    a_v = {n: [x for x in l if id(x) not in drop_v]
           for n, l in orig_via_by_net.items()}
    for r in rd.get('results') or []:
        for x in r.get('new_segments') or []:
            a_s.setdefault(x.net_id, []).append(x)
        for x in r.get('new_vias') or []:
            a_v.setdefault(x.net_id, []).append(x)
    for x in rd.get('all_swap_segments') or []:
        a_s.setdefault(x.net_id, []).append(x)
    for x in rd.get('all_swap_vias') or []:
        a_v.setdefault(x.net_id, []).append(x)
    return a_s, a_v
