"""kicad-cli names a run-dependent member item as each unconnected link's
anchor (threaded connectivity). The #648 source union must hand the repair
passes the same links for the same clusters, whatever anchors, order or
point order kicad-cli and pcbnew produced."""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

from kicad_oracle import cli_links_from_clusters  # noqa: E402

# Three clusters of net N: A (pad + track), B (track pair), C (via + track).
A = [(10.0, 10.0, 'F.Cu'), (12.0, 10.0, 'F.Cu'), (14.0, 10.0, 'F.Cu')]
B = [(14.5, 10.0, 'F.Cu'), (20.0, 10.0, 'F.Cu')]
C = [(20.0, 14.0, None), (20.0, 18.0, 'B.Cu')]
# A cluster of another net that the cli does not report must be ignored.
OTHER = {'M': [[(0.0, 0.0, 'F.Cu')], [(1.0, 0.0, 'F.Cu')]]}

# Two anchor variants kicad-cli produced for the same opens on one file:
# A-B named at different member items, B-C once via a zone outline vertex.
CLI_RUN1 = [('N', (14.0, 10.0, None, 'track'), (14.5, 10.0, None, 'track')),
            ('N', (20.0, 10.0, None, 'track'), (20.0, 14.0, None, 'via'))]
CLI_RUN2 = [('N', (55.0, 3.0, None, 'zone'), (20.0, 18.0, None, 'track')),
            ('N', (12.0, 10.0, None, 'track'), (20.0, 10.0, None, 'track'))]


def _clusters(seed):
    rnd = random.Random(seed)
    cl = [list(c) for c in (A, B, C)]
    for c in cl:
        rnd.shuffle(c)
    rnd.shuffle(cl)
    out = {'N': cl}
    out.update(OTHER)
    return out


def test_same_clusters_give_same_links():
    want = cli_links_from_clusters(CLI_RUN1, _clusters(0))
    for seed in range(1, 12):
        for cli in (CLI_RUN1, CLI_RUN2, list(reversed(CLI_RUN2))):
            assert cli_links_from_clusters(cli, _clusters(seed)) == want


def test_links_span_clusters_at_nearest_approach():
    links = cli_links_from_clusters(CLI_RUN2, _clusters(3))
    assert [l[0] for l in links] == ['N', 'N']
    pairs = {frozenset([l[1][:2], l[2][:2]]) for l in links}
    assert pairs == {frozenset([(14.0, 10.0), (14.5, 10.0)]),
                     frozenset([(20.0, 10.0), (20.0, 14.0)])}
    via_end = [e for l in links for e in l[1:] if e[:2] == (20.0, 14.0)][0]
    assert via_end[2] is None and via_end[3] == 'via'


def test_uncovered_net_keeps_cli_links():
    assert cli_links_from_clusters(CLI_RUN1, {}) == CLI_RUN1
    assert cli_links_from_clusters(CLI_RUN1, None) == CLI_RUN1


if __name__ == '__main__':
    _fails = 0
    for _name, _fn in sorted(globals().items()):
        if _name.startswith('test_') and callable(_fn):
            try:
                _fn()
                print(f'PASS: {_name}')
            except AssertionError as e:
                _fails += 1
                print(f'FAIL: {_name} {e}')
    print('ALL PASS' if not _fails else f'FAIL: {_fails}')
    sys.exit(1 if _fails else 0)
