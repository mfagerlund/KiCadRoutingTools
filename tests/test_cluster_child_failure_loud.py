"""A KiCad cluster child that fails (crash, launch failure, no output) must
say so: the caller then falls back to kicad-cli's run-dependent anchors, so a
silent None would hide the very nondeterminism the cluster source removes.
The failure is not memoised either: the next call asks KiCad again."""
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

import kicad_exact_fill  # noqa: E402
import kicad_oracle  # noqa: E402


def _run(stdout, rc, capsys):
    calls = []

    def fake_child(argv, **kw):
        calls.append(argv)
        return subprocess.CompletedProcess(argv, rc, stdout=stdout, stderr='boom')

    saved = (kicad_oracle.run_kicad_child, kicad_exact_fill.find_kicad_python)
    kicad_oracle.run_kicad_child = fake_child
    kicad_exact_fill.find_kicad_python = lambda: sys.executable
    fd, path = tempfile.mkstemp(suffix='.kicad_pcb')
    try:
        with os.fdopen(fd, 'w') as f:
            f.write('(kicad_pcb (version 20240108) (generator test))\n')
        kicad_oracle._CLUSTERS_MEMO.clear()
        first = kicad_oracle.kicad_net_clusters(path, {'GND'})
        second = kicad_oracle.kicad_net_clusters(path, {'GND'})
    finally:
        kicad_oracle.run_kicad_child, kicad_exact_fill.find_kicad_python = saved
        os.unlink(path)
    return first, second, calls, capsys.readouterr().out


def test_launch_failure_is_loud_and_not_memoised(capsys):
    first, second, calls, out = _run('', 0xC0000142, capsys)
    assert first is None and second is None
    assert len(calls) == 2, 'failure memoised: the second call never asked KiCad'
    assert 'WARNING KiCad cluster child failed' in out
    assert 'rc=3221225794' in out


def test_child_without_answer_is_loud(capsys):
    first, _second, _calls, out = _run('CLUSTERS_FAIL LoadBoard returned None', 3, capsys)
    assert first is None
    assert 'WARNING KiCad cluster child failed' in out
    assert 'CLUSTERS_FAIL' in out


def test_good_answer_is_quiet_and_memoised(capsys):
    first, second, calls, out = _run('CLUSTERS_JSON {"GND": [[[1, 2, "F.Cu", "pad"]]]}', 0, capsys)
    assert first == {'GND': [[(1, 2, 'F.Cu', 'pad')]]} and second == first
    assert len(calls) == 1
    assert 'WARNING' not in out
