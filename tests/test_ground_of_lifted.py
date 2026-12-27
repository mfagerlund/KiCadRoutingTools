"""The ground of lifted copper (net_rescue._ground), worked in the box its cells
lie in, is the ground the whole window gives: the cells marked one by one, the
margin and the rim taken over the window with scipy."""
import os
import sys

import numpy as np
from scipy import ndimage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
from net_rescue import _ground  # noqa: E402


def whole_window(runs, shape, margin, rim):
    near = np.zeros(shape, dtype=bool)
    for x, a, b in runs.tolist():
        a, b = max(a, 0), min(b, shape[1] - 1)
        if 0 <= x < shape[0] and a <= b:
            near[x, a:b + 1] = True
    if margin > 0 and near.any():
        near = ndimage.distance_transform_edt(~near) <= margin
    if rim and near.any():
        near &= ~ndimage.binary_erosion(near, np.ones((3, 3), dtype=bool), border_value=1)
    return near


def test_same_ground():
    rng = np.random.default_rng(7)
    seen = {'none': 0, 'edge': 0, 'inside': 0, 'full': 0}
    for step in range(3000):
        shape = tuple(int(v) for v in rng.integers(1, 40, 2))
        n = int(rng.integers(0, 25))
        cx, cy = rng.integers(-8, shape[0] + 8), rng.integers(-8, shape[1] + 8)
        x = cx + rng.integers(-5, 6, n)
        lo = cy + rng.integers(-5, 6, n)
        runs = np.column_stack([x, lo, lo + rng.integers(-1, 12, n)]).astype(np.int64)
        if step % 50 == 0:                      # the whole window taken
            runs = np.array([[i, -3, shape[1] + 3] for i in range(-1, shape[0] + 1)])
            seen['full'] += 1
        margin = float(rng.choice([0.0, 0.4, 1.0, 1.5, 3.7]))
        rim = bool(step % 2)
        want = whole_window(runs, shape, margin, rim)
        got, box = np.zeros(shape, dtype=bool), _ground(runs, shape, margin, rim)
        if box is None:
            seen['none'] += 1
        else:
            x0, y0, mask = box
            got[x0:x0 + mask.shape[0], y0:y0 + mask.shape[1]] = mask
            seen['edge' if 0 in (x0, y0) else 'inside'] += 1
        assert (got == want).all(), (step, shape, margin, rim)
    assert min(seen.values()) >= 50, seen


if __name__ == '__main__':
    test_same_ground()
    print('PASS test_same_ground')
