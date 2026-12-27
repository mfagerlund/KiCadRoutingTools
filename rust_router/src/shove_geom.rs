//! Geometry of the shove stage (py_router/shove_escape.py): distances between copper, the costs items lay on the
//! search raster, and the connected groups of a net.
//!
//! EXACT: every function gives the number the Python it stands in for gives, to the bit, so a board comes out the
//! same. Hence two lengths of a vector: `length` is Python's math.hypot, `f64::hypot` is numpy's.

use numpy::ndarray::{ArrayViewMut2, ArrayViewMut3, Axis};
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray2, PyReadwriteArray2, PyReadwriteArray3};
use pyo3::prelude::*;
use std::sync::Mutex;

type Quad = (f64, f64, f64, f64);

/// math.hypot: the root of the sum of squares, corrected by what the rounding lost.
#[inline]
fn length(x: f64, y: f64) -> f64 {
    let (x, y) = (x.abs(), y.abs());
    let (a, b) = if x < y { (y, x) } else { (x, y) };
    if b == 0.0 {
        return a;
    }
    let (p, q) = (a * a, b * b);
    let (pe, qe) = (a.mul_add(a, -p), b.mul_add(b, -q));
    let s = p + q;
    let se = q - (s - p);
    let h = s.sqrt();
    let hh = h * h;
    let he = h.mul_add(h, -hh);
    h + ((s - hh) + (se + pe + qe - he)) / (2.0 * h)
}

#[inline]
fn point_seg(px: f64, py: f64, b: Quad) -> f64 {
    let (x1, y1, x2, y2) = b;
    let (dx, dy) = (x2 - x1, y2 - y1);
    let d2 = dx * dx + dy * dy;
    let t = if d2 == 0.0 { 0.0 } else { (((px - x1) * dx + (py - y1) * dy) / d2).min(1.0).max(0.0) };
    length(px - x1 - t * dx, py - y1 - t * dy)
}

#[inline]
fn segments(a: Quad, b: Quad) -> f64 {
    let side = |px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64| (qx - px) * (ry - py) - (qy - py) * (rx - px);
    let (s1, s2) = (side(a.0, a.1, a.2, a.3, b.0, b.1), side(a.0, a.1, a.2, a.3, b.2, b.3));
    let (s3, s4) = (side(b.0, b.1, b.2, b.3, a.0, a.1), side(b.0, b.1, b.2, b.3, a.2, a.3));
    if s1 * s2 < 0.0 && s3 * s4 < 0.0 {
        return 0.0;
    }
    point_seg(a.0, a.1, b).min(point_seg(a.2, a.3, b)).min(point_seg(b.0, b.1, a)).min(point_seg(b.2, b.3, a))
}

/// Distance from a point to a segment (x1, y1, x2, y2).
#[pyfunction]
pub fn shove_pt_seg(px: f64, py: f64, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    point_seg(px, py, (x1, y1, x2, y2))
}

/// Distance between two segments (x1, y1, x2, y2).
#[pyfunction]
pub fn shove_seg_seg(a: Quad, b: Quad) -> f64 {
    segments(a, b)
}

/// The window's raster: cell i lies at x0 + step * i.
#[derive(Clone, Copy)]
struct Win {
    x0: f64,
    y0: f64,
    step: f64,
    nx: usize,
    ny: usize,
}

impl Win {
    /// (first row, end row, first column, end column) of the cells in the box (_Win.slab).
    fn slab(&self, b: Quad) -> Option<(usize, usize, usize, usize)> {
        let lo = |v: f64, o: f64| ((v - o) / self.step - 1e-9).ceil().max(0.0) as usize;
        let hi = |v: f64, o: f64, n: usize| (((v - o) / self.step + 1e-9).floor() + 1.0).max(0.0).min(n as f64) as usize;
        let (i0, i1) = (lo(b.0, self.x0), hi(b.2, self.x0, self.nx));
        let (j0, j1) = (lo(b.1, self.y0), hi(b.3, self.y0, self.ny));
        (i0 < i1 && j0 < j1).then_some((j0, j1, i0, i1))
    }
    #[inline(always)]
    fn x(&self, i: usize) -> f64 {
        self.x0 + self.step * i as f64
    }
    #[inline(always)]
    fn y(&self, j: usize) -> f64 {
        self.y0 + self.step * j as f64
    }
}

/// From the cell at (x, y) to a segment, as the two legs of the distance.
#[inline(always)]
fn legs(x: f64, y: f64, b: Quad) -> (f64, f64) {
    let (dx, dy) = (b.2 - b.0, b.3 - b.1);
    let d2 = dx * dx + dy * dy;
    if d2 == 0.0 {
        return (x - b.0, y - b.1);
    }
    let t = (((x - b.0) * dx + (y - b.1) * dy) / d2).max(0.0).min(1.0);
    (x - b.0 - t * dx, y - b.1 - t * dy)
}

/// The copper of a pad or area: closed outlines.
#[pyclass(frozen)]
pub struct ShovePolys {
    polys: Vec<Vec<(f64, f64)>>,
}

impl ShovePolys {
    fn edges(poly: &[(f64, f64)]) -> impl Iterator<Item = Quad> + '_ {
        (0..poly.len()).map(move |i| {
            let q = poly[(i + 1) % poly.len()];
            (poly[i].0, poly[i].1, q.0, q.1)
        })
    }

    fn within(poly: &[(f64, f64)], x: f64, y: f64) -> bool {
        let mut hit = false;
        let mut j = poly.len().wrapping_sub(1);
        for i in 0..poly.len() {
            let ((xi, yi), (xj, yj)) = (poly[i], poly[j]);
            if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
                hit = !hit;
            }
            j = i;
        }
        hit
    }

    fn from_seg(&self, s: Quad) -> f64 {
        let mut best = f64::INFINITY;
        for poly in &self.polys {
            if poly.len() > 2 && Self::within(poly, s.0, s.1) {
                return 0.0;
            }
            for e in Self::edges(poly) {
                best = best.min(segments(s, e));
                if best == 0.0 {
                    return 0.0;
                }
            }
        }
        best
    }

    /// Distance of the slab's cells from the copper, row by row; cells further than `far` may be given as infinite.
    fn cells(&self, w: &Win, s: (usize, usize, usize, usize), far: f64) -> Vec<f64> {
        let (j0, j1, i0, i1) = s;
        let nx = i1 - i0;
        let mut best = vec![f64::INFINITY; (j1 - j0) * nx];
        let mut near = vec![if far.is_finite() { far * far * (1.0 + 1e-9) + 1e-12 } else { f64::INFINITY }; best.len()];
        for poly in &self.polys {
            for e in Self::edges(poly) {
                for j in j0..j1 {
                    let y = w.y(j);
                    for i in i0..i1 {
                        let c = (j - j0) * nx + i - i0;
                        let (a, b) = legs(w.x(i), y, e);
                        let q = a * a + b * b;
                        // (squares only sort out the edges that cannot be the nearest)
                        if q <= near[c] {
                            best[c] = best[c].min(a.hypot(b));
                            near[c] = near[c].min(q * (1.0 + 1e-12));
                        }
                    }
                }
            }
            if poly.len() > 2 {
                for j in j0..j1 {
                    let y = w.y(j);
                    let row = &mut best[(j - j0) * nx..(j - j0 + 1) * nx];
                    let xc: Vec<f64> = Self::edges(poly)
                        .filter(|e| (e.1 > y) != (e.3 > y))
                        .map(|e| (e.2 - e.0) * (y - e.1) / (e.3 - e.1) + e.0)
                        .collect();
                    if xc.is_empty() {
                        continue;
                    }
                    for (i, d) in row.iter_mut().enumerate() {
                        let x = w.x(i + i0);
                        if xc.iter().filter(|&&c| c <= x).count() % 2 == 1 {
                            *d = 0.0;
                        }
                    }
                }
            }
        }
        best
    }
}

#[pymethods]
impl ShovePolys {
    #[new]
    fn new(polys: Vec<Vec<(f64, f64)>>) -> Self {
        ShovePolys { polys }
    }

    /// Distance from the segment (x1, y1, x2, y2); 0 where it starts inside or meets an edge.
    fn seg(&self, s: Quad) -> f64 {
        self.from_seg(s)
    }

    /// Whether any of the points lies inside the outlines (each on its own, even-odd).
    fn holds(&self, pts: Vec<(f64, f64)>) -> bool {
        pts.iter().any(|&(x, y)| self.polys.iter().any(|p| Self::within(p, x, y)))
    }

    /// Distances of the window's rows j0..j1 and columns i0..i1.
    #[pyo3(signature = (x0, y0, step, j0, j1, i0, i1))]
    #[allow(clippy::too_many_arguments)]
    fn raster<'py>(
        &self, py: Python<'py>, x0: f64, y0: f64, step: f64, j0: usize, j1: usize, i0: usize, i1: usize,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let w = Win { x0, y0, step, nx: i1, ny: j1 };
        let d = py.detach(|| self.cells(&w, (j0, j1, i0, i1), f64::INFINITY));
        let a = numpy::ndarray::Array2::from_shape_vec((j1 - j0, i1 - i0), d)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
        Ok(a.into_pyarray(py))
    }
}

/// What an item does to the cells nearer than `under`: kind 0 shuts them, 1 adds `amount`, 2 adds `amount` times the
/// share of `under` they fall short by. `layer` counts the copper layers, then the vias' own raster.
struct Op {
    layer: usize,
    under: f64,
    kind: u8,
    amount: f64,
}

fn lay(t: &mut ArrayViewMut3<f32>, v: &mut ArrayViewMut2<f32>, ops: &[Op], j: usize, i: usize, d: f64) {
    let nl = t.dim().0;
    for o in ops {
        if d < o.under {
            let c = if o.layer < nl { &mut t[(o.layer, j, i)] } else { &mut v[(j, i)] };
            match o.kind {
                0 => *c = f32::INFINITY,
                1 => *c += o.amount as f32,
                _ => *c += (o.amount * (o.under - d) / o.under) as f32,
            }
        }
    }
}

/// An item to lay: its segment (or its copper's box), what the distance is shortened by, how far it reaches, the
/// cells of its box, its ops and its copper.
struct Laid<'a> {
    seg: Quad,
    less: f64,
    slack: f64,
    far: f64,
    slab: (usize, usize, usize, usize),
    ops: &'a [Op],
    polys: Option<&'a ShovePolys>,
}

/// Lay the items, in order, on the rows from `top` on that `t` and `v` hold. No row reads another, so the rasters
/// come out the same however they are cut into bands.
fn lay_rows(w: &Win, items: &[Laid], top: usize, t: &mut ArrayViewMut3<f32>, v: &mut ArrayViewMut2<f32>) {
    let (nl, rows, _) = t.dim();
    for it in items {
        let (j0, j1, i0, i1) = (it.slab.0.max(top), it.slab.1.min(top + rows), it.slab.2, it.slab.3);
        if j0 >= j1 {
            continue;
        }
        if let Some(p) = it.polys {
            let d = p.cells(w, (j0, j1, i0, i1), it.far);
            for (c, d) in d.into_iter().enumerate() {
                if d < f64::INFINITY {
                    let (j, i) = (j0 + c / (i1 - i0), i0 + c % (i1 - i0));
                    lay(t, v, it.ops, j - top, i, d - it.less - it.slack);
                }
            }
            continue;
        }
        let near = it.far * it.far * (1.0 + 1e-9) + 1e-12;
        for j in j0..j1 {
            let y = w.y(j);
            for i in i0..i1 {
                let (a, b) = legs(w.x(i), y, it.seg);
                if a * a + b * b > near {
                    continue;
                }
                // (a cell shut on every layer the item touches stays as it is)
                let open = |o: &Op| if o.layer < nl { t[(o.layer, j - top, i)] } else { v[(j - top, i)] } < f32::INFINITY;
                if it.ops.iter().any(open) {
                    lay(t, v, it.ops, j - top, i, a.hypot(b) - it.less - it.slack);
                }
            }
        }
    }
}

/// Fewest cells to look at that are worth another thread, and the bands of rows per thread.
const CELLS_A_THREAD: usize = 60_000;
const BANDS: usize = 4;

/// Lay the items on the rasters `t` (layer, y, x) and `v` (y, x), in order. `items`: rows (x1, y1, x2, y2, reach,
/// less, slack), the reach of the box looked at and what the distance is shortened by; `ops`: rows (item, layer,
/// under, kind, amount), by item. An item with copper in `polys` is that copper, its row's segment its box. The work
/// is shared by up to `threads` threads; the rasters are the same for any number.
#[pyfunction]
#[pyo3(signature = (t, v, x0, y0, step, items, ops, polys=None, threads=1))]
#[allow(clippy::too_many_arguments)]
pub fn shove_stamp(
    py: Python<'_>,
    mut t: PyReadwriteArray3<f32>,
    mut v: PyReadwriteArray2<f32>,
    x0: f64,
    y0: f64,
    step: f64,
    items: PyReadonlyArray2<f64>,
    ops: PyReadonlyArray2<f64>,
    polys: Option<Vec<Option<Py<ShovePolys>>>>,
    threads: usize,
) -> PyResult<()> {
    let bad = |m: &str| Err(pyo3::exceptions::PyValueError::new_err(m.to_string()));
    let (mut t, mut v) = (t.as_array_mut(), v.as_array_mut());
    let (items, ops) = (items.as_array(), ops.as_array());
    let (nl, ny, nx) = t.dim();
    if v.dim() != (ny, nx) || items.ncols() != 7 || ops.ncols() != 5 {
        return bad("the rasters or tables differ in shape");
    }
    if polys.as_ref().is_some_and(|p| p.len() != items.nrows()) {
        return bad("one copper per item");
    }
    let mut of: Vec<Vec<Op>> = (0..items.nrows()).map(|_| Vec::new()).collect();
    for o in ops.rows() {
        if o[0] < 0.0 || o[0] as usize >= of.len() || o[1] < 0.0 || o[1] as usize > nl {
            return bad("an op names no item or layer");
        }
        of[o[0] as usize].push(Op { layer: o[1] as usize, under: o[2], kind: o[3] as u8, amount: o[4] });
    }
    let w = Win { x0, y0, step, nx, ny };
    let mut laid = Vec::with_capacity(of.len());
    let mut cells = 0;
    for (k, r) in items.rows().into_iter().enumerate() {
        let (seg, m, less, slack) = ((r[0], r[1], r[2], r[3]), r[4], r[5], r[6]);
        let b = (seg.0.min(seg.2) - m, seg.1.min(seg.3) - m, seg.0.max(seg.2) + m, seg.1.max(seg.3) + m);
        let far = of[k].iter().fold(f64::NEG_INFINITY, |a, o| a.max(o.under)) + less + slack;
        if let Some(slab) = w.slab(b).filter(|_| far > 0.0) {
            cells += (slab.1 - slab.0) * (slab.3 - slab.2);
            let polys = polys.as_ref().and_then(|p| p[k].as_ref()).map(|p| p.get());
            laid.push(Laid { seg, less, slack, far, slab, ops: &of[k], polys });
        }
    }
    let crew = threads.min(1 + cells / CELLS_A_THREAD).min(ny.max(1));
    py.detach(|| {
        if crew < 2 {
            return lay_rows(&w, &laid, 0, &mut t, &mut v);
        }
        let rows = ny.div_ceil(crew * BANDS);
        let bands = t.axis_chunks_iter_mut(Axis(1), rows).zip(v.axis_chunks_iter_mut(Axis(0), rows)).enumerate();
        let bands = Mutex::new(bands);
        let serve = || loop {
            let band = bands.lock().unwrap().next();
            match band {
                Some((k, (mut t, mut v))) => lay_rows(&w, &laid, k * rows, &mut t, &mut v),
                None => break,
            }
        };
        std::thread::scope(|s| {
            for _ in 1..crew {
                s.spawn(serve);
            }
            serve();
        });
    });
    Ok(())
}

enum Item {
    Seg(Quad, f64, u64),
    Via(f64, f64, f64),
    Pad(Py<ShovePolys>, f64, u64),
}

fn touch(a: &Item, b: &Item, eps: f64) -> bool {
    match (a, b) {
        (Item::Seg(s, w, l), Item::Seg(q, x, m)) => l == m && segments(*s, *q) < (w + x) / 2.0 - eps,
        (Item::Seg(s, w, _), Item::Via(x, y, z)) => point_seg(*x, *y, *s) < (w + z) / 2.0 - eps,
        (Item::Seg(s, w, l), Item::Pad(p, r, m)) => l & m != 0 && p.get().from_seg(*s) - r < w / 2.0 - eps,
        (Item::Via(x, y, z), Item::Via(a, b, c)) => length(x - a, y - b) < (z + c) / 2.0 - eps,
        (Item::Via(x, y, z), Item::Pad(p, r, _)) => p.get().from_seg((*x, *y, *x, *y)) - r < z / 2.0 - eps,
        (Item::Pad(p, r, l), Item::Pad(q, s, m)) => {
            l & m != 0
                && p.get().polys.iter().flat_map(|o| ShovePolys::edges(o)).map(|e| q.get().from_seg(e)).fold(f64::INFINITY, f64::min)
                    - r
                    - s
                    < eps
        }
        _ => touch(b, a, eps),
    }
}

/// The group of each item of a net, segments (x1, y1, x2, y2, width, layer), then vias (x, y, size), then pads
/// (copper, grown by, layers as bits, box): items are in one group when their copper joins them. The groups are
/// numbered in the order of their first items.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn shove_groups(
    py: Python<'_>,
    segs: Vec<(f64, f64, f64, f64, f64, u32)>,
    vias: Vec<(f64, f64, f64)>,
    pads: Vec<(Py<ShovePolys>, f64, u64, Quad)>,
    eps: f64,
) -> Vec<usize> {
    let mut items = Vec::new();
    let mut boxes: Vec<Quad> = Vec::new();
    for (x1, y1, x2, y2, w, l) in segs {
        let h = w / 2.0;
        boxes.push((x1.min(x2) - h, y1.min(y2) - h, x1.max(x2) + h, y1.max(y2) + h));
        items.push(Item::Seg((x1, y1, x2, y2), w, 1u64 << l));
    }
    for (x, y, z) in vias {
        let h = z / 2.0;
        boxes.push((x - h, y - h, x + h, y + h));
        items.push(Item::Via(x, y, z));
    }
    for (p, r, l, b) in pads {
        boxes.push(b);
        items.push(Item::Pad(p, r, l));
    }
    py.detach(|| {
        fn top(root: &mut [usize], mut i: usize) -> usize {
            while root[i] != i {
                root[i] = root[root[i]];
                i = root[i];
            }
            i
        }
        let n = items.len();
        let mut root: Vec<usize> = (0..n).collect();
        for i in 0..n {
            let b = boxes[i];
            for j in i + 1..n {
                let c = boxes[j];
                if c.0 <= b.2 && c.2 >= b.0 && c.1 <= b.3 && c.3 >= b.1 {
                    let (p, q) = (top(&mut root, i), top(&mut root, j));
                    if p != q && touch(&items[i], &items[j], eps) {
                        root[p.max(q)] = p.min(q);
                    }
                }
            }
        }
        let mut name = vec![usize::MAX; n];
        let mut next = 0;
        (0..n)
            .map(|i| {
                let r = top(&mut root, i);
                if name[r] == usize::MAX {
                    name[r] = next;
                    next += 1;
                }
                name[r]
            })
            .collect()
    })
}
