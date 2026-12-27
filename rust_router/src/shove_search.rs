//! The shove stage's cheapest path over its cost raster (py_router/shove_escape.py, _find_path).
//!
//! The graph: node l * n + cell per layer l and cell (n cells a layer), nl * n + cell for a via there. A track step
//! joins the eight neighbours of a layer at the mean of the two cells' cost factors times its length, a via costs
//! half its cost on each side, and the source and target cells hang on their end by END. A cell or via of infinite
//! cost has no edges.
//!
//! EXACT: the answer is the one scipy.sparse.csgraph.dijkstra gives on that graph (undirected, edges in f32, sums in
//! f64). It pops the least distance and of equal ones the highest node, and a node keeps the first predecessor that
//! gave it its distance; so of the neighbours that explain a node's distance the predecessor is the one with the
//! least distance, then the highest number. That rule needs only the final distances, so the search may visit the
//! nodes in any order: here A*, towards the nearest target cell as the crow flies on the raster (no cell costs less
//! than its length), until nothing left in the heap can lie on a path as cheap as the best one.

use numpy::{PyReadonlyArray2, PyReadonlyArray3};
use pyo3::prelude::*;
use rustc_hash::FxHashSet;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

const END: f32 = 1e-4;
const DIAGONAL: f32 = 1e-5; // what a diagonal step costs on top
const NEIGHBOURS: [(i64, i64); 8] = [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (-1, -1), (1, -1), (-1, 1)];

struct Entry {
    f: f64,
    d: f64,
    k: u32,
}
impl PartialEq for Entry {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Entry {
    // reversed: the heap pops the least f, and of equal ones the one furthest along
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.total_cmp(&self.f)
            .then_with(|| self.d.total_cmp(&o.d))
            .then_with(|| self.k.cmp(&o.k))
    }
}

/// The nodes to visit, roughly the least f first: shelves of a width, each a stack, and a heap for what lies past the
/// last shelf. The final distances do not depend on the order, a node reached for less is only visited again.
struct Queue {
    shelves: Vec<Vec<Entry>>,
    at: usize,
    per: f64,
    far: BinaryHeap<Entry>,
}

const SHELVES: usize = 1 << 14;

impl Queue {
    fn new(step: f64) -> Self {
        Queue { shelves: Vec::new(), at: 0, per: 2.0 / step, far: BinaryHeap::new() }
    }
    #[inline(always)]
    fn push(&mut self, e: Entry) {
        let i = ((e.f * self.per) as usize).max(self.at); // (a rounding may put it a hair back)
        if i >= SHELVES {
            self.far.push(e);
            return;
        }
        if i >= self.shelves.len() {
            self.shelves.resize_with(i + 1, Vec::new);
        }
        self.shelves[i].push(e);
    }
    #[inline(always)]
    fn pop(&mut self) -> Option<Entry> {
        while let Some(s) = self.shelves.get_mut(self.at) {
            if let Some(e) = s.pop() {
                return Some(e);
            }
            self.at += 1;
        }
        self.far.pop()
    }
}

struct Raster<'a> {
    t: &'a [f32],
    v: &'a [f32],
    nl: usize,
    ny: usize,
    nx: usize,
    straight: f32,
    diagonal: f32,
    banned: FxHashSet<(u32, u32)>,
    near_ban: Vec<bool>, // nodes a banned step touches; empty without any
}

impl Raster<'_> {
    /// Every edge of node `k`, as (other node, its cell, cost).
    #[inline(always)]
    fn edges<F: FnMut(usize, usize, f32)>(&self, k: usize, mut f: F) {
        let n = self.ny * self.nx;
        let (l, c) = (k / n, k % n);
        let ban = !self.near_ban.is_empty() && self.near_ban[k];
        let open = |o: usize| {
            !(ban && self.near_ban[o] && self.banned.contains(&(k.min(o) as u32, k.max(o) as u32)))
        };
        if l == self.nl {
            let w = self.v[c] / 2.0;
            if w.is_finite() {
                for m in 0..self.nl {
                    let o = m * n + c;
                    if self.t[o].is_finite() && open(o) {
                        f(o, c, w);
                    }
                }
            }
            return;
        }
        let here = self.t[k];
        if !here.is_finite() {
            return;
        }
        let (y, x) = ((c / self.nx) as i64, (c % self.nx) as i64);
        for (i, (dy, dx)) in NEIGHBOURS.iter().enumerate() {
            let (yy, xx) = (y + dy, x + dx);
            if yy < 0 || xx < 0 || yy >= self.ny as i64 || xx >= self.nx as i64 {
                continue;
            }
            let cell = yy as usize * self.nx + xx as usize;
            let o = l * n + cell;
            let sum = here + self.t[o];
            let w = if i < 4 { sum * self.straight } else { sum * self.diagonal + DIAGONAL };
            if w.is_finite() && open(o) {
                f(o, cell, w);
            }
        }
        let w = self.v[c] / 2.0;
        if w.is_finite() && open(self.nl * n + c) {
            f(self.nl * n + c, c, w);
        }
    }

    /// Whether any source meets any target: a flood from both, a ring at a time, until they touch or one is spent.
    fn joined(&self, from: &[u32], to: &[u32]) -> bool {
        let mut seen = vec![0u8; (self.nl + 1) * self.ny * self.nx];
        let mut front = [from.to_vec(), to.to_vec()];
        for (s, cells) in front.iter().enumerate() {
            for &k in cells {
                if seen[k as usize] != 0 && seen[k as usize] != s as u8 + 1 {
                    return true;
                }
                seen[k as usize] = s as u8 + 1;
            }
        }
        loop {
            let s = (front[1].len() < front[0].len()) as usize; // the smaller ring grows
            let mine = s as u8 + 1;
            let mut next = Vec::new();
            let mut met = false;
            for &k in &front[s] {
                self.edges(k as usize, |o, _, _| {
                    if seen[o] == 0 {
                        seen[o] = mine;
                        next.push(o as u32);
                    } else if seen[o] != mine {
                        met = true;
                    }
                });
                if met {
                    return true;
                }
            }
            if next.is_empty() {
                return false;
            }
            front[s] = next;
        }
    }

    /// Per cell the length to the nearest target cell, layers and walls ignored, a hair short.
    fn ahead(&self, to: &[u32], step: f64) -> Vec<f64> {
        let (ny, nx) = (self.ny, self.nx);
        let n = ny * nx;
        let a = step * (1.0 - 1e-5);
        let b = a * std::f64::consts::SQRT_2;
        let mut h = vec![f64::INFINITY; n];
        for &k in to {
            h[k as usize % n] = 0.0;
        }
        for y in 0..ny {
            for x in 0..nx {
                let mut m = h[y * nx + x];
                if x > 0 {
                    m = m.min(h[y * nx + x - 1] + a);
                }
                if y > 0 {
                    let up = (y - 1) * nx + x;
                    m = m.min(h[up] + a);
                    if x > 0 {
                        m = m.min(h[up - 1] + b);
                    }
                    if x + 1 < nx {
                        m = m.min(h[up + 1] + b);
                    }
                }
                h[y * nx + x] = m;
            }
        }
        for y in (0..ny).rev() {
            for x in (0..nx).rev() {
                let mut m = h[y * nx + x];
                if x + 1 < nx {
                    m = m.min(h[y * nx + x + 1] + a);
                }
                if y + 1 < ny {
                    let down = (y + 1) * nx + x;
                    m = m.min(h[down] + a);
                    if x > 0 {
                        m = m.min(h[down - 1] + b);
                    }
                    if x + 1 < nx {
                        m = m.min(h[down + 1] + b);
                    }
                }
                h[y * nx + x] = m;
            }
        }
        h
    }
}

/// The nodes of the cheapest path from the cells `source` to the cells `target` or a via on `land`, ends included,
/// or None. `t` holds the cost factor of each cell per layer (at least 1, or inf), `v` the cost of a via, `banned`
/// the steps (lower node, higher node) the path may not take.
#[pyfunction]
#[pyo3(signature = (t, v, source, target, land, step, banned))]
#[allow(clippy::too_many_arguments)]
pub fn shove_search(
    py: Python<'_>,
    t: PyReadonlyArray3<f32>,
    v: PyReadonlyArray2<f32>,
    source: PyReadonlyArray3<bool>,
    target: PyReadonlyArray3<bool>,
    land: PyReadonlyArray2<bool>,
    step: f64,
    banned: Vec<(u32, u32)>,
) -> PyResult<Option<Vec<u32>>> {
    let (ta, va, sa, da, la) = (t.as_array(), v.as_array(), source.as_array(), target.as_array(), land.as_array());
    let (nl, ny, nx) = ta.dim();
    if va.dim() != (ny, nx) || sa.dim() != (nl, ny, nx) || da.dim() != (nl, ny, nx) || la.dim() != (ny, nx) {
        return Err(pyo3::exceptions::PyValueError::new_err("the rasters differ in shape"));
    }
    let flat = "a raster is not C-contiguous";
    let slice = |ok: Option<&'_ [f32]>| ok.is_some();
    if !slice(ta.as_slice()) || !slice(va.as_slice()) {
        return Err(pyo3::exceptions::PyValueError::new_err(flat));
    }
    let (ts, vs) = (ta.as_slice().unwrap(), va.as_slice().unwrap());
    let n = ny * nx;
    let ids = |on: Vec<bool>, base: usize| -> Vec<u32> {
        on.iter().enumerate().filter(|(_, &b)| b).map(|(k, _)| (k + base) as u32).collect()
    };
    let from = ids(sa.iter().copied().collect(), 0);
    let mut to = ids(da.iter().copied().collect(), 0);
    let first_via = nl * n;
    to.extend(ids(la.iter().copied().collect(), first_via));
    Ok(py.detach(|| {
        let mut near_ban = Vec::new();
        if !banned.is_empty() {
            near_ban = vec![false; (nl + 1) * n];
            for &(a, b) in &banned {
                near_ban[a as usize] = true;
                near_ban[b as usize] = true;
            }
        }
        let r = Raster {
            t: ts,
            v: vs,
            nl,
            ny,
            nx,
            straight: (step / 2.0) as f32,
            diagonal: (step * 2.0f64.sqrt() / 2.0) as f32,
            banned: banned.into_iter().collect(),
            near_ban,
        };
        search(&r, &from, &to, step)
    }))
}

fn search(r: &Raster, from: &[u32], to: &[u32], step: f64) -> Option<Vec<u32>> {
    let n = r.ny * r.nx;
    let first_via = r.nl * n;
    if from.is_empty() || to.is_empty() || !r.joined(from, to) {
        return None;
    }
    let h = r.ahead(to, step);
    let mut d = vec![f64::INFINITY; (r.nl + 1) * n];
    // what the last step onto the target costs, per target node (0: no target)
    let mut last = vec![0f32; (r.nl + 1) * n];
    for &k in to {
        let k = k as usize;
        last[k] = if k < first_via { END } else { r.v[k - first_via] / 2.0 + END };
    }
    let mut open = Queue::new(step);
    for &k in from {
        let g = END as f64;
        d[k as usize] = g;
        open.push(Entry { f: g + h[k as usize % n], d: g, k });
    }
    let mut best = f64::INFINITY;
    while let Some(e) = open.pop() {
        if e.f > best * (1.0 + 1e-9) {
            continue; // (the entries of a shelf come in no order)
        }
        let k = e.k as usize;
        if d[k] < e.d {
            continue;
        }
        if last[k] > 0.0 {
            best = best.min(e.d + last[k] as f64);
        }
        r.edges(k, |o, cell, w| {
            let g = e.d + w as f64;
            if g < d[o] {
                d[o] = g;
                let f = g + h[cell];
                if f <= best * (1.0 + 1e-9) {
                    open.push(Entry { f, d: g, k: o as u32 });
                }
            }
        });
    }
    if !best.is_finite() {
        return None;
    }
    // back from the target: of the nodes that explain a distance the least far, then the highest
    let pick = |a: Option<usize>, o: usize| match a {
        Some(p) if (d[p], std::cmp::Reverse(p)) <= (d[o], std::cmp::Reverse(o)) => Some(p),
        _ => Some(o),
    };
    let mut at = to
        .iter()
        .map(|&k| k as usize)
        .filter(|&k| d[k] + last[k] as f64 == best)
        .fold(None, pick)?;
    let mut nodes = vec![at as u32];
    loop {
        // the source itself explains a source cell first: its distance is 0
        let mut prev = None;
        r.edges(at, |o, _, w| {
            if d[o] + w as f64 == d[at] {
                prev = pick(prev, o);
            }
        });
        if d[at] == END as f64 && prev.is_none() {
            break;
        }
        at = prev?;
        nodes.push(at as u32);
    }
    nodes.reverse();
    Some(nodes)
}
