//! The search of the routes planned together (py_router/plan_together.py, plan_routes -> search_leg).
//!
//! One net's way over the board's cells, layer by layer, from any cell of its own copper to any cell of the pads it
//! has yet to reach: eight moves a layer (a diagonal only between two cells free to the net), each paying its length
//! times its layer's cost, times (1 + the cell's history), times (1 + PF x the other nets' ways standing on the
//! cell); a change of layer where a via fits, paying the via's cost times (1 + the site's history) times (1 + PF x
//! the other ways within the via's reach). The estimate to go is the octile distance to the nearest pad.
//!
//! EXACT: every cost is formed from the same operations in the same order as the Python, so the same doubles; what is
//! taken out next is the least (estimate, cost, cell) as Python's heapq gives it, so the same cells are expanded in
//! the same order and the same way comes back.
//!
//! `plain` is that search as written. `quick` is what runs: the same cells in the same order, with what it reads and
//! writes laid out for speed, some three times as fast.
//! - THE GROUND is read a tile at a time, when the search first comes to it: one byte a cell says whether the net may
//!   enter it, whether it is free or the net's own, and whether it has a price of its own. Four tables of the board
//!   are read once a cell in place of eight times, and only where the search goes.
//! - A CELL is reached by adding a step to its number, never by dividing the board's number back, and THE ESTIMATE to
//!   go is worked out once a cell, not once a push.
//! - THE QUEUE stands in bands of the estimate: a later band waits unsorted, two numbers an entry; when its turn comes
//!   what is out of date is dropped and the rest sorted, and what is pushed into the band being worked on stands in a
//!   small heap beside it. A band holds every entry of its estimates, so the least of the two is the least of all.
//! - WHAT CANNOT GAIN IS NOT ASKED: the neighbours the cell before has reached at no more cost, and a via at a place
//!   already left by one from another layer at no more cost.
//! WHERE A BEST WAY CAN LIE AT ALL is found before that (`swept`, plan_sweep.rs): the costs alone, in single precision, need no order and
//! are swept a tile at a time. `quick` then enters only the cells within that precision of a best way, which hold every way it could
//! have come back with. No way there is no way at all, and `quick` is not asked.
//! It keeps its tables from one search to the next. What it does not take on -- a pad outside the search's box, a board
//! open to its very rim, a price below nothing, via offsets -- `plain` does; what `swept` does not (a price below open ground's, no AVX2), `quick` does alone.

use numpy::PyReadonlyArray1;
use pyo3::prelude::*;
use crate::plan_sweep::{able, slanted, turn, Cells, Places, CAP, INF, P, T};
use rustc_hash::{FxHashMap, FxHashSet};
use std::cell::RefCell;
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;
use std::sync::atomic::Ordering::{AcqRel, Acquire, Relaxed, Release};
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU64, AtomicUsize};

#[derive(Clone, Copy)]
struct Entry {
    f: f64,
    g: f64,
    u: i64,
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
    // reversed: BinaryHeap is a max-heap, the search pops the least (f, g, cell) as Python's heapq does
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.partial_cmp(&self.f)
            .unwrap_or(Ordering::Equal)
            .then_with(|| o.g.partial_cmp(&self.g).unwrap_or(Ordering::Equal))
            .then_with(|| o.u.cmp(&self.u))
    }
}

/// THE COSTS FOUND SO FAR and each cell's way in (the search's `g` and `par`): arrays over a box of the board -- the
/// window and the cells beside it, every layer -- and a map for any cell outside it. A cell outside the window's box
/// and not beside it is never stepped to (every step lands on a cell inside the window, `inz`), so outside the box
/// stand only sources and the vias they change layer by.
struct Costs {
    i0: i64,
    j0: i64,
    bw: i64,
    bh: i64,
    m: i64,
    n: i64,
    w: i64,
    g: Vec<f64>,
    // (0: no cost yet; u32::MAX: a source, no way in; else the box index of the cell it came from, plus one)
    from: Vec<u32>,
    far: FxHashMap<i64, (f64, i64)>,
}

impl Costs {
    fn new(win: Option<(i64, i64, i64, i64)>, w: i64, n: i64, nl: i64) -> Costs {
        let hgt = n / w;
        let (wi0, wj0, wi1, wj1) = win.unwrap_or((0, 0, w - 1, hgt - 1));
        let (i0, j0) = ((wi0 - 1).max(0), (wj0 - 1).max(0));
        let (i1, j1) = ((wi1 + 1).min(w - 1), (wj1 + 1).min(hgt - 1));
        let (bw, bh) = ((i1 - i0 + 1).max(0), (j1 - j0 + 1).max(0));
        let m = bw * bh;
        let cells = (m * nl) as usize;
        Costs { i0, j0, bw, bh, m, n, w, g: vec![0.0; cells], from: vec![0; cells], far: FxHashMap::default() }
    }

    #[inline]
    fn at(&self, u: i64) -> Option<usize> {
        let (li, idx) = (u / self.n, u % self.n);
        let (j, i) = (idx / self.w - self.j0, idx % self.w - self.i0);
        if i < 0 || j < 0 || i >= self.bw || j >= self.bh {
            return None;
        }
        Some((li * self.m + j * self.bw + i) as usize)
    }

    #[inline]
    fn cell(&self, k: usize) -> i64 {
        let k = k as i64;
        let (li, r) = (k / self.m, k % self.m);
        li * self.n + (r / self.bw + self.j0) * self.w + (r % self.bw + self.i0)
    }

    #[inline]
    fn g(&self, u: i64) -> f64 {
        match self.at(u) {
            Some(k) if self.from[k] != 0 => self.g[k],
            Some(_) => f64::INFINITY,
            None => self.far.get(&u).map_or(f64::INFINITY, |e| e.0),
        }
    }

    #[inline]
    fn set(&mut self, u: i64, gv: f64, p: Option<i64>) {
        match self.at(u) {
            Some(k) => {
                self.g[k] = gv;
                self.from[k] = match p.map(|q| self.at(q)) {
                    None => u32::MAX,
                    Some(Some(kq)) => kq as u32 + 1,
                    // (a way in from a cell outside the box: kept in the map, as that cell is)
                    Some(None) => {
                        self.far.insert(u, (gv, p.unwrap()));
                        u32::MAX - 1
                    }
                };
            }
            None => {
                self.far.insert(u, (gv, p.unwrap_or(-1)));
            }
        }
    }

    #[inline]
    fn par(&self, u: i64) -> Option<i64> {
        match self.at(u) {
            Some(k) => match self.from[k] {
                0 | u32::MAX => None,
                f if f == u32::MAX - 1 => self.far.get(&u).map(|e| e.1),
                f => Some(self.cell(f as usize - 1)),
            },
            None => self.far.get(&u).and_then(|e| if e.1 < 0 { None } else { Some(e.1) }),
        }
    }
}

/// WHAT A SEARCH IS ASKED: plan_search's arguments.
struct Ask<'a> {
    own: &'a [i32],
    vown: &'a [i32],
    used: &'a [i32],
    vused: &'a [i32],
    hist: &'a [f64],
    vhist: &'a [f64],
    inz: &'a [u8],
    lc: &'a [f64],
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: &'a [i64],
    targets: &'a [i64],
    txy: &'a [(i64, i64)],
    win: (i64, i64, i64, i64),
    room: Option<Dear<'a>>,
    tight: Option<Tight<'a>>,
    small: Option<Small<'a>>,
}

/// THE ROOM OF WIDE NETS: a step on a cell some of it lies on costs `neck` more of a step, a via at a place of it `via_neck`
struct Dear<'a> {
    cells: &'a [i32],
    neck: f64,
    places: &'a [i32],
    via_neck: f64,
}

/// A NET OF A WIDTH OF ITS OWN: a step costs `neck` more where that width has no room -- `near` a wall, on ground another
/// net's copper keeps (`theirs`), or as near to another's way or room, within the window, as a row of `reach` says
struct Tight<'a> {
    near: &'a [bool],
    theirs: &'a [i32],
    reach: Vec<i64>,
}

/// THE FLOOR'S VIA BESIDE THE RUN'S: each place at the cheaper of the two, the run's where it fits (`own`), the other for
/// `more` of a via more, each at the price of the ways in its own reach (`used`: the other's)
struct Small<'a> {
    own: &'a [i32],
    used: &'a [i32],
    more: f64,
}

impl Ask<'_> {
    /// Which cells of a layer's rectangle (board rows j0..j1, columns i0..i1) are dear to the net: a byte each, row by row
    fn dear(&self, li: usize, (j0, j1): (i64, i64), (i0, i1): (i64, i64), out: &mut Vec<bool>, far: &mut Vec<u8>) {
        out.clear();
        let (wide, n) = ((i1 - i0) as usize, self.inz.len());
        let Some(room) = &self.room else {
            out.resize(wide * (j1 - j0) as usize, false);
            return;
        };
        let at = |j: i64, i: i64| li * n + (j * self.w + i) as usize;
        let Some(t) = &self.tight else {
            for j in j0..j1 {
                out.extend(room.cells[at(j, i0)..at(j, i0) + wide].iter().map(|&x| x > 0));
            }
            return;
        };
        // (how far along its row each cell has another's way or room, as far as the reach goes: of the window alone)
        let k = t.reach.len() as i64 - 1;
        let (wi0, wj0, wi1, wj1) = self.win;
        let (y0, y1) = ((j0 - k).max(wj0), (j1 + k).min(wj1 + 1));
        let (x0, x1) = ((i0 - k).max(wi0), (i1 + k).min(wi1 + 1));
        far.clear();
        far.resize(wide * (y1 - y0).max(0) as usize, u8::MAX);
        for y in y0..y1 {
            let row = &mut far[(y - y0) as usize * wide..][..wide];
            let taken = |x: i64| room.cells[at(y, x)] > 0 || self.used[at(y, x)] > 0;
            let mut last = i64::MIN / 2;
            for x in x0..x1 {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    row[(x - i0) as usize] = (x - last).min(255) as u8;
                }
            }
            last = i64::MAX / 2;
            for x in (x0..x1).rev() {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    let d = &mut row[(x - i0) as usize];
                    *d = (*d).min((last - x).min(255) as u8);
                }
            }
        }
        for j in j0..j1 {
            let a = at(j, i0);
            let from = out.len();
            out.extend((a..a + wide).map(|v| t.near[v] || t.theirs[v] != 0 && t.theirs[v] != self.nid));
            for y in (j - k).max(y0)..(j + k + 1).min(y1) {
                let r = t.reach[(y - j).unsigned_abs() as usize].min(254) as u8;
                for (o, &d) in out[from..].iter_mut().zip(&far[(y - y0) as usize * wide..][..wide]) {
                    *o |= d <= r;
                }
            }
        }
    }

    /// what a via at a place costs the net, `beside` the other ways within its reach
    #[inline]
    fn via_price(&self, idx: usize, beside: i64) -> f64 {
        let v = self.vhist[idx] + self.room.as_ref().map_or(0.0, |r| if r.places[idx] > 0 { r.via_neck } else { 0.0 });
        let Some(s) = &self.small else {
            return self.via_cost * (1.0 + v) * (1.0 + self.pf * (beside as f64));
        };
        let run = if s.own[idx] == 0 || s.own[idx] == self.nid { (1.0 + v) * (1.0 + self.pf * (beside as f64)) } else { f64::INFINITY };
        let less = (1.0 + v + s.more) * (1.0 + self.pf * (s.used[idx] as f64));
        self.via_cost * (1.0 + (run.min(less) - 1.0))
    }

    /// whether a via at that place has a price of its own
    #[inline]
    fn via_dear(&self, idx: usize) -> bool {
        self.vused[idx] != 0
            || self.vhist[idx] != 0.0
            || self.room.as_ref().is_some_and(|r| r.places[idx] > 0)
            || self.small.as_ref().is_some_and(|s| s.used[idx] != 0 || s.own[idx] != 0 && s.own[idx] != self.nid)
    }
}

/// The search as written (the module's text): one heap, every table read where it is asked.
fn plain(ask: &Ask, v_off: &[i64]) -> Option<Vec<i64>> {
    let Ask { own, vown, used, vused, hist, inz, lc, w, nid, h, cmin, pf, sources, targets, txy, win, .. } = *ask;
    let (wi0, wj0, wi1, wj1) = win;
    let (mut dear, mut far) = (Vec::new(), Vec::new());
    let n = inz.len() as i64;
    let nl = lc.len() as i64;
    let total = n * nl;
    let sq2 = std::f64::consts::SQRT_2;
    let tgt: FxHashSet<i64> = targets.iter().copied().collect();
    let hf = |idx: i64| -> f64 {
        let (j, i) = (idx / w, idx % w);
        let mut d = 1.0e9_f64;
        for &(ti, tj) in txy {
            let (di, dj) = ((ti - i).abs(), (tj - j).abs());
            let e = (di.max(dj) as f64) + (sq2 - 1.0) * (di.min(dj) as f64);
            if e < d {
                d = e;
            }
        }
        d * h * cmin
    };
    // (the step, its length, the two cells a diagonal passes between)
    let moves: [(i64, f64, i64, i64); 8] = [
        (1, h, 0, 0),
        (-1, h, 0, 0),
        (w, h, 0, 0),
        (-w, h, 0, 0),
        (w + 1, h * sq2, 1, w),
        (w - 1, h * sq2, -1, w),
        (-w + 1, h * sq2, 1, -w),
        (-w - 1, h * sq2, -1, -w),
    ];
    let free = |o: i32| o == 0 || o == nid;
    let mut tab = Costs::new(Some(win), w, n, nl);
    let mut heap = BinaryHeap::new();
    for &u in sources {
        if u < 0 || u >= total {
            continue;
        }
        tab.set(u, 0.0, None);
        heap.push(Entry { f: hf(u % n), g: 0.0, u });
    }
    let mut best = f64::INFINITY;
    let mut best_end: Option<i64> = None;
    while let Some(Entry { f, g: gu, u }) = heap.pop() {
        if f >= best {
            break;
        }
        if gu > tab.g(u) {
            continue;
        }
        if tgt.contains(&u) {
            best = gu;
            best_end = Some(u);
            continue;
        }
        let (li, idx) = (u / n, u % n);
        let lcu = lc[li as usize];
        for &(d, sl, o1, o2) in &moves {
            let v = u + d;
            let vi = idx + d;
            if vi < 0 || vi >= n {
                continue;
            }
            let o = own[v as usize];
            if !free(o) && !tgt.contains(&v) {
                continue;
            }
            if o1 != 0 {
                let (a, b) = (idx + o1, idx + o2);
                if a < 0 || a >= n || b < 0 || b >= n {
                    continue;
                }
                if !free(own[(u + o1) as usize]) || !free(own[(u + o2) as usize]) {
                    continue;
                }
            }
            let (j, i) = (vi / w, vi % w);
            if inz[vi as usize] == 0 || i < wi0 || i > wi1 || j < wj0 || j > wj1 {
                continue;
            }
            ask.dear(li as usize, (j, j + 1), (i, i + 1), &mut dear, &mut far);
            let neck = if dear[0] { ask.room.as_ref().unwrap().neck } else { 0.0 };
            let gv = gu + sl * lcu * (1.0 + (hist[v as usize] + neck)) * (1.0 + pf * (used[v as usize] as f64));
            if gv < tab.g(v) {
                tab.set(v, gv, Some(u));
                heap.push(Entry { f: gv + hf(vi), g: gv, u: v });
            }
        }
        if free(vown[idx as usize]) {
            let mut share: i64 = 0;
            if pf != 0.0 {
                for k in 0..nl {
                    for &o in v_off {
                        let c = k * n + idx + o;
                        if c >= 0 && c < total {
                            share += used[c as usize] as i64;
                        }
                    }
                }
                share += vused[idx as usize] as i64;
            }
            let gv = gu + ask.via_price(idx as usize, share);
            let hv = hf(idx);
            for k in 0..nl {
                if k == li || lc[k as usize] <= 0.0 {
                    continue;
                }
                let v = k * n + idx;
                if gv < tab.g(v) && free(own[v as usize]) {
                    tab.set(v, gv, Some(u));
                    heap.push(Entry { f: gv + hv, g: gv, u: v });
                }
            }
        }
    }
    let end = match best_end {
        Some(e) => e,
        None => return None,
    };
    let mut path = vec![end];
    let mut u = end;
    while let Some(p) = tab.par(u) {
        path.push(p);
        u = p;
    }
    path.reverse();
    Some(path)
}

/// AN ENTRY OF THE QUEUE: ordered by its estimate, then its cost, then its cell. (Costs and estimates are never negative,
/// so their bits are ordered as they are; `u` is layer << 48 | row << 24 | column in the box, ordered as the board's own
/// numbers)
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Next {
    f: u64,
    g: u64,
    u: u64,
}

/// an entry of a band to come: its cost is its cell's, or it is out of date
#[derive(Clone, Copy, Default)]
struct Late {
    f: u64,
    u: u64,
}

const NIL: u32 = u32::MAX;

/// a band's entries stand in blocks of the one pool, the last block first: a search holds what it has pushed and no more
struct Block {
    e: [Late; 31],
    n: u32,
    before: u32,
}

/// THE BANDS TO COME, by the estimate
#[derive(Default)]
struct Bands {
    head: Vec<u32>,
    pool: Vec<Block>,
    spare: Vec<u32>,
    last: usize,
}

impl Bands {
    const MANY: usize = 1 << 16;
    /// bands to the least price of a step
    const FINE: f64 = 4.0;

    fn start(&mut self) {
        if self.head.is_empty() {
            self.head = vec![NIL; Self::MANY];
        }
        self.last = self.last.min(Self::MANY - 1);
        self.head[..=self.last].fill(NIL);
        self.pool.clear();
        self.spare.clear();
        self.last = 0;
    }

    #[inline]
    fn push(&mut self, b: usize, e: Late) {
        let mut at = self.head[b];
        if at == NIL || self.pool[at as usize].n == 31 {
            let before = at;
            at = match self.spare.pop() {
                Some(s) => {
                    (self.pool[s as usize].n, self.pool[s as usize].before) = (0, before);
                    s
                }
                None => {
                    self.pool.push(Block { e: [Late::default(); 31], n: 0, before });
                    self.pool.len() as u32 - 1
                }
            };
            self.head[b] = at;
            self.last = self.last.max(b);
        }
        let k = &mut self.pool[at as usize];
        k.e[k.n as usize] = e;
        k.n += 1;
    }
}

// a cell's byte: a step may end on it; it is free or the net's own copper (a diagonal may pass beside it); it has a price
// of its own (a history, another way, NARROW); it is a target; it is dear to the net (Ask::dear)
const ENTER: u8 = 1;
const OURS: u8 = 2;
const PRICED: u8 = 4;
const TARGET: u8 = 8;
const NARROW: u8 = 16;
// a place's byte: the net's via may stand there; a history or another way is on it
const VIA: u8 = 1;
const DEAR: u8 = 2;
// the way into a cell: 0 to 7 the step, 8 and up the layer a via came from, or none (a source)
const NONE: u8 = 0xff;

/// a tile is 1 << TILE cells wide
const TILE: usize = 5;

/// the tables of a search over its box, kept from one to the next: a cell's cost, way in and byte, a place's estimate, byte
/// and least cost a via has left it at, and the tiles that have been read
#[derive(Default)]
struct Room {
    g: Vec<f64>,
    way: Vec<u8>,
    ground: Vec<u8>,
    est: Vec<f64>,
    vias: Vec<u8>,
    left: Vec<f64>,
    tiles: Vec<bool>,
    bands: Bands,
    near: Vec<Reverse<Next>>,
    now: Vec<Next>,
}

thread_local! {
    static ROOM: RefCell<Room> = RefCell::new(Room::default());
}

fn fit<X: Clone>(v: &mut Vec<X>, n: usize, x: X) {
    if v.len() < n {
        *v = Vec::new(); // (the old one goes first: the two are never held together)
        *v = vec![x; n];
    }
}

/// THE BOX of the search: the window and the cells beside it, every layer
#[derive(Clone, Copy)]
struct Frame {
    i0: i64,
    j0: i64,
    bw: i64,
    bh: i64,
    m: i64,
    n: i64,
    w: i64,
}

impl Frame {
    /// (layer, row, column) in the box of the board's cell `u`
    fn at(&self, u: i64) -> Option<(i64, i64, i64)> {
        let (li, idx) = (u / self.n, u % self.n);
        let (j, i) = (idx / self.w - self.j0, idx % self.w - self.i0);
        if i < 0 || j < 0 || i >= self.bw || j >= self.bh {
            None
        } else {
            Some((li, j, i))
        }
    }

    /// the board's number of the place (row, column) of the box
    #[inline]
    fn place(&self, j: i64, i: i64) -> i64 {
        (j + self.j0) * self.w + i + self.i0
    }
}

/// `plain`, laid out for speed (the module's text). Err: not a search for it, or one it met an odd price in.
/// `only`: the cells it may enter (`swept`), None for all
fn quick(ask: &Ask, only: Option<&Only>) -> Result<Option<Vec<i64>>, ()> {
    let Ask { own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, win, .. } = *ask;
    let (n, nl) = (inz.len() as i64, lc.len() as i64);
    let (total, hgt) = (n * nl, n / w);
    let (wi0, wj0, wi1, wj1) = win;
    let (i0, j0) = ((wi0 - 1).max(0), (wj0 - 1).max(0));
    let (i1, j1) = ((wi1 + 1).min(w - 1), (wj1 + 1).min(hgt - 1));
    let (bw, bh) = ((i1 - i0 + 1).max(0), (j1 - j0 + 1).max(0));
    let bx = Frame { i0, j0, bw, bh, m: bw * bh, n, w };
    let m = bx.m;
    // (every cell a step lands on is `inz` and in the window, so within the box, and none of the box's rim is)
    let within = |j: i64, i: i64| i + i0 >= wi0 && i + i0 <= wi1 && j + j0 >= wj0 && j + j0 <= wj1;
    let rim = |j: i64, i: i64| within(j, i) && inz[bx.place(j, i) as usize] != 0;
    if m == 0
        || nl > 100
        || bw >= 1 << 24
        || bh >= 1 << 24
        || h * cmin <= 0.0
        || (0..bw).any(|i| rim(0, i) || rim(bh - 1, i))
        || (0..bh).any(|j| rim(j, 0) || rim(j, bw - 1))
        || targets.iter().any(|&t| t < 0 || t >= total || bx.at(t).is_none())
        || sources.iter().any(|&u| u >= 0 && u < total && lc[(u / n) as usize] <= 0.0)
    {
        return Err(());
    }
    let sq2 = std::f64::consts::SQRT_2;
    let octile = |a: i64, b: i64| (a.max(b) as f64) + (sq2 - 1.0) * (a.min(b) as f64);
    // the points the estimate is measured to. A point with all eight neighbours among them is the nearest of itself alone
    let pts: FxHashSet<(i64, i64)> = txy.iter().copied().collect();
    let inner = |&(a, b): &(i64, i64)| (-1..=1).all(|x| (-1..=1).all(|y| pts.contains(&(a + x, b + y))));
    let edge: Vec<(i64, i64)> = pts.iter().copied().filter(|p| !inner(p)).collect();
    ROOM.with(|room| {
        let room = &mut *room.borrow_mut();
        let (mu, bwu, bhu, nlu) = (m as usize, bw as usize, bh as usize, nl as usize);
        let (tw, th) = ((bwu >> TILE) + 1, (bhu >> TILE) + 1);
        fit(&mut room.g, mu * nlu, 0.0);
        fit(&mut room.way, mu * nlu, 0);
        fit(&mut room.ground, mu * nlu, 0);
        fit(&mut room.est, mu, 0.0);
        fit(&mut room.vias, mu, 0);
        fit(&mut room.left, mu, 0.0);
        room.tiles.clear();
        room.tiles.resize(tw * th * nlu, false);
        room.bands.start();
        room.now.clear();
        room.near.clear();
        let (g, way, ground) = (&mut room.g[..mu * nlu], &mut room.way[..mu * nlu], &mut room.ground[..mu * nlu]);
        let (est, vias, left) = (&mut room.est[..mu], &mut room.vias[..mu], &mut room.left[..mu]);
        let (tiles, bands, now) = (&mut room.tiles[..], &mut room.bands, &mut room.now);
        let mut near = BinaryHeap::from(std::mem::take(&mut room.near));

        // A TILE READ: its cells' bytes, no cost yet; and once for all its layers what is left to go and the vias' places.
        // false: a price below nothing, which the queue cannot hold
        let (mut dear, mut far) = (Vec::new(), Vec::new());
        let mut read = |li: usize, ty: usize, tx: usize, g: &mut [f64], ground: &mut [u8], tiles: &mut [bool], est: &mut [f64], vias: &mut [u8], left: &mut [f64]| {
            let first = (0..nlu).all(|l| !tiles[(l * th + ty) * tw + tx]);
            tiles[(li * th + ty) * tw + tx] = true;
            let (a0, a1) = (tx << TILE, ((tx + 1) << TILE).min(bwu));
            let (b0, b1) = (ty << TILE, ((ty + 1) << TILE).min(bhu));
            let mut sound = true;
            // (of the points, those that are the nearest of some cell of the tile, by its middle's distance and its width)
            let mut near_by: Vec<(i64, i64)> = Vec::new();
            if first {
                let (ci, cj) = (i0 + (a0 + a1) as i64 / 2, j0 + (b0 + b1) as i64 / 2);
                let d: Vec<f64> = edge.iter().map(|&(ti, tj)| octile((ti - ci).abs(), (tj - cj).abs())).collect();
                let least = d.iter().copied().fold(f64::INFINITY, f64::min) + 2.0 * octile(1 << TILE, 1 << TILE);
                near_by.extend(edge.iter().zip(&d).filter(|(_, &d)| d <= least).map(|(&p, _)| p));
            }
            if ask.room.is_some() {
                ask.dear(li, (j0 + b0 as i64, j0 + b1 as i64), (i0 + a0 as i64, i0 + a1 as i64), &mut dear, &mut far);
            }
            // (its columns in the window)
            let (q0, q1) = ((wi0 - i0 - a0 as i64).max(0) as usize, (wi1 + 1 - i0 - a0 as i64).max(0) as usize);
            for j in b0..b1 {
                let (r0, r1) = (j * bwu + a0, j * bwu + a1);
                let seen = j as i64 + j0 >= wj0 && j as i64 + j0 <= wj1;
                let x0 = bx.place(j as i64, a0 as i64) as usize;
                let (x1, v0) = (x0 + a1 - a0, li * n as usize + x0);
                let v1 = v0 + a1 - a0;
                g[li * mu + r0..li * mu + r1].fill(f64::INFINITY);
                let (ow, us, hi, iz) = (&own[v0..v1], &used[v0..v1], &hist[v0..v1], &inz[x0..x1]);
                for (q, c) in ground[li * mu + r0..li * mu + r1].iter_mut().enumerate() {
                    let ours = ow[q] == 0 || ow[q] == nid;
                    *c = (ours && iz[q] != 0 && seen && q >= q0 && q < q1) as u8 * ENTER | ours as u8 * OURS | (us[q] != 0 || hi[q] != 0.0) as u8 * PRICED;
                }
                if ask.room.is_some() {
                    let its = &dear[(j - b0) * (a1 - a0)..][..a1 - a0];
                    for (c, &d) in ground[li * mu + r0..li * mu + r1].iter_mut().zip(its) {
                        *c |= d as u8 * (PRICED | NARROW);
                    }
                }
                if let Some(only) = only {
                    let bits = only.get(&(li, ty, tx)).map_or(0, |b| b[j - b0]);
                    for (q, c) in ground[li * mu + r0..li * mu + r1].iter_mut().enumerate() {
                        *c &= !((bits >> q & 1 == 0) as u8 * ENTER);
                    }
                }
                sound &= hi.iter().fold(true, |s, &x| s & (x >= -1.0));
                if first {
                    let es = &mut est[r0..r1];
                    es.fill(1.0e9);
                    for &(ti, tj) in &near_by {
                        let (ti, dj) = ((ti - i0) as i32, (tj - j as i64 - j0).abs() as f64);
                        for (q, e) in es.iter_mut().enumerate() {
                            let di = (ti - (a0 + q) as i32).abs() as f64;
                            let d = (if di > dj { di } else { dj }) + (sq2 - 1.0) * (if di > dj { dj } else { di });
                            *e = if d < *e { d } else { *e };
                        }
                    }
                    for (q, e) in es.iter_mut().enumerate() {
                        let own_point = edge.len() < pts.len() && pts.contains(&(i0 + (a0 + q) as i64, j0 + j as i64));
                        *e = (if own_point { 0.0 } else { *e }) * h * cmin;
                    }
                    left[r0..r1].fill(f64::INFINITY);
                    for (x, c) in (x0..x1).zip(vias[r0..r1].iter_mut()) {
                        *c = (vown[x] == 0 || vown[x] == nid) as u8 * VIA | ask.via_dear(x) as u8 * DEAR;
                    }
                    sound &= vhist[x0..x1].iter().fold(true, |s, &x| s & (x >= -1.0));
                }
            }
            sound
        };
        macro_rules! reach {
            ($li:expr, $j:expr, $i:expr) => {{
                let (li, ty, tx) = ($li as usize, $j as usize >> TILE, $i as usize >> TILE);
                if !tiles[(li * th + ty) * tw + tx] && !read(li, ty, tx, g, ground, tiles, est, vias, left) {
                    return Err(());
                }
            }};
        }
        for &t in targets {
            let (li, j, i) = bx.at(t).unwrap();
            reach!(li, j, i);
            // (a target is stepped on whatever stands there)
            ground[(li * m + j * bw + i) as usize] |= TARGET | (within(j, i) && inz[bx.place(j, i) as usize] != 0) as u8 * ENTER;
        }
        let mut f0 = f64::INFINITY;
        let mut start: Vec<Next> = Vec::with_capacity(sources.len());
        for &u in sources {
            // (a source outside the box steps into nothing: every step lands inside the window)
            if let Some((li, j, i)) = (u >= 0 && u < total).then(|| bx.at(u)).flatten() {
                reach!(li, j, i);
                let r = (j * bw + i) as usize;
                (g[li as usize * mu + r], way[li as usize * mu + r]) = (0.0, NONE);
                f0 = f0.min(est[r]);
                start.push(Next { f: est[r].to_bits(), g: 0.0_f64.to_bits(), u: (li as u64) << 48 | (j as u64) << 24 | i as u64 });
            }
        }
        // THE QUEUE: `near` holds what is pushed into the band being worked on, `now` the rest of that band, sorted, the least
        // last, `bands` those to come
        let to_band = Bands::FINE / (h * cmin);
        let mut cur = 0usize;
        macro_rules! push {
            ($f:expr, $g:expr, $u:expr) => {{
                let b = ((($f - f0) * to_band) as usize).min(Bands::MANY - 1);
                if b <= cur {
                    near.push(Reverse(Next { f: $f.to_bits(), g: $g.to_bits(), u: $u }));
                } else {
                    bands.push(b, Late { f: $f.to_bits(), u: $u });
                }
            }};
        }
        for e in start {
            push!(f64::from_bits(e.f), 0.0_f64, e.u);
        }
        // (the step in the box, its row and column, its length, the cells a diagonal passes between)
        let steps: [(i64, i64, i64, f64, i64, i64); 8] = [
            (1, 0, 1, h, 0, 0),
            (-1, 0, -1, h, 0, 0),
            (bw, 1, 0, h, 0, 0),
            (-bw, -1, 0, h, 0, 0),
            (bw + 1, 1, 1, h * sq2, 1, bw),
            (bw - 1, 1, -1, h * sq2, -1, bw),
            (-bw + 1, -1, 1, h * sq2, 1, -bw),
            (-bw - 1, -1, -1, h * sq2, -1, -bw),
        ];
        let neck = ask.room.as_ref().map_or(0.0, |r| r.neck);
        let price: Vec<[f64; 8]> = lc.iter().map(|&c| std::array::from_fn(|q| steps[q].3 * c)).collect();
        // THE STEPS A CELL IS LEFT BY, by the step it was reached by: not back to the cell before it, nor to the two that
        // one reaches along an axis, a step no longer than the one from here -- these have its cost already, or less
        const ALL: [usize; 8] = [0, 1, 2, 3, 4, 5, 6, 7];
        const ON: [[usize; 5]; 8] = [
            [0, 2, 3, 4, 6],
            [1, 2, 3, 5, 7],
            [0, 1, 2, 4, 5],
            [0, 1, 3, 6, 7],
            [0, 2, 4, 5, 6],
            [1, 2, 4, 5, 7],
            [0, 3, 4, 6, 7],
            [1, 3, 5, 6, 7],
        ];
        let cell = |u: u64| ((u >> 48) as i64, (u >> 24 & 0xffffff) as i64, (u & 0xffffff) as i64);
        let mask = (1i64 << TILE) - 1;
        let mut best = f64::INFINITY;
        let mut end: Option<(i64, i64, i64)> = None;
        'all: loop {
            let from_near = match (near.peek(), now.last()) {
                (Some(Reverse(a)), Some(b)) => a < b,
                (Some(_), None) => true,
                (None, Some(_)) => false,
                (None, None) => {
                    // the next band that holds anything, what is out of date left out
                    loop {
                        if cur >= bands.last {
                            break 'all;
                        }
                        cur += 1;
                        if bands.head[cur] != NIL {
                            break;
                        }
                    }
                    let mut at = std::mem::replace(&mut bands.head[cur], NIL);
                    while at != NIL {
                        let b = &bands.pool[at as usize];
                        for e in &b.e[..b.n as usize] {
                            let (li, j, i) = cell(e.u);
                            let r = j * bw + i;
                            let gu = g[(li * m + r) as usize];
                            if (gu + est[r as usize]).to_bits() == e.f {
                                now.push(Next { f: e.f, g: gu.to_bits(), u: e.u });
                            }
                        }
                        bands.spare.push(at);
                        at = b.before;
                    }
                    now.sort_unstable_by(|a, b| b.cmp(a));
                    continue;
                }
            };
            let e = if from_near { near.pop().unwrap().0 } else { now.pop().unwrap() };
            if f64::from_bits(e.f) >= best {
                break;
            }
            let (li, j, i) = cell(e.u);
            let gu = f64::from_bits(e.g);
            let r = j * bw + i;
            let k = li * m + r;
            if gu > g[k as usize] {
                continue;
            }
            if ground[k as usize] & TARGET != 0 {
                best = gu;
                end = Some((li, j, i));
                continue;
            }
            if i & mask == 0 || i & mask == mask || j & mask == 0 || j & mask == mask {
                for y in (j - 1).max(0)..=(j + 1).min(bh - 1) {
                    for x in (i - 1).max(0)..=(i + 1).min(bw - 1) {
                        reach!(li, y, x);
                    }
                }
            }
            let idx = bx.place(j, i);
            // (a source on the box's rim has neighbours beyond it)
            let inside = i > 0 && j > 0 && i < bw - 1 && j < bh - 1;
            let q_ = way[k as usize] as usize;
            for &q in if q_ < 8 { &ON[q_][..] } else { &ALL[..] } {
                let (d, dj, di, _, o1, o2) = steps[q];
                let (jv, iv) = (j + dj, i + di);
                if !inside && (jv < 0 || iv < 0 || jv >= bh || iv >= bw) {
                    continue;
                }
                let kv = (k + d) as usize;
                let c = ground[kv];
                if c & ENTER == 0 || o1 != 0 && ground[(k + o1) as usize] & ground[(k + o2) as usize] & OURS == 0 {
                    continue;
                }
                let gv = if c & PRICED == 0 {
                    gu + price[li as usize][q]
                } else {
                    let v = (li * n + idx + dj * w + di) as usize;
                    gu + price[li as usize][q] * (1.0 + (hist[v] + if c & NARROW != 0 { neck } else { 0.0 })) * (1.0 + pf * (used[v] as f64))
                };
                if gv < g[kv] {
                    (g[kv], way[kv]) = (gv, q as u8);
                    let f = gv + est[(r + d) as usize];
                    if f < best {
                        push!(f, gv, (li as u64) << 48 | (jv as u64) << 24 | iv as u64);
                    }
                }
            }
            // (a place is left by a via once: from another layer of it, at no less cost, a via leads nowhere cheaper)
            let v = vias[r as usize];
            if v & VIA != 0 && gu < left[r as usize] {
                left[r as usize] = gu;
                let gv = gu + if v & DEAR == 0 { via_cost } else { ask.via_price(idx as usize, vused[idx as usize] as i64) };
                let f = gv + est[r as usize];
                for l in 0..nl {
                    if l == li || lc[l as usize] <= 0.0 {
                        continue;
                    }
                    reach!(l, j, i);
                    let kv = (l * m + r) as usize;
                    if gv < g[kv] && ground[kv] & OURS != 0 {
                        (g[kv], way[kv]) = (gv, 8 + li as u8);
                        if f < best {
                            push!(f, gv, (l as u64) << 48 | (j as u64) << 24 | i as u64);
                        }
                    }
                }
            }
        }
        room.near = near.into_vec();
        let Some((mut li, mut j, mut i)) = end else { return Ok(None) };
        let mut path = vec![];
        loop {
            path.push(li * n + bx.place(j, i));
            match way[(li * m + j * bw + i) as usize] {
                NONE => break,
                q if q < 8 => (j, i) = (j - steps[q as usize].1, i - steps[q as usize].2),
                q => li = q as i64 - 8,
            }
        }
        path.reverse();
        Ok(Some(path))
    })
}

#[derive(Default)]
struct Swept {
    cells: Vec<Cells>,
    places: Vec<Places>,
    slot: Vec<u32>,
}
thread_local! {
    static SWEPT: RefCell<Swept> = RefCell::new(Swept::default());
}

/// A TILE TO SWEEP, and what one thread needs for it: where it stands, its layers with their rims, which of them to begin with
struct Job {
    t: usize,
    s: usize,
    fresh: bool,
    sound: bool,
    dirty: Vec<bool>,
    pads: Vec<[[u32; P]; P]>,
    dear: Vec<bool>,
    far: Vec<u8>,
    cells: *mut Cells,
    places: *mut Places,
    slot: *const u32,
}

impl Job {
    fn new(nl: usize) -> Job {
        Job {
            t: 0,
            s: 0,
            fresh: false,
            sound: true,
            dirty: vec![false; nl],
            pads: vec![[[INF; P]; P]; nl],
            dear: Vec::new(),
            far: Vec::new(),
            cells: std::ptr::null_mut(),
            places: std::ptr::null_mut(),
            slot: std::ptr::null(),
        }
    }
}

/// how many threads a long search may use (`plan_search_threads`), and how many tiles it takes at once for each
static THREADS: AtomicUsize = AtomicUsize::new(1);
static AT_ONCE: AtomicUsize = AtomicUsize::new(4);
static LONG: AtomicUsize = AtomicUsize::new(32);

/// THE THREADS OF ONE LONG SEARCH. `next`: which lot of jobs it is, how many it has, and the next to be taken, in one word, so that a
/// thread that slept through a lot takes nothing of it. The jobs are few and short, so a thread waits for them awake.
#[derive(Default)]
struct Crew {
    jobs: AtomicPtr<Job>,
    next: AtomicU64,
    done: AtomicUsize,
    over: AtomicBool,
}

impl Crew {
    /// one job of the lot at hand taken and done; false: none is left
    fn one(&self, work: &(impl Fn(&mut Job) + Sync)) -> bool {
        let mut x = self.next.load(Acquire);
        loop {
            let (k, len) = (x & 0xffff, x >> 16 & 0xffff);
            if k >= len {
                return false;
            }
            match self.next.compare_exchange_weak(x, x + 1, AcqRel, Acquire) {
                Ok(_) => {
                    // (this job is this thread's alone: the word gave its number once, and the lot is not over until it is done)
                    work(unsafe { &mut *self.jobs.load(Relaxed).add(k as usize) });
                    self.done.fetch_add(1, Release);
                    return true;
                }
                Err(now) => x = now,
            }
        }
    }

    fn wait(tries: &mut u32) {
        *tries += 1;
        if *tries < 2_000 {
            std::hint::spin_loop();
        } else {
            std::thread::yield_now();
        }
    }

    fn serve(&self, work: &(impl Fn(&mut Job) + Sync)) {
        let mut tries = 0;
        while !self.over.load(Acquire) {
            if self.one(work) {
                tries = 0;
            } else {
                Crew::wait(&mut tries);
            }
        }
    }

    /// the first `k` jobs done, this thread helping
    fn all(&self, k: usize, work: &(impl Fn(&mut Job) + Sync)) {
        self.done.store(0, Relaxed);
        let lot = (self.next.load(Relaxed) >> 32).wrapping_add(1) & 0xffff_ffff;
        self.next.store(lot << 32 | (k as u64) << 16, Release);
        while self.one(work) {}
        let mut tries = 0;
        while self.done.load(Acquire) < k {
            Crew::wait(&mut tries);
        }
    }
}

/// the crew goes when the search leaves, however it does
struct Over<'a>(&'a Crew);
impl Drop for Over<'_> {
    fn drop(&mut self) {
        self.0.over.store(true, Release);
    }
}

/// How many threads a long plan_search may use, itself among them: the same way comes back for any number. `long`: how many tiles
/// make a search long, `each`: how many tiles are taken at once for each thread (tests and measurements set them)
#[pyfunction]
#[pyo3(signature = (n, long=32, each=4))]
pub fn plan_search_threads(n: usize, long: usize, each: usize) {
    THREADS.store(n.clamp(1, 64), Relaxed);
    LONG.store(long, Relaxed);
    AT_ONCE.store(each.clamp(1, 64), Relaxed);
}

type Only = FxHashMap<(usize, usize, usize), [u32; 32]>;

/// THE CELLS A BEST WAY MAY LIE ON (plan_sweep.rs), by layer and tile, a bit a cell. None: there is no way. Err: not a search for it
fn swept(ask: &Ask) -> Result<Option<Only>, ()> {
    // (a finer unit tells more ways apart, a coarser one counts dearer ones)
    for fine in [15, 10, 5] {
        if let Some(found) = swept_by(ask, fine)? {
            return Ok(found);
        }
    }
    Err(())
}

/// `swept`, its costs counted in units of the cheapest step / 2^fine. Ok(None): a way may cost more than can be counted
fn swept_by(ask: &Ask, fine: i32) -> Result<Option<Option<Only>>, ()> {
    let Ask { own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, win, .. } = *ask;
    let (n, nl) = (inz.len() as i64, lc.len());
    let (total, hgt) = (n * nl as i64, n / w);
    let (wi0, wj0, wi1, wj1) = win;
    let (i0, j0) = ((wi0 - 1).max(0), (wj0 - 1).max(0));
    let (i1, j1) = ((wi1 + 1).min(w - 1), (wj1 + 1).min(hgt - 1));
    let (bw, bh) = (i1 - i0 + 1, j1 - j0 + 1);
    if bw <= 0 || bh <= 0 || h * cmin <= 0.0 || pf < 0.0 || via_cost < 0.0 || !able() || lc.iter().any(|&c| c > 0.0 && c < cmin) {
        return Err(());
    }
    let bx = Frame { i0, j0, bw, bh, m: bw * bh, n, w };
    let within = |j: i64, i: i64| i + i0 >= wi0 && i + i0 <= wi1 && j + j0 >= wj0 && j + j0 <= wj1;
    let pts: FxHashSet<(i64, i64)> = txy.iter().copied().collect();
    let sq2 = std::f64::consts::SQRT_2;
    let octile = |a: i64, b: i64| (a.max(b) as f64) + (sq2 - 1.0) * (a.min(b) as f64);
    let units = 2f64.powi(fine) / (h * cmin);
    let per = units as f32;
    let whole = |x: f32| -> u32 { (x * per).min(CAP as f32) as u32 };
    // THE TARGETS, each with its end price: what is still to go from it by the estimate. That is nothing at a point of `txy`; a target
    // beside them all is taken in the order of its cost AND that (`plain`), and the first one taken ends the search
    let mut tgt: FxHashMap<(i64, i64, i64), u32> = FxHashMap::default();
    for &t in targets {
        let Some(at) = (t >= 0 && t < total).then(|| bx.at(t)).flatten() else { return Err(()) };
        let (i, j) = (at.2 + i0, at.1 + j0);
        let left = pts.iter().map(|&(ti, tj)| octile((ti - i).abs(), (tj - j).abs())).fold(f64::INFINITY, f64::min);
        tgt.insert(at, whole((left.min(1.0e9) * h * cmin) as f32));
    }
    let open: Vec<bool> = lc.iter().map(|&c| c > 0.0).collect();
    let mut src: Vec<(i64, i64, i64)> = Vec::new();
    for &u in sources {
        if let Some(at) = (u >= 0 && u < total).then(|| bx.at(u)).flatten() {
            if !open[at.0 as usize] {
                return Err(());
            }
            src.push(at);
        }
    }
    let inner = |&(a, b): &(i64, i64)| (-1..=1).all(|x| (-1..=1).all(|y| pts.contains(&(a + x, b + y))));
    let edge: Vec<(i64, i64)> = pts.iter().copied().filter(|p| !inner(p)).collect();
    let inside: Vec<(i64, i64)> = pts.iter().copied().filter(|p| inner(p)).collect();
    let (tw, th) = ((bw as usize >> TILE) + 1, (bh as usize >> TILE) + 1);
    let slack = |best: u32| -> u32 {
        // (how many steps a way of that cost has, a via each at most; under three units lost a step, and what single precision loses)
        let steps = best as u64 / ((1u64 << fine) - 1) + 1;
        (6 * steps + (best as u64 >> 19) + 64).min(INF as u64) as u32
    };
    SWEPT.with(|room| {
        let Swept { cells, places, slot } = &mut *room.borrow_mut();
        slot.clear();
        slot.resize(tw * th, NIL);
        let mut n_read = 0usize;
        // the room a tile not yet read is to have
        let room_for = |ty: usize, tx: usize, n_read: &mut usize, cells: &mut Vec<Cells>, places: &mut Vec<Places>| -> usize {
            let s = *n_read;
            *n_read += 1;
            if places.len() <= s {
                places.push(Places { est: [[0; T]; T], via: [[0; T]; T] });
            }
            while cells.len() < (s + 1) * nl {
                cells.push(Cells::shut());
            }
            s
        };
        // a tile read, all its layers: false where a price is below that of open ground, which the estimate does not hold for
        let fill = |ty: usize, tx: usize, cells: &mut [Cells], p: &mut Places, dear: &mut Vec<bool>, far: &mut Vec<u8>| -> bool {
            let (a0, b0) = ((tx << TILE) as i64, (ty << TILE) as i64);
            let (a1, b1) = ((a0 + T as i64).min(bw), (b0 + T as i64).min(bh));
            let mut sound = true;
            for l in 0..nl {
                let c = &mut cells[l];
                c.g = [[INF; T]; T];
                c.cost = [[INF; T]; T];
                c.wall = [[INF; P]; P];
                if !open[l] {
                    continue;
                }
                for j in (b0 - 1).max(0)..(b1 + 1).min(bh) {
                    let (x0, x1) = ((a0 - 1).max(0), (a1 + 1).min(bw));
                    let v = l * n as usize + bx.place(j, x0) as usize;
                    let out = &mut c.wall[(j - b0 + 1) as usize][(x0 - a0 + 1) as usize..];
                    for (o, &x) in out.iter_mut().zip(&own[v..v + (x1 - x0) as usize]) {
                        *o = if x == 0 || x == nid { 0 } else { INF };
                    }
                }
                let neck = ask.room.as_ref().map_or(0.0, |r| r.neck) as f32;
                let some = ask.room.is_some();
                if some {
                    ask.dear(l, (j0 + b0, j0 + b1), (i0 + a0, i0 + a1), dear, far);
                }
                let wide = (a1 - a0) as usize;
                let base = (h * lc[l]) as f32;
                let pf = pf as f32;
                for j in b0..b1 {
                    if j + j0 < wj0 || j + j0 > wj1 {
                        continue;
                    }
                    let x = bx.place(j, a0) as usize;
                    let v = l * n as usize + x;
                    let (us, hi, iz) = (&used[v..v + wide], &hist[v..v + wide], &inz[x..x + wide]);
                    let wall: [u32; P] = c.wall[(j - b0 + 1) as usize];
                    let out = &mut c.cost[(j - b0) as usize];
                    for q in 0..wide {
                        let k = base * (1.0 + hi[q] as f32) * (1.0 + pf * us[q] as f32);
                        out[q] = if iz[q] != 0 && wall[q + 1] == 0 { whole(k) } else { INF };
                    }
                    if some {
                        for (q, &d) in dear[(j - b0) as usize * wide..][..wide].iter().enumerate() {
                            if d && out[q] < INF {
                                out[q] = whole(base * (1.0 + (hi[q] as f32 + neck)) * (1.0 + pf * us[q] as f32));
                            }
                        }
                    }
                    for (q, o) in out[..wide].iter_mut().enumerate() {
                        if a0 + q as i64 + i0 < wi0 || a0 + q as i64 + i0 > wi1 {
                            *o = INF;
                        }
                    }
                    sound &= hi.iter().fold(true, |s, &x| s & (x >= 0.0)) && neck >= 0.0;
                }
                turn(c);
            }
            p.est = [[INF; T]; T];
            p.via = [[INF; T]; T];
            let (ci, cj) = (i0 + (a0 + a1) / 2, j0 + (b0 + b1) / 2);
            let d: Vec<f64> = edge.iter().map(|&(ti, tj)| octile((ti - ci).abs(), (tj - cj).abs())).collect();
            let least = d.iter().copied().fold(f64::INFINITY, f64::min) + 2.0 * octile(T as i64, T as i64);
            let near_by: Vec<(i64, i64)> = edge.iter().zip(&d).filter(|(_, &d)| d <= least).map(|(&p, _)| p).collect();
            let k = (h * cmin) as f32;
            for j in b0..b1 {
                let mut es = [f32::INFINITY; T];
                for &(ti, tj) in &near_by {
                    let (ti, dj) = ((ti - i0 - a0) as i32, (tj - j - j0).abs() as f32);
                    for (q, e) in es.iter_mut().enumerate() {
                        let di = (ti - q as i32).abs() as f32;
                        let d = (if di > dj { di } else { dj }) + (SQ - 1.0) * (if di > dj { dj } else { di });
                        *e = if d < *e { d } else { *e };
                    }
                }
                // (a hair less, so that single precision never makes it more than the way)
                for (o, &e) in p.est[(j - b0) as usize].iter_mut().zip(&es) {
                    *o = whole(e * (k * 0.99999));
                }
                let x = bx.place(j, a0) as usize;
                for (q, v) in p.via[(j - b0) as usize][..(a1 - a0) as usize].iter_mut().enumerate() {
                    if vown[x + q] == 0 || vown[x + q] == nid {
                        *v = whole(if ask.via_dear(x + q) { ask.via_price(x + q, vused[x + q] as i64) } else { via_cost } as f32);
                        sound &= vhist[x + q] >= 0.0;
                    }
                }
            }
            // (the inside of a pad: none of the points the distances were taken to)
            for &(i, j) in &inside {
                let (y, x) = (j - j0 - b0, i - i0 - a0);
                if y >= 0 && x >= 0 && y < T as i64 && x < T as i64 {
                    p.est[y as usize][x as usize] = 0;
                }
            }
            sound
        };
        let (mut dear, mut far) = (Vec::new(), Vec::new());
        let mut read = |ty: usize, tx: usize, n_read: &mut usize, cells: &mut Vec<Cells>, places: &mut Vec<Places>, slot: &mut Vec<u32>| -> bool {
            let s = room_for(ty, tx, n_read, cells, places);
            slot[ty * tw + tx] = s as u32;
            fill(ty, tx, &mut cells[s * nl..(s + 1) * nl], &mut places[s], &mut dear, &mut far)
        };
        const SQ: f32 = std::f32::consts::SQRT_2;
        let tile_of = |j: i64, i: i64| (j as usize >> TILE, i as usize >> TILE);
        let low = T - 1;
        // (targets: stepped on whatever stands there)
        let mut goals: FxHashMap<usize, Vec<(usize, usize, usize, u32)>> = FxHashMap::default();
        for (&(l, j, i), &end) in &tgt {
            let (ty, tx) = tile_of(j, i);
            if slot[ty * tw + tx] == NIL && !read(ty, tx, &mut n_read, cells, places, slot) {
                return Err(());
            }
            goals.entry(ty * tw + tx).or_default().push((l as usize, j as usize & low, i as usize & low, end));
            let idx = bx.place(j, i) as usize;
            let v = l as usize * n as usize + idx;
            let c = &mut cells[slot[ty * tw + tx] as usize * nl + l as usize];
            let (y, x) = (j as usize & low, i as usize & low);
            if c.cost[y][x] == INF && within(j, i) && inz[idx] != 0 && open[l as usize] {
                // (its price as `quick` reckons it: dear or not is asked of the one cell)
                let mut neck = 0.0;
                if let Some(r) = &ask.room {
                    let mut one = Vec::new();
                    ask.dear(l as usize, (j + j0, j + j0 + 1), (i + i0, i + i0 + 1), &mut one, &mut Vec::new());
                    neck = if one[0] { r.neck } else { 0.0 };
                }
                c.cost[y][x] = whole((h * lc[l as usize] * (1.0 + (hist[v] + neck)) * (1.0 + pf * used[v] as f64)) as f32);
                c.turned[x][y] = c.cost[y][x];
            }
        }
        let mut dirty = vec![vec![false; nl]; tw * th];
        let mut prio = vec![u32::MAX; tw * th];
        let mut heap: BinaryHeap<Reverse<(u32, u32)>> = BinaryHeap::new();
        for &(l, j, i) in &src {
            let (ty, tx) = tile_of(j, i);
            let t = ty * tw + tx;
            if slot[t] == NIL && !read(ty, tx, &mut n_read, cells, places, slot) {
                return Err(());
            }
            let s = slot[t] as usize;
            let (y, x) = (j as usize & low, i as usize & low);
            cells[s * nl + l as usize].g[y][x] = 0;
            // (the tile itself and those beside it: a source on a tile's rim is a gain for them at once)
            for (dy, dx) in (-1i64..=1).flat_map(|a| (-1i64..=1).map(move |b| (a, b))) {
                let (a, b) = (ty as i64 + dy, tx as i64 + dx);
                if a < 0 || b < 0 || a >= th as i64 || b >= tw as i64 {
                    continue;
                }
                let touch = |d: i64, x: usize| d == 0 || d < 0 && x == 0 || d > 0 && x == low;
                if touch(dy, y) && touch(dx, x) {
                    let q = a as usize * tw + b as usize;
                    dirty[q][l as usize] = true;
                    let f = places[s].est[y][x];
                    if f < prio[q] {
                        prio[q] = f;
                        heap.push(Reverse((f, q as u32)));
                    }
                }
            }
        }
        let mut best = INF;
        // ONE TILE SWEPT, on whatever thread: read first if it has not been. It writes to nothing but the job and, of a tile not read
        // before, that tile's own room, which no other job looks at (to them it is not there yet, and holds no way).
        let work = |job: &mut Job| {
            let (ty, tx, s) = (job.t / tw, job.t % tw, job.s);
            if job.fresh {
                let (mine, p) = unsafe { (std::slice::from_raw_parts_mut(job.cells.add(s * nl), nl), &mut *job.places.add(s)) };
                job.sound = fill(ty, tx, mine, p, &mut job.dear, &mut job.far);
                if !job.sound {
                    return;
                }
            }
            let (mine, p) = unsafe { (std::slice::from_raw_parts(job.cells.add(s * nl), nl), &*job.places.add(s)) };
            // the tile with the rim its neighbours lend it
            for l in 0..nl {
                if !open[l] {
                    continue;
                }
                let pad = &mut job.pads[l];
                for y in 0..T {
                    pad[y + 1][1..=T].copy_from_slice(&mine[l].g[y]);
                }
                let side = |dy: i64, dx: i64| -> Option<&[[u32; T]; T]> {
                    let (a, b) = (ty as i64 + dy, tx as i64 + dx);
                    if a < 0 || b < 0 || a >= th as i64 || b >= tw as i64 {
                        return None;
                    }
                    let k = unsafe { *job.slot.add(a as usize * tw + b as usize) };
                    (k != NIL).then(|| unsafe { &(*job.cells.add(k as usize * nl + l)).g })
                };
                match side(-1, 0) { Some(g) => pad[0][1..=T].copy_from_slice(&g[low]), None => pad[0][1..=T].fill(INF) }
                match side(1, 0) { Some(g) => pad[P - 1][1..=T].copy_from_slice(&g[0]), None => pad[P - 1][1..=T].fill(INF) }
                let (a, b) = (side(0, -1), side(0, 1));
                for y in 0..T {
                    pad[y + 1][0] = a.map_or(INF, |g| g[y][low]);
                    pad[y + 1][P - 1] = b.map_or(INF, |g| g[y][0]);
                }
                pad[0][0] = side(-1, -1).map_or(INF, |g| g[low][low]);
                pad[0][P - 1] = side(-1, 1).map_or(INF, |g| g[low][0]);
                pad[P - 1][0] = side(1, -1).map_or(INF, |g| g[0][low]);
                pad[P - 1][P - 1] = side(1, 1).map_or(INF, |g| g[0][0]);
            }
            crate::plan_sweep::tile(&mut job.pads, mine, &open, p, &mut job.dirty);
        };
        let mut jobs = vec![Job::new(nl)];
        let crew = Crew::default();
        // THE TILES, the least estimate first; in a long search as many at once as there are threads for. In what order they are swept
        // is all one: the costs only ever fall, to the same least ones, and the search ends when no tile is left that could hold a
        // cheaper way than the best
        let sound = std::thread::scope(|threads| {
            let _over = Over(&crew);
            let (mut swept_tiles, long) = (0, LONG.load(Relaxed));
            loop {
                if swept_tiles == long {
                    // (a long search: is there a way at all?)
                    if best == INF && shut_in(ask) {
                        return Some(false);
                    }
                    let hands = THREADS.load(Relaxed);
                    if hands > 1 {
                        jobs.resize_with(AT_ONCE.load(Relaxed) * hands, || Job::new(nl));
                        crew.jobs.store(jobs.as_mut_ptr(), Relaxed);
                        for _ in 1..hands {
                            threads.spawn(|| crew.serve(&work));
                        }
                    }
                }
                let mut k = 0;
                while k < jobs.len() {
                    let Some(&Reverse((f, q))) = heap.peek() else { break };
                    if best < INF && f > best + slack(best) {
                        break;
                    }
                    heap.pop();
                    let t = q as usize;
                    // (an older entry of a tile that has been taken since: a lot must not hold a tile twice)
                    if prio[t] == u32::MAX || f > prio[t] {
                        continue;
                    }
                    prio[t] = u32::MAX;
                    let job = &mut jobs[k];
                    job.t = t;
                    job.fresh = slot[t] == NIL;
                    job.s = if job.fresh { room_for(t / tw, t % tw, &mut n_read, cells, places) } else { slot[t] as usize };
                    std::mem::swap(&mut job.dirty, &mut dirty[t]);
                    dirty[t].fill(false);
                    k += 1;
                }
                if k == 0 {
                    return Some(true);
                }
                swept_tiles += k;
                for job in &mut jobs[..k] {
                    (job.cells, job.places, job.slot) = (cells.as_mut_ptr(), places.as_mut_ptr(), slot.as_ptr());
                }
                if k == 1 {
                    work(&mut jobs[0]);
                } else {
                    crew.all(k, &work);
                }
                for job in &jobs[..k] {
                    if !job.sound {
                        return None;
                    }
                    slot[job.t] = job.s as u32;
                }
                for job in &jobs[..k] {
                    let (t, s) = (job.t, job.s);
                    let (ty, tx) = (t / tw, t % tw);
                    let mut gain = [[u32::MAX; 3]; 3];
                    for l in 0..nl {
                        if !open[l] {
                            continue;
                        }
                        let pad = &job.pads[l];
                        // which neighbour gains: a rim cell that got cheaper and is cheaper than what lies beyond it
                        let old = &mut cells[s * nl + l].g;
                        let est = &places[s].est;
                        let mut side = [[u32::MAX; 3]; 3];
                        for z in 0..T {
                            for (y, x, dy, dx) in [(0, z, 0usize, 1usize), (low, z, 2, 1), (z, 0, 1, 0), (z, low, 1, 2)] {
                                let v = pad[y + 1][x + 1];
                                if v < old[y][x] {
                                    let f = v + est[y][x];
                                    let more = match (dy, dx) {
                                        (0, _) => pad[0][x].max(pad[0][x + 1]).max(pad[0][x + 2]),
                                        (2, _) => pad[P - 1][x].max(pad[P - 1][x + 1]).max(pad[P - 1][x + 2]),
                                        (_, 0) => pad[y][0].max(pad[y + 1][0]).max(pad[y + 2][0]),
                                        _ => pad[y][P - 1].max(pad[y + 1][P - 1]).max(pad[y + 2][P - 1]),
                                    };
                                    if v < more && f < side[dy][dx] {
                                        side[dy][dx] = f;
                                    }
                                }
                            }
                        }
                        for (y, x, dy, dx) in [(0, 0, 0usize, 0usize), (0, low, 0, 2), (low, 0, 2, 0), (low, low, 2, 2)] {
                            let v = pad[y + 1][x + 1];
                            if v < old[y][x] {
                                side[dy][dx] = v + est[y][x];
                            }
                        }
                        for y in 0..T {
                            old[y].copy_from_slice(&pad[y + 1][1..=T]);
                        }
                        for dy in 0..3 {
                            for dx in 0..3 {
                                if side[dy][dx] < u32::MAX {
                                    let (a, b) = (ty as i64 + dy as i64 - 1, tx as i64 + dx as i64 - 1);
                                    if a >= 0 && b >= 0 && a < th as i64 && b < tw as i64 {
                                        dirty[a as usize * tw + b as usize][l] = true;
                                        gain[dy][dx] = gain[dy][dx].min(side[dy][dx]);
                                    }
                                }
                            }
                        }
                    }
                    for dy in 0..3 {
                        for dx in 0..3 {
                            let f = gain[dy][dx];
                            if f < u32::MAX {
                                let q = (ty + dy - 1) * tw + tx + dx - 1;
                                if f < prio[q] {
                                    prio[q] = f;
                                    heap.push(Reverse((f, q as u32)));
                                }
                            }
                        }
                    }
                    if let Some(its) = goals.get(&t) {
                        for &(l, y, x, end) in its {
                            best = best.min(cells[s * nl + l].g[y][x].saturating_add(end)).min(INF);
                        }
                    }
                }
            }
        });
        match sound {
            None => return Err(()),
            Some(false) => return Ok(Some(None)),
            Some(true) => {}
        }
        if best >= CAP {
            // no way, if none was given up for its cost: no step from a cell that was reached can have come to more than is counted
            let (mut far, mut step) = (0, 0);
            let most = |a: &[[u32; T]; T], m: u32| a.iter().flatten().fold(m, |m, &x| if x < INF { m.max(x) } else { m });
            for (s, p) in places.iter().enumerate().take(n_read) {
                step = most(&p.via, step);
                for c in &cells[s * nl..(s + 1) * nl] {
                    far = most(&c.g, far);
                    step = most(&c.cost, step);
                }
            }
            return Ok((far + slanted(step) < CAP).then_some(None));
        }
        // THE CELLS OF A BEST WAY: back from the pads over every step that is as cheap as the cheapest, within what the rounding loses. That
        // is lost once along a whole way, not at every step of it: what a step is dearer than the cheapest is taken from what is left
        let g_at = |l: usize, j: i64, i: i64| -> u32 {
            if j < 0 || i < 0 || j >= bh || i >= bw {
                return INF;
            }
            match slot[(j as usize >> TILE) * tw + (i as usize >> TILE)] {
                NIL => INF,
                s => cells[s as usize * nl + l].g[j as usize & low][i as usize & low],
            }
        };
        let slack = |steps: u64| (3 * steps + (best as u64 >> 19) + 64).min(slack(best) as u64) as u32;
        // HOW MUCH THAT IS: what the steps of one way that costs the least lose. The best way costs no more than that one does unrounded,
        // so counted it is dearer by no more. (Its price does not tell its steps: over ground a hundred times as dear as open ground, a
        // hundred times too many of them, and then all the board is within what they lose)
        let mut steps = 0;
        let mut at = tgt.iter().find(|&(&(l, j, i), &end)| g_at(l as usize, j, i).saturating_add(end) == best).map(|(&at, _)| at);
        while let Some((l, j, i)) = at {
            let s = slot[(j as usize >> TILE) * tw + (i as usize >> TILE)] as usize;
            let (y, x, l) = (j as usize & low, i as usize & low, l as usize);
            let c = &cells[s * nl + l];
            if c.g[y][x] == 0 {
                break;
            }
            let mut from = (INF, 0, 0, 0);
            for (dj, di) in [(0i64, 1i64), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let mut k = c.cost[y][x];
                if dj != 0 && di != 0 && k < INF {
                    k = slanted(k).max(c.wall[(y as i64 + 1 + dj) as usize][x + 1]).max(c.wall[y + 1][(x as i64 + 1 + di) as usize]);
                }
                from = from.min((g_at(l, j + dj, i + di) + k, l as i64, j + dj, i + di));
            }
            if c.wall[y + 1][x + 1] == 0 {
                for o in (0..nl).filter(|&o| o != l && open[o]) {
                    from = from.min((cells[s * nl + o].g[y][x] + places[s].via[y][x], o as i64, j, i));
                }
            }
            steps += 1;
            // (never: no step to it, or more of them than its price buys. The slack is then what the price tells)
            if from.0 > c.g[y][x] || slack(steps) == slack(u32::MAX as u64) {
                steps = u32::MAX as u64;
                break;
            }
            at = Some((from.1, from.2, from.3));
        }
        let eps = slack(steps);
        let mut only: Only = FxHashMap::default();
        let mut todo: BinaryHeap<Reverse<(u32, usize, i64, i64)>> = BinaryHeap::new();
        for (&(l, j, i), &end) in &tgt {
            let g = g_at(l as usize, j, i).saturating_add(end);
            if g <= best + eps {
                todo.push(Reverse((g - best, l as usize, j, i)));
            }
        }
        while let Some(Reverse((lost, l, j, i))) = todo.pop() {
            let row = &mut only.entry((l, j as usize >> TILE, i as usize >> TILE)).or_insert([0; 32])[j as usize & low];
            if *row >> (i as usize & low) & 1 != 0 {
                continue;
            }
            *row |= 1 << (i as usize & low);
            let s = slot[(j as usize >> TILE) * tw + (i as usize >> TILE)] as usize;
            let (y, x) = (j as usize & low, i as usize & low);
            let c = &cells[s * nl + l];
            let (here, most) = (c.g[y][x], c.g[y][x] + eps - lost);
            let k = c.cost[y][x];
            if k < INF {
                for (dj, di) in [(0i64, 1i64), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                    let k = if dj != 0 && di != 0 {
                        slanted(k).max(c.wall[(y as i64 + 1 + dj) as usize][x + 1]).max(c.wall[y + 1][(x as i64 + 1 + di) as usize])
                    } else {
                        k
                    };
                    let g = g_at(l, j + dj, i + di) + k;
                    if g <= most {
                        todo.push(Reverse((lost + g.saturating_sub(here), l, j + dj, i + di)));
                    }
                }
            }
            let via = places[s].via[y][x];
            if via < INF && c.wall[y + 1][x + 1] == 0 {
                for o in (0..nl).filter(|&o| o != l && open[o]) {
                    let g = cells[s * nl + o].g[y][x] + via;
                    if g <= most {
                        todo.push(Reverse((lost + g.saturating_sub(here), o, j, i)));
                    }
                }
            }
        }
        Ok(Some(Some(only)))
    })
}

/// how many cells `shut_in` looks at before it gives up
const POCKET: usize = 1_000;

/// NO WAY, SEEN FROM THE PADS: the cells a way could come to a target from, taken backwards over every step `plain` may take
/// (and some it may not). Prices do not say whether there is a way, so where that ground ends without a source on it there is
/// none, at any price, and the sweep need not go over all the sources' side to find it. Given up after `POCKET` cells: the
/// targets do not stand in a small pocket, and nothing is known.
fn shut_in(ask: &Ask) -> bool {
    let Ask { own, vown, inz, lc, w, nid, sources, targets, win, .. } = *ask;
    let n = inz.len() as i64;
    let (nl, total) = (lc.len() as i64, n * lc.len() as i64);
    let (wi0, wj0, wi1, wj1) = win;
    let free = |o: i32| o == 0 || o == nid;
    let within = |x: i64| x % w >= wi0 && x % w <= wi1 && x / w >= wj0 && x / w <= wj1;
    let from: FxHashSet<i64> = sources.iter().copied().filter(|&u| u >= 0 && u < total).collect();
    // (a source may stand outside the window: a via there reaches the other layers at the same place, and a step comes in from them)
    let over: FxHashSet<i64> = from.iter().map(|&u| u % n).collect();
    let goal: FxHashSet<i64> = targets.iter().copied().filter(|&t| t >= 0 && t < total).collect();
    if goal.iter().any(|t| from.contains(t) || !within(t % n)) {
        return false;
    }
    let mut seen = goal.clone();
    let mut todo: Vec<i64> = goal.iter().copied().collect();
    while let Some(v) = todo.pop() {
        if seen.len() > goal.len() + POCKET {
            return false;
        }
        let (l, x) = (v / n, v % n);
        let mut came = |u: i64| -> bool {
            if from.contains(&u) {
                return true;
            }
            // (but for the sources, a way goes over free cells of the window and of the sources' places, and ends at the first target)
            if (within(u % n) || over.contains(&(u % n))) && free(own[u as usize]) && seen.insert(u) {
                todo.push(u);
            }
            false
        };
        // a step into v from beside it: v within the window, on the board, free or a target
        if inz[x as usize] != 0 {
            for (dj, di) in [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let y = x + dj * w + di;
                if y < 0 || y >= n {
                    continue;
                }
                if dj != 0 && di != 0 {
                    let (a, b) = (x + dj * w, x + di);
                    if a < 0 || a >= n || b < 0 || b >= n || !free(own[(l * n + a) as usize]) || !free(own[(l * n + b) as usize]) {
                        continue;
                    }
                }
                if came(l * n + y) {
                    return false;
                }
            }
        }
        // a via into v, from any layer
        if lc[l as usize] > 0.0 && free(own[v as usize]) && free(vown[x as usize]) {
            for k in (0..nl).filter(|&k| k != l) {
                if came(k * n + x) {
                    return false;
                }
            }
        }
    }
    true
}

/// own[layer * N + cell]: 0 free, a net's id (its copper: free to that net alone), -1 blocked. vown[cell]: the same
/// for a via's barrel. used / vused: the other ways standing on a cell / within a via's spacing of a cell. hist /
/// vhist: the cells' and the via sites' history. inz[cell]: 1 inside the board. lc[layer]: the layer's cost (<= 0: not
/// routed on). Cells are layer * N + j * w + i. -> the way's cells from a source to a target, or None.
///
/// `win` (i0, j0, i1, j1): the search's window, or None for the whole board. No step leaves it.
///
/// `room` (cells, neck, places, via neck), `tight` (near a wall, others' ground, reach in cells), `small` (the run's via's
/// places, used by the floor's via, what it costs more): what is dear to the net (Dear, Tight), and the two sizes of via
/// (Small). Each is a table of the board; a search reads what lies on its way.
#[pyfunction]
#[pyo3(signature = (own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None,
                    room=None, tight=None, small=None))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn plan_search(
    own: PyReadonlyArray1<i32>,
    vown: PyReadonlyArray1<i32>,
    used: PyReadonlyArray1<i32>,
    vused: PyReadonlyArray1<i32>,
    hist: PyReadonlyArray1<f64>,
    vhist: PyReadonlyArray1<f64>,
    inz: PyReadonlyArray1<u8>,
    lc: Vec<f64>,
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: Vec<i64>,
    targets: Vec<i64>,
    txy: Vec<(i64, i64)>,
    v_off: Vec<i64>,
    win: Option<(i64, i64, i64, i64)>,
    room: Option<(PyReadonlyArray1<i32>, f64, PyReadonlyArray1<i32>, f64)>,
    tight: Option<(PyReadonlyArray1<bool>, PyReadonlyArray1<i32>, f64)>,
    small: Option<(PyReadonlyArray1<i32>, PyReadonlyArray1<i32>, f64)>,
) -> PyResult<Option<Vec<i64>>> {
    let inz = inz.as_slice()?;
    let ask = Ask {
        own: own.as_slice()?,
        vown: vown.as_slice()?,
        used: used.as_slice()?,
        vused: vused.as_slice()?,
        hist: hist.as_slice()?,
        vhist: vhist.as_slice()?,
        inz,
        lc: &lc,
        w,
        nid,
        h,
        cmin,
        via_cost,
        pf,
        sources: &sources,
        targets: &targets,
        txy: &txy,
        win: win.unwrap_or((0, 0, w - 1, inz.len() as i64 / w - 1)),
        room: match &room {
            None => None,
            Some((cells, neck, places, via_neck)) => Some(Dear { cells: cells.as_slice()?, neck: *neck, places: places.as_slice()?, via_neck: *via_neck }),
        },
        tight: match &tight {
            None => None,
            Some((near, theirs, r)) => {
                // (a row's reach, so many rows off: the cells of the disc of r cells)
                let inside = |j: i64, i: i64| (j * j + i * i) as f64 <= r * r + 1e-9;
                let reach = (0..).take_while(|&j| inside(j, 0)).map(|j| (0..).take_while(|&i| inside(j, i)).count() as i64 - 1).collect();
                Some(Tight { near: near.as_slice()?, theirs: theirs.as_slice()?, reach })
            }
        },
        small: match &small {
            None => None,
            Some((own, used, more)) => Some(Small { own: own.as_slice()?, used: used.as_slice()?, more: *more }),
        },
    };
    if v_off.is_empty() {
        match swept(&ask) {
            Ok(None) => return Ok(None),
            Ok(Some(only)) => {
                if let Ok(way) = quick(&ask, Some(&only)) {
                    return Ok(way);
                }
            }
            Err(()) => {}
        }
        if let Ok(way) = quick(&ask, None) {
            return Ok(way);
        }
    }
    Ok(plain(&ask, &v_off))
}
