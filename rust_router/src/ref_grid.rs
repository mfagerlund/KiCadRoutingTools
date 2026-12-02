//! Dense per-window refcount store for the obstacle map (blocked cells, vias,
//! via rungs).
//!
//! Replaces `Vec<FxHashMap<u64, u16>>` refcount maps with one layer-major `u16`
//! window that grows geometrically to cover every stamped cell, plus a per-layer
//! hash overflow for cells the capped window cannot reach. The observable
//! contents are those of the hash maps it replaces: the same (cell, count)
//! pairs, a cell present iff its count > 0, `len` = number of present cells.
//! Only the ORDER of `for_each` differs (dense row-major, then overflow), so
//! callers that need a stable order sort (blocked_via_cells_at_rung does).
//!
//! Why: the rescue-map builds are memory-bound hash inserts (~33 ns/cell on
//! rp2350); a direct-indexed counter is ~3x cheaper per cell, and the
//! A* `is_via_blocked` lookup becomes an array read.

use rustc_hash::FxHashMap;

/// Minimum growth margin in cells.
const GROW_MARGIN: i64 = 128;
/// Window area cap per layer (cells). 1<<24 u16 counters = 32 MB per layer;
/// a 200 x 200 mm board at a 0.05 mm grid fits. Beyond it cells go to the
/// hash overflow (exact, just slower).
pub const DENSE_MAX_CELLS: i64 = 1 << 24;
/// A count that reached u16::MAX stays there: adds saturate and removes leave
/// it, so a cell stamped 65,535 times or more stays present (blocked) for the
/// life of the store instead of wrapping to absent.
const SATURATED: u16 = u16::MAX;

#[inline]
fn key(gx: i32, gy: i32) -> u64 {
    ((gx as u64 & 0xFFFF_FFFF) << 32) | (gy as u64 & 0xFFFF_FFFF)
}

#[inline]
fn unkey(k: u64) -> (i32, i32) {
    ((k >> 32) as u32 as i32, (k & 0xFFFF_FFFF) as u32 as i32)
}

#[derive(Clone)]
pub struct RefGrid {
    min_x: i32,
    min_y: i32,
    width: i32, // 0 = no window yet
    height: i32,
    num_layers: usize,
    max_cells: i64,
    counts: Vec<u16>, // num_layers * width * height, layer-major, row-major
    overflow: Vec<FxHashMap<u64, u16>>,
    live: usize, // cells with count > 0 (dense + overflow)
}

impl RefGrid {
    pub fn new(num_layers: usize) -> Self {
        Self::with_cap(num_layers, DENSE_MAX_CELLS)
    }

    /// Test hook: a small cap forces the overflow path.
    pub fn with_cap(num_layers: usize, max_cells: i64) -> Self {
        RefGrid {
            min_x: 0,
            min_y: 0,
            width: 0,
            height: 0,
            num_layers,
            max_cells: max_cells.min(i32::MAX as i64),
            counts: Vec::new(),
            overflow: (0..num_layers).map(|_| FxHashMap::default()).collect(),
            live: 0,
        }
    }

    #[inline]
    fn plane(&self) -> usize {
        self.width as usize * self.height as usize
    }

    #[inline]
    fn idx(&self, gx: i32, gy: i32) -> Option<usize> {
        let dx = gx.wrapping_sub(self.min_x);
        let dy = gy.wrapping_sub(self.min_y);
        if (dx as u32) < self.width as u32 && (dy as u32) < self.height as u32 {
            Some(dy as usize * self.width as usize + dx as usize)
        } else {
            None
        }
    }

    /// Grow the window to include (gx, gy): geometric margin first (a sweep
    /// then costs O(area) in total), a fixed margin if that exceeds the cap,
    /// no growth if even that does. Overflow cells that land inside the new
    /// window move into it.
    #[cold]
    #[inline(never)]
    fn grow(&mut self, gx: i32, gy: i32) {
        let (x, y) = (gx as i64, gy as i64);
        for geometric in [true, false] {
            let (mx, my) = if geometric {
                (GROW_MARGIN.max(self.width as i64 / 2), GROW_MARGIN.max(self.height as i64 / 2))
            } else {
                (GROW_MARGIN, GROW_MARGIN)
            };
            let (a, b, c, d) = if self.width == 0 {
                (x - mx, y - my, x + mx, y + my)
            } else {
                let (ox, oy) = (self.min_x as i64, self.min_y as i64);
                (ox.min(x - mx), oy.min(y - my),
                 (ox + self.width as i64 - 1).max(x + mx), (oy + self.height as i64 - 1).max(y + my))
            };
            let (a, b) = (a.max(i32::MIN as i64), b.max(i32::MIN as i64));
            let (c, d) = (c.min(i32::MAX as i64 - 1), d.min(i32::MAX as i64 - 1));
            let (nw, nh) = (c - a + 1, d - b + 1);
            // Each side first: two cells at opposite i32 corners give sides of
            // 2^32 - 1, whose product overflows i64.
            if nw > self.max_cells || nh > self.max_cells || nw * nh > self.max_cells {
                continue;
            }
            self.remap(a as i32, b as i32, nw as i32, nh as i32);
            return;
        }
    }

    fn remap(&mut self, a: i32, b: i32, nw: i32, nh: i32) {
        let (nwu, nhu) = (nw as usize, nh as usize);
        let mut nc = vec![0u16; self.num_layers * nwu * nhu];
        if self.width > 0 {
            let (ow, oh) = (self.width as usize, self.height as usize);
            let ox = (self.min_x - a) as usize;
            let oy = (self.min_y - b) as usize;
            for l in 0..self.num_layers {
                for dy in 0..oh {
                    let src = l * ow * oh + dy * ow;
                    let dst = l * nwu * nhu + (oy + dy) * nwu + ox;
                    nc[dst..dst + ow].copy_from_slice(&self.counts[src..src + ow]);
                }
            }
        }
        self.min_x = a;
        self.min_y = b;
        self.width = nw;
        self.height = nh;
        self.counts = nc;
        let plane = self.plane();
        for l in 0..self.num_layers {
            if self.overflow[l].is_empty() {
                continue;
            }
            let inside: Vec<(u64, u16)> = self.overflow[l]
                .iter()
                .filter(|(&k, _)| { let (x, y) = unkey(k); self.idx(x, y).is_some() })
                .map(|(&k, &c)| (k, c))
                .collect();
            for (k, c) in inside {
                self.overflow[l].remove(&k);
                let (x, y) = unkey(k);
                let i = self.idx(x, y).unwrap();
                self.counts[l * plane + i] = c;
            }
        }
    }

    /// Add `n` (> 0) references; true when the cell went from absent to present.
    /// The count saturates at u16::MAX (see SATURATED).
    #[inline]
    pub fn add(&mut self, gx: i32, gy: i32, layer: usize, n: u16) -> bool {
        if self.idx(gx, gy).is_none() {
            self.grow(gx, gy);
        }
        let fresh = match self.idx(gx, gy) {
            Some(i) => {
                let j = layer * self.plane() + i;
                let p = &mut self.counts[j];
                let was = *p;
                *p = was.saturating_add(n);
                was == 0
            }
            None => {
                let c = self.overflow[layer].entry(key(gx, gy)).or_insert(0);
                let was = *c;
                *c = was.saturating_add(n);
                was == 0
            }
        };
        if fresh {
            self.live += 1;
        }
        fresh
    }

    /// One reference; true on the 0 -> 1 transition.
    #[inline]
    pub fn inc(&mut self, gx: i32, gy: i32, layer: usize) -> bool {
        self.add(gx, gy, layer, 1)
    }

    /// Drop one reference; true on the 1 -> 0 transition. Absent or
    /// saturated: no-op.
    #[inline]
    pub fn dec(&mut self, gx: i32, gy: i32, layer: usize) -> bool {
        let gone = match self.idx(gx, gy) {
            Some(i) => {
                let j = layer * self.plane() + i;
                let p = &mut self.counts[j];
                match *p {
                    0 => false,
                    1 => { *p = 0; true }
                    SATURATED => false,
                    _ => { *p -= 1; false }
                }
            }
            None => {
                let m = &mut self.overflow[layer];
                if m.is_empty() {
                    return false;
                }
                let k = key(gx, gy);
                match m.get_mut(&k) {
                    Some(c) if *c == SATURATED => false,
                    Some(c) if *c > 1 => { *c -= 1; false }
                    Some(_) => { m.remove(&k); true }
                    None => false,
                }
            }
        };
        if gone {
            self.live -= 1;
        }
        gone
    }

    #[inline]
    pub fn get(&self, gx: i32, gy: i32, layer: usize) -> u16 {
        match self.idx(gx, gy) {
            Some(i) => self.counts[layer * self.plane() + i],
            None => {
                let m = &self.overflow[layer];
                if m.is_empty() { 0 } else { *m.get(&key(gx, gy)).unwrap_or(&0) }
            }
        }
    }

    #[inline]
    pub fn contains(&self, gx: i32, gy: i32, layer: usize) -> bool {
        self.get(gx, gy, layer) != 0
    }

    /// Number of present cells over all layers.
    #[inline]
    pub fn len(&self) -> usize {
        self.live
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.live == 0
    }

    /// Visit every present cell as (layer, gx, gy, count). Order: dense
    /// layer-major row-major, then overflow (hash order).
    pub fn for_each(&self, mut f: impl FnMut(usize, i32, i32, u16)) {
        if self.live == 0 {
            return;
        }
        let w = self.width as usize;
        let plane = self.plane();
        for l in 0..self.num_layers {
            let layer = &self.counts[l * plane..(l + 1) * plane];
            for (i, &c) in layer.iter().enumerate() {
                if c != 0 {
                    f(l, self.min_x + (i % w) as i32, self.min_y + (i / w) as i32, c);
                }
            }
            for (&k, &c) in self.overflow[l].iter() {
                let (x, y) = unkey(k);
                f(l, x, y, c);
            }
        }
    }

    /// Drop everything and release the window.
    pub fn clear(&mut self) {
        *self = RefGrid::with_cap(self.num_layers, self.max_cells);
    }

    pub fn shrink_to_fit(&mut self) {
        for m in &mut self.overflow {
            m.shrink_to_fit();
        }
    }
}
