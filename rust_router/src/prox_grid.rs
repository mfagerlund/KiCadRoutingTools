//! Dense per-layer store for the obstacle map's layer-proximity costs.
//!
//! The obstacle map held `FxHashMap<u64, i32>` per layer, and the A* step
//! looks a cost up for every neighbour it expands, so each expansion paid a
//! hash probe. This grid answers the same lookup with a bounds check and two
//! loads: a dense table over a window of 16 x 16 cell tiles maps each tile to
//! a lazily allocated block of costs (or NONE).
//!
//! Semantics are exactly the map's: a cell is present iff its cost is
//! nonzero (only positive costs are ever stored, as a running max from 0),
//! an absent cell reads 0, `len()` is the number of present cells and
//! `for_each` visits every present cell once (no caller depends on order).
//!
//! Memory is bounded: the table never covers more than TABLE_MAX_TILES tiles
//! and at most TILE_CAP tiles are allocated. A cell that does not fit (far
//! coordinates, or the tile cap reached) goes to an overflow hash map, and
//! from then until `clear` no tile is allocated and the table does not grow,
//! so a cell is in the overflow map iff its tile has no block. Pathological
//! input degrades speed, never values.

use rustc_hash::FxHashMap;

use crate::types::pack_xy;

const SHIFT: i32 = 4;
const SIDE: i32 = 1 << SHIFT;
const MASK: i32 = SIDE - 1;
const CELLS: usize = (SIDE * SIDE) as usize;
const NONE: u32 = u32::MAX;
/// Tiles of margin added on each side when the table grows.
const GROW_MARGIN: i32 = 8;
/// Largest table (tiles): 2^20 tiles = 4 MiB of indices, 16384 x 16384 cells.
const TABLE_MAX_TILES: i64 = 1 << 20;
/// Most cost blocks per layer: 2^16 x 1 KiB = 64 MiB.
const TILE_CAP: usize = 1 << 16;

#[inline]
fn off(gx: i32, gy: i32) -> usize {
    (((gy & MASK) << SHIFT) | (gx & MASK)) as usize
}

#[derive(Default)]
pub struct ProxGrid {
    /// Window in tile coordinates.
    tx0: i32,
    ty0: i32,
    tw: i32, // 0 = no table
    th: i32,
    table: Vec<u32>,
    /// Allocated cost blocks; the first `used` are live, the rest are a pool
    /// kept zeroed for reuse after `clear`.
    tiles: Vec<Box<[i32; CELLS]>>,
    /// Absolute tile coordinates of each live block.
    keys: Vec<(i32, i32)>,
    used: usize,
    overflow: FxHashMap<u64, i32>,
    /// A cell went to the overflow map: no new blocks, no growth until clear.
    spilled: bool,
    len: usize,
}

impl Clone for ProxGrid {
    fn clone(&self) -> Self {
        if self.len == 0 {
            return ProxGrid::default();
        }
        ProxGrid {
            tx0: self.tx0,
            ty0: self.ty0,
            tw: self.tw,
            th: self.th,
            table: self.table.clone(),
            tiles: self.tiles[..self.used].to_vec(),
            keys: self.keys.clone(),
            used: self.used,
            overflow: self.overflow.clone(),
            spilled: self.spilled,
            len: self.len,
        }
    }
}

impl ProxGrid {
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    fn slot(&self, tx: i32, ty: i32) -> Option<usize> {
        let x = tx.wrapping_sub(self.tx0) as u32;
        let y = ty.wrapping_sub(self.ty0) as u32;
        if x < self.tw as u32 && y < self.th as u32 {
            Some(y as usize * self.tw as usize + x as usize)
        } else {
            None
        }
    }

    /// The stored cost, 0 when absent.
    #[inline]
    pub fn get(&self, gx: i32, gy: i32) -> i32 {
        if let Some(s) = self.slot(gx >> SHIFT, gy >> SHIFT) {
            let i = self.table[s];
            if i != NONE {
                return self.tiles[i as usize][off(gx, gy)];
            }
        }
        if self.overflow.is_empty() {
            return 0;
        }
        self.overflow.get(&pack_xy(gx, gy)).copied().unwrap_or(0)
    }

    /// Grow the table to cover tiles [tx_lo..=tx_hi] x [ty_lo..=ty_hi] plus a
    /// margin. False when that would pass TABLE_MAX_TILES.
    fn grow(&mut self, tx_lo: i32, ty_lo: i32, tx_hi: i32, ty_hi: i32) -> bool {
        let (mut x0, mut y0, mut x1, mut y1) = (
            tx_lo as i64 - GROW_MARGIN as i64,
            ty_lo as i64 - GROW_MARGIN as i64,
            tx_hi as i64 + GROW_MARGIN as i64,
            ty_hi as i64 + GROW_MARGIN as i64,
        );
        if self.tw > 0 {
            x0 = x0.min(self.tx0 as i64);
            y0 = y0.min(self.ty0 as i64);
            x1 = x1.max(self.tx0 as i64 + self.tw as i64 - 1);
            y1 = y1.max(self.ty0 as i64 + self.th as i64 - 1);
        }
        let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
        if w * h > TABLE_MAX_TILES {
            return false;
        }
        let mut table = vec![NONE; (w * h) as usize];
        for (i, &(tx, ty)) in self.keys[..self.used].iter().enumerate() {
            table[((ty as i64 - y0) * w + (tx as i64 - x0)) as usize] = i as u32;
        }
        self.tx0 = x0 as i32;
        self.ty0 = y0 as i32;
        self.tw = w as i32;
        self.th = h as i32;
        self.table = table;
        true
    }

    /// Make sure the table covers this tile range, unless spilled or capped.
    fn reserve(&mut self, tx_lo: i32, ty_lo: i32, tx_hi: i32, ty_hi: i32) {
        if self.spilled {
            return;
        }
        let covered = self.tw > 0
            && self.slot(tx_lo, ty_lo).is_some()
            && self.slot(tx_hi, ty_hi).is_some();
        if !covered && !self.grow(tx_lo, ty_lo, tx_hi, ty_hi) {
            self.spilled = true;
        }
    }

    /// Block index for a cell's tile, allocating it when allowed.
    #[inline]
    fn block_for(&mut self, gx: i32, gy: i32) -> Option<usize> {
        let (tx, ty) = (gx >> SHIFT, gy >> SHIFT);
        if !self.spilled && self.slot(tx, ty).is_none() {
            self.reserve(tx, ty, tx, ty);
        }
        let s = self.slot(tx, ty)?;
        let i = self.table[s];
        if i != NONE {
            return Some(i as usize);
        }
        if self.spilled || self.used >= TILE_CAP {
            self.spilled = true;
            return None;
        }
        if self.used == self.tiles.len() {
            self.tiles.push(Box::new([0; CELLS]));
        }
        self.keys.truncate(self.used);
        self.keys.push((tx, ty));
        self.table[s] = self.used as u32;
        self.used += 1;
        Some(self.used - 1)
    }

    /// Store max(current, cost); cost must be > 0.
    #[inline]
    pub fn set_max(&mut self, gx: i32, gy: i32, cost: i32) {
        debug_assert!(cost > 0);
        match self.block_for(gx, gy) {
            Some(b) => {
                let c = &mut self.tiles[b][off(gx, gy)];
                if *c == 0 {
                    self.len += 1;
                }
                *c = (*c).max(cost);
            }
            None => {
                let e = self.overflow.entry(pack_xy(gx, gy)).or_insert(0);
                if *e == 0 {
                    self.len += 1;
                }
                *e = (*e).max(cost);
            }
        }
    }

    /// Cover a batch's bounding box (cells) with one table growth.
    pub fn reserve_cells(&mut self, gx_lo: i32, gy_lo: i32, gx_hi: i32, gy_hi: i32) {
        self.reserve(gx_lo >> SHIFT, gy_lo >> SHIFT, gx_hi >> SHIFT, gy_hi >> SHIFT);
    }

    /// Remove every cost. Blocks are zeroed and kept for reuse; the table
    /// keeps its window.
    pub fn clear(&mut self) {
        for i in 0..self.used {
            let (tx, ty) = self.keys[i];
            if let Some(s) = self.slot(tx, ty) {
                self.table[s] = NONE;
            }
            self.tiles[i].fill(0);
        }
        self.keys.clear();
        self.used = 0;
        self.overflow.clear();
        self.spilled = false;
        self.len = 0;
    }

    /// Release the block pool and excess capacity.
    pub fn shrink_to_fit(&mut self) {
        self.tiles.truncate(self.used);
        self.tiles.shrink_to_fit();
        self.keys.shrink_to_fit();
        self.overflow.shrink_to_fit();
        if self.len == 0 {
            self.tw = 0;
            self.th = 0;
            self.table = Vec::new();
        }
    }

    /// Visit every present cell as (pack_xy key, cost).
    pub fn for_each(&self, mut f: impl FnMut(u64, i32)) {
        for i in 0..self.used {
            let (tx, ty) = self.keys[i];
            let t = &self.tiles[i];
            for (o, &v) in t.iter().enumerate() {
                if v != 0 {
                    let gx = (tx << SHIFT) | (o as i32 & MASK);
                    let gy = (ty << SHIFT) | (o as i32 >> SHIFT);
                    f(pack_xy(gx, gy), v);
                }
            }
        }
        for (&k, &v) in self.overflow.iter() {
            f(k, v);
        }
    }

    /// Bytes held (table, blocks incl. pool, overflow estimate).
    pub fn heap_bytes(&self) -> usize {
        self.table.capacity() * 4
            + self.tiles.len() * CELLS * 4
            + self.keys.capacity() * 8
            + self.overflow.capacity() * 13
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(s: &mut u64) -> u64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        *s >> 33
    }

    fn check(g: &ProxGrid, m: &FxHashMap<u64, i32>, probes: &[(i32, i32)]) {
        assert_eq!(g.len(), m.len());
        for &(x, y) in probes {
            let want = m.get(&pack_xy(x, y)).copied().unwrap_or(0);
            assert_eq!(g.get(x, y), want, "cell {x},{y}");
        }
        let mut seen: FxHashMap<u64, i32> = FxHashMap::default();
        g.for_each(|k, v| {
            assert!(seen.insert(k, v).is_none());
        });
        assert_eq!(&seen, m);
    }

    fn run(seed: u64, span: i32, far: bool) {
        let mut s = seed;
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        for round in 0..4 {
            let mut probes = Vec::new();
            for _ in 0..4000 {
                let mut x = (lcg(&mut s) % (2 * span as u64)) as i32 - span;
                let mut y = (lcg(&mut s) % (2 * span as u64)) as i32 - span;
                if far && lcg(&mut s) % 50 == 0 {
                    x = x.wrapping_mul(1 << 14);
                    y = y.wrapping_add(i32::MIN / 2);
                }
                let c = 1 + (lcg(&mut s) % 1000) as i32;
                g.set_max(x, y, c);
                let e = m.entry(pack_xy(x, y)).or_insert(0);
                *e = (*e).max(c);
                probes.push((x, y));
                probes.push((x + 1, y - 1));
            }
            check(&g, &m, &probes);
            let c = g.clone();
            check(&c, &m, &probes);
            if round % 2 == 1 {
                g.clear();
                m.clear();
                check(&g, &m, &probes);
            }
        }
        g.shrink_to_fit();
        check(&g, &m, &[]);
    }

    #[test]
    fn matches_hashmap_dense() {
        for seed in 1..20 {
            run(seed, 70, false);
        }
    }

    #[test]
    fn matches_hashmap_far_coordinates() {
        for seed in 1..20 {
            run(seed, 3000, true);
        }
    }

    #[test]
    fn tile_cap_spills_to_overflow() {
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        // one cell per tile, more tiles than the cap
        let n = (TILE_CAP as i32) + 500;
        let row = 300;
        let mut probes = Vec::new();
        for i in 0..n {
            let (x, y) = ((i % row) * SIDE, (i / row) * SIDE);
            g.set_max(x, y, 1 + i % 7);
            *m.entry(pack_xy(x, y)).or_insert(0) = 1 + i % 7;
            if i % 97 == 0 {
                probes.push((x, y));
                probes.push((x + 1, y));
            }
        }
        assert!(g.spilled && !g.overflow.is_empty());
        check(&g, &m, &probes);
        g.clear();
        m.clear();
        g.set_max(5, 5, 3);
        m.insert(pack_xy(5, 5), 3);
        assert!(!g.spilled);
        check(&g, &m, &[(5, 5), (6, 5)]);
    }
}
