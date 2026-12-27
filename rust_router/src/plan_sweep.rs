//! THE COSTS OF THE WAYS, A TILE AT A TIME (plan_search.rs, `swept`).
//!
//! A search in the order of its costs jumps about the board, and most of a costly one is waiting for memory. The costs themselves need
//! no order: a tile of 32 x 32 places, all layers, is swept until nothing in it gets cheaper, then its neighbours that gain by it are, the
//! least estimate first, until no tile is left that could hold a way cheaper than the best. The costs are single precision; what comes back
//! is every cell that may lie on a best way or on one that costs the same within that precision, and the exact search then runs on those.

pub const TILE: usize = 5;
pub const T: usize = 1 << TILE;
/// a tile with a rim of one cell about it
pub const P: usize = T + 2;
pub const INF: f32 = f32::INFINITY;

/// a tile's cells on one layer: what a straight step onto each costs (INF: none may), 0 where a diagonal may pass beside it, else INF
#[derive(Clone)]
pub struct Cells {
    pub cost: [[f32; T]; T],
    pub wall: [[f32; P]; P],
    pub g: [[f32; T]; T],
    pub turned: [[f32; T]; T],
    pub wall_turned: [[f32; P]; P],
}

impl Cells {
    pub fn shut() -> Cells {
        Cells { cost: [[INF; T]; T], wall: [[INF; P]; P], g: [[INF; T]; T], turned: [[INF; T]; T], wall_turned: [[INF; P]; P] }
    }
}

/// a tile's places: the estimate to go, what a via there costs (INF: none fits)
#[derive(Clone)]
pub struct Places {
    pub est: [[f32; T]; T],
    pub via: [[f32; T]; T],
}

type Pad = [[f32; P]; P];
const SQ2: f32 = std::f32::consts::SQRT_2;

#[cfg(target_arch = "x86_64")]
mod wide {
    use super::*;
    use std::arch::x86_64::*;

    /// rows j0.. in the order given, each from the one before it (`from` = -1: above, 1: below). true: something got cheaper
    #[target_feature(enable = "avx2")]
    unsafe fn sweep(g: &mut Pad, c: &[[f32; T]; T], wall: &[[f32; P]; P], down: bool) -> bool {
        let sq = _mm256_set1_ps(SQ2);
        let mut less = _mm256_setzero_ps();
        let first = if down { 0 } else { P - 1 };
        let p = g[first].as_ptr();
        let mut up = [_mm256_loadu_ps(p.add(1)), _mm256_loadu_ps(p.add(9)), _mm256_loadu_ps(p.add(17)), _mm256_loadu_ps(p.add(25))];
        let mut from = first;
        for z in 0..T {
            let j = if down { z + 1 } else { T - z };
            let (l, r) = (_mm256_set1_ps(g[from][0]), _mm256_set1_ps(g[from][P - 1]));
            let left = [l, up[0], up[1], up[2]];
            let right = [up[1], up[2], up[3], r];
            let (cost, wu, wj, gp) = (c[j - 1].as_ptr(), wall[from].as_ptr(), wall[j].as_ptr(), g[j].as_mut_ptr());
            let mut now = up;
            for k in 0..4 {
                let o = 8 * k;
                let at = _mm256_loadu_ps(cost.add(o));
                let slant = _mm256_add_ps(_mm256_mul_ps(at, sq), _mm256_loadu_ps(wu.add(o + 1)));
                let nw = _mm256_add_ps(slant, _mm256_loadu_ps(wj.add(o)));
                let ne = _mm256_add_ps(slant, _mm256_loadu_ps(wj.add(o + 2)));
                let a = _mm256_permute2f128_ps(left[k], up[k], 0x21);
                let a = _mm256_castsi256_ps(_mm256_alignr_epi8(_mm256_castps_si256(up[k]), _mm256_castps_si256(a), 12));
                let b = _mm256_permute2f128_ps(up[k], right[k], 0x21);
                let b = _mm256_castsi256_ps(_mm256_alignr_epi8(_mm256_castps_si256(b), _mm256_castps_si256(up[k]), 4));
                let m = _mm256_min_ps(_mm256_add_ps(a, nw), _mm256_add_ps(b, ne));
                let m = _mm256_min_ps(m, _mm256_add_ps(up[k], at));
                let was = _mm256_loadu_ps(gp.add(o + 1));
                now[k] = _mm256_min_ps(m, was);
                less = _mm256_or_ps(less, _mm256_cmp_ps(now[k], was, _CMP_LT_OQ));
                _mm256_storeu_ps(gp.add(o + 1), now[k]);
            }
            up = now;
            from = j;
        }
        _mm256_movemask_ps(less) != 0
    }

    #[target_feature(enable = "avx2")]
    unsafe fn turn(a: &Pad, b: &mut Pad) {
        for j in 0..P {
            for i in [0, P - 1] {
                b[i][j] = a[j][i];
                b[j][i] = a[i][j];
            }
        }
        for y in (1..=T).step_by(8) {
            for x in (1..=T).step_by(8) {
                let r: [__m256; 8] = std::array::from_fn(|k| _mm256_loadu_ps(a[y + k].as_ptr().add(x)));
                let t: [__m256; 8] = [
                    _mm256_unpacklo_ps(r[0], r[1]),
                    _mm256_unpackhi_ps(r[0], r[1]),
                    _mm256_unpacklo_ps(r[2], r[3]),
                    _mm256_unpackhi_ps(r[2], r[3]),
                    _mm256_unpacklo_ps(r[4], r[5]),
                    _mm256_unpackhi_ps(r[4], r[5]),
                    _mm256_unpacklo_ps(r[6], r[7]),
                    _mm256_unpackhi_ps(r[6], r[7]),
                ];
                let s: [__m256; 8] = [
                    _mm256_shuffle_ps(t[0], t[2], 0x44),
                    _mm256_shuffle_ps(t[0], t[2], 0xEE),
                    _mm256_shuffle_ps(t[1], t[3], 0x44),
                    _mm256_shuffle_ps(t[1], t[3], 0xEE),
                    _mm256_shuffle_ps(t[4], t[6], 0x44),
                    _mm256_shuffle_ps(t[4], t[6], 0xEE),
                    _mm256_shuffle_ps(t[5], t[7], 0x44),
                    _mm256_shuffle_ps(t[5], t[7], 0xEE),
                ];
                for k in 0..4 {
                    _mm256_storeu_ps(b[x + k].as_mut_ptr().add(y), _mm256_permute2f128_ps(s[k], s[k + 4], 0x20));
                    _mm256_storeu_ps(b[x + k + 4].as_mut_ptr().add(y), _mm256_permute2f128_ps(s[k], s[k + 4], 0x31));
                }
            }
        }
    }

    #[target_feature(enable = "avx2")]
    unsafe fn settle(g: &mut Pad, c: &Cells) -> bool {
        let mut any = false;
        let mut quiet = 0;
        let mut h: Pad = [[INF; P]; P];
        loop {
            for flat in [false, true] {
                if flat {
                    turn(g, &mut h);
                }
                let mut less = false;
                for down in [true, false] {
                    let l = if flat { sweep(&mut h, &c.turned, &c.wall_turned, down) } else { sweep(g, &c.cost, &c.wall, down) };
                    less |= l;
                    quiet = if l { 1 } else { quiet + 1 };
                    if quiet == 4 {
                        break;
                    }
                }
                any |= less;
                if flat && less {
                    turn(&h, g);
                }
                if quiet == 4 {
                    return any;
                }
            }
        }
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn tile(gs: &mut [Pad], tiles: &[Cells], open: &[bool], p: &Places, dirty: &mut [bool]) {
        // (a source's first step may be a via: they are asked once whether or not a step along a layer was cheaper)
        let mut first = true;
        loop {
            let mut any = std::mem::take(&mut first);
            for l in 0..gs.len() {
                if dirty[l] && open[l] {
                    any |= settle(&mut gs[l], &tiles[l]);
                }
                dirty[l] = false;
            }
            if !any {
                return;
            }
            super::vias(gs, tiles, open, p, dirty);
            if !dirty.iter().any(|&d| d) {
                return;
            }
        }
    }
}

#[inline(always)]
fn vias(gs: &mut [Pad], tiles: &[Cells], open: &[bool], p: &Places, dirty: &mut [bool]) {
    for j in 0..T {
        let mut m = [INF; T];
        for (g, _) in gs.iter().zip(open).filter(|(_, &o)| o) {
            for i in 0..T {
                let x = g[j + 1][i + 1];
                m[i] = if x < m[i] { x } else { m[i] };
            }
        }
        for i in 0..T {
            m[i] += p.via[j][i];
        }
        for (l, g) in gs.iter_mut().enumerate() {
            if !open[l] {
                continue;
            }
            let mut any = 0u32;
            let w = &tiles[l].wall[j + 1];
            for i in 0..T {
                let x = m[i] + w[i + 1];
                let y = g[j + 1][i + 1];
                any |= (x < y) as u32;
                g[j + 1][i + 1] = if x < y { x } else { y };
            }
            dirty[l] |= any != 0;
        }
    }
}

/// the same, its rows and columns changed about (the sweeps along a row are then sweeps down one)
pub fn turn(c: &mut Cells) {
    for j in 0..T {
        for i in 0..T {
            c.turned[i][j] = c.cost[j][i];
        }
    }
    for j in 0..P {
        for i in 0..P {
            c.wall_turned[i][j] = c.wall[j][i];
        }
    }
}

/// whether this machine can sweep eight cells at once: without it the search in order is no slower
pub fn able() -> bool {
    #[cfg(target_arch = "x86_64")]
    {
        std::arch::is_x86_feature_detected!("avx2")
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        false
    }
}

/// a tile, all its layers, until nothing gets cheaper (`able` first)
pub fn tile(gs: &mut [Pad], tiles: &[Cells], open: &[bool], p: &Places, dirty: &mut [bool]) {
    #[cfg(target_arch = "x86_64")]
    if able() {
        unsafe { wide::tile(gs, tiles, open, p, dirty) }
    }
}
