//! THE COSTS OF THE WAYS, A TILE AT A TIME (plan_search.rs, `swept`).
//!
//! A search in the order of its costs jumps about the board, and most of a costly one is waiting for memory. The costs themselves need
//! no order: a tile of 32 x 32 places, all layers, is swept until nothing in it gets cheaper, then its neighbours that gain by it are, the
//! least estimate first, until no tile is left that could hold a way cheaper than the best. The costs are whole numbers of a small unit, each
//! step's rounded down, so that a way is never more than a few units a step too cheap however dear it is; what comes back is every cell that
//! may lie on a best way or on one that costs the same within that, and the exact search then runs on those.

pub const TILE: usize = 5;
pub const T: usize = 1 << TILE;
/// a tile with a rim of one cell about it
pub const P: usize = T + 2;
/// no way, no step (four of them still fit a word)
pub const INF: u32 = 1 << 30;
/// what a step that costs more is taken to cost: a way with one is never told from one that costs too much to be counted
pub const CAP: u32 = INF - 64;

/// a tile's cells on one layer: what a straight step onto each costs (INF: none may), 0 where a diagonal may pass beside it, else INF
#[derive(Clone)]
pub struct Cells {
    pub cost: [[u32; T]; T],
    pub wall: [[u32; P]; P],
    pub g: [[u32; T]; T],
    pub turned: [[u32; T]; T],
    pub wall_turned: [[u32; P]; P],
}

impl Cells {
    pub fn shut() -> Cells {
        Cells { cost: [[INF; T]; T], wall: [[INF; P]; P], g: [[INF; T]; T], turned: [[INF; T]; T], wall_turned: [[INF; P]; P] }
    }
}

/// a tile's places: the estimate to go, what a via there costs (INF: none fits)
#[derive(Clone)]
pub struct Places {
    pub est: [[u32; T]; T],
    pub via: [[u32; T]; T],
}

type Pad = [[u32; P]; P];
const SQ2: f32 = std::f32::consts::SQRT_2;

/// a slanted step where a straight one costs `c`
#[inline(always)]
pub fn slanted(c: u32) -> u32 {
    (c as f32 * SQ2) as u32
}

#[cfg(target_arch = "x86_64")]
mod wide {
    use super::*;
    use std::arch::x86_64::*;

    #[inline]
    #[target_feature(enable = "avx2")]
    unsafe fn load(at: *const u32) -> __m256i {
        _mm256_loadu_si256(at.cast())
    }

    /// rows j0.. in the order given, each from the one before it (`from` = -1: above, 1: below). true: something got cheaper
    #[target_feature(enable = "avx2")]
    unsafe fn sweep(g: &mut Pad, c: &[[u32; T]; T], wall: &[[u32; P]; P], down: bool) -> bool {
        let sq = _mm256_set1_ps(SQ2);
        let mut same = _mm256_set1_epi32(-1);
        let first = if down { 0 } else { P - 1 };
        let p = g[first].as_ptr();
        let mut up = [load(p.add(1)), load(p.add(9)), load(p.add(17)), load(p.add(25))];
        let mut from = first;
        for z in 0..T {
            let j = if down { z + 1 } else { T - z };
            let (l, r) = (_mm256_set1_epi32(g[from][0] as i32), _mm256_set1_epi32(g[from][P - 1] as i32));
            let left = [l, up[0], up[1], up[2]];
            let right = [up[1], up[2], up[3], r];
            let (cost, wu, wj, gp) = (c[j - 1].as_ptr(), wall[from].as_ptr(), wall[j].as_ptr(), g[j].as_mut_ptr());
            let mut now = up;
            for k in 0..4 {
                let o = 8 * k;
                let at = load(cost.add(o));
                let slant = _mm256_cvttps_epi32(_mm256_mul_ps(_mm256_cvtepi32_ps(at), sq));
                let slant = _mm256_max_epu32(slant, load(wu.add(o + 1)));
                let nw = _mm256_max_epu32(slant, load(wj.add(o)));
                let ne = _mm256_max_epu32(slant, load(wj.add(o + 2)));
                let a = _mm256_permute2x128_si256(left[k], up[k], 0x21);
                let a = _mm256_alignr_epi8(up[k], a, 12);
                let b = _mm256_permute2x128_si256(up[k], right[k], 0x21);
                let b = _mm256_alignr_epi8(b, up[k], 4);
                let m = _mm256_min_epu32(_mm256_add_epi32(a, nw), _mm256_add_epi32(b, ne));
                let m = _mm256_min_epu32(m, _mm256_add_epi32(up[k], at));
                let was = load(gp.add(o + 1));
                now[k] = _mm256_min_epu32(m, was);
                same = _mm256_and_si256(same, _mm256_cmpeq_epi32(now[k], was));
                _mm256_storeu_si256(gp.add(o + 1).cast(), now[k]);
            }
            up = now;
            from = j;
        }
        _mm256_movemask_epi8(same) != -1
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
                let r: [__m256; 8] = std::array::from_fn(|k| _mm256_loadu_ps(a[y + k].as_ptr().add(x).cast()));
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
                    _mm256_storeu_ps(b[x + k].as_mut_ptr().add(y).cast(), _mm256_permute2f128_ps(s[k], s[k + 4], 0x20));
                    _mm256_storeu_ps(b[x + k + 4].as_mut_ptr().add(y).cast(), _mm256_permute2f128_ps(s[k], s[k + 4], 0x31));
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
                let x = m[i].max(w[i + 1]);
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
