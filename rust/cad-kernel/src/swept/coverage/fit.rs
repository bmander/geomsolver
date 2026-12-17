//! Reconstruct the skin on a coarser subgrid of the measured lines.
use super::raster::Lines;
use crate::swept::arranged::patches::{self, Grid, Root};
use crate::{
    topo::Brep,
    util::space::{add, dot, scale, sub},
    KernelError, V,
};

impl Lines {
    fn index(&self, p: V) -> [usize; 3] {
        let g = self.grid;
        [0, 1, 2].map(|k| (((p[k] - g.origin[k]) / g.d).round() as usize).min(g.count[k] - 1))
    }

    fn side(&self, p: V) -> f64 {
        let [x, y, _] = self.index(p);
        let g = self.grid;
        let line = &self.axes[2][x + g.count[0] * y];
        let z = (p[2] - g.origin[2]) / g.d;
        if line.partition_point(|h| h.height < z) % 2 != 0 {
            -1.
        } else {
            1.
        }
    }

    fn root(&self, p: V, k: usize, l: f64, m: usize) -> Result<Root, KernelError> {
        let x = self.index(p);
        let i = (k + 1) % 3;
        let j = (k + 2) % 3;
        let g = self.grid;
        let line = &self.axes[k][x[i] + g.count[i] * x[j]];
        let h = line
            .iter()
            .filter(|h| {
                h.height >= x[k] as f64 && h.height < (x[k] + m) as f64 && (h.n[k] > 0.) == (l < 0.)
            })
            .min_by(|a, b| {
                (a.height - x[k] as f64 - m as f64 * 0.5)
                    .abs()
                    .total_cmp(&(b.height - x[k] as f64 - m as f64 * 0.5).abs())
            })
            .ok_or_else(|| KernelError::failed("inconsistent sweep ray crossing"))?;
        let mut p = p;
        p[k] = g.origin[k] + g.d * h.height;
        Ok(Root {
            p,
            n: h.n.map(f64::from),
        })
    }
    fn fit_point(&self, p: V, limit: f64) -> V {
        let g = self.grid;
        let x = self.index(p);
        let mut best = f64::INFINITY;
        let mut step = [0.; 3];
        for k in 0..3 {
            let i = (k + 1) % 3;
            let j = (k + 2) % 3;
            for a in x[i].saturating_sub(1)..=(x[i] + 1).min(g.count[i] - 1) {
                for b in x[j].saturating_sub(1)..=(x[j] + 1).min(g.count[j] - 1) {
                    let mut q = [0.; 3];
                    q[i] = g.origin[i] + a as f64 * g.d;
                    q[j] = g.origin[j] + b as f64 * g.d;
                    for h in &self.axes[k][a + b * g.count[i]] {
                        q[k] = g.origin[k] + h.height * g.d;
                        let diff = sub(q, p);
                        let r = dot(diff, diff);
                        if r < best {
                            best = r;
                            let n = h.n.map(f64::from);
                            step = scale(n, dot(diff, n).clamp(-limit, limit))
                        }
                    }
                }
            }
        }
        add(p, step)
    }
    pub fn fit(&self, m: usize, tol: f64) -> Result<Brep, KernelError> {
        let g = self.grid;
        let count = g.count.map(|n| (n - 1) / m + 3);
        if count
            .iter()
            .try_fold(1usize, |n, &x| n.checked_mul(x))
            .is_none_or(|n| n > 10_000_000)
        {
            return Err(KernelError::failed("sweep panel grid exceeds budget"));
        }
        let d = m as f64 * g.d;
        let grid = Grid {
            origin: g.origin.map(|x| x - d),
            count,
            stride: [1, count[0], count[0] * count[1]],
            d,
        };
        let mut vals = (0..count.iter().product())
            .map(|i| self.side(grid.point(i)))
            .collect::<Vec<_>>();
        let changed = clean(&grid, &mut vals);
        let (v, p) = patches::arrange(&grid, &|x| self.side(x), &vals, |i, k, l, _| {
            if changed[i] || changed[i + grid.stride[k]] {
                let mut n = [0.; 3];
                n[k] = -l;
                let mut p = grid.point(i);
                p[k] += d * if changed[i] { 0.2 } else { 0.8 };
                return Ok(Root { p, n });
            }
            self.root(grid.point(i), k, l, m)
        })?;
        patches::sew(
            &v,
            &p,
            |x, l| self.fit_point(x, l),
            d,
            tol,
            false,
            |nets| self.prepare(nets, &grid),
        )
    }
}

// A checkerboard face or a pair of opposite isolated corners
// admits disjoint cycles in one cell. Resolve these sub-grid
// ambiguities by connecting the material through the corner with
// most material neighbours. Only add, so the iteration terminates.
fn clean(grid: &Grid, vals: &mut [f64]) -> Vec<bool> {
    let mut changed = vec![false; vals.len()];
    let s = grid.stride;
    let offsets: [usize; 8] =
        std::array::from_fn(|i| (0..3).filter(|k| i & (1 << k) != 0).map(|k| s[k]).sum());
    let mut active = Vec::new();
    for i in 0..vals.len() - offsets[7] {
        if (0..2).any(|k| i / s[k] % grid.count[k] + 1 == grid.count[k]) {
            continue;
        }
        if offsets.iter().any(|&j| vals[i + j] != vals[i]) {
            active.push(i)
        }
    }
    loop {
        let mut done = true;
        for &i in &active {
            let inside = offsets.map(|j| vals[i + j] < 0.);
            let mut ambiguous = false;
            for j in [0, 3, 5, 6] {
                for k in [3usize, 5, 6] {
                    let a = k & k.wrapping_neg();
                    if inside[j] == inside[j ^ k]
                        && inside[j] != inside[j ^ a]
                        && inside[j] != inside[j ^ a ^ k]
                    {
                        ambiguous = true;
                    }
                }
            }
            let n = inside.iter().filter(|&&x| x).count();
            if (n == 2 || n == 6)
                && (0..4).any(|j| inside[j] == (n == 2) && inside[j] == inside[j ^ 7])
            {
                ambiguous = true;
            }
            if !ambiguous {
                continue;
            }
            let j = (0..8)
                .filter(|&j| !inside[j])
                .max_by_key(|&j| {
                    let x = i + offsets[j];
                    (0..3).filter(|k| inside[j ^ (1 << k)]).count() * 8
                        + s.iter()
                            .filter(|&&h| x >= h && x + h < vals.len())
                            .map(|&h| (vals[x - h] < 0.) as usize + (vals[x + h] < 0.) as usize)
                            .sum::<usize>()
                })
                .unwrap();
            vals[i + offsets[j]] = -1.;
            changed[i + offsets[j]] = true;
            done = false;
        }
        if done {
            break;
        }
    }
    changed
}
