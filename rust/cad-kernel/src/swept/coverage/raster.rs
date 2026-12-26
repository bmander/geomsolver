//! Analytic line/triangle intersections. Use the same half-open rule
//! on every shared edge, including between adjacent motion intervals.
use super::prism::Skin;
use crate::util::{
    par,
    space::{cross, norm, scale, sub},
};
use crate::{mesh::Mesh, trajectory::Motion, KernelError, V};
#[derive(Clone, Copy)]
pub(super) struct Grid {
    pub origin: V,
    pub count: [usize; 3],
    pub d: f64,
}
impl Grid {
    pub fn new(mesh: &Mesh, poses: &[Motion], d: f64) -> Result<Self, KernelError> {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut include = |p: V| {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        };
        for &p in &mesh.pts {
            include(p)
        }
        let (l, h) = (lo, hi);
        lo = [f64::INFINITY; 3];
        hi = [f64::NEG_INFINITY; 3];
        for pose in poses {
            for a in 0..8 {
                let p = pose.point([0, 1, 2].map(|k| if a & (1 << k) == 0 { l[k] } else { h[k] }));
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        let count = [0, 1, 2].map(|k| ((hi[k] - lo[k]) / d + 6.).ceil() as usize);
        if count[0]
            .saturating_mul(count[1])
            .max(count[1].saturating_mul(count[2]))
            .max(count[2].saturating_mul(count[0]))
            > 4_000_000
            || count.iter().any(|&n| !(6..=8192).contains(&n))
            || count.map(|x| x as u64).into_iter().product::<u64>() > 2_000_000_000
        {
            return Err(KernelError::failed("sweep grid exceeds addressable domain"));
        }
        let origin = [0, 1, 2].map(|k| lo[k] - [2.371, 2.527, 2.683][k] * d);
        Ok(Self { origin, count, d })
    }
}
#[derive(Clone, Copy)]
pub(super) struct Hit {
    pub height: f64,
    pub n: [f32; 3],
}

pub(super) struct Lines {
    pub grid: Grid,
    pub axes: [Vec<Vec<Hit>>; 3],
}
impl Lines {
    fn empty(grid: Grid) -> Self {
        let axes =
            [0, 1, 2].map(|k| vec![vec![]; grid.count[(k + 1) % 3] * grid.count[(k + 2) % 3]]);
        Self { axes, grid }
    }
    fn triangle(&mut self, a: V, b: V, c: V, sign: i8) {
        let n = cross(sub(b, a), sub(c, a));
        let size = norm(n);
        if size == 0. {
            return;
        }
        let unit = scale(n, sign as f64 / size).map(|x| x as f32);
        let g = self.grid;
        let [a, b, c] = [a, b, c].map(|p| scale(sub(p, g.origin), 1. / g.d));
        for k in 0..3 {
            if unit[k] == 0. {
                continue;
            }
            let i = (k + 1) % 3;
            let j = (k + 2) % 3;
            let (mut l, mut m, mut h) = (a, b, c);
            if l[j] > m[j] {
                std::mem::swap(&mut l, &mut m)
            }
            if m[j] > h[j] {
                std::mem::swap(&mut m, &mut h)
            }
            if l[j] > m[j] {
                std::mem::swap(&mut l, &mut m)
            }
            for y in l[j].ceil() as usize..h[j].ceil() as usize {
                let cut = |p: V, q: V| {
                    let t = (y as f64 - p[j]) / (q[j] - p[j]);
                    [p[i] + (q[i] - p[i]) * t, p[k] + (q[k] - p[k]) * t]
                };
                let mut left = cut(l, h);
                let mut right = if (y as f64) < m[j] {
                    cut(l, m)
                } else {
                    cut(m, h)
                };
                if left[0] > right[0] {
                    std::mem::swap(&mut left, &mut right)
                }
                for x in left[0].ceil() as usize..right[0].ceil() as usize {
                    let height = left[1]
                        + (right[1] - left[1]) * ((x as f64 - left[0]) / (right[0] - left[0]));
                    self.axes[k][y * g.count[i] + x].push(Hit { height, n: unit });
                }
            }
        }
    }
    pub fn new(mesh: &Mesh, poses: &[Motion], d: f64) -> Result<Self, KernelError> {
        let grid = Grid::new(mesh, poses, d)?;
        let skin = Skin::new(mesh)?;
        let steps = poses.len() - 1;
        let workers = steps.min(par::threads()).min(4);
        let parts = par::indices(workers, |w| {
            let mut lines = Self::empty(grid);
            skin.project(
                &mesh.pts,
                poses,
                w * steps / workers,
                (w + 1) * steps / workers,
                |a, b, c, s| lines.triangle(a, b, c, s),
            );
            lines
        });
        // joined in the order of the steps, however many shared them: hits of one height are
        // taken in the order they were made, and so must not stand in the order of the shares
        let mut parts = parts.into_iter();
        let mut all = parts.next().unwrap();
        for part in parts {
            for (out, more) in all.axes.iter_mut().zip(part.axes) {
                for (a, mut b) in out.iter_mut().zip(more) {
                    if a.is_empty() {
                        *a = b
                    } else {
                        a.append(&mut b)
                    }
                }
            }
        }
        for (k, axis) in all.axes.iter_mut().enumerate() {
            for line in axis {
                line.sort_by(|a, b| a.height.total_cmp(&b.height));
                let mut depth = 0i32;
                let mut len = 0;
                for i in 0..line.len() {
                    let h = line[i];
                    let before = depth;
                    depth += if h.n[k] < 0. { 1 } else { -1 };
                    if depth < 0 {
                        return Err(KernelError::failed("negative coverage on sweep ray"));
                    }
                    if depth == 0 || before == 0 {
                        if len > 0 && (line[len - 1].height - h.height).abs() < 1e-9 {
                            len -= 1
                        } else {
                            line[len] = h;
                            len += 1
                        }
                    }
                }
                if depth != 0 {
                    return Err(KernelError::failed("unbalanced sweep ray"));
                }
                line.truncate(len);
            }
        }
        Ok(all)
    }
    pub fn volumes(&self) -> V {
        [0, 1, 2].map(|k| {
            self.axes[k]
                .iter()
                .flat_map(|line| line.chunks_exact(2))
                .map(|p| p[1].height - p[0].height)
                .sum::<f64>()
                * self.grid.d.powi(3)
        })
    }
}
