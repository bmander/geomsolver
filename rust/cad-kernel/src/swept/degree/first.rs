//! The first Newton step of every restart of a cell at once. Nine in ten
//! leave the cell on it. The line is taken into the source's coordinates at
//! each instant, so that what depends on the source alone is kept. This only
//! leaves starts out: what may stay is solved from the beginning in
//! solve.rs. See lean/FirstStep.lean.
use super::{index::Seed, solve::Source, *};

/// The motion at an instant many cells are restarted from.
pub(super) struct Instant {
    pub pose: Motion,
    // Where it takes the axes.
    turn: [V; 3],
    twist: Twist,
    // The rate of the body velocity, affine in the point: its columns and
    // its value at the origin.
    rate: Option<([V; 3], V)>,
}
fn turned(pose: &Motion) -> [V; 3] {
    [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|x| pose.vector(x))
}
impl Instant {
    pub fn new(path: &Trajectory, t: f64) -> Result<Self, KernelError> {
        let pose = path.at(t)?;
        let at = |p| path.body_velocity_rate(t, p);
        let rate = at([0.; 3]).and_then(|o| {
            let x = sub(at([1., 0., 0.])?, o);
            let y = sub(at([0., 1., 0.])?, o);
            Some(([x, y, sub(at([0., 0., 1.])?, o)], o))
        });
        Ok(Self {
            pose,
            turn: turned(&pose),
            twist: Twist::body(pose),
            rate,
        })
    }
}

/// How many starts are read together.
const N: usize = 4;
type Lane = [f64; N];
type Lanes = [Lane; 3];

#[inline(always)]
fn each(f: impl Fn(usize) -> f64) -> Lane {
    std::array::from_fn(f)
}
#[inline(always)]
fn along(d: V, x: &Lanes) -> Lane {
    each(|i| d[0] * x[0][i] + d[1] * x[1][i] + d[2] * x[2][i])
}
#[inline(always)]
fn inner(a: &Lanes, b: &Lanes) -> Lane {
    each(|i| a[0][i] * b[0][i] + a[1][i] * b[1][i] + a[2][i] * b[2][i])
}
#[inline(always)]
fn outer(a: &Lanes, b: &Lanes) -> Lanes {
    [(1, 2), (2, 0), (0, 1)].map(|(j, k)| each(|i| a[j][i] * b[k][i] - a[k][i] * b[j][i]))
}
#[inline(always)]
fn affine(columns: &[V; 3], origin: V, p: &Lanes) -> Lanes {
    [0, 1, 2].map(|k| {
        let [x, y, z] = columns.map(|c| c[k]);
        each(|i| origin[k] + x * p[0][i] + y * p[1][i] + z * p[2][i])
    })
}

/// Up to `N` starts on a source, those left over a repeat of the first.
enum Block {
    Patch {
        p: Lanes,
        a: Lanes,
        b: Lanes,
        n: Lanes,
        // The normal's derivatives, and what they gain as the source turns.
        nu: Lanes,
        nv: Lanes,
        an: Lanes,
        bn: Lanes,
    },
    Curve {
        p: Lanes,
        a: Lanes,
    },
    // A patch at either end of the motion.
    Flat {
        p: Lanes,
        a: Lanes,
        b: Lanes,
    },
}

/// The starts of a cell on its source, in the order they are tried.
pub(super) struct Starts {
    pub sources: Vec<Source>,
    at: Vec<Uv>,
    blocks: Vec<Block>,
}
impl Starts {
    pub fn new(sources: Vec<Source>, at: Vec<Uv>) -> Self {
        let blocks = sources
            .chunks(N)
            .map(|part| {
                let lanes = |f: &dyn Fn(&Source) -> V| -> Lanes {
                    let v: [V; N] = std::array::from_fn(|i| f(part.get(i).unwrap_or(&part[0])));
                    [0, 1, 2].map(|k| each(|i| v[i][k]))
                };
                let jet = |k: usize| {
                    lanes(&|s| match s {
                        Source::Patch(jet) => jet[k],
                        Source::Curve(p, a) => [*p, *a][k.min(1)],
                        Source::Flat(p, a, b) => [*p, *a, *b][k.min(2)],
                    })
                };
                let (p, a) = (jet(0), jet(1));
                if matches!(part[0], Source::Curve(..)) {
                    return Block::Curve { p, a };
                }
                if matches!(part[0], Source::Flat(..)) {
                    return Block::Flat { p, a, b: jet(2) };
                }
                let [b, aa, ab, bb] = [2, 3, 4, 5].map(jet);
                let n = outer(&a, &b);
                let sum = |x: Lanes, y: Lanes| [0, 1, 2].map(|k| each(|i| x[k][i] + y[k][i]));
                Block::Patch {
                    nu: sum(outer(&aa, &b), outer(&a, &ab)),
                    nv: sum(outer(&ab, &b), outer(&a, &bb)),
                    an: outer(&a, &n),
                    bn: outer(&b, &n),
                    p,
                    a,
                    b,
                    n,
                }
            })
            .collect();
        Self {
            sources,
            at,
            blocks,
        }
    }

    /// The starts at `t` that may stay by the cell, a bit each. All of them
    /// where the motion `now` is needed and not given.
    pub fn staying(
        &self,
        seed: &Seed,
        line: Line,
        pose: &Motion,
        now: Option<&Instant>,
        t: f64,
        tol: f64,
    ) -> u32 {
        let turn = now.map_or_else(|| turned(pose), |now| now.turn);
        let [lx, ly] = [line.x, line.y].map(|d| turn.map(|x| dot(d, x)));
        let o = sub(pose.point([0.; 3]), line.origin);
        let [ox, oy] = [dot(line.x, o), dot(line.y, o)];
        let velocity = now.map(|now| {
            let w = now.twist.omega;
            (now, w, [[0., w[2], -w[1]], [-w[2], 0., w[0]], [w[1], -w[0], 0.]])
        });
        // How far from the middle `solve` allows, with room for rounding.
        let reach = |k: usize| (seed.hi[k] - seed.lo[k]) * 1.2501;
        let from = |k: usize, x: f64| x - 0.5 * (seed.lo[k] + seed.hi[k]);
        // Whether x - step/det is too far, where det can be trusted.
        let left = |k: usize, x: &Lane, step: &Lane, det: &Lane| -> [bool; N] {
            let r = reach(k);
            std::array::from_fn(|i| (x[i] * det[i] - step[i]).abs() > r * det[i].abs())
        };
        let time = [from(2, t); N];
        let mut all = 0u32;
        for (j, block) in self.blocks.iter().enumerate() {
            let at = |k: usize| each(|i| self.at.get(j * N + i).map_or(0., |x| from(k, x[k])));
            let row = |p: &Lanes, l: V, o: f64| {
                let x = along(l, p);
                each(|i| x[i] + o)
            };
            // Two unknowns: the parameter along a, and the one along w,
            // which is the `k`th and starts at `s`.
            let plane = |p: &Lanes, a: &Lanes, w: &Lanes, k: usize, s: &Lane| -> [bool; N] {
                let (rx, ry) = (row(p, lx, ox), row(p, ly, oy));
                let (ax, ay) = (along(lx, a), along(ly, a));
                let (wx, wy) = (along(lx, w), along(ly, w));
                let det = each(|i| ax[i] * wy[i] - wx[i] * ay[i]);
                let du = each(|i| wy[i] * rx[i] - wx[i] * ry[i]);
                let dw = each(|i| ax[i] * ry[i] - ay[i] * rx[i]);
                let sure =
                    each(|i| 1e-9 * (ax[i].abs() + wx[i].abs()) * (ay[i].abs() + wy[i].abs()));
                let (u, w) = (left(0, &at(0), &du, &det), left(k, s, &dw, &det));
                std::array::from_fn(|i| {
                    (det[i].abs() > sure[i])
                        & (rx[i].abs() + ry[i].abs() > 2. * tol)
                        & (u[i] | w[i])
                })
            };
            let gone: [bool; N] = match block {
                Block::Flat { p, a, b } => plane(p, a, b, 1, &at(1)),
                Block::Curve { p, a } => {
                    let Some((now, _, spin)) = &velocity else {
                        return u32::MAX;
                    };
                    plane(p, a, &affine(spin, now.twist.v0, p), 2, &time)
                }
                Block::Patch {
                    p,
                    a,
                    b,
                    n,
                    nu,
                    nv,
                    an,
                    bn,
                } => {
                    let Some((now, w, spin)) = &velocity else {
                        return u32::MAX;
                    };
                    let Some((columns, origin)) = &now.rate else {
                        return u32::MAX;
                    };
                    let vel = affine(spin, now.twist.v0, p);
                    let rate = affine(columns, *origin, p);
                    let (rx, ry) = (row(p, lx, ox), row(p, ly, oy));
                    let rn = inner(n, &vel);
                    let x = [along(lx, a), along(lx, b), along(lx, &vel)];
                    let y = [along(ly, a), along(ly, b), along(ly, &vel)];
                    let turned = |dn: &Lanes, c: &Lanes| {
                        let (s, r) = (inner(dn, &vel), along(*w, c));
                        each(|i| s[i] + r[i])
                    };
                    let g = [turned(nu, an), turned(nv, bn), inner(n, &rate)];
                    let (yg, gx, xy) = (outer(&y, &g), outer(&g, &x), outer(&x, &y));
                    let det = inner(&x, &yg);
                    let step = |k: usize| {
                        each(|i| yg[k][i] * rx[i] + gx[k][i] * ry[i] + xy[k][i] * rn[i])
                    };
                    let sum = |v: &Lanes| each(|i| v[0][i].abs() + v[1][i].abs() + v[2][i].abs());
                    let (sx, sy, sg) = (sum(&x), sum(&y), sum(&g));
                    let u = left(0, &at(0), &step(0), &det);
                    let v = left(1, &at(1), &step(1), &det);
                    let t = left(2, &time, &step(2), &det);
                    std::array::from_fn(|i| {
                        (det[i].abs() > 1e-9 * sx[i] * sy[i] * sg[i])
                            & (rx[i].abs() + ry[i].abs() > 2. * tol)
                            & (u[i] | v[i] | t[i])
                    })
                }
            };
            for (i, gone) in gone.into_iter().enumerate() {
                all |= u32::from(!gone) << (j * N + i);
            }
        }
        all & (u32::MAX >> (32 - self.sources.len().clamp(1, 32)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_start_left_out_had_no_root() {
        let tool = crate::build::prism(
            &crate::build::disc([0.; 3], [0., 0., 1.], 1.),
            -1.,
            1.,
        )
        .unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 1., 2.], [3., 1., 2.]],
            [1., -0.7, 0.4],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let (mut out, mut kept, mut ends) = (0, 0, 0);
        for d in [[0.18, 1., -0.12], [1., 0.1, 0.], [-0.6, 0.3, 1.]] {
            let line = Line::new([1.2, 0.6, 1.1], d).unwrap();
            for s in env.index.crossed(line) {
                let Some(starts) = env.index.starts(&env, s) else {
                    continue;
                };
                for (n, starts) in [2, 4].into_iter().zip(starts) {
                    // A patch at either end has one instant of its own.
                    let slab = env.slab(s).map(|v| &v.at[n / 4]);
                    for j in 0..slab.map_or(1, Vec::len) {
                        let now = slab.map(|v| &v[j]);
                        let t = solve::start(s.lo[2], s.hi[2], n, j);
                        let pose = env.pose(t).unwrap();
                        let bits = starts.staying(s, line, &pose, now, t, env.tol);
                        for (i, uv) in starts.at.iter().enumerate() {
                            if bits & (1 << i) != 0 {
                                kept += 1;
                                continue;
                            }
                            out += 1;
                            ends += usize::from(now.is_none());
                            assert!(env.solve(s, line, [uv[0], uv[1], t]).is_none());
                        }
                    }
                }
            }
        }
        assert!(out > 100 && kept > 100 && ends > 10, "{out} {kept} {ends}");
    }
}
