//! Local conservative reconstruction. Measure material in overlapping
//! neighbourhoods with a partition of unity of linear hats. Each hat
//! integrates exactly along a measured interval. On a fitted patch use
//! the same primitive as a flux, via the divergence theorem. This gives
//! a local displacement constraint without moving any shared seam.
use super::raster::Lines;
use crate::{
    util::space::{add, cross, norm, scale},
    V,
};

type Net = [[V; 3]; 3];
struct Lattice {
    origin: V,
    step: f64,
    stride: [usize; 3],
    cells: Vec<V>,
}
impl Lattice {
    fn coordinates(&self, p: V) -> [(usize, f64); 3] {
        [0, 1, 2].map(|k| {
            let t = (p[k] - self.origin[k]) / self.step;
            (t as usize * self.stride[k], t.fract())
        })
    }
    fn weights(&self, p: V) -> [(usize, f64); 8] {
        let ix = self.coordinates(p);
        std::array::from_fn(|j| {
            let mut a = 0;
            let mut w = 1.;
            for (k, &(i, r)) in ix.iter().enumerate() {
                a += i;
                if j & (1 << k) == 0 {
                    w *= 1. - r
                } else {
                    w *= r;
                    a += self.stride[k]
                }
            }
            (a, w)
        })
    }
    // The primitive at a crossing is one on every complete hat
    // below it and a quadratic on each of the two remaining hats.
    // Store first differences, then take one prefix sum per line.
    fn flux(&mut self, p: V, k: usize, q: f64) {
        let ix = self.coordinates(p);
        let (z, t) = ix[k];
        let i = (k + 1) % 3;
        let j = (k + 2) % 3;
        let pair = |a: usize| [(ix[a].0, 1. - ix[a].1), (ix[a].0 + self.stride[a], ix[a].1)];
        for (x, u) in pair(i) {
            for (y, v) in pair(j) {
                let a = x + y + z;
                let w = q * u * v * self.step / 3.;
                let l = 0.5 * (1. - t) * (1. - t);
                let r = 0.5 * t * t;
                self.cells[a - self.stride[k]][k] += w * l;
                self.cells[a][k] += w * (1. - l - r);
                self.cells[a + self.stride[k]][k] += w * r;
            }
        }
    }
    fn residual(mut self, count: [usize; 3]) -> Vec<f64> {
        for a in (0..self.cells.len()).rev() {
            for (k, &n) in count.iter().enumerate() {
                let s = self.stride[k];
                if a / s % n + 1 < n {
                    self.cells[a][k] += self.cells[a + s][k]
                }
            }
        }
        self.cells.into_iter().map(|p| p.iter().sum()).collect()
    }
}

fn integrate(net: &Net, lattice: &mut Lattice) -> V {
    let t = 0.5 * (0.6f64).sqrt();
    let quad = [(0.5 - t, 5. / 18.), (0.5, 4. / 9.), (0.5 + t, 5. / 18.)];
    let basis = |u: f64| [(1. - u) * (1. - u), 2. * u * (1. - u), u * u];
    let grad = |u: f64| [-2. * (1. - u), 2. - 4. * u, 2. * u];
    let eval = |x: [f64; 3], y: [f64; 3]| {
        let mut p = [0.; 3];
        for i in 0..3 {
            for j in 0..3 {
                p = add(p, scale(net[i][j], x[i] * y[j]));
            }
        }
        p
    };
    let mut gradient = [0.; 3];
    for (u, wu) in quad {
        for (v, wv) in quad {
            let p = eval(basis(u), basis(v));
            let n = scale(
                cross(eval(grad(u), basis(v)), eval(basis(u), grad(v))),
                wu * wv,
            );
            for (k, &q) in n.iter().enumerate() {
                lattice.flux(p, k, -q)
            }
            gradient = add(gradient, scale(n, basis(u)[1] * basis(v)[1]));
        }
    }
    gradient
}

impl Lines {
    pub fn conserve(&self, nets: &[Net], middle: &mut [(V, V)], d: f64) {
        let g = self.grid;
        let step = 6. * d;
        let count = g.count.map(|n| (n as f64 * g.d / step).ceil() as usize + 8);
        let mut lattice = Lattice {
            origin: g.origin.map(|x| x - 4. * step),
            step,
            stride: [1, count[0], count[0] * count[1]],
            cells: vec![[0.; 3]; count.iter().product()],
        };
        for k in 0..3 {
            let i = (k + 1) % 3;
            let j = (k + 2) % 3;
            for (a, line) in self.axes[k].iter().enumerate() {
                let mut p = [0.; 3];
                p[i] = g.origin[i] + (a % g.count[i]) as f64 * g.d;
                p[j] = g.origin[j] + (a / g.count[i]) as f64 * g.d;
                for h in line {
                    p[k] = g.origin[k] + h.height * g.d;
                    lattice.flux(p, k, h.n[k].signum() as f64 * g.d * g.d)
                }
            }
        }
        let mut area = vec![0.; lattice.cells.len()];
        let controls = nets
            .iter()
            .zip(middle.iter())
            .map(|(net, &(p, _))| {
                let n = integrate(net, &mut lattice);
                let l = norm(n);
                let weights = lattice.weights(p);
                for (a, w) in weights {
                    area[a] += w * l
                }
                (scale(n, 1. / l), weights)
            })
            .collect::<Vec<_>>();
        let residual = lattice.residual(count);
        for ((_, pole), (normal, weights)) in middle.iter_mut().zip(controls) {
            let distance = weights
                .iter()
                .map(|&(a, w)| w * residual[a] / area[a].max(0.01 * d * d))
                .sum::<f64>();
            *pole = add(*pole, scale(normal, distance.clamp(-0.32 * d, 0.32 * d)))
        }
    }
}
