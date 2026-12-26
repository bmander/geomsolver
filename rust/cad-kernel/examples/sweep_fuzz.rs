//! **Sweeps fuzzed**: a tool drawn at random carried by a motion drawn at random, the solid
//! `swept::shell::sweep` makes of it held to what a sweep is.
//!
//! The oracle uses nothing of the sweep. Every tool has its signed distance written here in closed
//! form, and every motion its pose, so for a point `p`
//!
//! ```text
//! phi(p) = the least over t in [0, 1] of the tool's distance from the pose at t carried back to p
//! ```
//!
//! is known to `SLACK`, and `p` is in the sweep where `phi(p) <= 0`. A solid that is built is asked:
//!
//! * `check`: the kernel's own reading of its topology;
//! * `face`: `phi` is nought at points of every face (outside, a face stands off the sweep; inside,
//!   it is a wall the sweep covers);
//! * `inside`: a point is in the solid's mesh where `phi` says so, at points of the tool at random
//!   poses, about the box, and beside the faces.
//!
//! Every case is its seed's alone, and is run in a process of its own, so that one that panics, or
//! goes on for ever, is a finding and not the end of the run.
//!
//! `cargo run --release -p cad-kernel --example sweep_fuzz -- run [FROM] [TO] [KEEP]`
//! runs the seeds, `KEEP` (a tool's or a motion's name, or part of `tool/motion`) keeping some;
//! `-- one SEED` runs one and says more; `-- tools` holds the tools' distances to their B-reps,
//! `-- paths` the rates of the motions to their poses, and `-- mesh FILE` meshes a STEP file. `JOBS` (2) cases at once, `LIMIT` (60) seconds each,
//! `SIZE` (10) the tool's, `ROAD=door` asks the public sweep, `Solid::swept`, in its place, and
//! `EVEN=1` takes every motion at an even pace, which sweeps the same but for `back`,
//! `STRETCH=a,b` takes only that much of every motion, from `a` to `b` of [0, 1], and
//! `DUMP=file` writes the solid as STEP.
use cad_kernel::boolean::{boolean, Op};
use cad_kernel::trajectory::{Motion, Path, Trajectory};
use cad_kernel::util::{rng::Rng, space::*};
use cad_kernel::{build, mesh, swept, topo::Brep, KernelError};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;
use std::time::{Duration, Instant};

type V = [f64; 3];
type M = [[f64; 3]; 3];

/// How far `phi` may be above the true least.
const SLACK: f64 = 1e-4;
/// How far a face may stand off the sweep's boundary, for a tool of size 10.
const HELD: f64 = 1.5e-3;

// ---------------------------------------------------------------- tools

/// A solid known twice over: its signed distance here, its B-rep the kernel's.
#[derive(Clone, Debug)]
enum Tool {
    Ball(f64),
    Block(V),
    /// Radius, half height, about z.
    Drum(f64, f64),
    /// Radii at the foot and the top, half height, about z.
    Cone(f64, f64, f64),
    Ring(f64, f64),
    /// A convex polyhedron: its corners, its planes.
    Hull(Vec<V>, Vec<(V, f64)>),
    /// A block less another at its corner.
    Ell(V, V),
    /// A block with a round hole along z, off its middle.
    Bored(V, [f64; 2], f64),
    /// Two balls apart.
    Pair(f64, f64, f64),
    /// A drum with a block across it.
    Hammer(f64, f64, V),
}

fn boxed(p: V, h: V) -> f64 {
    let q: V = std::array::from_fn(|i| p[i].abs() - h[i]);
    length(q.map(|x| x.max(0.))) + q[0].max(q[1]).max(q[2]).min(0.)
}
fn drum(p: V, r: f64, h: f64) -> f64 {
    let (a, b) = (p[0].hypot(p[1]) - r, p[2].abs() - h);
    a.max(0.).hypot(b.max(0.)) + a.max(b).min(0.)
}

impl Tool {
    /// Negative inside. Where a tool is made of two, no more than the distance.
    fn distance(&self, p: V) -> f64 {
        match self {
            Tool::Ball(r) => length(p) - r,
            Tool::Block(h) => boxed(p, *h),
            Tool::Drum(r, h) => drum(p, *r, *h),
            Tool::Cone(a, b, h) => {
                let q = [p[0].hypot(p[1]), p[2]];
                let (dx, dy) = (b - a, 2. * h);
                let n = dx.hypot(dy);
                let side = ((q[0] - a) * dy - (q[1] + h) * dx) / n;
                let cap = q[1].abs() - h;
                if side <= 0. && cap <= 0. {
                    return side.max(cap);
                }
                let foot = |r: f64, z: f64| (q[0] - r).max(0.).hypot(q[1] - z);
                let t = (((q[0] - a) * dx + (q[1] + h) * dy) / (n * n)).clamp(0., 1.);
                let slant = (q[0] - a - t * dx).hypot(q[1] + h - t * dy);
                slant.min(foot(*a, -h)).min(foot(*b, *h))
            }
            Tool::Ring(a, r) => (p[0].hypot(p[1]) - a).hypot(p[2]) - r,
            Tool::Hull(_, planes) => planes.iter().map(|(n, d)| dot(*n, p) - d).fold(f64::NEG_INFINITY, f64::max),
            Tool::Ell(h, cut) => boxed(p, *h).max(-boxed(sub(p, *h), *cut)),
            Tool::Bored(h, [x, y], r) => boxed(p, *h).max(r - (p[0] - x).hypot(p[1] - y)),
            Tool::Pair(a, b, d) => (length(sub(p, [-d, 0., 0.])) - a).min(length(sub(p, [*d, 0., 0.])) - b),
            Tool::Hammer(r, h, head) => drum(p, *r, *h).min(boxed(sub(p, [0., 0., *h]), *head)),
        }
    }

    fn brep(&self) -> Result<Brep, KernelError> {
        let z = [0., 0., 1.];
        let block = |c: V, h: V| build::block(sub(c, h), add(c, h));
        match self {
            Tool::Ball(r) => build::sphere([0.; 3], z, *r),
            Tool::Block(h) => block([0.; 3], *h),
            Tool::Drum(r, h) => build::prism(&build::disc([0., 0., -h], z, *r), 0., 2. * h),
            Tool::Cone(a, b, h) => build::cone([0., 0., -h], z, *a, *b, 2. * h),
            Tool::Ring(a, r) => build::torus([0.; 3], z, *a, *r),
            Tool::Hull(points, _) => cad_kernel::hull(points),
            Tool::Ell(h, cut) => boolean(&block([0.; 3], *h)?, &block(*h, *cut)?, Op::Cut, 1e-7),
            Tool::Bored(h, [x, y], r) => {
                let hole = build::prism(&build::disc([*x, *y, -h[2] - 1.], z, *r), 0., 2. * h[2] + 2.)?;
                boolean(&block([0.; 3], *h)?, &hole, Op::Cut, 1e-7)
            }
            Tool::Pair(a, b, d) => {
                let (a, b) = (build::sphere([-d, 0., 0.], z, *a)?, build::sphere([*d, 0., 0.], z, *b)?);
                boolean(&a, &b, Op::Union, 1e-7)
            }
            Tool::Hammer(r, h, head) => {
                let shaft = build::prism(&build::disc([0., 0., -h], z, *r), 0., 2. * h)?;
                boolean(&shaft, &block([0., 0., *h], *head)?, Op::Union, 1e-7)
            }
        }
    }
}

/// The planes of the convex hull of a few points, every three of them tried.
fn planes(points: &[V]) -> Vec<(V, f64)> {
    let mut out: Vec<(V, f64)> = vec![];
    for i in 0..points.len() {
        for j in 0..points.len() {
            for k in 0..points.len() {
                let n = cross(sub(points[j], points[i]), sub(points[k], points[i]));
                let l = length(n);
                if l < 1e-9 {
                    continue;
                }
                let n = scale(n, 1. / l);
                let d = dot(n, points[i]);
                if points.iter().all(|&p| dot(n, p) <= d + 1e-9) && !out.iter().any(|(m, _)| dot(*m, n) > 1. - 1e-12) {
                    out.push((n, d));
                }
            }
        }
    }
    out
}

const TOOLS: [&str; 10] = ["ball", "block", "drum", "cone", "ring", "hull", "ell", "bored", "pair", "hammer"];

fn tool(kind: &str, rng: &mut Rng, s: f64) -> Tool {
    let mut u = |a: f64, b: f64| s * rng.uniform(a, b);
    match kind {
        "ball" => Tool::Ball(u(0.3, 1.)),
        "block" => Tool::Block([u(0.15, 1.), u(0.15, 1.), u(0.15, 1.)]),
        "drum" => Tool::Drum(u(0.2, 0.9), u(0.15, 1.)),
        "cone" => {
            let a = u(0.3, 0.9);
            Tool::Cone(a, a * u(0.2, 0.8) / s, u(0.2, 1.))
        }
        "ring" => {
            let a = u(0.5, 0.8);
            Tool::Ring(a, a * u(0.15, 0.7) / s)
        }
        "hull" => {
            let n = 4 + (u(0., 6.) / s) as usize;
            let points: Vec<V> = (0..n).map(|_| [u(-1., 1.), u(-1., 1.), u(-1., 1.)]).collect();
            let p = planes(&points);
            Tool::Hull(points, p)
        }
        "ell" => {
            let h = [u(0.4, 1.), u(0.4, 1.), u(0.15, 0.9)];
            Tool::Ell(h, [h[0] * u(0.5, 1.5) / s, h[1] * u(0.5, 1.5) / s, 3. * h[2]])
        }
        "bored" => {
            let h = [u(0.4, 1.), u(0.4, 1.), u(0.15, 0.8)];
            let r = h[0].min(h[1]) * u(0.2, 0.6) / s;
            Tool::Bored(h, [(h[0] - r) * u(-0.7, 0.7) / s, (h[1] - r) * u(-0.7, 0.7) / s], r)
        }
        "pair" => {
            let (a, b) = (u(0.2, 0.45), u(0.2, 0.45));
            Tool::Pair(a, b, (a + b) * u(0.55, 0.9) / s)
        }
        "hammer" => {
            let r = u(0.12, 0.3);
            let head = [r * u(1.3, 3.) / s, r * u(1.3, 3.) / s, u(0.12, 0.35)];
            Tool::Hammer(r, u(0.5, 0.9), head)
        }
        _ => panic!("no tool {kind}"),
    }
}

// ---------------------------------------------------------------- motions

/// A number with its first two rates.
#[derive(Clone, Copy, Debug)]
struct J([f64; 3]);
impl J {
    fn of(x: f64) -> J {
        J([x, 0., 0.])
    }
    fn chain(self, f: [f64; 3]) -> J {
        J([f[0], f[1] * self.0[1], f[2] * self.0[1] * self.0[1] + f[1] * self.0[2]])
    }
    fn sin(self) -> J {
        let (s, c) = self.0[0].sin_cos();
        self.chain([s, c, -s])
    }
    fn cos(self) -> J {
        let (s, c) = self.0[0].sin_cos();
        self.chain([c, -s, -c])
    }
}
impl std::ops::Add for J {
    type Output = J;
    fn add(self, o: J) -> J {
        J(std::array::from_fn(|i| self.0[i] + o.0[i]))
    }
}
impl std::ops::Mul for J {
    type Output = J;
    fn mul(self, o: J) -> J {
        let (a, b) = (self.0, o.0);
        J([a[0] * b[0], a[1] * b[0] + a[0] * b[1], a[2] * b[0] + 2. * a[1] * b[1] + a[0] * b[2]])
    }
}
impl std::ops::Mul<f64> for J {
    type Output = J;
    fn mul(self, o: f64) -> J {
        J(self.0.map(|x| x * o))
    }
}

/// `x0 + x1 t + sum of a sin(2 pi k t) + b (1 - cos(2 pi k t))`.
#[derive(Clone, Debug)]
struct Wave {
    line: [f64; 2],
    waves: Vec<(f64, f64)>,
}
impl Wave {
    fn at(&self, t: J) -> J {
        let mut x = J::of(self.line[0]) + t * self.line[1];
        for (k, &(a, b)) in self.waves.iter().enumerate() {
            let w = t * (TAU * (k + 1) as f64);
            x = x + w.sin() * a + (J::of(1.) + w.cos() * -1.) * b;
        }
        x
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Pace {
    Even,
    /// At rest at both ends.
    Eased,
    /// Out, and most of the way back.
    Back,
    /// A stretch of the motion, from here to there.
    Part(f64, f64),
}
impl Pace {
    fn at(self, t: J) -> J {
        match self {
            Pace::Even => t,
            Pace::Eased => t * t * (J::of(3.) + t * -2.),
            Pace::Back => t * (J::of(1.) + t * -0.8) * 3.2,
            Pace::Part(a, b) => J::of(a) + t * (b - a),
        }
    }
}

/// Turns about axes fixed in space, one after another, about a pivot at the origin that is carried
/// along `center`.
#[derive(Clone, Debug)]
struct Carry {
    axes: Vec<(V, Wave)>,
    center: [Wave; 3],
    pace: Pace,
}

fn turn(a: V, w: J) -> [[J; 3]; 3] {
    let (s, c) = (w.sin(), w.cos());
    let k = [[0., -a[2], a[1]], [a[2], 0., -a[0]], [-a[1], a[0], 0.]];
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let e = if i == j { 1. } else { 0. };
            c * (e - a[i] * a[j]) + J::of(a[i] * a[j]) + s * k[i][j]
        })
    })
}

impl Carry {
    fn read(&self, t: f64) -> ([[J; 3]; 3], [J; 3]) {
        let t = self.pace.at(J([t, 1., 0.]));
        let mut r: [[J; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| J::of(if i == j { 1. } else { 0. })));
        for (a, w) in &self.axes {
            let n = turn(*a, w.at(t));
            r = std::array::from_fn(|i| std::array::from_fn(|j| n[i][0] * r[0][j] + n[i][1] * r[1][j] + n[i][2] * r[2][j]));
        }
        (r, std::array::from_fn(|i| self.center[i].at(t)))
    }
    fn pose(&self, t: f64) -> (M, V) {
        let (r, c) = self.read(t);
        (r.map(|x| x.map(|y| y.0[0])), c.map(|y| y.0[0]))
    }
}

impl Path for Carry {
    fn at(&self, t: f64) -> Result<Motion, KernelError> {
        let (r, c) = self.read(t);
        let m = |k: usize| r.map(|x| x.map(|y| y.0[k]));
        Ok(Motion::of_parts(m(0), m(1), c.map(|y| y.0[0]), c.map(|y| y.0[1])))
    }
    fn body_velocity_rate(&self, t: f64, p: V) -> Option<V> {
        // The rate of turnᵀ (turn' p + centre').
        let (r, c) = self.read(t);
        let w = |k: usize| -> V { std::array::from_fn(|i| dot(r[i].map(|y| y.0[k]), p) + c[i].0[k]) };
        let (v, a) = (w(1), w(2));
        Some(std::array::from_fn(|j| (0..3).map(|i| r[i][j].0[1] * v[i] + r[i][j].0[0] * a[i]).sum()))
    }
}

const MOTIONS: [&str; 9] = ["slide", "gentle", "tumble", "wild", "general", "eased", "back", "loop", "straight"];

/// A motion for a tool of size `s`. Every one is drawn over the reals: none is made to be regular.
fn motion(kind: &str, rng: &mut Rng, s: f64) -> Carry {
    let unit = |rng: &mut Rng| loop {
        let v: V = std::array::from_fn(|_| rng.uniform(-1., 1.));
        let l = length(v);
        if l > 0.1 && l < 1. {
            return scale(v, 1. / l);
        }
    };
    let line = |w: f64| Wave { line: [0., w], waves: vec![] };
    // (a way to go of some tool's sizes, and how much it bends)
    let way = |rng: &mut Rng, far: f64, bend: f64| -> [Wave; 3] {
        let d = scale(unit(rng), far * s);
        std::array::from_fn(|i| Wave {
            line: [0., d[i]],
            waves: if bend == 0. { vec![] } else { (0..2).map(|k| { let b = bend * s / (k + 1) as f64; (rng.uniform(-b, b), rng.uniform(-b, b)) }).collect() },
        })
    };
    let basis = |rng: &mut Rng, most: f64| -> Vec<(V, Wave)> {
        [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].into_iter().map(|a| (a, line(rng.uniform(-most, most)))).collect()
    };
    let mut pace = Pace::Even;
    let (axes, center) = match kind {
        "straight" => (vec![], way(rng, 3., 0.)),
        "slide" => { let far = rng.uniform(1., 6.); (vec![], way(rng, far, 0.6)) }
        "gentle" => { let far = rng.uniform(2., 6.); (basis(rng, 0.6), way(rng, far, 0.2)) }
        "tumble" => { let far = rng.uniform(1., 8.); (basis(rng, PI), way(rng, far, 0.4)) }
        "wild" => { let far = rng.uniform(0., 2.); (basis(rng, 2. * TAU), way(rng, far, 0.8)) }
        "general" | "eased" | "back" => {
            pace = match kind { "eased" => Pace::Eased, "back" => Pace::Back, _ => Pace::Even };
            let far = rng.uniform(1., 5.);
            let axes = (0..2).map(|_| {
                let a = unit(rng);
                (a, Wave { line: [rng.uniform(-PI, PI), rng.uniform(-3., 3.)], waves: vec![(rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6))] })
            }).collect();
            (axes, way(rng, far, 0.5))
        }
        "loop" => {
            let far = rng.uniform(0.5, 2.);
            let axes = (0..2).map(|_| (unit(rng), Wave { line: [0., 0.], waves: vec![(rng.uniform(-1., 1.), rng.uniform(-1., 1.))] })).collect();
            let mut c = way(rng, 0., far);
            c.iter_mut().for_each(|w| w.line = [0.; 2]);
            (axes, c)
        }
        _ => panic!("no motion {kind}"),
    };
    Carry { axes, center, pace }
}

// ---------------------------------------------------------------- the oracle

struct Oracle {
    tool: Tool,
    path: Carry,
    /// How fast the path's centre goes and how fast it turns, at most, over each of `CELLS`.
    fast: Vec<[f64; 2]>,
    centers: Vec<V>,
}
const CELLS: usize = 256;

impl Oracle {
    fn new(tool: Tool, path: Carry) -> Oracle {
        // The rates read at the ends and the middles of a cell, and a margin for between them.
        let rate = |t: f64| {
            let (r, c) = path.read(t);
            let turning = (0..3).map(|i| (0..3).map(|j| r[i][j].0[1].powi(2)).sum::<f64>()).sum::<f64>();
            [length(c.map(|y| y.0[1])), (turning / 2.).sqrt()]
        };
        let n = 4 * CELLS;
        let rates: Vec<[f64; 2]> = (0..=n).map(|i| rate(i as f64 / n as f64)).collect();
        let most: [f64; 2] = std::array::from_fn(|k| rates.iter().map(|r| r[k]).fold(0., f64::max));
        let fast = (0..CELLS)
            .map(|i| std::array::from_fn(|k| 1.02 * rates[4 * i..=4 * i + 4].iter().map(|r| r[k]).fold(0., f64::max) + 0.01 * most[k]))
            .collect();
        let centers = (0..CELLS).map(|i| path.pose((i as f64 + 0.5) / CELLS as f64).1).collect();
        Oracle { tool, path, fast, centers }
    }
    fn at(&self, p: V, t: f64) -> f64 {
        let (r, c) = self.path.pose(t);
        let q = sub(p, c);
        self.tool.distance(std::array::from_fn(|j| r[0][j] * q[0] + r[1][j] * q[1] + r[2][j] * q[2]))
    }
    /// The least over the motion, no more than `slack` above it, and when.
    fn phi(&self, p: V, slack: f64) -> (f64, f64) {
        let coarse = 48;
        let read: Vec<f64> = (0..=coarse).map(|i| self.at(p, i as f64 / coarse as f64)).collect();
        let mut best = (f64::INFINITY, 0.);
        for i in 0..=coarse {
            if (i > 0 && read[i - 1] < read[i]) || (i < coarse && read[i + 1] < read[i]) {
                continue;
            }
            let (mut a, mut b) = ((i as f64 - 1.).max(0.) / coarse as f64, (i as f64 + 1.).min(coarse as f64) / coarse as f64);
            for t in [a, b] {
                let v = self.at(p, t);
                if v < best.0 { best = (v, t) }
            }
            let g = 0.5 * (5f64.sqrt() - 1.);
            let (mut x, mut y) = (b - g * (b - a), a + g * (b - a));
            let (mut fx, mut fy) = (self.at(p, x), self.at(p, y));
            while b - a > 1e-9 {
                if fx < fy { b = y; y = x; fy = fx; x = b - g * (b - a); fx = self.at(p, x) }
                else { a = x; x = y; fx = fy; y = a + g * (b - a); fy = self.at(p, y) }
            }
            if fx.min(fy) < best.0 { best = if fx < fy { (fx, x) } else { (fy, y) } }
        }
        // No step passes over a lower point: the distance changes no faster than the point is carried.
        for i in 0..CELLS {
            let (mut t, end) = (i as f64 / CELLS as f64, (i + 1) as f64 / CELLS as f64);
            let [v, w] = self.fast[i];
            let speed = (v + w * (length(sub(p, self.centers[i])) + v / CELLS as f64)).max(1e-12);
            while t < end {
                let f = self.at(p, t);
                if f < best.0 { best = (f, t) }
                t += (f - best.0 + slack) / speed;
            }
        }
        best
    }
}

// ---------------------------------------------------------------- one case

struct Case {
    seed: u32,
    tool: &'static str,
    motion: &'static str,
}

/// What a seed draws. The kinds go round, so that a run of 90 has every pair.
fn case(seed: u32) -> Case {
    let i = seed as usize;
    Case { seed, tool: TOOLS[i % TOOLS.len()], motion: MOTIONS[(i / TOOLS.len()) % MOTIONS.len()] }
}

fn drawn(c: &Case) -> (Tool, Carry, f64) {
    let s: f64 = std::env::var("SIZE").ok().and_then(|x| x.parse().ok()).unwrap_or(10.);
    let mut rng = Rng::new(c.seed.wrapping_mul(2654435761).wrapping_add(77));
    let t = tool(c.tool, &mut rng, 1.);
    let mut way = motion(c.motion, &mut rng, s);
    if std::env::var_os("EVEN").is_some() {
        way.pace = Pace::Even;
    }
    if let Ok(part) = std::env::var("STRETCH") {
        let (a, b) = part.split_once(',').expect("STRETCH=a,b");
        way.pace = Pace::Part(a.parse().expect("from"), b.parse().expect("to"));
    }
    (scaled(t, s), way, s)
}

fn scaled(t: Tool, s: f64) -> Tool {
    let v = |a: V| scale(a, s);
    match t {
        Tool::Ball(r) => Tool::Ball(r * s),
        Tool::Block(h) => Tool::Block(v(h)),
        Tool::Drum(r, h) => Tool::Drum(r * s, h * s),
        Tool::Cone(a, b, h) => Tool::Cone(a * s, b * s, h * s),
        Tool::Ring(a, r) => Tool::Ring(a * s, r * s),
        Tool::Hull(p, _) => { let p: Vec<V> = p.into_iter().map(v).collect(); let f = planes(&p); Tool::Hull(p, f) }
        Tool::Ell(h, c) => Tool::Ell(v(h), v(c)),
        Tool::Bored(h, [x, y], r) => Tool::Bored(v(h), [x * s, y * s], r * s),
        Tool::Pair(a, b, d) => Tool::Pair(a * s, b * s, d * s),
        Tool::Hammer(r, h, k) => Tool::Hammer(r * s, h * s, v(k)),
    }
}

/// How many times the mesh goes round `p`.
fn winding(m: &mesh::Mesh, p: V) -> f64 {
    let mut sum = 0.;
    for t in &m.tris {
        let [a, b, c] = t.map(|i| sub(m.pts[i as usize], p));
        let (x, y, z) = (length(a), length(b), length(c));
        sum += 2. * dot(a, cross(b, c)).atan2(x * y * z + dot(a, b) * z + dot(b, c) * x + dot(c, a) * y);
    }
    sum / (4. * PI)
}

/// A word, and what there is to say of it.
fn judged(c: &Case, loud: bool) -> (String, String) {
    let (tool, path, s) = drawn(c);
    if loud {
        println!("{tool:.6?}\n{path:.6?}");
    }
    let brep = match tool.brep() {
        Ok(b) => b,
        Err(e) => return ("tool".into(), e.to_string()),
    };
    let way = Trajectory::General(Arc::new(path.clone()));
    let start = Instant::now();
    let made = if std::env::var("ROAD").is_ok_and(|r| r == "door") {
        cad_kernel::Solid::swept(&cad_kernel::Solid::leaf(brep), &way, [0., 1.], 1e-6)
            .map_err(|e| format!("{e:?}"))
            .and_then(|s| s.built().map_err(|e| format!("{e:?}")))
    } else {
        swept::shell::sweep(&brep, &way, 0.).map_err(|e| e.to_string())
    };
    let took = start.elapsed().as_secs_f64();
    let b = match made {
        Ok(b) => b,
        Err(e) => return ("refused".into(), format!("{took:.1} s: {e}")),
    };
    if let Ok(to) = std::env::var("DUMP") {
        match cad_kernel::step::write_stating(&b, "swept", 1e-3, cad_kernel::step::Fit::Exact) {
            Ok((text, ..)) => std::fs::write(to, text).unwrap(),
            Err(e) => println!("no STEP: {e}"),
        }
    }
    let said = format!("{took:.1} s, {} faces", b.faces().len());
    if let Err(e) = b.check(1e-3 * s / 10.) {
        return ("check".into(), format!("{said}: {e}"));
    }
    // What the kernel asks of a solid in a file.
    let context = cad_kernel::step_read::context::Context { entity: 0, length: 1., angle: 1., uncertainty: Some(1e-3) };
    if let Err(e) = cad_kernel::step_read::sound::sound(&b, &context) {
        if let (true, Some(f)) = (loud, e.face) {
            around(&b, f as usize);
        }
        return ("unsound".into(), format!("{said}: {}", e.msg));
    }
    let m = match mesh::mesh(&b, 2e-3 * s, 0.2) {
        Ok(m) => m,
        Err(e) => return ("mesh".into(), format!("{said}: {e}")),
    };
    let oracle = Oracle::new(tool, path);
    let slack = SLACK * s / 10.;
    let held = HELD * s / 10.;
    let mut rng = Rng::new(c.seed ^ 0x5eed);
    // Points of the faces: the mesh's own stand on them, not its triangles'.
    let mut order: Vec<usize> = (0..m.tris.len()).collect();
    for i in (1..order.len()).rev() {
        order.swap(i, rng.int(i + 1));
    }
    let mut each = vec![0; b.faces().len()];
    let mut worst = [(0f64, [0.; 3], 0, 0.); 2];
    let mut read = 0;
    for &i in &order {
        let f = m.of[i] as usize;
        if each[f] >= 60 || (read > 4000 && each[f] >= 6) {
            continue;
        }
        each[f] += 1;
        read += 1;
        let p = m.pts[m.tris[i][rng.int(3)] as usize];
        let (phi, t) = oracle.phi(p, slack);
        let w = &mut worst[(phi < 0.) as usize];
        if phi.abs() > w.0.abs() {
            *w = (phi, p, f, t);
        }
    }
    let faces = |w: (f64, V, usize, f64)| format!("{:+.1e} at {:.4?}, {}, t {:.4}", w.0, w.1, b.faces()[w.2].name, w.3);
    if loud {
        println!("{read} points of faces: {} | {}", faces(worst[0]), faces(worst[1]));
    }
    let beyond: Vec<String> = worst.iter().filter(|w| w.0.abs() > held).map(|w| faces(*w)).collect();
    // Where points are, by the mesh and by the motion.
    let (mut wrong, mut asked) = (vec![], 0);
    let clear = 3. * m.sag.max(2e-3 * s);
    let (lo, hi) = m.pts.iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(l, h), p| {
        (std::array::from_fn(|i| l[i].min(p[i])), std::array::from_fn(|i| h[i].max(p[i])))
    });
    let clock = Instant::now();
    for k in 0..1500 {
        if clock.elapsed() > Duration::from_secs(8) {
            break;
        }
        let p: V = match k % 3 {
            0 => std::array::from_fn(|i| rng.uniform(lo[i], hi[i])),
            1 => {
                let (r, c) = oracle.path.pose(rng.next());
                let q = loop {
                    let q: V = std::array::from_fn(|_| rng.uniform(-1.5 * s, 1.5 * s));
                    if oracle.tool.distance(q) < 0. { break q }
                };
                std::array::from_fn(|i| dot(r[i], q) + c[i])
            }
            _ => {
                let p = m.pts[rng.int(m.pts.len())];
                std::array::from_fn(|i| p[i] + rng.uniform(-3. * clear, 3. * clear))
            }
        };
        let (phi, t) = oracle.phi(p, slack);
        if phi.abs() < clear {
            continue;
        }
        asked += 1;
        let round = winding(&m, p);
        if (round - if phi < 0. { 1. } else { 0. }).abs() > 0.2 {
            wrong.push(format!("round {round:.2} where phi {phi:+.1e} at {p:.4?}, t {t:.4}"));
        }
    }
    if !wrong.is_empty() {
        return ("inside".into(), format!("{said}: {} of {asked} points, {} | {}", wrong.len(), wrong[0], beyond.join(" | ")));
    }
    if !beyond.is_empty() {
        return ("face".into(), format!("{said}: {}", beyond.join(" | ")));
    }
    ("ok".into(), format!("{said}, off {:.1e} {:.1e}, {asked} points", worst[0].0, worst[1].0))
}

// ---------------------------------------------------------------- many

fn run(from: u32, to: u32, keep: &str) {
    let jobs: usize = std::env::var("JOBS").ok().and_then(|x| x.parse().ok()).unwrap_or(2);
    let limit: f64 = std::env::var("LIMIT").ok().and_then(|x| x.parse().ok()).unwrap_or(60.);
    let me = std::env::current_exe().unwrap();
    let mut left: Vec<Case> = (from..to).rev().map(case).filter(|c| format!("{}/{}", c.tool, c.motion).contains(keep)).collect();
    let mut going: Vec<(Case, std::process::Child, Instant)> = vec![];
    while !left.is_empty() || !going.is_empty() {
        while going.len() < jobs && !left.is_empty() {
            let c = left.pop().unwrap();
            let child = std::process::Command::new(&me)
                .args(["one", &c.seed.to_string(), "quiet"])
                .stdout(std::process::Stdio::piped())
                .stderr(std::process::Stdio::piped())
                .spawn()
                .unwrap();
            going.push((c, child, Instant::now()));
        }
        let mut i = 0;
        while i < going.len() {
            let done = going[i].1.try_wait().unwrap().is_some();
            let late = going[i].2.elapsed().as_secs_f64() > limit;
            if !done && !late {
                i += 1;
                continue;
            }
            let (c, mut child, _) = going.swap_remove(i);
            if !done {
                let _ = child.kill();
            }
            let out = child.wait_with_output().unwrap();
            let text = String::from_utf8_lossy(&out.stdout);
            let line = text.lines().last().unwrap_or("").to_string();
            let line = if !done {
                format!("timeout {limit} s")
            } else if out.status.success() {
                line
            } else {
                let err = String::from_utf8_lossy(&out.stderr);
                let at = err.lines().position(|l| l.contains("panicked")).unwrap_or(0);
                format!("panic {}", err.lines().skip(at).take(2).collect::<Vec<_>>().join(" "))
            };
            println!("{:5} {:14} {line}", c.seed, format!("{}/{}", c.tool, c.motion));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// The oracle's own control: each tool's distance against its B-rep, which are written apart.
fn tools(each: u32) {
    for kind in TOOLS {
        let (mut off, mut wrong) = (0f64, 0);
        for seed in 0..each {
            let mut rng = Rng::new(seed.wrapping_mul(2654435761).wrapping_add(77));
            let t = scaled(tool(kind, &mut rng, 1.), 10.);
            let m = mesh::mesh(&t.brep().unwrap(), 0.02, 0.2).unwrap();
            off = m.pts.iter().map(|&p| t.distance(p).abs()).fold(off, f64::max);
            for _ in 0..500 {
                let p: V = std::array::from_fn(|_| rng.uniform(-12., 12.));
                let d = t.distance(p);
                let round = if d < 0. { 1. } else { 0. };
                wrong += (d.abs() > 0.06 && (winding(&m, p) - round).abs() > 0.2) as usize;
            }
        }
        println!("{kind:8} points of its faces off by {off:.1e}, {wrong} of {} points misplaced", 500 * each);
    }
}

/// A face's edges, what is across them, and where they run.
fn around(b: &Brep, f: usize) {
    let face = &b.faces()[f];
    println!("face {f} {} ({}, {}reversed)", face.name, face.surface.kind(), if face.reversed { "" } else { "not " });
    for c in face.loops.iter().flatten() {
        let (i, e) = (c.edge, &b.edges()[c.edge.index()]);
        let across = b.faces().iter().enumerate().filter(|(g, x)| *g != f && x.loops.iter().flatten().any(|d| d.edge == i));
        let across: Vec<String> = across.map(|(g, x)| format!("{g} {}", x.name)).collect();
        println!(" edge {i}{} tol {:.0e}, across {}", if c.reversed { " back" } else { "" }, e.tol(), across.join(" and "));
        for k in 0..=6 {
            let f = if c.reversed { 1. - k as f64 / 6. } else { k as f64 / 6. };
            let t = e.t[0] + (e.t[1] - e.t[0]) * f;
            let uv = c.pcurve.at(t, e, &face.surface, b.vertices());
            println!("   {:9.5?} uv {:9.5?}", e.point(t, b.vertices()), uv);
        }
    }
}

/// What `degree::steady` makes of each motion: its rate against its poses' differences.
fn paths(each: u32) {
    for (k, kind) in MOTIONS.iter().enumerate() {
        let (mut off, mut speeds) = (0f64, [f64::INFINITY, 0f64]);
        for seed in 0..each {
            let mut rng = Rng::new(seed.wrapping_mul(2654435761).wrapping_add(k as u32));
            let way = Trajectory::General(Arc::new(motion(kind, &mut rng, 10.)));
            let path = match swept::degree::steady(&way, [0.; 3], 10.) {
                Ok(p) => p,
                Err(e) => { println!("{kind} {seed}: {e}"); continue }
            };
            for i in 0..200 {
                let (t, h) = ((i as f64 + 0.5) / 200., 1e-6);
                for q in [[0.; 3], [10., 0., 0.], [0., 10., 0.], [0., 0., 10.]] {
                    let (a, b) = (path.pose(t - h).unwrap().point(q), path.pose(t + h).unwrap().point(q));
                    let v = path.at(t).unwrap().velocity(q);
                    off = off.max(length(sub(v, scale(sub(b, a), 0.5 / h))) / length(v).max(1.));
                    speeds = [speeds[0].min(length(v)), speeds[1].max(length(v))];
                }
            }
        }
        println!("{kind:9} rates off by {off:.1e}, speeds {speeds:.2?}");
    }
}

fn main() {
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize, d: u32| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    match args.first().map(String::as_str) {
        Some("run") => run(number(1, 0), number(2, 90), args.get(3).map_or("", String::as_str)),
        Some("mesh") => {
            let text = std::fs::read_to_string(&args[1]).unwrap();
            for given in cad_kernel::step_read::read(&text).unwrap() {
                match mesh::mesh(&given.brep, 2e-2, 0.2) {
                    Ok(m) => println!("ok {} triangles", m.tris.len()),
                    Err(e) => println!("mesh {e}"),
                }
            }
        }
        Some("at") => {
            // The oracle's word on points given as lines of three numbers.
            let (tool, path, _) = drawn(&case(number(1, 0)));
            let oracle = Oracle::new(tool, path);
            for line in std::io::stdin().lines().map_while(Result::ok) {
                let x: Vec<f64> = line
                    .split(|c: char| !(c.is_ascii_digit() || "+-.e".contains(c)))
                    .filter_map(|w| w.parse().ok())
                    .collect();
                if let [x, y, z, ..] = x[..] {
                    let (phi, t) = oracle.phi([x, y, z], 1e-7);
                    println!("{phi:+.3e} t {t:.5} at {x:.5} {y:.5} {z:.5}");
                }
            }
        }
        Some("paths") => paths(number(1, 10)),
        Some("tools") => tools(number(1, 20)),
        Some("one") => {
            let c = case(number(1, 0));
            let loud = args.get(2).is_none();
            let (word, said) = judged(&c, loud);
            println!("{word} {said}");
        }
        _ => eprintln!("sweep_fuzz run [FROM] [TO] [KEEP] | one SEED | tools [EACH] | paths [EACH] | mesh STEP | at SEED <points"),
    }
}
