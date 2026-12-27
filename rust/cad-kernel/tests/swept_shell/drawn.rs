//! Tools and motions drawn at random, and an oracle of what they sweep that asks nothing of the
//! kernel. `examples/sweep_fuzz.rs` runs them by the hundred, and says what is asked of each.
use cad_kernel::boolean::{boolean, Op};
use cad_kernel::build::{Profile, ProfileEdge};
use cad_kernel::geom::{BSpline, Frame};
use cad_kernel::nurbs::Net;
use cad_kernel::trajectory::{Motion, Path, Trajectory};
use cad_kernel::util::{rng::Rng, space::*};
use cad_kernel::{build, mesh, swept, topo::Brep, KernelError};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub type V = [f64; 3];
pub type M = [[f64; 3]; 3];

/// How far `phi` may be above the true least.
pub const SLACK: f64 = 1e-4;
/// How far a face may stand off the sweep's boundary, for a tool of size 10.
pub const HELD: f64 = 1.5e-3;

/// The tolerance a sweep of a tool of size `s` is asked for: 1e-3, and of one
/// larger than 100 a hundred-thousandth of its size.
pub fn asked_for(s: f64) -> f64 {
    (1e-5 * s).max(1e-3)
}

// ---------------------------------------------------------------- tools

/// A solid known twice over: its signed distance here, its B-rep the kernel's.
#[derive(Clone, Debug)]
pub enum Tool {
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
    /// A block with every edge rounded: its half sizes, the radius.
    Round(V, f64),
    /// A drum with both its rims rounded.
    Puck(f64, f64, f64),
    /// A drum shut by two half balls: radius, half length between their middles.
    Pill(f64, f64),
    /// A polygon in its plane, z half its height.
    Star(Vec<[f64; 2]>, f64),
    /// The same of a closed cubic spline of simple knots, by its control points.
    Flower(Vec<[f64; 2]>, f64),
    /// A block with a round hole through its middle along an axis askew to it.
    Oblique(V, V, f64),
    /// A ball with a round hole along z, off its middle.
    Bead(f64, f64, f64),
    /// An ellipsoid.
    Egg(V),
    /// A block with a square way through along z.
    Window(V, [f64; 2]),
    /// A stretch of a ring from the x axis on.
    Elbow(f64, f64, f64),
    /// A closed cubic spline beside the z axis, turned about it: its control points, distance and height.
    Lathe(Vec<[f64; 2]>),
    /// An elliptic drum: its half axes, half height.
    Column(f64, f64, f64),
    /// A block with a ball taken out of its middle, reached from nowhere.
    Hollow(V, f64),
    /// Four corners at the foot joined to four at the top, by walls that are no planes.
    Twist([[f64; 2]; 4], [[f64; 2]; 4], f64),
    /// Two blocks through one another.
    Cross(V, V),
    /// A cone with a round hole along it.
    Horn(f64, f64, f64, f64),
    /// What two balls share: their radii, how far each is from the middle.
    Lens([f64; 2], [f64; 2]),
    /// A drum with a groove round it, of half a ring.
    Wheel(f64, f64, f64),
    /// The eighth of a ball.
    Octant(f64),
    /// A `Flower` with a round hole through it.
    Flute(Vec<[f64; 2]>, f64, f64),
    /// Parts in general position, each joined to those before it, cut from them or shared with them:
    /// the part, how it is turned and where it stands.
    Made(Vec<(Op, Tool, M, V)>),
}

pub fn boxed(p: V, h: V) -> f64 {
    let q: V = std::array::from_fn(|i| p[i].abs() - h[i]);
    length(q.map(|x| x.max(0.))) + q[0].max(q[1]).max(q[2]).min(0.)
}
pub fn drum(p: V, r: f64, h: f64) -> f64 {
    let (a, b) = (p[0].hypot(p[1]) - r, p[2].abs() - h);
    a.max(0.).hypot(b.max(0.)) + a.max(b).min(0.)
}

/// How far a point is from the segment.
fn beside(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
    (q[0] - t * d[0]).hypot(q[1] - t * d[1])
}
fn polygon(p: [f64; 2], c: &[[f64; 2]]) -> f64 {
    let (mut near, mut inside) = (f64::INFINITY, false);
    for (i, &b) in c.iter().enumerate() {
        let a = c[(i + c.len() - 1) % c.len()];
        near = near.min(beside(p, a, b));
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) {
            inside = !inside;
        }
    }
    if inside { -near } else { near }
}
/// A closed uniform cubic spline at `u` from its `k`th knot on, with two rates.
fn spline(c: &[[f64; 2]], k: usize, u: f64) -> [[f64; 2]; 3] {
    let (n, w) = (c.len(), 1. - u);
    let b = [
        [w * w * w / 6., (3. * u * u * u - 6. * u * u + 4.) / 6., (3. * w * w * w - 6. * w * w + 4.) / 6., u * u * u / 6.],
        [-w * w / 2., (3. * u * u - 4. * u) / 2., (4. * w - 3. * w * w) / 2., u * u / 2.],
        [w, 3. * u - 2., 3. * w - 2., u],
    ];
    b.map(|b| std::array::from_fn(|i| (0..4).map(|j| b[j] * c[(k + j) % n][i]).sum()))
}
fn splined(p: [f64; 2], c: &[[f64; 2]]) -> f64 {
    const PARTS: usize = 12;
    let n = c.len() * PARTS;
    // The weights of the four poles about each sample, the same between any two knots.
    let weights: [[f64; 4]; PARTS] = std::array::from_fn(|i| {
        let u = i as f64 / PARTS as f64;
        let w = 1. - u;
        [w * w * w / 6., (3. * u * u * u - 6. * u * u + 4.) / 6., (3. * w * w * w - 6. * w * w + 4.) / 6., u * u * u / 6.]
    });
    let mut far = Vec::with_capacity(n);
    let (mut least, mut leg) = (f64::INFINITY, 0f64);
    for k in 0..c.len() {
        let q: [[f64; 2]; 4] = std::array::from_fn(|j| c[(k + j) % c.len()]);
        leg = leg.max((q[1][0] - q[0][0]).hypot(q[1][1] - q[0][1]));
        for b in &weights {
            let [x, y] = [0, 1].map(|i| (0..4).map(|j| b[j] * q[j][i]).sum::<f64>() - p[i]);
            let l = x.hypot(y);
            least = least.min(l);
            far.push(l);
        }
    }
    let mut best = (f64::INFINITY, 0.);
    for i in 0..n {
        if far[i] > far[(i + 1) % n] || far[i] > far[(i + n - 1) % n] {
            continue;
        }
        // The curve runs no faster than its longest leg, so nothing by this sample is the nearest.
        if far[i] - leg / PARTS as f64 > least {
            continue;
        }
        let mut x = i as f64 / PARTS as f64;
        for _ in 0..12 {
            let at = x.rem_euclid(c.len() as f64);
            let [q, d, e] = spline(c, (at as usize).min(c.len() - 1), at - (at as usize).min(c.len() - 1) as f64);
            let r = [q[0] - p[0], q[1] - p[1]];
            let (g, h) = (r[0] * d[0] + r[1] * d[1], d[0] * d[0] + d[1] * d[1] + r[0] * e[0] + r[1] * e[1]);
            let l = r[0].hypot(r[1]);
            if l < best.0 {
                best = (l, (d[0] * r[1] - d[1] * r[0]).signum());
            }
            let step = if h > 0. { -g / h } else { -g.signum() * 0.02 };
            x += step.clamp(-0.05, 0.05);
            if step.abs() < 1e-13 { break }
        }
    }
    // It goes round to the left, so that from inside the way to it is to the right.
    best.1 * best.0
}
/// A shape in its plane, taken `h` up and down.
fn raised(flat: f64, z: f64, h: f64) -> f64 {
    let b = z.abs() - h;
    flat.max(0.).hypot(b.max(0.)) + flat.max(b).min(0.)
}
/// The distance from an ellipsoid, by the root of what its foot's multiplier solves.
fn ellipsoid(p: V, e: V) -> f64 {
    let y = p.map(f64::abs);
    let least = (0..3).min_by(|&i, &j| e[i].total_cmp(&e[j])).unwrap();
    let inside = (0..3).map(|i| (y[i] / e[i]).powi(2)).sum::<f64>() < 1.;
    // x_i = e_i^2 y_i / (e_i^2 + t), t over (-least^2, inf), the sum of (x_i / e_i)^2 falling from inf to 0.
    let sum = |t: f64| (0..3).map(|i| (e[i] * y[i] / (e[i] * e[i] + t)).powi(2)).sum::<f64>();
    let low = -e[least] * e[least];
    let (mut a, mut b) = (low, length([0, 1, 2].map(|i| e[i] * y[i])));
    // On the middle plane of the shortest axis the root can be the pole itself.
    for _ in 0..200 {
        let m = 0.5 * (a + b);
        if m <= a || m >= b { break }
        if sum(m) > 1. { a = m } else { b = m }
    }
    let mut x: V = std::array::from_fn(|i| if e[i] * e[i] + b > 1e-12 { e[i] * e[i] * y[i] / (e[i] * e[i] + b) } else { 0. });
    let rest = 1. - (0..3).filter(|&i| i != least).map(|i| (x[i] / e[i]).powi(2)).sum::<f64>();
    if y[least] < 1e-9 && b - low < 1e-9 {
        x[least] = e[least] * rest.max(0.).sqrt();
    }
    let d = length(sub(x, y));
    if inside { -d } else { d }
}

/// How far a point is from walls between two polygons, the lines of each at a height straight, and
/// whether it is within them. The least over the height is the one of a wall's segment there.
fn twisted(p: V, [a, b]: [&[[f64; 2]; 4]; 2], h: f64) -> f64 {
    let at = |v: f64, k: usize| [0, 1].map(|i| (1. - v) * a[k % 4][i] + v * b[k % 4][i]);
    let off = |v: f64, k: usize| beside([p[0], p[1]], at(v, k), at(v, k + 1)).hypot(p[2] - h * (2. * v - 1.));
    let mut near = f64::INFINITY;
    const N: usize = 16;
    for k in 0..4 {
        let read: [f64; N + 1] = std::array::from_fn(|i| off(i as f64 / N as f64, k));
        for i in 0..=N {
            near = near.min(read[i]);
            if (i > 0 && read[i - 1] < read[i]) || (i < N && read[i + 1] < read[i]) {
                continue;
            }
            let (mut lo, mut hi) = ((i as f64 - 1.).max(0.) / N as f64, (i as f64 + 1.).min(N as f64) / N as f64);
            for _ in 0..40 {
                let (x, y) = (lo + (hi - lo) / 3., hi - (hi - lo) / 3.);
                if off(x, k) < off(y, k) { hi = y } else { lo = x }
            }
            near = near.min(off(0.5 * (lo + hi), k));
        }
    }
    let within = |v: f64| polygon([p[0], p[1]], &[0, 1, 2, 3].map(|k| at(v, k))) < 0.;
    for (v, z) in [(0., -h), (1., h)] {
        if within(v) { near = near.min((p[2] - z).abs()) }
    }
    if p[2].abs() < h && within(0.5 * (p[2] / h + 1.)) { -near } else { near }
}
/// A closed uniform cubic spline of simple knots, by its control points, placed in space.
fn closed_spline(c: &[[f64; 2]], place: impl Fn([f64; 2]) -> V) -> Result<Arc<BSpline>, KernelError> {
    let n = c.len();
    let p = |k: usize| place(c[k % n]);
    // Open at the ends of its span, where the poles are those of a cut there.
    let mix = |a: V, b: V, t: f64| add(scale(a, 1. - t), scale(b, t));
    let first = add(scale(add(p(0), p(2)), 1. / 6.), scale(p(1), 2. / 3.));
    let mut poles = vec![first, mix(p(1), p(2), 1. / 3.)];
    poles.extend((2..=n).map(p));
    poles.extend([mix(p(n), p(n + 1), 2. / 3.), first]);
    let mut knots = vec![0.; 4];
    knots.extend((1..n).map(|k| k as f64));
    knots.extend([n as f64; 4]);
    Ok(Arc::new(BSpline::new(3, knots, poles)?))
}

impl Tool {
    /// Negative inside. Where a tool is made of two, no more than the distance.
    pub fn distance(&self, p: V) -> f64 {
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
            Tool::Round(h, r) => boxed(p, h.map(|x| x - r)) - r,
            Tool::Puck(r, h, o) => drum(p, r - o, h - o) - o,
            Tool::Pill(r, h) => length(sub(p, [0., 0., p[2].clamp(-h, *h)])) - r,
            Tool::Star(c, h) => raised(polygon([p[0], p[1]], c), p[2], *h),
            Tool::Flower(c, h) => raised(splined([p[0], p[1]], c), p[2], *h),
            Tool::Oblique(h, a, r) => boxed(p, *h).max(r - length(cross(p, *a))),
            Tool::Bead(a, x, r) => (length(p) - a).max(r - (p[0] - x).hypot(p[1])),
            Tool::Egg(e) => ellipsoid(p, *e),
            Tool::Window(h, w) => {
                let q = [p[0].abs() - w[0], p[1].abs() - w[1]];
                boxed(p, *h).max(-(q[0].max(0.).hypot(q[1].max(0.)) + q[0].max(q[1]).min(0.)))
            }
            Tool::Elbow(a, r, turn) => {
                // Beyond an end, the distance from the flat disc there.
                let at = p[1].atan2(p[0]);
                let end = |w: f64| {
                    let (s, c) = w.sin_cos();
                    let off = -s * p[0] + c * p[1];
                    (off, ((c * p[0] + s * p[1] - a).hypot(p[2]) - r).max(0.).hypot(off))
                };
                let ring = (p[0].hypot(p[1]) - a).hypot(p[2]) - r;
                let ((d0, e0), (d1, e1)) = (end(0.), end(*turn));
                // Turned through less than half a turn.
                if (0.0..=*turn).contains(&at) { if ring < 0. { ring.max(-d0).max(d1) } else { ring } } else { e0.min(e1) }
            }
            Tool::Lathe(c) => splined([p[0].hypot(p[1]), p[2]], c),
            Tool::Column(a, b, h) => raised(ellipsoid([p[0], p[1], 0.], [*a, *b, 1e3 * (a + b)]), p[2], *h),
            Tool::Hollow(h, r) => boxed(p, *h).max(r - length(p)),
            Tool::Twist(a, b, h) => twisted(p, [a, b], *h),
            Tool::Cross(a, b) => boxed(p, *a).min(boxed(p, *b)),
            Tool::Horn(a, b, h, r) => Tool::Cone(*a, *b, *h).distance(p).max(r - p[0].hypot(p[1])),
            Tool::Lens(r, d) => (length(sub(p, [0., 0., -d[0]])) - r[0]).max(length(sub(p, [0., 0., d[1]])) - r[1]),
            Tool::Wheel(r, h, o) => drum(p, *r, *h).max(o - (p[0].hypot(p[1]) - r).hypot(p[2])),
            Tool::Octant(r) => (length(p) - r).max(-p[0]).max(-p[1]).max(-p[2]),
            Tool::Flute(c, h, r) => raised(splined([p[0], p[1]], c), p[2], *h).max(r - p[0].hypot(p[1])),
            Tool::Made(parts) => parts.iter().fold(f64::INFINITY, |d, (op, part, r, c)| {
                let q = sub(p, *c);
                let own = part.distance(std::array::from_fn(|j| dot([r[0][j], r[1][j], r[2][j]], q)));
                match op {
                    Op::Union => d.min(own),
                    Op::Cut => d.max(-own),
                    Op::Common => d.max(own),
                }
            }),
        }
    }

    pub fn brep(&self) -> Result<Brep, KernelError> {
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
            Tool::Round(h, r) => cad_kernel::rounded(&block([0.; 3], *h)?, &(0..12).collect::<Vec<_>>(), *r, 1e-7),
            Tool::Puck(r, h, o) => {
                let drum = build::prism(&build::disc([0., 0., -h], z, *r), 0., 2. * h)?;
                let rims: Vec<usize> = (0..drum.edges().len()).filter(|&i| drum.edges()[i].closed()).collect();
                cad_kernel::rounded(&drum, &rims, *o, 1e-7)
            }
            Tool::Pill(r, h) => {
                let y = [0., -1., 0.];
                let arc = |c: f64, span: [f64; 2]| ProfileEdge::Arc { frame: Frame::new([0., 0., c], y, [1., 0., 0.]), r: *r, span: Some(span) };
                let line = |a: V, b: V| ProfileEdge::Line { a, b };
                let l = vec![arc(-h, [-PI / 2., 0.]), line([*r, 0., -h], [*r, 0., *h]), arc(*h, [0., PI / 2.]), line([0., 0., h + r], [0., 0., -h - r])];
                build::revolve(&Profile { origin: [0.; 3], normal: y, loops: vec![l], names: vec![] }, [0.; 3], z, TAU)
            }
            Tool::Star(c, h) => {
                let at = |i: usize| { let [x, y] = c[i % c.len()]; [x, y, -h] };
                let l = (0..c.len()).map(|i| ProfileEdge::Line { a: at(i), b: at(i + 1) }).collect();
                build::prism(&Profile { origin: [0., 0., -h], normal: z, loops: vec![l], names: vec![] }, 0., 2. * h)
            }
            Tool::Flower(c, h) => {
                let curve = closed_spline(c, |q| [q[0], q[1], -h])?;
                build::prism(&Profile { origin: [0., 0., -h], normal: z, loops: vec![vec![ProfileEdge::Spline(curve)]], names: vec![] }, 0., 2. * h)
            }
            Tool::Oblique(h, a, r) => {
                let l = 2. * length(*h);
                let hole = build::prism(&build::disc(scale(*a, -l), *a, *r), 0., 2. * l)?;
                boolean(&block([0.; 3], *h)?, &hole, Op::Cut, 1e-7)
            }
            Tool::Bead(a, x, r) => {
                let hole = build::prism(&build::disc([*x, 0., -2. * a], z, *r), 0., 4. * a)?;
                boolean(&build::sphere([0.; 3], z, *a)?, &hole, Op::Cut, 1e-7)
            }
            Tool::Egg(e) => build::ellipsoid([0.; 3], z, [1., 0., 0.], *e),
            Tool::Window(h, w) => boolean(&block([0.; 3], *h)?, &block([0.; 3], [w[0], w[1], 2. * h[2]])?, Op::Cut, 1e-7),
            Tool::Elbow(a, r, turn) => build::revolve(&build::disc([*a, 0., 0.], [0., 1., 0.], *r), [0.; 3], z, *turn),
            Tool::Lathe(c) => {
                let curve = closed_spline(c, |q| [q[0], 0., q[1]])?;
                let section = Profile { origin: [0.; 3], normal: [0., -1., 0.], loops: vec![vec![ProfileEdge::Spline(curve)]], names: vec![] };
                build::revolve(&section, [0.; 3], z, TAU)
            }
            Tool::Column(a, b, h) => {
                let map = cad_kernel::affine::Affine::new([[*a, 0., 0.], [0., *b, 0.], [0., 0., 1.]], [0.; 3])?;
                Ok(build::prism(&build::disc([0., 0., -h], z, 1.), 0., 2. * h)?.mapped(&map))
            }
            Tool::Hollow(h, r) => boolean(&block([0.; 3], *h)?, &build::sphere([0.; 3], z, *r)?, Op::Cut, 1e-7),
            Tool::Twist(a, b, h) => {
                let wall = |k: usize| {
                    let row = |i: usize| vec![[a[i % 4][0], a[i % 4][1], -h], [b[i % 4][0], b[i % 4][1], *h]];
                    Net::of(1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.], vec![row(k), row(k + 1)], None)
                };
                build::lofted([0.; 3], z, [-h, *h], vec![(0..4).map(wall).collect()])
            }
            Tool::Cross(a, b) => boolean(&block([0.; 3], *a)?, &block([0.; 3], *b)?, Op::Union, 1e-7),
            Tool::Horn(a, b, h, r) => {
                let hole = build::prism(&build::disc([0., 0., -2. * h], z, *r), 0., 4. * h)?;
                boolean(&Tool::Cone(*a, *b, *h).brep()?, &hole, Op::Cut, 1e-7)
            }
            Tool::Lens(r, d) => {
                let ball = |k: usize, z0: f64| build::sphere([0., 0., z0], z, r[k]);
                boolean(&ball(0, -d[0])?, &ball(1, d[1])?, Op::Common, 1e-7)
            }
            Tool::Wheel(r, h, o) => {
                boolean(&Tool::Drum(*r, *h).brep()?, &build::torus([0.; 3], z, *r, *o)?, Op::Cut, 1e-7)
            }
            Tool::Octant(r) => {
                let corner = build::block([0.; 3], [2. * r; 3])?;
                boolean(&build::sphere([0.; 3], z, *r)?, &corner, Op::Common, 1e-7)
            }
            Tool::Flute(c, h, r) => {
                let hole = build::prism(&build::disc([0., 0., -2. * h], z, *r), 0., 4. * h)?;
                boolean(&Tool::Flower(c.clone(), *h).brep()?, &hole, Op::Cut, 1e-7)
            }
            Tool::Made(parts) => {
                let mut made: Option<Brep> = None;
                for (op, part, r, c) in parts {
                    let own = part.brep()?.mapped(&cad_kernel::affine::Affine::new(*r, *c)?);
                    made = Some(match made {
                        Some(m) => boolean(&m, &own, *op, 1e-7)?,
                        None => own,
                    });
                }
                Ok(made.expect("a part"))
            }
        }
    }
}

/// The planes of the convex hull of a few points, every three of them tried.
pub fn planes(points: &[V]) -> Vec<(V, f64)> {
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

pub const TOOLS: [&str; 10] = ["ball", "block", "drum", "cone", "ring", "hull", "ell", "bored", "pair", "hammer"];

/// The seeds from 10000 on draw these.
pub const MORE_TOOLS: [&str; 10] = ["round", "puck", "pill", "star", "flower", "oblique", "bead", "egg", "window", "elbow"];

/// The seeds from 40000 on draw these: walls that are no quadric, and what is hollow or thin.
pub const LAST_TOOLS: [&str; 10] = ["lathe", "column", "hollow", "twist", "cross", "horn", "lens", "wheel", "octant", "flute"];

/// Tools nobody thought of: parts in general position, joined, cut and shared.
pub const MADE_TOOLS: [&str; 10] = ["joined", "less", "shared", "two", "three", "three", "three", "four", "four", "five"];

/// A `Made` of size about `1`. Every part does something to what the parts before it made: of as many
/// points drawn in the smaller of the two, some are in both and some are not.
fn made(kind: &str, rng: &mut Rng) -> Tool {
    let n = match kind { "three" => 3, "four" => 4, "five" => 5, _ => 2 };
    let part = |rng: &mut Rng| {
        let kinds = ["block", "drum", "cone", "ball", "ring", "hull"];
        let own = scaled(tool(kinds[rng.int(kinds.len())], rng, 1.), rng.uniform(0.4, 0.8));
        let axis = unit(std::array::from_fn(|_| rng.uniform(-1., 1.)));
        let r = turn(axis, J([rng.uniform(0., TAU), 0., 0.])).map(|row| row.map(|x| x.0[0]));
        (own, r)
    };
    let within = |t: &Tool, rng: &mut Rng| loop {
        let p: V = std::array::from_fn(|_| rng.uniform(-1.5, 1.5));
        if t.distance(p) < 0. { break p }
    };
    let (first, r) = part(rng);
    let mut parts = vec![(Op::Union, first, r, [0.; 3])];
    while parts.len() < n {
        let so_far = Tool::Made(parts.clone());
        let op = match kind {
            "joined" => Op::Union,
            "less" => Op::Cut,
            "shared" => Op::Common,
            _ => [Op::Union, Op::Cut, Op::Union, Op::Cut, Op::Common][rng.int(5)],
        };
        let (own, r) = part(rng);
        let c = within(&so_far, rng);
        let next = Tool::Made(vec![(Op::Union, own.clone(), r, c)]);
        let both = |a: &Tool, b: &Tool, rng: &mut Rng| (0..100).filter(|_| { let p = within(a, rng); b.distance(p) < -0.02 }).count();
        let (kept, taken) = (both(&so_far, &next, rng), both(&next, &so_far, rng));
        let does = match op {
            Op::Union => taken < 80 && kept < 80,
            Op::Cut => (10..70).contains(&kept),
            Op::Common => (30..90).contains(&kept),
        };
        if does {
            parts.push((op, own, r, c));
        }
    }
    Tool::Made(parts)
}

pub fn tool(kind: &str, rng: &mut Rng, s: f64) -> Tool {
    if MADE_TOOLS.contains(&kind) {
        return scaled(made(kind, rng), s);
    }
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
        "round" => {
            let h = [u(0.25, 0.9), u(0.25, 0.9), u(0.25, 0.9)];
            Tool::Round(h, h[0].min(h[1]).min(h[2]) * u(0.15, 0.8) / s)
        }
        "puck" => {
            let (r, h) = (u(0.3, 0.9), u(0.2, 0.9));
            Tool::Puck(r, h, r.min(h) * u(0.15, 0.8) / s)
        }
        "pill" => Tool::Pill(u(0.2, 0.6), u(0.15, 0.6)),
        "star" => {
            let n = 3 + (u(0., 4.) / s) as usize;
            let (a, b) = (u(0.6, 1.), u(0.3, 0.55));
            let c = (0..2 * n).map(|k| { let (y, x) = (PI * k as f64 / n as f64).sin_cos(); let r = if k % 2 == 0 { a } else { b }; [r * x, r * y] }).collect();
            Tool::Star(c, u(0.15, 0.8))
        }
        "flower" => {
            let n = 5 + (u(0., 4.) / s) as usize;
            let c = (0..n).map(|k| { let (y, x) = (TAU * k as f64 / n as f64).sin_cos(); let r = u(0.45, 1.); [r * x, r * y] }).collect();
            Tool::Flower(c, u(0.15, 0.8))
        }
        "oblique" => {
            let h = [u(0.5, 1.), u(0.5, 1.), u(0.15, 0.5)];
            let (tip, way) = (u(0.2, 0.7) / s, u(0., TAU) / s);
            Tool::Oblique(h, [tip.sin() * way.cos(), tip.sin() * way.sin(), tip.cos()], h[0].min(h[1]) * u(0.15, 0.4) / s)
        }
        "bead" => {
            let a = u(0.4, 0.9);
            let r = a * u(0.15, 0.5) / s;
            Tool::Bead(a, (a - r) * u(0., 0.7) / s, r)
        }
        "egg" => Tool::Egg([u(0.25, 1.), u(0.25, 1.), u(0.25, 1.)]),
        "window" => {
            let h = [u(0.4, 1.), u(0.4, 1.), u(0.15, 0.8)];
            Tool::Window(h, [h[0] * u(0.3, 0.8) / s, h[1] * u(0.3, 0.8) / s])
        }
        "elbow" => {
            let a = u(0.4, 0.8);
            Tool::Elbow(a, a * u(0.2, 0.7) / s, u(0.6, 2.8) / s)
        }
        "lathe" => {
            let a = u(0.45, 0.65);
            let n = 5 + (u(0., 3.) / s) as usize;
            let turn = |k: usize| (TAU * k as f64 / n as f64).sin_cos();
            Tool::Lathe((0..n).map(|k| { let ((y, x), r) = (turn(k), a * u(0.35, 0.8) / s); [a + r * x, r * y] }).collect())
        }
        "column" => Tool::Column(u(0.2, 0.9), u(0.2, 0.9), u(0.15, 1.)),
        "hollow" => {
            let h = [u(0.3, 1.), u(0.3, 1.), u(0.3, 1.)];
            Tool::Hollow(h, h[0].min(h[1]).min(h[2]) * u(0.3, 0.9) / s)
        }
        "twist" => {
            let mut square = |from: f64| {
                let (r, turn) = (u(0.4, 1.), u(from, from + 0.7) / s);
                [0, 1, 2, 3].map(|k| { let (y, x) = (TAU * k as f64 / 4. + turn).sin_cos(); let r = r * u(0.7, 1.) / s; [r * x, r * y] })
            };
            Tool::Twist(square(0.), square(0.2), u(0.3, 0.9))
        }
        "cross" => {
            let (a, b) = ([u(0.6, 1.), u(0.15, 0.4), u(0.15, 0.4)], [u(0.15, 0.4), u(0.6, 1.), u(0.15, 0.4)]);
            Tool::Cross(a, b)
        }
        "horn" => {
            let (a, b) = (u(0.4, 0.9), u(0.2, 0.9));
            Tool::Horn(a, b, u(0.2, 0.9), a.min(b) * u(0.3, 0.8) / s)
        }
        "lens" => {
            let r = [u(0.7, 1.), u(0.7, 1.)];
            Tool::Lens(r, r.map(|r| r * u(0.2, 0.7) / s))
        }
        "wheel" => {
            let (r, h) = (u(0.5, 1.), u(0.2, 0.5));
            Tool::Wheel(r, h, h * u(0.3, 0.8) / s)
        }
        "octant" => Tool::Octant(u(0.6, 1.)),
        "flute" => {
            let n = 5 + (u(0., 4.) / s) as usize;
            let c = (0..n).map(|k| { let (y, x) = (TAU * k as f64 / n as f64).sin_cos(); let r = u(0.55, 1.); [r * x, r * y] }).collect();
            Tool::Flute(c, u(0.15, 0.8), u(0.1, 0.3))
        }
        _ => panic!("no tool {kind}"),
    }
}

// ---------------------------------------------------------------- motions

/// A number with its first two rates.
#[derive(Clone, Copy, Debug)]
pub struct J([f64; 3]);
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
pub struct Wave {
    line: [f64; 2],
    waves: Vec<(f64, f64)>,
}
impl Wave {
    pub fn at(&self, t: J) -> J {
        let mut x = J::of(self.line[0]) + t * self.line[1];
        for (k, &(a, b)) in self.waves.iter().enumerate() {
            let w = t * (TAU * (k + 1) as f64);
            x = x + w.sin() * a + (J::of(1.) + w.cos() * -1.) * b;
        }
        x
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pace {
    Even,
    /// At rest at both ends.
    Eased,
    /// Out, and most of the way back.
    Back,
    /// At rest half way, and no hastier than its cube there.
    Dwell,
    /// A stretch of the motion, from here to there.
    Part(f64, f64),
}
impl Pace {
    pub fn at(self, t: J) -> J {
        match self {
            Pace::Even => t,
            Pace::Eased => t * t * (J::of(3.) + t * -2.),
            Pace::Back => t * (J::of(1.) + t * -0.8) * 3.2,
            Pace::Dwell => { let x = t + J::of(-0.5); J::of(0.5) + x * x * x * 4. }
            Pace::Part(a, b) => J::of(a) + t * (b - a),
        }
    }
}

/// Turns about axes fixed in space, one after another, about a pivot at the origin that is carried
/// along `center`. The tool stands `arm` from the pivot.
#[derive(Clone, Debug)]
pub struct Carry {
    axes: Vec<(V, Wave)>,
    arm: V,
    center: [Wave; 3],
    pace: Pace,
}

pub fn turn(a: V, w: J) -> [[J; 3]; 3] {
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
        (r, std::array::from_fn(|i| self.center[i].at(t) + r[i][0] * self.arm[0] + r[i][1] * self.arm[1] + r[i][2] * self.arm[2]))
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

pub const MOTIONS: [&str; 9] = ["slide", "gentle", "tumble", "wild", "general", "eased", "back", "loop", "straight"];
/// The seeds from 20000 on draw these: motions that are special in one way or another, as those of
/// machines are.
pub const MORE_MOTIONS: [&str; 9] = ["planar", "spin", "screw", "turn", "dwell", "tiny", "drill", "pivot", "rocker"];

/// The seeds from 80000 on draw these: motions squared up with the tool's own axes, as those of machines
/// are. Whole edges and faces of the tool then slide in themselves, or stand still, for all the time.
pub const SQUARE_MOTIONS: [&str; 9] = ["axial", "feed", "crank", "hinge", "revolve", "auger", "sway", "roll", "swim"];

/// A motion for a tool of size `s`. Every one is drawn over the reals: none is made to be regular.
pub fn motion(kind: &str, rng: &mut Rng, s: f64) -> Carry {
    let unit = |rng: &mut Rng| loop {
        let v: V = std::array::from_fn(|_| rng.uniform(-1., 1.));
        let l = length(v);
        if l > 0.1 && l < 1. {
            return scale(v, 1. / l);
        }
    };
    let line = |w: f64| Wave { line: [0., w], waves: vec![] };
    let one = |rng: &mut Rng| -> V {
        let k = (rng.uniform(0., 3.) as usize).min(2);
        std::array::from_fn(|i| if i == k { 1. } else { 0. })
    };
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
    let mut arm = [0.; 3];
    let still: [Wave; 3] = std::array::from_fn(|_| line(0.));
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
        // In the plane of x and y, whose faces across z slide in themselves.
        "planar" => {
            let far = rng.uniform(1., 5.);
            let mut c = way(rng, far, 0.4);
            c[2] = line(0.);
            (vec![([0., 0., 1.], line(rng.uniform(-PI, PI)))], c)
        }
        // About an axis beside the tool, part of the way round.
        "spin" => {
            arm = scale(unit(rng), rng.uniform(0., 2.) * s);
            (vec![(unit(rng), line(rng.uniform(0.5, 5.)))], still)
        }
        "screw" => {
            arm = scale(unit(rng), rng.uniform(0., 1.5) * s);
            let a = unit(rng);
            let lead = rng.uniform(0.3, 3.) * s;
            (vec![(a, line(rng.uniform(1., 9.)))], a.map(|x| line(x * lead)))
        }
        // Once round, back to where it starts.
        "turn" => {
            arm = scale(unit(rng), rng.uniform(0., 2.) * s);
            (vec![(unit(rng), line(TAU))], still)
        }
        "dwell" => {
            pace = Pace::Dwell;
            let far = rng.uniform(1., 5.);
            (basis(rng, 1.5), way(rng, far, 0.3))
        }
        // By hundredths of the tool, as a joint has play.
        "tiny" => {
            let far = rng.uniform(0.005, 0.05);
            (basis(rng, 0.03), way(rng, far, 0.005))
        }
        // Along its own axis, turning about it.
        "drill" => (vec![([0., 0., 1.], line(rng.uniform(-9., 9.)))], [line(0.), line(0.), line(rng.uniform(0.3, 4.) * s)]),
        // About a point of it that stands still.
        "pivot" => {
            arm = scale(unit(rng), rng.uniform(0., 0.8) * s);
            (basis(rng, 2.), still)
        }
        // Out and back by the way it went.
        "rocker" => {
            arm = scale(unit(rng), rng.uniform(0., 1.5) * s);
            (vec![(unit(rng), Wave { line: [0., 0.], waves: vec![(rng.uniform(0.3, 1.5), 0.)] })], still)
        }
        "axial" => { let (a, far) = (one(rng), rng.uniform(0.3, 4.) * s); (vec![], a.map(|x| line(x * far))) }
        // Along the diagonals of its blocks.
        "feed" => {
            let (a, far) = (one(rng), rng.uniform(0.5, 4.) * s);
            (vec![], a.map(|x| line((1. - x) * far)))
        }
        // Round a circle, square as it is.
        "crank" => {
            let (k, r) = ((rng.uniform(0., 3.) as usize).min(2), rng.uniform(0.2, 2.) * s);
            let mut c = still.clone();
            c[(k + 1) % 3].waves = vec![(0., r)];
            c[(k + 2) % 3].waves = vec![(r, 0.)];
            (vec![], c)
        }
        "hinge" | "revolve" | "auger" | "sway" => {
            let a = one(rng);
            arm = scale(one(rng), rng.uniform(0., 2.) * s);
            match kind {
                "hinge" => (vec![(a, line(rng.uniform(0.5, 5.)))], still),
                "revolve" => (vec![(a, line(TAU))], still),
                "auger" => {
                    let lead = rng.uniform(0.3, 3.) * s;
                    (vec![(a, line(rng.uniform(1., 9.)))], a.map(|x| line(x * lead)))
                }
                _ => (vec![(a, Wave { line: [0., 0.], waves: vec![(rng.uniform(0.3, 1.5), 0.)] })], still),
            }
        }
        // As a wheel does on the plane of x and y.
        "roll" => {
            let (turn, r) = (rng.uniform(0.5, 5.), rng.uniform(0.3, 1.) * s);
            (vec![([0., 1., 0.], line(turn))], [line(turn * r), line(0.), line(0.)])
        }
        // In the plane of y and z, a little about.
        "swim" => {
            let far = rng.uniform(1., 4.);
            let mut c = way(rng, far, 0.4);
            c[0] = line(0.);
            (vec![([1., 0., 0.], line(rng.uniform(-2., 2.)))], c)
        }
        _ => panic!("no motion {kind}"),
    };
    Carry { axes, arm, center, pace }
}

// ---------------------------------------------------------------- the oracle

pub struct Oracle {
    tool: Tool,
    path: Carry,
    /// How fast the path's centre goes and how fast it turns, at most, over each of `CELLS`.
    fast: Vec<[f64; 2]>,
    centers: Vec<V>,
}
pub const CELLS: usize = 256;

impl Oracle {
    pub fn new(tool: Tool, path: Carry) -> Oracle {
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
    pub fn at(&self, p: V, t: f64) -> f64 {
        let (r, c) = self.path.pose(t);
        let q = sub(p, c);
        self.tool.distance(std::array::from_fn(|j| r[0][j] * q[0] + r[1][j] * q[1] + r[2][j] * q[2]))
    }
    /// The least over the motion, no more than `slack` above it, and when.
    pub fn phi(&self, p: V, slack: f64) -> (f64, f64) {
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

pub struct Case {
    pub seed: u32,
    pub tool: &'static str,
    pub motion: &'static str,
}

/// What a seed draws. The kinds go round, so that a run of 90 has every pair. From 10000 on the
/// tools are the further ones, from 20000 on the motions, and from 30000 on both. From 40000 on the
/// tools are the last ones, with the first motions, and from 60000 on with the further ones. From 80000 on
/// the motions are squared up with the tools, in the same order of these.
pub fn case(seed: u32) -> Case {
    let i = seed as usize;
    let tools = if i / 160000 % 2 == 1 { MADE_TOOLS } else if i / 40000 % 2 == 1 { LAST_TOOLS } else if i / 10000 % 2 == 1 { MORE_TOOLS } else { TOOLS };
    let motions = if i / 80000 % 2 == 1 { SQUARE_MOTIONS } else if i / 20000 % 2 == 1 { MORE_MOTIONS } else { MOTIONS };
    Case { seed, tool: tools[i % 10], motion: motions[(i / 10) % 9] }
}

pub fn drawn(c: &Case) -> (Tool, Carry, f64) {
    sized(c, std::env::var("SIZE").ok().and_then(|x| x.parse().ok()).unwrap_or(10.))
}

/// The same for a tool of size `s`.
pub fn sized(c: &Case, s: f64) -> (Tool, Carry, f64) {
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

pub fn scaled(t: Tool, s: f64) -> Tool {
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
        Tool::Round(h, r) => Tool::Round(v(h), r * s),
        Tool::Puck(r, h, o) => Tool::Puck(r * s, h * s, o * s),
        Tool::Pill(r, h) => Tool::Pill(r * s, h * s),
        Tool::Star(c, h) => Tool::Star(c.into_iter().map(|p| p.map(|x| x * s)).collect(), h * s),
        Tool::Flower(c, h) => Tool::Flower(c.into_iter().map(|p| p.map(|x| x * s)).collect(), h * s),
        Tool::Oblique(h, a, r) => Tool::Oblique(v(h), a, r * s),
        Tool::Bead(a, x, r) => Tool::Bead(a * s, x * s, r * s),
        Tool::Egg(e) => Tool::Egg(v(e)),
        Tool::Window(h, w) => Tool::Window(v(h), w.map(|x| x * s)),
        Tool::Elbow(a, r, w) => Tool::Elbow(a * s, r * s, w),
        Tool::Lathe(c) => Tool::Lathe(c.into_iter().map(|p| p.map(|x| x * s)).collect()),
        Tool::Column(a, b, h) => Tool::Column(a * s, b * s, h * s),
        Tool::Hollow(h, r) => Tool::Hollow(v(h), r * s),
        Tool::Twist(a, b, h) => Tool::Twist(a.map(|p| p.map(|x| x * s)), b.map(|p| p.map(|x| x * s)), h * s),
        Tool::Cross(a, b) => Tool::Cross(v(a), v(b)),
        Tool::Horn(a, b, h, r) => Tool::Horn(a * s, b * s, h * s, r * s),
        Tool::Lens(r, d) => Tool::Lens(r.map(|x| x * s), d.map(|x| x * s)),
        Tool::Wheel(r, h, o) => Tool::Wheel(r * s, h * s, o * s),
        Tool::Octant(r) => Tool::Octant(r * s),
        Tool::Flute(c, h, r) => Tool::Flute(c.into_iter().map(|p| p.map(|x| x * s)).collect(), h * s, r * s),
        Tool::Made(p) => Tool::Made(p.into_iter().map(|(op, t, r, c)| (op, scaled(t, s), r, v(c))).collect()),
    }
}

/// How many times the mesh goes round `p`.
pub fn winding(m: &mesh::Mesh, p: V) -> f64 {
    let mut sum = 0.;
    for t in &m.tris {
        let [a, b, c] = t.map(|i| sub(m.pts[i as usize], p));
        let (x, y, z) = (length(a), length(b), length(c));
        sum += 2. * dot(a, cross(b, c)).atan2(x * y * z + dot(a, b) * z + dot(b, c) * x + dot(c, a) * y);
    }
    sum / (4. * PI)
}

/// A word, and what there is to say of it.
pub fn judged(c: &Case, loud: bool) -> (String, String) {
    judged_of(c, drawn(c), loud)
}

pub fn judged_of(c: &Case, (tool, path, s): (Tool, Carry, f64), loud: bool) -> (String, String) {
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
        cad_kernel::Solid::swept(&cad_kernel::Solid::leaf(brep), &way, [0., 1.], asked_for(s))
            .map_err(|e| format!("{e:?}"))
            .and_then(|s| s.built().map_err(|e| format!("{e:?}")))
            .map(|b| (b, 0))
    } else {
        swept::shell::sweep_counted(&brep, &way, 0., asked_for(s)).map_err(|e| e.to_string())
    };
    let took = start.elapsed().as_secs_f64();
    let (b, again) = match made {
        Ok(b) => b,
        Err(e) => return ("refused".into(), format!("{took:.1} s: {e}")),
    };
    if let Ok(to) = std::env::var("DUMP") {
        match cad_kernel::step::write_stating(&b, "swept", asked_for(s), cad_kernel::step::Fit::Exact) {
            Ok((text, ..)) => std::fs::write(to, text).unwrap(),
            Err(e) => println!("no STEP: {e}"),
        }
    }
    let mut said = format!("{took:.1} s, {} faces", b.faces().len());
    if again > 0 {
        said += &format!(", divided {again} ways before");
    }
    if let Err(e) = b.check(1e-3 * s / 10.) {
        return ("check".into(), format!("{said}: {e}"));
    }
    // What the kernel asks of a solid in a file.
    let context = cad_kernel::step_read::context::Context { entity: 0, length: 1., angle: 1., uncertainty: Some(asked_for(s)) };
    if let Err(e) = cad_kernel::step_read::sound::sound(&b, &context) {
        if let (true, Some(f)) = (loud, e.face) {
            around(&b, f as usize);
        }
        return ("unsound".into(), format!("{said}: {}", e.msg));
    }
    let m = match mesh::mesh(&b, 2e-3 * s, 0.2) {
        Ok(m) => m,
        Err(e) => {
            // (told by its number)
            let face = e.msg.strip_prefix("face ").and_then(|s| s.split(' ').next()?.parse().ok());
            if let (true, Some(f)) = (loud, face) {
                around(&b, f);
            }
            return ("mesh".into(), format!("{said}: {e}"));
        }
    };
    let oracle = Oracle::new(tool, path);
    let slack = SLACK * s / 10.;
    let held = HELD * s / 10.;
    let mut rng = Rng::new(c.seed ^ 0x5eed);
    // Points of the faces: the mesh's own stand on them, but for one kind, not its triangles'.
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
        let mut p = m.pts[m.tris[i][rng.int(3)] as usize];
        let (mut phi, mut t) = oracle.phi(p, slack);
        // A side that two faces draw is parted at its middle, which is on its chord
        // (`mesh::split_shared_diagonals`). What the face answers for is under that.
        if phi.abs() > held {
            let own = &b.faces()[f].surface;
            let under = own.point(own.inverse(p));
            if length(sub(under, p)) <= m.sag {
                p = under;
                (phi, t) = oracle.phi(p, slack);
            }
        }
        if phi.abs() > held && past_its_trims(&b, f, p, m.sag) {
            continue;
        }
        if loud && phi.abs() > held {
            println!("beyond: face {f} {} {phi:+.1e} at {p:.5?} t {t:.5}", b.faces()[f].name);
        }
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

/// Whether a mesh's point is on a face's surface but beside the face: on the chord of an edge that
/// bends, by no more than the mesh may be off it. The face has nothing to answer for there.
fn past_its_trims(b: &Brep, f: usize, p: V, sag: f64) -> bool {
    const PARTS: usize = 2000;
    let face = &b.faces()[f];
    let at = face.surface.inverse(p);
    let (mut inside, mut near) = (false, f64::INFINITY);
    for l in &face.loops {
        let mut ring: Vec<[f64; 2]> = vec![];
        for c in l {
            let e = &b.edges()[c.edge.index()];
            for k in 0..PARTS {
                let k = if c.reversed { PARTS - k } else { k };
                let t = e.t[0] + (e.t[1] - e.t[0]) * k as f64 / PARTS as f64;
                near = near.min(length(sub(e.point(t, b.vertices()), p)));
                ring.push(c.pcurve.at(t, e, &face.surface, b.vertices()));
            }
        }
        for (i, y) in ring.iter().enumerate() {
            let x = ring[(i + ring.len() - 1) % ring.len()];
            if (x[1] > at[1]) != (y[1] > at[1]) && at[0] < x[0] + (y[0] - x[0]) * (at[1] - x[1]) / (y[1] - x[1]) {
                inside = !inside;
            }
        }
    }
    !inside && near <= sag
}

/// A face's edges, what is across them, and where they run.
pub fn around(b: &Brep, f: usize) {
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
