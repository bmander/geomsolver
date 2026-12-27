//! Linear charts of the contact surface g(u,v,t) = 0.
//!
//! Along an eliminated direction e the contact is a graph over the
//! quotient plane exactly where grad g . e keeps one sign. The set of
//! admissible directions is an intersection of half spaces, so the
//! direction with the largest margin on the trim is a small max-min.
use super::region::*;
use super::piece::Material;
use crate::{util::space::*, V};

pub struct Chart<'a> {
    pub material: &'a Material<'a>,
    /// Physical lengths of unit steps in u, v and t.
    pub size: V,
    pub origin: V,
    /// Rows to plane coordinates a and b, then directions back to
    /// scaled source coordinates for a, b and the eliminated r.
    pub rows: [V; 3],
    pub back: [V; 3],
}

impl Chart<'_> {
    pub fn plane(&self, x: V) -> V {
        let y = [0, 1, 2].map(|k| (x[k] - self.origin[k]) * self.size[k]);
        self.rows.map(|r| dot(r, y))
    }
    pub fn lift(&self, [a, b, r]: V) -> V {
        let y = add(add(scale(self.back[0], a), scale(self.back[1], b)), scale(self.back[2], r));
        [0, 1, 2].map(|k| self.origin[k] + y[k] / self.size[k])
    }
}

impl Map for Chart<'_> {
    fn at(&self, [a, b]: [f64; 2], [mut r, ..]: V) -> Option<(V, V, [V; 2])> {
        for _ in 0..12 {
            let x = self.lift([a, b, r]);
            if !(x[2] > -0.05 && x[2] < 1.05) {
                return None;
            }
            let (world, tangents, g, grad) = self.material.jet(x)?;
            let grad = [0, 1, 2].map(|k| grad[k] / self.size[k]);
            let pivot = dot(grad, self.back[2]);
            if !(pivot > 0.) {
                return None;
            }
            let step = g / pivot;
            if step.abs() < 1e-6 {
                let slope = [0, 1].map(|k| [-dot(grad, self.back[k]) / pivot, 0., 0.]);
                // The last step is taken along the tangents. What that
                // leaves out is its square, below rounding of the exchange.
                let mut p = world;
                for k in 0..3 {
                    p = sub(p, scale(tangents[k], step * self.back[2][k] / self.size[k]));
                }
                return Some((p, [r - step, 0., 0.], slope));
            }
            if !(step.abs() < 1e3) {
                return None;
            }
            r -= step;
        }
        None
    }
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// The point nearest the origin of the hull of some of these corners, and
/// the corners of the least face it lies on.
fn nearest(c: &[V]) -> (V, Vec<V>) {
    match *c {
        [a] => (a, vec![a]),
        [a, b] => {
            let e = sub(b, a);
            let f = -dot(a, e) / dot(e, e).max(1e-300);
            if f <= 0. {
                (a, vec![a])
            } else if f >= 1. {
                (b, vec![b])
            } else {
                (add(a, scale(e, f)), vec![a, b])
            }
        }
        [a, b, c] => {
            let n = cross(sub(b, a), sub(c, a));
            // Inside all three sides, seen along the normal.
            let inside = |p: V, q: V| dot(cross(sub(q, p), n), p) >= 0.;
            if dot(n, n) > 1e-24 && inside(a, b) && inside(b, c) && inside(c, a) {
                return (scale(n, dot(n, a) / dot(n, n)), vec![a, b, c]);
            }
            least([[a, b], [b, c], [c, a]].iter().map(|s| nearest(s)))
        }
        [a, b, c, d] => least([[a, b, c], [a, b, d], [a, c, d], [b, c, d]].iter().map(|s| nearest(s))),
        _ => unreachable!(),
    }
}
fn least(all: impl Iterator<Item = (V, Vec<V>)>) -> (V, Vec<V>) {
    all.min_by(|p, q| dot(p.0, p.0).total_cmp(&dot(q.0, q.0))).unwrap()
}
/// Whether the origin is in the tetrahedron.
fn encloses(c: &[V]) -> bool {
    let [a, b, c, d] = *c else { return false };
    let side = |a: V, b: V, c: V, d: V| {
        let n = cross(sub(b, a), sub(c, a));
        dot(n, sub(d, a)) * -dot(n, a) >= 0.
    };
    side(a, b, c, d) && side(a, b, d, c) && side(a, c, d, b) && side(b, c, d, a)
}

/// The unit direction whose least product with all of these is largest,
/// and that product. By duality it is that of the point of their hull
/// nearest the origin (Gilbert, Johnson and Keerthi). None where the hull
/// holds the origin: then no direction is good for all.
fn direction(grads: &[V]) -> Option<(f64, V)> {
    let mut corners = vec![*grads.first()?];
    let mut v = corners[0];
    for _ in 0..60 {
        let l = dot(v, v);
        if l < 1e-16 {
            return None;
        }
        let next = *grads.iter().min_by(|a, b| dot(**a, v).total_cmp(&dot(**b, v))).unwrap();
        if dot(next, v) > l * (1. - 1e-9) || corners.contains(&next) {
            break;
        }
        corners.push(next);
        if encloses(&corners) {
            return None;
        }
        (v, corners) = nearest(&corners);
    }
    let v = normalised(v)?;
    let m = grads.iter().map(|g| dot(*g, v)).fold(f64::MAX, f64::min);
    (m > 0.).then_some((m, v))
}

/// The same among directions orthogonal to 'axis'.
fn across_axis(grads: &[V], axis: V) -> Option<(f64, V)> {
    direction(&grads.iter().map(|g| sub(*g, scale(axis, dot(*g, axis)))).collect::<Vec<_>>())
}

/// The least bad product where no direction is good for all, over an even
/// spread of directions.
fn best_of_none(grads: &[V]) -> f64 {
    // A direction is dropped at the first gradients that are no better than
    // the best so far. Neighbours are alike, so they are read far apart.
    let n = grads.len();
    let step = (1..).map(|i| n / 7 + i).find(|&s| gcd(s, n) == 1).unwrap_or(1);
    let blocks: Vec<[[f64; 8]; 3]> = (0..n.div_ceil(8))
        .map(|b| [0, 1, 2].map(|k| std::array::from_fn(|i| grads[(8 * b + i).min(n - 1) * step % n][k])))
        .collect();
    let mut best = f64::MIN;
    for i in 0..100 {
        let z = 1. - (2 * i + 1) as f64 / 100.;
        let a = i as f64 * 2.399963229728653;
        let r = (1. - z * z).sqrt();
        let d = [r * a.cos(), r * a.sin(), z];
        let mut m = f64::MAX;
        for [x, y, z] in &blocks {
            let along: [f64; 8] = std::array::from_fn(|i| x[i] * d[0] + y[i] * d[1] + z[i] * d[2]);
            m = along.into_iter().fold(m, |m, a| if a < m { a } else { m });
            if m <= best {
                break;
            }
        }
        best = best.max(m);
    }
    best.min(0.)
}

/// The direction in a plane along a side of the smallest rectangle about
/// these points, over a fan of rotations.
fn snug(points: &[V], x: V, y: V) -> V {
    let at = |c: f64| add(scale(x, c.cos()), scale(y, c.sin()));
    let area = |c: f64| {
        [c, c + std::f64::consts::FRAC_PI_2]
            .map(|c| {
                let d = at(c);
                let (lo, hi) = points.iter().map(|p| dot(*p, d)).fold((f64::MAX, f64::MIN), |(l, h), v| (l.min(v), h.max(v)));
                hi - lo
            })
            .iter()
            .product::<f64>()
    };
    at((0..180).map(|i| i as f64 * std::f64::consts::PI / 360.).min_by(|a, b| area(*a).total_cmp(&area(*b))).unwrap())
}

/// The largest least alignment of one direction with all of these unit
/// gradients. Negative where no projection carries them. It is found from a
/// sample, which takes in the worst of all of them until none is worse: a
/// sheet that curls within a few stations of a corner has no chart either.
pub fn margin(grads: &[V]) -> f64 {
    if grads.is_empty() {
        return -1.;
    }
    let mut some: Vec<V> = grads.iter().copied().step_by(grads.len().div_ceil(160)).collect();
    loop {
        let Some((m, e)) = direction(&some) else { return best_of_none(&some) };
        let (least, worst) = grads.iter().map(|g| (dot(*g, e), *g)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        if least > m - 1e-3 || some.contains(&worst) {
            return least;
        }
        some.push(worst);
    }
}

/// Which way the constraint climbs at each of a region's stations. It says
/// nothing where it has no slope to speak of beside the others: along a ridge,
/// which is a contact itself at every instant, only a rounding is left.
pub fn slopes(material: &Material, pts: &[V], size: V) -> Vec<Option<V>> {
    let grads: Vec<Option<V>> =
        pts.iter().map(|&x| material.jet(x).map(|j| [0, 1, 2].map(|k| j.3[k] / size[k]))).collect();
    let most = grads.iter().flatten().map(|g| norm(*g)).fold(0., f64::max);
    grads.into_iter().map(|g| g.filter(|g| norm(*g) > 1e-6 * most).and_then(normalised)).collect()
}

/// Candidate charts for closed material loops of a face contact.
pub fn candidates<'a>(material: &'a Material<'a>, loops: &[Vec<V>]) -> Vec<(f64, Chart<'a>)> {
    let pts: Vec<V> = loops.iter().flatten().copied().collect();
    let size = material.size(&pts);
    let n = pts.len() as f64;
    let origin = [0, 1, 2].map(|k| pts.iter().map(|p| p[k]).sum::<f64>() / n);
    let grads: Vec<V> = slopes(material, &pts, size).into_iter().flatten().collect();
    let local: Vec<V> = pts.iter().map(|x| [0, 1, 2].map(|k| (x[k] - origin[k]) * size[k])).collect();
    let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    let mut out: Vec<(f64, Chart)> = vec![];
    let mut push = |margin: f64, a: V, e: V, shear: bool| {
        // a is orthogonal to e. Complete the frame, optionally
        // straightening the strip b against a.
        let b = cross(e, a);
        let mut k = 0.;
        if shear {
            let (mut aa, mut ab, mut sa, mut sb) = (0., 0., 0., 0.);
            for x in &local {
                let (p, q) = (dot(*x, a), dot(*x, b));
                sa += p;
                sb += q;
                aa += p * p;
                ab += p * q;
            }
            k = (ab - sa * sb / n) / (aa - sa * sa / n).max(1e-30);
            if k.abs() < 0.03 || k.abs() > 30. {
                return;
            }
        }
        let rows = [a, sub(b, scale(a, k)), e];
        let same = |c: &Chart| c.rows.iter().zip(&rows).all(|(x, y)| dot(*x, *y).abs() > (1. - 1e-6) * norm(*x) * norm(*y));
        if out.iter().any(|(_, c)| same(c)) {
            return;
        }
        out.push((
            margin,
            Chart { material, size, origin, rows, back: [add(a, scale(b, k)), b, e] },
        ));
    };
    for z in axes {
        if let Some((m, e)) = across_axis(&grads, z) {
            push(m, z, e, false);
            push(m, z, e, true);
        }
        for s in [1., -1.] {
            let e = scale(z, s);
            let m = grads.iter().map(|&q| dot(q, e)).fold(f64::MAX, f64::min);
            if m > 0.02 {
                for a in axes {
                    if a != z {
                        push(m, a, e, false);
                        push(m, a, e, true);
                    }
                }
            }
        }
    }
    if let Some((m, e)) = direction(&grads) {
        let (x, y) = across(e);
        push(m, snug(&local, x, y), e, false);
    }
    out
}

/// The bounding sheet seen along a world direction. Its rates cannot fail
/// where the sheet's own arguments fold, since it is a graph over the plane
/// up to the fold. The state is the scaled source coordinates.
pub struct View<'a> {
    pub material: &'a Material<'a>,
    pub size: V,
    /// Two axes of the plane and the direction seen along.
    pub axes: [V; 3],
    /// The side of the fold it shows.
    hand: f64,
}

impl<'a> View<'a> {
    pub fn plane(&self, world: V) -> [f64; 2] {
        [dot(self.axes[0], world), dot(self.axes[1], world)]
    }
    pub fn state(&self, x: V) -> V {
        [0, 1, 2].map(|k| x[k] * self.size[k])
    }
    /// The rows of the equations g = 0 and of the two plane coordinates.
    fn rows(&self, x: V) -> Option<(V, f64, [V; 3])> {
        let (world, t, g, grad) = self.material.jet(x)?;
        let grad = [0, 1, 2].map(|k| grad[k] / self.size[k]);
        let l = norm(grad);
        let row = |e: V| [0, 1, 2].map(|k| dot(e, t[k]) / self.size[k]);
        Some((world, g / l, [scale(grad, 1. / l), row(self.axes[0]), row(self.axes[1])]))
    }
    /// The view that keeps furthest from the sheet's edge-on directions,
    /// with the least cosine it has at these stations.
    pub fn best(material: &'a Material<'a>, stations: &[(V, V)]) -> Option<(f64, View<'a>)> {
        let args: Vec<V> = stations.iter().map(|s| s.0).collect();
        let normals: Vec<V> = stations.iter().filter_map(|s| normalised(s.1)).collect();
        let (margin, e) = direction(&normals)?;
        let (x, y) = across(e);
        let seen: Vec<V> = args.iter().filter_map(|&x| material.jet(x)).map(|j| j.0).collect();
        let x = snug(&seen, x, y);
        let y = cross(e, x);
        let mut view = View { material, size: material.size(&args), axes: [x, y, e], hand: 1. };
        let hands: Vec<f64> = args.iter().filter_map(|&x| view.rows(x)).map(|(_, _, m)| dot(m[0], cross(m[1], m[2]))).collect();
        view.hand = hands.iter().sum::<f64>().signum();
        // A trim may run just over the fold. Its places there are still held
        // to the side seen, by the fit.
        Some((margin, view))
    }
}

impl Map for View<'_> {
    fn at(&self, [a, b]: [f64; 2], mut y: V) -> Option<(V, V, [V; 2])> {
        for _ in 0..20 {
            let x = [0, 1, 2].map(|k| y[k] / self.size[k]);
            if !(x[2] > -0.05 && x[2] < 1.05) {
                return None;
            }
            let (world, g, m) = self.rows(x)?;
            let back = [cross(m[1], m[2]), cross(m[2], m[0]), cross(m[0], m[1])];
            let det = dot(m[0], back[0]);
            if !(det * self.hand > 0.) {
                return None;
            }
            let [p, q] = self.plane(world);
            let step = scale(add(add(scale(back[0], -g), scale(back[1], a - p)), scale(back[2], b - q)), 1. / det);
            let l = norm(step);
            if l < 1e-6 || g.abs().max((a - p).hypot(b - q)) < 1e-11 {
                return Some((add(world, add(scale(self.axes[0], a - p), scale(self.axes[1], b - q))), y, [scale(back[1], 1. / det), scale(back[2], 1. / det)]));
            }
            if !(l < 1e3) {
                return None;
            }
            y = add(y, step);
        }
        None
    }
}

#[test]
fn the_best_direction_is_that_of_the_hull_nearest_the_origin() {
    // Along the axis of a cone of directions, its worst product the cosine.
    let ring = |c: f64| -> Vec<V> {
        let r = (1. - c * c).sqrt();
        (0..12).map(|i| i as f64 * std::f64::consts::FRAC_PI_6).map(|a| [r * a.cos(), r * a.sin(), c]).collect()
    };
    let (m, d) = direction(&ring(0.3)).unwrap();
    assert!((m - 0.3).abs() < 1e-9 && distance(d, [0., 0., 1.]) < 1e-9);
    // A quarter of it alone lets the direction lean over.
    let (m, d) = direction(&ring(0.3)[..4]).unwrap();
    assert!(m > 0.3 && d[1] > 0.1);
    // No direction is good for all of a ring and its opposite.
    let both: Vec<V> = ring(0.3).into_iter().chain(ring(-0.3)).collect();
    assert!(direction(&both).is_none() && margin(&both) <= 0.);
    assert!(across_axis(&ring(0.3), [1., 0., 0.]).is_some_and(|(m, d)| (m - 0.3).abs() < 1e-9 && d[0] == 0.));
}

// Three stations in a thousand turn the other way, none of them among those
// the sample starts from.
#[test]
fn a_few_stations_that_turn_over_leave_no_margin() {
    let mut grads: Vec<V> = (0..1000)
        .map(|i| {
            let a = i as f64 * 2.4;
            unit([0.1 * a.cos(), 0.1 * a.sin(), 1.])
        })
        .collect();
    let whole = margin(&grads);
    assert!(whole > 0.99, "{whole}");
    for g in &mut grads[1..4] {
        g[2] = -g[2];
    }
    assert!(margin(&grads) <= 0.);
    // One leaning far leaves what the whole of them leaves.
    grads[1..4].iter_mut().for_each(|g| *g = unit([1., 0., 0.4]));
    let most = direction(&grads).unwrap().0;
    assert!((margin(&grads) - most).abs() < 2e-3, "{} {most}", margin(&grads));
}
