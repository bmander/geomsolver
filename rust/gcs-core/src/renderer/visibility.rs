//! Visibility against a prepared solid, shared by drawing projection and the 3D overview.
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::{plane, solid::LocalPoint};
use super::Renderer;
use crate::solid::{slabs, Box3};

/// The boundary's faces by their boxes, for the rays asked what they cross: a long face by several
/// (`solid::slabs`), so that the boxes over a place are about as many however far the faces run.
///
/// The faces of a large flat side are a tree of their own.  A view square to the side sees them all
/// edge on, where a ray crosses none of them and one along the side runs through many of their
/// boxes, so that view passes by the tree.
pub(super) struct FaceIndex {
    /// Each tree with the normal its faces have in common, if they do.
    trees: Vec<(Option<[f64; 3]>, slabs::Tree)>,
}

/// The fewest faces a flat side has a tree of its own for, as a share of them all: there are never
/// more trees than this and two.
const SIDE: usize = 16;

/// Whether a ray along `eye` runs along a face of normal `n`, and so crosses it nowhere.
fn edge_on(n: [f64; 3], eye: [f64; 3]) -> bool { plane::dot(n, eye).abs() <= 1e-12 }

impl FaceIndex {
    fn new(boundary: &[crate::csg::Piece], eps: f64) -> Self {
        let reaches: Vec<Reach> = boundary.iter().map(|f| Reach::of(f, eps)).collect();
        let waste: Vec<f64> = reaches.iter().zip(boundary).map(|(r, f)| {
            if r.edges.is_empty() { 0.0 } else { slabs::waste(&r.bounds, f.n, r.area) }
        }).collect();
        // (nought and its negative are one)
        let normal = |f: &crate::csg::Piece| f.n.map(|x| (x + 0.0).to_bits());
        let mut sides: std::collections::BTreeMap<[u64; 3], usize> = Default::default();
        for f in boundary { *sides.entry(normal(f)).or_default() += 1; }
        sides.retain(|_, n| *n * SIDE >= boundary.len());
        let mut boxes: Vec<_> = sides.iter_mut().enumerate().map(|(i, (n, tree))| {
            *tree = i;
            (Some(n.map(f64::from_bits)), Vec::new())
        }).collect();
        // the rest, and apart from them the faces nothing bounds, which any node over one would reach
        // as far as
        boxes.extend([(None, Vec::new()), (None, Vec::new())]);
        let rest = sides.len();
        for (i, (r, count)) in reaches.iter().zip(slabs::pieces(&waste)).enumerate() {
            let cut = if count == 1 { vec![r.bounds] } else { slabs::slabs(&r.edges, &r.bounds, count) };
            let tree = match r.edges.is_empty() {
                true => rest + 1,
                false => sides.get(&normal(&boundary[i])).copied().unwrap_or(rest),
            };
            boxes[tree].1.extend(cut.into_iter().map(|b| (i, b.grown(r.margin))));
        }
        Self { trees: boxes.into_iter().map(|(n, b)| (n, slabs::Tree::new(b))).collect() }
    }

    /// The faces a ray may cross between `near` and `far`, one by several of its boxes as often.
    fn visit(&self, p: [f64; 3], eye: [f64; 3], near: f64, far: f64, mut face: impl FnMut(usize)) {
        for (n, tree) in &self.trees {
            if n.is_some_and(|n| edge_on(n, eye)) { continue }
            tree.visit(p, eye, near, far, |i| { face(i); Some(()) });
        }
    }
}

impl Renderer<'_> {
    /// Orthographic occlusion uses retained boundary crossings and the same material classifier.
    /// A section's limit excludes all material on the discarded side.
    pub fn occludes(&self, m: LocalPoint, eye: [f64; 3], limit: Option<f64>) -> bool {
        let solid = self.solid;
        let eps = solid.epsilon();
        let bounds = solid.bounds();
        if bounds.is_empty() {
            return false;
        }
        let m = m.0;
        let far = (0..3)
            .map(|k| {
                eye[k]
                    * (if eye[k] >= 0.0 {
                        bounds.hi[k]
                    } else {
                        bounds.lo[k]
                    } - m[k])
            })
            .sum::<f64>();
        let end = limit.unwrap_or(far + eps).min(far + eps);
        if end <= eps {
            return false;
        }
        let step = |t: f64| std::array::from_fn(|k| m[k] + t * eye[k]);
        let mut cuts = vec![eps, end];
        let index = self.visibility.get_or_init(|| {
            FaceIndex::new(solid.boundary(), eps)
        });
        let mut candidates = 0;
        // a face tried by two of its boxes has its crossing twice, and nothing lies between the two
        index.visit(m, eye, eps, end, |i| {
            candidates += 1;
            let f = &solid.boundary()[i];
            if edge_on(f.n, eye) {
                return;
            }
            let denominator = plane::dot(f.n, eye);
            let t = plane::dot(f.n, std::array::from_fn(|k| f.pts[0][k] - m[k])) / denominator;
            if t <= eps || t >= end {
                return;
            }
            let x = step(t);
            if f.pts.iter().enumerate().all(|(i, a)| {
                let b = f.pts[(i + 1) % f.pts.len()];
                let edge = std::array::from_fn(|k| b[k] - a[k]);
                plane::dot(
                    f.n,
                    plane::cross(edge, std::array::from_fn(|k| x[k] - a[k])),
                ) >= -eps * plane::norm(edge)
            }) {
                cuts.push(t);
            }
        });
        let mut stats = self.stats.get();
        stats.visibility_rays += 1;
        stats.boundary_candidates += candidates;
        stats.boundary_exhaustive += solid.boundary().len();
        self.stats.set(stats);
        cuts.sort_by(f64::total_cmp);
        cuts.windows(2).any(|w| {
            w[1] - w[0] > eps * 1e-3 && solid.contains(LocalPoint(step((w[0] + w[1]) * 0.5)))
        })
    }
}

/// Where a ray may cross a face by the polygon test, whose half-planes are grown by a tolerance:
/// the region the edges bound, and `margin` all round it.
struct Reach {
    /// No edges where nothing bounds the region: `bounds` is then all of space.
    edges: Vec<[[f64; 3]; 2]>,
    bounds: Box3,
    margin: f64,
    area: f64,
}

impl Reach {
    /// A blunt corner's grown half-planes meet within the margin of it.  An acute one's meet in a
    /// long mitre, far beyond a tolerance at a thin triangle's tip, and that point stands in the
    /// corner's place: the box is long only where the mitre is.
    fn of(face: &crate::csg::Piece, eps: f64) -> Self {
        let unbounded = || Reach {
            edges: Vec::new(),
            bounds: Box3 { lo: [f64::NEG_INFINITY; 3], hi: [f64::INFINITY; 3] },
            margin: 0.0,
            area: 0.0,
        };
        let (n, eps) = (face.n, eps / plane::norm(face.n));
        let nn = plane::dot(n, n);
        // the test reads the corners along the normal, so where they stand on the face's plane
        let flat = |v: [f64; 3], off: f64| -> [f64; 3] { std::array::from_fn(|k| v[k] - off / nn * n[k]) };
        let mut sides: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(face.pts.len());
        for (i, &a) in face.pts.iter().enumerate() {
            let b = face.pts[(i + 1) % face.pts.len()];
            let e: [f64; 3] = std::array::from_fn(|k| b[k] - a[k]);
            let length = plane::norm(e);
            if length == 0.0 { continue }
            let along = flat(e, plane::dot(n, e));
            let run = plane::norm(along);
            // a side that hardly lies in the plane bounds nothing in it
            if !(run > length * (1.0 - 1e-9)) { return unbounded() }
            let a = flat(a, plane::dot(n, a) - plane::dot(n, face.pts[0]));
            sides.push((a, along.map(|x| x / run)));
        }
        if sides.len() < 3 { return unbounded() }
        let mut corners = Vec::with_capacity(sides.len());
        for (i, &(p, out)) in sides.iter().enumerate() {
            let into = sides[(i + sides.len() - 1) % sides.len()].1;
            if plane::dot(into, out) >= 0.0 {
                corners.push(p);
                continue;
            }
            let turn = plane::dot(n, plane::cross(into, out)) / nn.sqrt();
            // a collapsed corner's mitre is nowhere in particular
            if !(turn > 1.4e-6) { return unbounded() }
            corners.push(std::array::from_fn(|k| p[k] + eps * 1.000_001 / turn * (into[k] - out[k])));
        }
        let bounds = Box3::of(corners.iter().copied());
        let scale = bounds.lo.into_iter().chain(bounds.hi).fold(1.0f64, |m, x| m.max(x.abs()));
        let edges = (0..corners.len()).map(|i| [corners[i], corners[(i + 1) % corners.len()]]).collect();
        // (√2 of the tolerance: a right angle's corner)
        let margin = eps * std::f64::consts::SQRT_2 * 1.000_001 + scale * f64::EPSILON * 16.0;
        Self { edges, bounds, margin, area: face.area() }
    }
}
