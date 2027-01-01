//! **What two solids share, read where their boundaries meet** (#1887).
//!
//! The boundary of `A ∩ B` is the part of `A`'s inside `B` and the part of `B`'s inside `A`, and a
//! facet no facet of the other solid reaches is wholly in one of the two or wholly out: the other's
//! boundary would have to cross it to be otherwise.  So a facet is cut by the facets that reach it
//! and by no others, and one point of each part left uncut says for all of it, asked of the other
//! solid's **whole** boundary.  Facets nothing reaches that meet at a corner are joined clear of the
//! other's boundary, so one point says for all of a run of them.  Nothing is left out for being far
//! from the contact: a part of one solid deep in the other, or a second place where they cross, is
//! found by the same reading.
//!
//! A tree of either whole solid (`intersection`, what a term is evaluated by) answers the same and
//! costs the facets of both: two parts that touch along a line paid for every facet they have, each
//! cut by the planes of faces nowhere near it.

use super::{side, split, Node, Piece, Poly, Side};
use crate::bvh::{Bounds, Bvh};
use crate::graph::UnionFind;
use crate::plane;
use crate::solid::{crossing, RAYS, SNAP};

/// How far off a facet another's are read as reaching it, in tolerances: past the one its own plane
/// is judged at, so what leaves the plane there is seen leaving it.
const REACH: f64 = 8.0;

/// What two solids share, and what reading it took.
#[derive(Clone, Debug, Default)]
pub struct Common {
    /// The boundary of the common material, each face named as the solid it is of names it.
    pub pieces: Vec<Piece>,
    /// The facets cut into another's reach and the points asked of a whole boundary: the work of
    /// the reading, for a gate to count where a clock would not do.
    pub work: usize,
}

/// One solid's boundary about the pair's origin, indexed for what reaches a facet and for the
/// facets a ray crosses.
struct Bounded {
    polys: Vec<Poly>,
    tree: Bvh<3>,
    bounds: Bounds<3>,
}

/// The box about `pts`, `by` wider each way.
fn boxed(pts: &[[f64; 3]], by: f64) -> Bounds<3> {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in pts {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k] - by);
            hi[k] = hi[k].max(p[k] + by);
        }
    }
    Bounds { lo, hi }
}

impl Bounded {
    fn new(pieces: &[Piece], origin: [f64; 3]) -> Bounded {
        let polys: Vec<Poly> = pieces.iter().filter(|p| p.pts.len() >= 3).map(|p| {
            let pts: Vec<[f64; 3]> =
                p.pts.iter().map(|v| std::array::from_fn(|k| v[k] - origin[k])).collect();
            Poly {
                w: plane::dot(p.n, pts[0]), pts, n: p.n, path: p.path.clone(), prim: p.prim,
                smooth: p.smooth, src: 0,
            }
        }).collect();
        let bounds = boxed(&polys.iter().flat_map(|p| p.pts.iter().copied()).collect::<Vec<_>>(), 0.0);
        // each box wider by what a crossing near the facet's outline is read within
        let tree = Bvh::new(polys.iter().map(|p| {
            let b = boxed(&p.pts, 0.0);
            let span = (0..3).map(|k| b.hi[k] - b.lo[k]).fold(1e-12, f64::max);
            boxed(&p.pts, 2.0 * span * SNAP)
        }));
        Bounded { polys, tree, bounds }
    }

    /// Whether the solid holds `x`, a point off its boundary: by the parity of a ray's crossings,
    /// another direction tried where one passes too near an outline to be counted, and `None` where
    /// every one does.
    fn holds(&self, x: [f64; 3]) -> Option<bool> {
        if !self.bounds.overlaps(Bounds { lo: x, hi: x }) {
            return Some(false);
        }
        RAYS.iter().find_map(|&d| {
            let mut hits = Some(0usize);
            self.tree.query_ray(x, d, 0.0, f64::INFINITY, |i| {
                let p = &self.polys[i];
                hits = hits.and_then(|h| Some(h + crossing(&p.pts, p.n, p.w, x, d)? as usize));
            });
            hits
        }).map(|h| h % 2 == 1)
    }
}

/// The convex cell about facet `p` its cutters are read in, as half-spaces `m·x ≤ e`: `reach` off
/// its plane each way, and off its own sides.  A side too short to say which way it runs bounds
/// nothing, which leaves the cell larger and no less a cell.
fn cell(p: &Poly, reach: f64, tol: f64) -> Vec<([f64; 3], f64)> {
    let mut out = vec![(p.n, p.w + reach), (plane::scaled(p.n, -1.0), reach - p.w)];
    for (i, a) in p.pts.iter().enumerate() {
        let b = p.pts[(i + 1) % p.pts.len()];
        let along = std::array::from_fn(|k| b[k] - a[k]);
        let Some(m) = plane::unit(plane::cross(along, p.n)) else { continue };
        let e = plane::dot(m, *a);
        if p.pts.iter().all(|v| plane::dot(m, *v) <= e + tol) {
            out.push((m, e + reach));
        }
    }
    out
}

/// The part of `q` in a cell, `None` where none of it is farther than `tol` inside.
fn within(q: &Poly, cell: &[([f64; 3], f64)], tol: f64) -> Option<Poly> {
    let sides: Vec<Side> = cell.iter().map(|&(m, e)| side(q, m, e, tol)).collect();
    if sides.iter().any(|s| matches!(s, Side::Front | Side::Coplanar(_))) {
        return None;
    }
    let mut q = q.clone();
    for (&(m, e), s) in cell.iter().zip(&sides) {
        if matches!(s, Side::Spanning) {
            match side(&q, m, e, tol) {
                Side::Back => {}
                Side::Spanning => q = split(q, m, e, tol).1?,
                Side::Front | Side::Coplanar(_) => return None,
            }
        }
    }
    Some(q)
}

/// The parts of `p` no polygon of the tree crosses.  A part on a node's plane is cut by what stands
/// on either side of it: it goes through the front, and what comes of it through the back.
fn cut(p: Poly, tree: &Node, tol: f64) -> Vec<Poly> {
    let mut out = Vec::new();
    // each with the node it is at and those it has yet to go through
    let mut work: Vec<(Poly, Option<&Node>, Vec<&Node>)> = vec![(p, Some(tree), Vec::new())];
    while let Some((p, at, mut after)) = work.pop() {
        let Some(node) = at.or_else(|| after.pop()) else {
            out.push(p);
            continue;
        };
        let (front, back) = (node.front.as_deref(), node.back.as_deref());
        let Some((n, w)) = node.plane else {
            work.push((p, None, after));
            continue;
        };
        match side(&p, n, w, tol) {
            Side::Front => work.push((p, front, after)),
            Side::Back => work.push((p, back, after)),
            Side::Coplanar(_) => {
                after.extend(back);
                work.push((p, front, after));
            }
            Side::Spanning => {
                let (f, b) = split(p, n, w, tol);
                work.extend(b.map(|b| (b, back, after.clone())));
                work.extend(f.map(|f| (f, front, after)));
            }
        }
    }
    out
}

fn middle(p: &Poly) -> [f64; 3] {
    let k = 1.0 / p.pts.len() as f64;
    p.pts.iter().fold([0.0; 3], |c, v| std::array::from_fn(|i| c[i] + v[i] * k))
}

/// Whether `x`, on the plane of `q`, is in its outline, or within `tol` of it.
fn covers(q: &Poly, x: [f64; 3], tol: f64) -> bool {
    q.pts.iter().enumerate().all(|(i, a)| {
        let b = q.pts[(i + 1) % q.pts.len()];
        let along = std::array::from_fn(|k| b[k] - a[k]);
        plane::unit(plane::cross(along, q.n))
            .is_none_or(|m| plane::dot(m, std::array::from_fn(|k| x[k] - a[k])) <= tol)
    })
}

/// Whether a polygon is no wider than its own cuts are judged to: which side of the other solid it
/// is on is not known, and it holds nothing either way.
fn sliver(p: &Poly, tol: f64) -> bool {
    let round: f64 = (0..p.pts.len()).map(|i| {
        let (a, b) = (p.pts[i], p.pts[(i + 1) % p.pts.len()]);
        plane::norm(std::array::from_fn(|k| b[k] - a[k]))
    }).sum();
    plane::norm(crate::solid::area_vector(&p.pts)) <= 2.0 * tol * round
}

/// The parts of `p` inside `other`, or `None` where nothing of `other`'s boundary reaches it.  Where
/// it lies on that boundary the two share the material behind it if they face one way and none if
/// they do not, and the one face is `keeps`'s to give: the first solid's, so it is not given twice.
fn inside(p: &Poly, other: &Bounded, keeps: bool, tol: f64, work: &mut usize) -> Option<Vec<Poly>> {
    let reach = REACH * tol;
    let at = boxed(&p.pts, reach);
    let mut near = Vec::new();
    if other.bounds.overlaps(at) {
        let sides = cell(p, reach, tol);
        other.tree.query_box(at, |k| near.extend(within(&other.polys[k], &sides, tol)));
    }
    if near.is_empty() {
        return None;
    }
    *work += near.len();
    let flat: Vec<Poly> = near.iter()
        .filter(|q| matches!(side(q, p.n, p.w, tol), Side::Coplanar(_))).cloned().collect();
    let faces = Bvh::new(flat.iter().map(|q| boxed(&q.pts, tol)));
    let parts = cut(p.clone(), &Node::new(near, tol), tol);
    let lone = parts.len() == 1;
    let (mut kept, mut whole) = (Vec::new(), true);
    for part in parts {
        if !lone && sliver(&part, tol) {
            continue;
        }
        let x = middle(&part);
        let mut on = None;
        faces.query_box(Bounds { lo: x, hi: x }, |k| {
            if on.is_none() && covers(&flat[k], x, tol) {
                on = Some(plane::dot(flat[k].n, p.n) > 0.0);
            }
        });
        let held = match on {
            Some(alike) => alike && keeps,
            None => {
                *work += 1;
                other.holds(x).unwrap_or(false)
            }
        };
        if held { kept.push(part) } else { whole = false }
    }
    // cut and nothing taken away: the facet, as it came (`rejoin`)
    Some(if whole && !kept.is_empty() { vec![p.clone()] } else { kept })
}

/// For each of the facets `clear` that nothing of `other`'s boundary reaches, whether `other` holds
/// it: asked once of all that are joined corner to corner, for no path over them meets that
/// boundary.
fn held(of: &[Poly], clear: &[usize], other: &Bounded, work: &mut usize) -> Vec<bool> {
    // (nought and its negative are one place)
    let mut corners: Vec<([u64; 3], usize)> = clear.iter().enumerate()
        .flat_map(|(k, &i)| of[i].pts.iter().map(move |x| (x.map(|c| (c + 0.0).to_bits()), k)))
        .collect();
    corners.sort_unstable();
    let mut joined = UnionFind::new(clear.len());
    for w in corners.windows(2) {
        if w[0].0 == w[1].0 {
            joined.union(w[0].1, w[1].1);
        }
    }
    let (label, n) = joined.labels();
    let mut found: Vec<Option<bool>> = vec![None; n];
    for (&i, &l) in clear.iter().zip(&label) {
        if found[l].is_none() {
            *work += 1;
            found[l] = other.holds(middle(&of[i]));
        }
    }
    label.iter().map(|&l| found[l].unwrap_or(false)).collect()
}

/// **The boundary of the material two solids share**, each given by its own boundary, in one frame.
/// `eps` is the pair's (`Csg::epsilon`), as every evaluation of a term judges its cuts.
pub fn common_boundary(a: &[Piece], b: &[Piece], eps: f64) -> Common {
    let mut out = Common::default();
    let Some(&origin) = a.iter().find_map(|p| p.pts.first()) else { return out };
    let tol = eps * 1e-3;
    let (a, b) = (Bounded::new(a, origin), Bounded::new(b, origin));
    if !a.bounds.overlaps(b.bounds) {
        return out;
    }
    let mut polys = Vec::new();
    for (of, other, keeps) in [(&a, &b, true), (&b, &a, false)] {
        let mut clear = Vec::new();
        for (i, p) in of.polys.iter().enumerate() {
            match inside(p, other, keeps, tol, &mut out.work) {
                Some(parts) => polys.extend(parts),
                None => clear.push(i),
            }
        }
        let held = held(&of.polys, &clear, other, &mut out.work);
        polys.extend(clear.iter().zip(held).filter(|(_, h)| *h).map(|(&i, _)| of.polys[i].clone()));
    }
    out.pieces = polys.into_iter().map(|p| Piece {
        pts: p.pts.iter().map(|v| std::array::from_fn(|k| v[k] + origin[k])).collect(),
        n: p.n, path: p.path, prim: p.prim, smooth: p.smooth,
    }).collect();
    out
}
