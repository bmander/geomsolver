//! **The distance from a set of several conditions** (#183 F2): `distance(p, S)` where `S`'s body
//! states several things of its point — on two faces (an edge), on three (a corner), within two
//! faces' sides kept off them (a round's ball centres), on two surfaces (where they meet).  Read
//! from the set's terms (`model::Target::Set`), never from what the set is for:
//! - the points on several faces' patches are the boundary's own edges or vertices there, read
//!   off it exactly (`solid::faces`);
//! - any other conjunction of a face's side or surface, or a distance from a point, is the
//!   nearest point satisfying every condition, found by sequential projection onto the
//!   conditions linearised where the last step stood (each step a small quadratic program,
//!   solved exactly by its active set): a local nearest point, from the point measured;
//! - within (or beyond) every face of a body and nothing more, the body's own signed distance
//!   (`BodyFaces::signed_distance`), where each face's foot is its nearest point: no one surface's
//!   side bounds a body with a concave edge, and the projection onto the nearest face's side runs
//!   on past its patch at a convex corner.
use super::faces::{along_run, BodyFaces, Reading, SectionSize};
use crate::model::{RegionShape, RegionTerm, Sketch, Target};
use crate::space::{add, cross, distance, dot, norm, normalised, scale, sub};
use crate::vocab::Cmp;
use std::sync::Arc;

type V = [f64; 3];
/// A condition's value and gradient at a point.
type Fv = Arc<dyn Fn(V) -> (f64, V) + Send + Sync>;

/// One condition on the set's point: `f ≤ 0`, or `f = 0`; `convex` where `f` is known convex
/// (affine, for an equality), so the set of points keeping it is.
#[derive(Clone)]
pub struct Cond {
    f: Fv,
    eq: bool,
    convex: bool,
}

/// How a set's distance is read.
#[derive(Clone)]
pub enum SetDistance {
    /// The points on several faces' patches: edges two groups share, read off the boundary.
    Edges { body: Arc<BodyFaces>, edges: Vec<u32>, faces: Vec<usize> },
    /// Points: the vertices three groups share.
    Points(Vec<V>),
    /// One face's patch.
    Patch(Arc<Reading>),
    /// Anything else, as conditions.
    Conditions(Conds),
    /// The nearest of several: a set within a body's faces where the body is in pieces, each
    /// shell's conditions apart (within all of them at once is within none).
    Nearest(Vec<SetDistance>),
    /// The material within every face of a body, or (`beyond`) what is outside it.
    Body { body: Arc<BodyFaces>, beyond: bool },
    /// A drawn face's region read through its plane (#737), or (`beyond`) what is outside it: the
    /// distance in the plane from the point's foot to it.
    Section { at: crate::plane::Basis, region: Arc<crate::solid::field::PlanarField>, beyond: bool },
}

pub use super::faces::Read;

/// A set's conditions, and which they are: a number of their own, shared by their clones (the same
/// conditions), by which the last nearest point found on a thread is remembered (`nearest`).
#[derive(Clone)]
pub struct Conds {
    cs: Vec<Cond>,
    id: u64,
}

thread_local! {
    /// The last nearest point found on this thread: of which conditions (`Conds::id`), from which
    /// point (its bits), and the point found.
    static LAST: std::cell::Cell<Option<(u64, [u64; 3], Option<V>)>> = const { std::cell::Cell::new(None) };
}

impl Conds {
    fn new(cs: Vec<Cond>) -> Conds {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        Conds { cs, id: NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed) }
    }

    /// The point keeping every condition nearest `p` (`nearest`).  A region's terms ask it twice
    /// from one point — `std.rounds`' `distance(p, centres) >= r` and `distance(p, rolled) <=
    /// distance(p, centres) + r`, which reads `rolled` from `centres`' nearest point (#994) — so
    /// the last answer on each thread is remembered against the conditions and the point, bit for
    /// bit: the same steps from the same start onto the same conditions, taken once.
    fn nearest(&self, p: V) -> Option<V> {
        let at = p.map(f64::to_bits);
        if let Some((id, from, q)) = LAST.get() {
            if id == self.id && from == at {
                return q;
            }
        }
        let q = nearest(&self.cs, p, p, 0.0);
        LAST.set(Some((self.id, at, q)));
        q
    }

    /// The nearest point, or any point keeping every condition less than `under` from `p`, where the
    /// steps stand on one before they settle: not remembered, being no answer but to this.
    fn nearer(&self, p: V, under: f64) -> Option<V> {
        match LAST.get() {
            Some((id, from, q)) if id == self.id && from == p.map(f64::to_bits) => q,
            _ => {
                let q = nearest(&self.cs, p, p, under);
                if q.is_none_or(|q| norm(sub(p, q)) >= under) {
                    LAST.set(Some((self.id, p.map(f64::to_bits), q)));
                }
                q
            }
        }
    }

    /// Whether `x` keeps every condition, as `nearest` holds the point it ends on to them.
    fn keeps(&self, x: V) -> bool {
        let bar = 1e-7 * (1.0 + norm(x));
        self.cs.iter().all(|c| { let v = (c.f)(x).0; (if c.eq { v.abs() } else { v }) <= bar })
    }
}

/// The face `f` names, as its patch (`F`, not `F.surface`).
fn patch(f: &crate::model::FaceRef) -> crate::model::FaceRef {
    crate::model::FaceRef { surface: false, ..f.clone() }
}

/// The side of the faces `r` reads, and its gradient: one for each surface where they lie on
/// several meeting convex and `split` is asked (`Reading::convex_pieces`), else the side of the
/// face whose patch is nearest.  Beside each, whether it is a convex function: a piece's surface
/// bulging out of the material (`BodyFaces::bulges`: a plane, or a cylinder, a sphere or a cone
/// with the material inside it), its side the signed distance from that convex solid, so held
/// at most nothing its linearisation anywhere holds the material.
fn sides(r: Reading, split: bool) -> Vec<(Fv, bool)> {
    let r = Arc::new(r);
    match split.then(|| r.convex_pieces()).flatten() {
        Some(pieces) => pieces.into_iter().map(|fi| {
            let body = r.body.clone();
            let convex = body.bulges(fi, false, false);
            (Arc::new(move |x| body.side_grad(fi, x)) as Fv, convex)
        }).collect(),
        None => vec![(Arc::new(move |x| r.side_grad(x)) as Fv, false)],
    }
}

/// **A smooth chain read face by face as well** (#994): one measure for each face of `r`'s chain —
/// a smooth chain of several faces, one chain (not pieces apart), read through its nearest face —
/// beside the chain's own reading, each under `d` only where the point is nearer than `d` to a
/// patch of the chain.  Every patch is of the chain's surface, so a point at least `d` off that
/// surface is at least `d` off each patch, and each of these says only what the distance from the
/// surface says — however the chain's own reading picks its face, at its rim too
/// (`BodyFaces::nearest_face`): the set is the same.  What they add is the shape of the offset
/// where the nearest face turns from one to another: where an arc's offset closes onto its axis — a
/// pocket's floor rounded as tight as its corner, in a pocket whose reflex corner keeps its chain
/// from bulging one way (`BodyFaces::bulging`); a rim rounded to the uprights' radius over a
/// block's outline with a tab, its sides, rounds and fills one chain — the centres' corner is the
/// two walls' offsets meeting on the axis, and a projection onto the nearest face's side alone
/// steps from one wall's to the other's, never onto both (`nearest`).  Each face reads:
/// - where the point's foot lies on its patch, its surface's side, the patch's distance;
/// - past a seam into a face of the chain bulging toward the ball on its own (`BodyFaces::bulges`:
///   a wall into a pocket's corner arc, the arc into the next wall), the plane tangent to that
///   next face where the seam's point nearest the point is (`BodyFaces::tangent_side`, turned by
///   `beyond` toward the side the point is on), where the point is nearer that face than `d` —
///   the chain read as a convex one is about the corner, so the step sees the wall beyond the arc
///   as well as the one the point is nearest; the next face's plane, not this one's, as they are
///   one where the seam is tangent, and where it is tangent only to the drawing's numbers (a turn
///   of a hair, #994's `rim_seams`) it is the side of the face the point stands beyond, so it
///   reads `d` where that face's patch does, and a centre on its offset is kept however its
///   distance rounds — and nothing (`d`, no gradient) where the point is not nearer than `d`: the
///   next face is no further from the point than this one's patch, so it says all this one would;
/// - past a seam into any other face of the chain (a reflex corner's arc or fill, whose tangent
///   plane runs on through the pocket or the tab beyond it), nothing: that face is nearer, and
///   says it;
/// - past an edge reflex from the side the ball is on, where the chain's own reading is of another
///   face, its patch farther (`BodyFaces::nearest_face`: a lug standing proud of the plate whose
///   side goes on into it, past the edge it meets the plate's top in), nothing: the material the
///   ball is in goes on past that edge, and the surface run on, down through the plate, bounds
///   none of it; and where that other face is as near (a corner's ball standing its radius under
///   the lug's rim), the patch's own distance, from the edge, not the run-on surface's, which
///   stands nearer than any of the patch;
/// - past any other edge, its side carried on where the point is nearer the patch than `d` (a
///   tangent plane through the patch's nearest point is no further than it), nothing where not.
/// A face far from the point holds with no gradient, no row of a step's program (`nearest`), so a
/// step chooses among the faces near the point.  Empty for one face, and for chains apart.
fn faces_apart(r: &Reading, c: f64, beyond: bool, d: f64) -> Vec<Fv> {
    /// How far a face of the chain is read from the point, in the distance held (`d`): a face whose
    /// box is farther says nothing without reading its patch.  Within `d` alone is all the set
    /// needs, but a face whose foot lies on its patch a little past `d` gives a row that holds
    /// where the step stands and keeps the next step from landing past it; twice `d` is the reach
    /// the gate holds (`docs/contract/sets.md`, "Not yet one rule").
    const SEEN: f64 = 2.0;
    if !r.smooth || r.faces.len() < 2 || !r.chains.is_empty() {
        return Vec::new();
    }
    let sigma = if beyond { 1.0 } else { -1.0 };
    // (looked up, not scanned, as each face's condition is read: a chain grows with a body, #994)
    let chain: Arc<std::collections::BTreeSet<usize>> = Arc::new(r.faces.iter().copied().collect());
    let all: Arc<Vec<usize>> = Arc::new(r.faces.clone());
    // the faces of the chain each bulging toward the ball on its own
    let toward: Arc<std::collections::BTreeSet<usize>> =
        Arc::new(r.faces.iter().copied().filter(|&g| r.body.bulges(g, beyond, true)).collect());
    r.faces.iter().map(|&fi| {
        let (body, chain, toward, all) = (r.body.clone(), chain.clone(), toward.clone(), all.clone());
        // the faces it goes on into across a seam, which a point near them reads through it
        let beside: Vec<usize> = r.body.edges_of(fi).iter().filter(|&&e| r.body.seam(e))
            .flat_map(|&e| r.body.faces_of(e).to_vec()).filter(|&h| h != fi && chain.contains(&h))
            .collect();
        Arc::new(move |x| {
            // far from its patch, by its boxes (`SEEN` times `d`), nothing: where the set's point is,
            // a face holding it back is within `d` (#994), so a chain grown with a body is read only
            // where the point is
            let nothing = (c * d, [0.0; 3]);
            let far = |h: usize| body.patch_gap(h, x) > SEEN * d;
            // (and where only its own is far, it speaks past a seam alone, of a next face bulging
            // toward the ball and nearer than `d`)
            if far(fi) && !beside.iter().any(|&h| toward.contains(&h) && body.patch_gap(h, x) < d) {
                return nothing;
            }
            let (past, (s, g)) = body.carried_past(fi, x);
            let side = (c * sigma * s, scale(g, c * sigma));
            let Some((e, off, at)) = past else { return (c * s.abs(), scale(g, c * s.signum())) };
            // (the edge is round its surface's pieces, one of which bounds it, #952)
            let next = body.faces_of(e).iter().copied().find(|&h| !body.same_surface(h, fi) && chain.contains(&h));
            match next {
                Some(h) if body.seam(e) => {
                    if !toward.contains(&h) || body.patch_distance(h, x) >= d {
                        return nothing;
                    }
                    // the next face's tangent plane there: this one's, where the seam is tangent,
                    // and where it is tangent only to the drawing's numbers (a turn of a hair), the
                    // side of the face the point stands beyond
                    let (s, g) = body.tangent_side(h, at, x);
                    (c * sigma * s, scale(g, c * sigma))
                }
                // (a reflex edge as the ball sees it, the chain read by another face)
                _ if off < d && body.convex(e) == Some(beyond) => match body.nearest_face(&all, x, &[]) {
                    Some(g) if g != fi && body.patch_distance(g, x) > off => nothing,
                    Some(g) if g != fi && off > 0.0 => (c * off, scale(sub(x, body.back(at)), c / off)),
                    _ => side,
                },
                _ => if off < d { side } else { nothing },
            }
        }) as Fv
    }).collect()
}

/// The face a term reads, as a patch (`Some(false)`) or a surface (`Some(true)`) held to
/// nothing further: `q coincident F` / `q coincident F.surface`.
fn on_face(t: &RegionTerm, sk: &Sketch) -> Option<(crate::model::FaceRef, bool)> {
    let (f, c) = super::faces::measured_face(t)?;
    let at = t.lo.value(sk).ok()?;
    (c > 0.0 && t.cmp == Cmp::Le && at == 0.0 && t.unmoved()).then(|| (f.clone(), f.surface))
}

impl SetDistance {
    /// A set's distance, from its terms.
    pub fn of(sk: &Sketch, terms: &[RegionTerm], read: &mut Read) -> Result<SetDistance, String> {
        if terms.is_empty() {
            return Err("a set measured from states nothing of its point".to_string());
        }
        // on the patches of several faces: the boundary's own edges or corners there
        let patches: Option<Vec<crate::model::FaceRef>> = terms.iter()
            .map(|t| on_face(t, sk).filter(|(_, surface)| !surface).map(|(f, _)| f)).collect();
        if let Some(fs) = patches {
            // its edges or corners there: of one body (#961)
            let readings = super::faces::one_body(sk, &fs.iter().collect::<Vec<_>>(), read)?;
            let body = readings[0].body.clone();
            return Ok(match readings.as_slice() {
                [one] => SetDistance::Patch(Arc::new(Reading { body, faces: one.faces.clone(), smooth: one.smooth,
                    chains: one.chains.clone(), held: Vec::new() })),
                [a, b] => SetDistance::Edges {
                    edges: body.creases(&a.faces, &b.faces),
                    faces: a.faces.iter().chain(&b.faces).copied().collect(),
                    body,
                },
                _ => {
                    let groups: Vec<&[usize]> = readings.iter().map(|r| r.faces.as_slice()).collect();
                    SetDistance::Points(body.vertices_among(&groups).into_iter().map(|(v, _)| v).collect())
                }
            });
        }
        // within (or beyond) a drawn face's region, read through its plane (#737)
        if let [t @ RegionTerm { shape: RegionShape::Section { face }, hi: None, .. }] = terms {
            if t.cmp != Cmp::In && t.value(sk)? == (0.0, 0.0) {
                let (at, region, _) = crate::solid::field::section(sk, *face as usize)?;
                return Ok(SetDistance::Section { at, region: Arc::new(region), beyond: t.cmp == Cmp::Ge });
            }
        }
        // within (or beyond) every face of a body, and nothing more: its material, read by its
        // signed distance where that is exact
        if let [t @ RegionTerm { shape: RegionShape::FaceSide { face }, hi: None, .. }] = terms {
            if t.cmp != Cmp::In && t.value(sk)? == (0.0, 0.0) {
                let r = super::faces::reading(sk, &patch(face), read)?;
                if r.faces.len() == r.body.brep().0.faces().len() && r.body.distance_slack().is_some() {
                    return Ok(SetDistance::Body { body: r.body.clone(), beyond: t.cmp == Cmp::Ge });
                }
            }
        }
        // the faces the set's point is within: a distance off one of those in pieces is read
        // piece by piece (`Reading::convex_pieces`)
        let within: Vec<crate::model::FaceRef> = terms.iter().filter_map(|t| match &t.shape {
            RegionShape::FaceSide { face } if t.cmp == Cmp::Le => Some(patch(face)),
            _ => None,
        }).collect();
        // and the faces it is outside of (a concave edge's ball, outside both)
        let beyond: Vec<crate::model::FaceRef> = terms.iter().filter_map(|t| match &t.shape {
            RegionShape::FaceSide { face } if t.cmp == Cmp::Ge => Some(patch(face)),
            _ => None,
        }).collect();
        let sides_of = Sides { within: &within, beyond: &beyond, over: Default::default() };
        // within the faces of a body in pieces: the conditions of each shell apart, the nearest
        // read
        let mut pieces: Vec<Arc<BodyFaces>> = Vec::new();
        for f in &within {
            let r = super::faces::reading(sk, f, read)?;
            let (of, _) = r.body.shells();
            let apart = r.faces.first().is_some_and(|&f0| r.faces.iter().any(|&fi| of[fi] != of[f0]));
            if apart && !pieces.iter().any(|b| Arc::ptr_eq(b, &r.body)) {
                pieces.push(r.body.clone());
            }
        }
        if let [body] = &pieces[..] {
            let mut each = Vec::new();
            for k in 0..body.shells().1 {
                // a shell none of a term's faces is on holds none of the set
                let terms = terms.iter().map(|t| conditions(sk, t, read, &sides_of, Some((body, k))))
                    .collect::<Result<Vec<_>, String>>()?;
                if let Some(conds) = terms.into_iter().collect::<Option<Vec<_>>>() {
                    each.push(SetDistance::Conditions(Conds::new(conds.into_iter().flatten().collect())));
                }
            }
            return Ok(SetDistance::Nearest(each));
        }
        let mut conds = Vec::new();
        for t in terms {
            conds.push(conditions(sk, t, read, &sides_of, None)?.expect("every term holds somewhere unsplit"));
        }
        // (a ball gone on over the face beyond a wall is outside that face, `Rims::off`, and may stand behind
        // the wall's own surface, as where the wall leans out over the foot, #1969)
        for (face, rims) in sides_of.over.into_inner() {
            for (t, conds) in terms.iter().zip(&mut conds) {
                let RegionShape::FaceSide { face: f } = &t.shape else { continue };
                if t.cmp != Cmp::Ge || t.hi.is_some() || patch(f) != face { continue }
                for cond in conds {
                    let (rims, own) = (rims.clone(), cond.f.clone());
                    cond.convex = false;
                    cond.f = Arc::new(move |x| if rims.gone_over(x) { (-1.0, [0.0; 3]) } else { own(x) });
                }
            }
        }
        let conds = conds.into_iter().flatten().collect();
        Ok(SetDistance::Conditions(Conds::new(conds)))
    }

    /// The distance from the set (infinite from an empty one).
    pub fn distance(&self, p: V) -> f64 {
        match self {
            SetDistance::Edges { body, edges, .. } => body.nearest_edge(edges, p).map_or(f64::INFINITY, |e| e.2),
            SetDistance::Points(ps) => ps.iter().map(|q| norm(sub(p, *q))).fold(f64::INFINITY, f64::min),
            SetDistance::Patch(r) => r.distance(p, false),
            SetDistance::Conditions(cs) => cs.nearest(p).map_or(f64::INFINITY, |q| norm(sub(p, q))),
            SetDistance::Nearest(each) => each.iter().map(|s| s.distance(p)).fold(f64::INFINITY, f64::min),
            SetDistance::Body { body, beyond } => {
                let v = body.signed_distance(p).0;
                (if *beyond { -v } else { v }).max(0.0)
            }
            SetDistance::Section { at, region, beyond } => {
                let (x, y) = at.view_coords(p);
                let v = region.value([x, y]);
                (if *beyond { -v } else { v }).max(0.0)
            }
        }
    }

    /// The distance from the set, or, where that is under `under`, any distance from it up to there: a
    /// point of the set found that near settles that the nearest is no farther, and which it is is
    /// not sought.
    pub fn distance_under(&self, p: V, under: f64) -> f64 {
        match self {
            SetDistance::Conditions(cs) => cs.nearer(p, under).map_or(f64::INFINITY, |q| norm(sub(p, q))),
            SetDistance::Nearest(each) => {
                let mut d = f64::INFINITY;
                for s in each {
                    d = d.min(s.distance_under(p, under));
                    if d < under { break; }
                }
                d
            }
            _ => self.distance(p),
        }
    }

    /// The distance from the set, its nearest point sought from `start` where it is read as
    /// conditions (`nearest`'s steps linearised there first): a set within another, from the
    /// other's point nearest `p` (`std.rounds`' `rolled` within `centres`, #994).  Of two points of
    /// the set found, the nearer `p`: that one, and the set's point nearest `start` — each a point
    /// of the set, so no nearer than the set's nearest, and the second found where steps toward a
    /// far `p` do not settle (a set of no inside, a ball's centre where it closes onto a point).
    /// Where `start` is of the set, it is the set's nearest too, being the nearest of a set that
    /// holds it, and nothing is sought: a ball rolled along an edge, all along it.
    pub fn distance_from(&self, p: V, start: V) -> f64 {
        match self {
            SetDistance::Conditions(cs) if cs.keeps(start) => norm(sub(p, start)),
            SetDistance::Conditions(cs) => {
                let found = [nearest(&cs.cs, p, start, 0.0), cs.nearest(start)];
                found.into_iter().flatten().map(|q| norm(sub(p, q))).fold(f64::INFINITY, f64::min)
            }
            SetDistance::Nearest(each) => {
                each.iter().map(|s| s.distance_from(p, start)).fold(f64::INFINITY, f64::min)
            }
            _ => self.distance(p),
        }
    }

    /// Each set of conditions this is read as (one, or a union's).
    fn each(&self, read: &mut dyn FnMut(&[Cond])) {
        match self {
            SetDistance::Conditions(cs) => read(&cs.cs),
            SetDistance::Nearest(each) => each.iter().for_each(|s| s.each(read)),
            _ => {}
        }
    }

    /// The set's point nearest `p`, where it is read as conditions.
    pub fn nearest(&self, p: V) -> Option<V> {
        match self {
            SetDistance::Conditions(cs) => cs.nearest(p),
            SetDistance::Nearest(each) => each.iter().filter_map(|s| s.nearest(p))
                .min_by(|a, b| norm(sub(p, *a)).total_cmp(&norm(sub(p, *b)))),
            _ => None,
        }
    }
}

/// `sign · (m − k)`, and its gradient.
fn shift(m: Fv, k: f64, sign: f64) -> Fv {
    Arc::new(move |x| { let (v, g) = m(x); (sign * (v - k), scale(g, sign)) })
}

/// The faces a set says its point is within, and those it says it is outside of.
struct Sides<'a> {
    within: &'a [crate::model::FaceRef],
    beyond: &'a [crate::model::FaceRef],
    /// The rims of each face the set measures as far as an edge's faces reach, where a ball goes on over the
    /// face beyond one.
    over: std::cell::RefCell<Vec<(crate::model::FaceRef, Arc<Rims>)>>,
}

/// A term of a set measured from, as conditions on its point, on the `sides` of the faces the set
/// says its point is on — the faces of `shell` alone where one is named (a body, and which of its
/// shells): `None` where the term's faces have none on it.
fn conditions(sk: &Sketch, t: &RegionTerm, read: &mut Read, sides_of: &Sides,
    shell: Option<(&Arc<BodyFaces>, usize)>) -> Result<Option<Vec<Cond>>, String> {
    let within = sides_of.within;
    // the faces a face reference names, kept to the shell
    let mut reading = |f: &crate::model::FaceRef| -> Result<Option<Reading>, String> {
        let r = super::faces::reading(sk, f, read)?;
        Ok(match shell {
            Some((body, k)) if Arc::ptr_eq(body, &r.body) => {
                let (of, _) = body.shells();
                let faces: Vec<usize> = r.faces.iter().copied().filter(|&fi| of[fi] == k).collect();
                (!faces.is_empty()).then_some(Reading { faces, ..r })
            }
            _ => Some(r),
        })
    };
    let crate::model::OffsetBy { lo, first, grow } = t.stood(sk)?;
    let hi = t.hi.unwrap_or(lo);
    // a measure `m` held by the term: `m ≤ lo`, `m ≥ lo`, `lo ≤ m ≤ hi` (`m = lo` where they meet)
    // `convex` where every condition made is: `m` affine, or convex held below a number (concave
    // held above one)
    let held_as = |m: Fv, convex: bool| -> Vec<Cond> {
        match t.cmp {
            Cmp::Le => vec![Cond { f: shift(m, lo + grow, 1.0), eq: false, convex }],
            Cmp::Ge => vec![Cond { f: shift(m, lo + grow, -1.0), eq: false, convex }],
            Cmp::In if hi == lo => vec![Cond { f: shift(m, lo, 1.0), eq: true, convex }],
            Cmp::In => vec![Cond { f: shift(m.clone(), hi, 1.0), eq: false, convex },
                            Cond { f: shift(m, lo, -1.0), eq: false, convex }],
        }
    };
    let held = |m: Fv| held_as(m, false);
    // the faces' sides carried on past them (`BodyFaces::carried_side_grad`), each `σ·side` held:
    // `σ` grows it into the side the point is on, where the side is that face's convex solid's, so
    // it is that solid's signed distance turned round there and the condition convex — one
    // condition each face
    let carried = |r: &Reading, past: bool, sigma: f64| -> Vec<Cond> {
        // a plane's side carried on past it is its own (`carried_side_grad`), so the faces of a
        // chain on one plane — a face and the caps a round leaves on its surface beside it, one
        // per corner of every pocket it is the top of — say one condition, not one each (#994)
        r.body.one_per_plane(&r.faces).into_iter().flat_map(|fi| {
            let body = r.body.clone();
            held_as(Arc::new(move |x| {
                let (s, g) = if past { body.carried_side_grad(fi, x) } else { body.side_grad(fi, x) };
                (sigma * s, scale(g, sigma))
            }), true)
        }).collect()
    };
    // which way the point stands of face `f`, where the set says: within (`Some(false)`) or
    // outside (`Some(true)`)
    let side_of = |f: &crate::model::FaceRef| -> Option<bool> {
        let f = patch(f);
        if sides_of.beyond.contains(&f) { Some(true) } else if within.contains(&f) { Some(false) } else { None }
    };
    match &t.shape {
        // within faces on several surfaces meeting convex: within each surface's side
        RegionShape::FaceSide { face } => {
            let Some(r) = reading(face)? else { return Ok(None) };
            // within (or outside) a face convex toward the point, or a smooth chain bulging that
            // way: each face's side, a chain's carried on past it
            if t.cmp != Cmp::In && t.hi.is_none() && r.convex_pieces().is_none() {
                if let Some(past) = r.bulging(t.cmp == Cmp::Ge) {
                    return Ok(Some(carried(&r, past, 1.0)));
                }
            }
            // (held at most nothing, a convex side is a convex condition)
            let held_within = t.cmp == Cmp::Le && t.hi.is_none();
            Ok(Some(sides(r, t.cmp == Cmp::Le).into_iter()
                .flat_map(|(side, convex)| held_as(side, convex && held_within)).collect()))
        }
        // a distance from a face's surface as far as an edge's faces reach (#1931): the surface's
        // own, but past a rim the distance from the rim, where a ball is held by it
        RegionShape::Measured { .. } if t.cmp != Cmp::In && let Some((face, c, edge)) = super::faces::measured_reach(t) => {
            let off = (lo + grow) / c;
            let plain = RegionTerm { shape: RegionShape::Measured { of: vec![(Target::Face(face.clone()), c)] }, ..t.clone() };
            let Some(conds) = conditions(sk, &plain, read, sides_of, shell)? else { return Ok(None) };
            let rims = Rims::of(sk, edge, face, Some(off), read)?;
            if rims.pieces.is_empty() {
                return Ok(Some(conds));
            }
            let rims = Arc::new(rims);
            if t.cmp == Cmp::Ge && !rims.over.is_empty() {
                sides_of.over.borrow_mut().push((patch(face), rims.clone()));
            }
            let (rims, sign) = (rims, if t.cmp == Cmp::Ge { -c } else { c });
            Ok(Some(conds.into_iter().map(|cond| {
                let (rims, own) = (rims.clone(), cond.f);
                // (on the surface where the distance is nothing, and so on the rim past it)
                Cond { eq: cond.eq, convex: false, f: Arc::new(move |x| match rims.off(x) {
                    Some((d, way)) => (sign * (d - off), scale(way, sign)),
                    None => own(x),
                }) }
            }).collect()))
        }
        // as far as an edge's faces reach: short of each one's rims
        RegionShape::Reach { edge } => Ok(Some(rims_of(sk, edge, read)?.into_iter().map(|rims| {
            Cond { eq: false, convex: false, f: Arc::new(move |x| rims.past(x).map_or((-1.0, [0.0; 3]), |(q, way)| (dot(sub(x, q), way), way))) }
        }).collect())),
        RegionShape::Measured { of } => {
            let [(target, c)] = of.as_slice() else {
                return Err("a set measured from bounds one measurement at a time".to_string());
            };
            let c = *c;
            let m: Fv = match target {
                Target::Face(f) if f.surface => {
                    let Some(r) = reading(f)? else { return Ok(None) };
                    // on the surface: its side is nothing, a smooth condition
                    if t.cmp == Cmp::Le && lo == 0.0 && grow == 0.0 {
                        let r = Arc::new(r);
                        return Ok(Some(vec![Cond { f: Arc::new(move |x| r.side_grad(x)), eq: true, convex: false }]));
                    }
                    // at least a distance off faces on several surfaces meeting convex, within them:
                    // off each (outside them, another piece's surface runs on past the crease)
                    let split = t.cmp == Cmp::Ge && within.contains(&patch(f));
                    // within them by as far as their surface's radius: on what it closes onto
                    if split && c > 0.0 {
                        if let Some(on) = closed_onto(&r, (lo + grow) / c) {
                            return Ok(Some(on));
                        }
                    }
                    // at least a distance off a face convex toward the side the point is on, or a
                    // smooth chain bulging toward it: off each face's side, a chain's carried on
                    // past it (`BodyFaces::bulging`), each its own condition, so a projection sees
                    // every face meeting at a corner of the offset, and the steps stop on it
                    if t.cmp == Cmp::Ge && c > 0.0 && r.convex_pieces().is_none() {
                        if let Some(beyond) = side_of(f) {
                            if let Some(past) = r.bulging(beyond) {
                                return Ok(Some(carried(&r, past, if beyond { c } else { -c })));
                            }
                        }
                    }
                    // any other: off the side of the face whose patch is nearest — and, a smooth
                    // chain bulging no one way (a pocket's walls with a reflex corner), off each
                    // face's patch besides (`faces_apart`): what that reading says already, so the
                    // set is the same, but a projection sees each face meeting at a corner of the
                    // offset
                    let pieces = split && r.convex_pieces().is_some();
                    let apart = match side_of(f) {
                        Some(beyond) if t.cmp == Cmp::Ge && c > 0.0 && !pieces => {
                            faces_apart(&r, c, beyond, (lo + grow) / c)
                        }
                        _ => Vec::new(),
                    };
                    let mut conds: Vec<Cond> = sides(r, split).into_iter()
                        .flat_map(|(side, _)| held(Arc::new(move |x| {
                            let (s, g) = side(x);
                            (c * s.abs(), scale(g, c * s.signum()))
                        }))).collect();
                    conds.extend(apart.into_iter().flat_map(held));
                    return Ok(Some(conds));
                }
                Target::Ent(e) if e.kind == crate::model::EntKind::Point => {
                    let o = sk.world_point(e.i());
                    Arc::new(move |x| {
                        let d = sub(x, o);
                        let n = norm(d);
                        (c * n, if n > 0.0 { scale(d, c / n) } else { [0.0; 3] })
                    })
                }
                _ => return Err("a set measured from is on faces, within their sides or at \
                                 distances from their surfaces or from points"
                    .to_string()),
            };
            Ok(Some(held(m)))
        }
        // within the faces a run of edges ends on, as it runs: `σ·side ≤ 0` for each — of the run
        // nearest the point where the edges are in several (`EndRuns`): the `k`th condition the
        // `k`th face that run ends on, nothing where it ends on fewer
        RegionShape::Ends { edge } => {
            let Target::Set { terms: inner, .. } = edge.as_ref() else {
                return Err("where an edge ends is read of a set".to_string());
            };
            let runs = Arc::new(EndRuns::of(&SetDistance::of(sk, inner, read)?, None)?);
            let most = runs.runs.iter().map(|run| run.sides.len()).max().unwrap_or(0);
            Ok(Some((0..most).map(|k| {
                let runs = runs.clone();
                Cond { convex: false, f: Arc::new(move |x| match runs.nearest(x).get(k).copied().flatten() {
                    Some((c, sign)) => {
                        let (v, g) = runs.body.end_side(&c, x);
                        (sign * v, scale(g, sign))
                    }
                    None => (-1.0, [0.0; 3]),
                }), eq: false }
            }).collect()))
        }
        // a ball's, a cylinder's, a cone's or a half-space's: its measure's signed distance
        // from the surface its number makes, by differences
        shape => {
            use crate::solid::field::region::Term;
            let Some(measure) = super::region::measure_at(sk, shape, lo, first)? else {
                return Err("a set measured from is on faces, within their sides or at distances \
                            from their surfaces, from points or from its own bounds".to_string());
            };
            // convex where the term's value is a convex function: the signed distance from a
            // ball, a cylinder or a cone of at most a quarter turn held within, and a half-space's
            // ordinate however held (a linearisation of it anywhere then holds the set)
            use crate::solid::field::region::Measure;
            let convex = match (&measure, t.cmp) {
                (Measure::Ordinate { .. }, _) => true,
                (Measure::Point(_) | Measure::Line { .. }, Cmp::Le) => true,
                (Measure::Cone { .. }, Cmp::Le) => lo + grow <= std::f64::consts::FRAC_PI_2,
                _ => false,
            };
            let term = Arc::new(Term { measure, cmp: t.cmp, lo, hi: t.hi, grow });
            let numeric = |f: Arc<dyn Fn(V) -> f64 + Send + Sync>| -> Fv {
                Arc::new(move |x: V| {
                    let h = 1e-6 * (1.0 + norm(x));
                    let g: V = std::array::from_fn(|k| {
                        let (mut a, mut b) = (x, x);
                        a[k] += h;
                        b[k] -= h;
                        (f(a) - f(b)) / (2.0 * h)
                    });
                    (f(x), g)
                })
            };
            Ok(Some(if t.cmp == Cmp::In && hi == lo {
                let t2 = term.clone();
                vec![Cond { f: numeric(Arc::new(move |x| t2.from_surface(x, lo))), eq: true, convex: false }]
            } else {
                let t2 = term.clone();
                vec![Cond { f: numeric(Arc::new(move |x| t2.value(x))), eq: false, convex }]
            }))
        }
    }
}

/// **Within faces and at least their surface's radius off it** (`side ≤ −d`, `d` the radius of the
/// one surface the faces `r` reads lie on: `q inside F` with `q distance(>= d) F.surface`, a round's
/// ball centres): the surface offset inward by `d` closes onto what it is drawn about
/// (`Surface::offset`) — a cylinder its axis, a sphere its centre, a torus's tube its middle
/// circle — so the points within the faces by `d` are that curve or point alone, the centres of a
/// ball as wide as a cylinder rolled inside it.  Held to it as conditions with a gradient
/// everywhere on it: two planes through a line, three through a point, a plane and a cylinder
/// about a circle's axis — where the side's own turns over at the axis, and the nearest point's
/// steps toward it never settle.  `None` where the faces lie on several surfaces or the offset is
/// still a surface (or nothing).
fn closed_onto(r: &Reading, d: f64) -> Option<Vec<Cond>> {
    use crate::brep::geom::{Curve, Offset};
    let (b, mm, _) = r.body.brep();
    let first = &b.faces()[*r.faces.first()?];
    // the side is the surface's signed distance, turned where the face is: within by `d` is the
    // surface's offset to `∓d` (in the boundary's millimetres)
    let level = if first.reversed { d } else { -d } * mm;
    let onto = first.surface.offset(level, r.body.tolerance() * mm)?;
    if matches!(onto, Offset::Surface(_)) || r.surfaces().0.len() != 1 {
        return None;
    }
    let plane = |o: V, n: V| Cond { f: Arc::new(move |x: V| (dot(n, sub(x, o)), n)), eq: true, convex: true };
    Some(match onto {
        Offset::Point(c) => {
            let o = r.body.back(c);
            vec![plane(o, [1.0, 0.0, 0.0]), plane(o, [0.0, 1.0, 0.0]), plane(o, [0.0, 0.0, 1.0])]
        }
        Offset::Curve(Curve::Line { p, d: a }) => {
            let (o, (e1, e2)) = (r.body.back(p), crate::space::across(a));
            vec![plane(o, e1), plane(o, e2)]
        }
        Offset::Curve(Curve::Circle(f, big)) => {
            let (o, a, big) = (r.body.back(f.o), f.z, big / mm);
            // in its plane, and as far from its axis as its radius
            let round = Cond {
                f: Arc::new(move |x: V| {
                    let w = sub(x, o);
                    let radial = sub(w, scale(a, dot(w, a)));
                    let rho = norm(radial);
                    (rho - big, if rho > 0.0 { scale(radial, 1.0 / rho) } else { crate::space::across(a).0 })
                }),
                eq: true,
                convex: false,
            };
            vec![plane(o, a), round]
        }
        _ => return None,
    })
}

/// The point satisfying every condition nearest `p`: from `start` (`p` itself, or a point near the
/// set), each step the nearest point of the conditions linearised where the last one stood.  Where every condition is convex its
/// linearisation holds all of its points, so a step's point keeping every condition is the
/// nearest: the steps stop there.  (Their own fixed point is no steadier: a step onto a surface
/// curved tightly about a point far off — a ball's centres a hair short of closing onto a pocket
/// corner's axis, seen from the corner — moves along it by the distance over the radius times any
/// error in where the last step stood, and the steps wander round it.)  Where the steps do not
/// settle, the nearest point they stood on that keeps every condition (#994): a condition holding
/// with no gradient is no row of a step (`faces_apart`'s face whose patch the point is not near),
/// so a step from a point keeping it, its row gone, can land back where it fails, and the two
/// alternate — a ball's centres about a blend ended by a side an eye stands out past, its patch
/// beyond the blend's end holding a centre back only near it.  Such a point is of the set, and
/// its distance no less than the nearest's: a centre found, never a set read as empty.  And where
/// the conditions read where a step landed have no point in common, the step is taken back half
/// way, a few times, before the nearest point stood on is all there is.  And where every condition
/// is convex and the steps have not settled in a few, each step's rows are kept as cuts beside the
/// next's (`CUTS` of them): a convex condition's linearisation anywhere holds all of its points, so
/// the cuts bound the set from outside, and the steps stop swinging across an edge where a surface
/// curved tighter than the point is far meets a plane (brep-bench's
/// offset/slant-cut-cylinder-grown-by-four: a point 4 from the edge where a cylinder of radius 3
/// meets a slanted plane, each step onto the cylinder's tangent plane at the last one turning it
/// farther round the ellipse).  Where some condition is not convex there are no such cuts, and
/// steps that swing back and forth across the point they would settle on — onto a surface curved
/// tighter than the point is far, each as long as the last — are taken in part (`pace`): the steps'
/// fixed point is the same, and they reach it (Benchy's well, a ball of 0.6 between two rounds of
/// 1: a centre 0.48 from the point, on offsets of radius 0.4, two points alternated between for
/// good, and the nearest centre kept was one farther off).  Only the way along the set is taken in
/// part: the way back onto it is whole, so the steps land on the set as fast at any pace.  Taken in
/// part as well, at the slowest it left seven eighths of how far each step stood off the set to the
/// next, and eighty of them ended a hair past the bar: the nearest centre, all but reached, was put
/// down for one stood on at the start, 0.03 farther (#1771: a ball of 4.25 in a bend of 5, its
/// centres round an arc of 0.75).  The part taken only falls, to what the last two steps say lands:
/// grown back where the set is flat, up to a join past which it curves tightly, the steps swung at
/// the join for good (#1771: a ball of 0.95 of the bend's radius).  Steps taken in part may be many
/// where the set curves tightly, and are let run while they shorten; where `STALLED` of them have
/// not halved the shortest, they wander and are ended (a field read about a round refused asks tens
/// of thousands of these, and most settle nowhere).
///
/// `under` more than nothing, only whether a point is that near is asked: the steps stop at the
/// first point they stand on that keeps every condition and is less than `under` from `p` — but where
/// they swing, once they settle.
fn nearest(cs: &[Cond], p: V, start: V, under: f64) -> Option<V> {
    let tol = 1e-12 * (1.0 + norm(p));
    let kept = 1e-9 * (1.0 + norm(p));
    let bar = 1e-7 * (1.0 + norm(p));
    let convex = cs.iter().all(|c| c.convex);
    let mut x = start;
    let mut rows: Vec<(V, f64, bool)> = Vec::with_capacity(cs.len());
    // the nearest point stood on keeping every condition, and how far
    let mut kept_at: Option<(f64, V)> = None;
    let (mut last, mut halved) = (start, 0);
    // how much of each step is taken, and the last step whole
    let (mut pace, mut stride) = (1.0, [0.0; 3]);
    // the step that last halved the shortest before it: how long, and which
    let mut shortest = (f64::INFINITY, 0);
    let mut cuts: std::collections::VecDeque<(V, f64, bool)> = std::collections::VecDeque::new();
    for k in 0..STEPS[1] {
        if k >= STEPS[0] && pace == 1.0 || pace < 1.0 && k > shortest.1 + STALLED {
            break;
        }
        rows.clear();
        let mut off: f64 = 0.0;
        rows.extend(cs.iter().filter_map(|c| {
            let (v, g) = (c.f)(x);
            off = off.max(if c.eq { v.abs() } else { v.max(0.0) });
            // a · y ≤ b, the condition linearised at x — none where it holds with no gradient
            // (`faces_apart`'s faces far from the point), so the rows a step chooses among are
            // the conditions near it
            (c.eq || v > 0.0 || g != [0.0; 3]).then(|| (g, dot(g, x) - v, c.eq))
        }));
        // (this step's inequalities kept as cuts for the next, once the steps have not settled in
        // a few)
        let own = rows.len();
        rows.extend(cuts.iter().copied());
        if convex && k + 1 >= UNSETTLED {
            cuts.extend(rows[..own].iter().filter(|r| !r.2));
            let over = cuts.len().saturating_sub(CUTS);
            cuts.drain(..over);
        }
        // (every condition just read there keeps within `kept`, inside the final reading's bar)
        if convex && k > 0 && off <= kept {
            return Some(x);
        }
        if k > 0 && off <= bar {
            let d = norm(sub(x, p));
            // (steps that swing are let settle: one on the set there is only near its nearest)
            if d < under && pace == 1.0 {
                return Some(x);
            }
            if kept_at.is_none_or(|(e, _)| d < e) {
                kept_at = Some((d, x));
            }
        }
        // (where the conditions read where a step landed have no point in common — it stood
        // where a chain is read through another face, a hair inside a body its patches are of —
        // back half way toward where the last step stood, a few times)
        let Some(y) = project(p, &rows, tol) else {
            if halved < 8 && k > 0 {
                halved += 1;
                x = scale(add(x, last), 0.5);
                continue;
            }
            return kept_at.map(|(_, y)| y);
        };
        let step = norm(sub(y, x));
        last = x;
        // (in part along the set alone: the way back onto it, to the linearised conditions' point
        // nearest where the step stands, is taken whole)
        let on = if pace == 1.0 { x } else { project(x, &rows, tol).unwrap_or(x) };
        let way = sub(y, on);
        // (a step turning back on the last and no shorter than half of it: the steps swing across
        // the point they would settle on, and from there on each is taken for the part that lands
        // on it, read off the last two — a step of which `pace` was taken left `left` of it — but
        // no less than half the part taken so far, and never more again: where the set is flat up
        // to a join and curved past it, a pace grown back over the flat swings at the join anew)
        let left = dot(way, stride) / dot(stride, stride);
        if !convex && k + 1 >= UNSETTLED && left < 0.0 && step > 0.5 * norm(stride) {
            pace = (pace / (1.0 - left)).max(0.5 * pace).max(SLOWEST);
        }
        stride = way;
        if step < 0.5 * shortest.0 {
            shortest = (step, k);
        }
        // (taken in part they close on it by a part each, and stop within what is kept)
        let settled = step <= if pace == 1.0 { tol } else { kept };
        x = if settled || pace == 1.0 { y } else { add(on, scale(way, pace)) };
        if settled {
            break;
        }
    }
    // only a point that keeps every condition: where the steps ended, or the nearest stood on
    let off = cs.iter().map(|c| {
        let v = (c.f)(x).0;
        if c.eq { v.abs() } else { v.max(0.0) }
    }).fold(0.0, f64::max);
    if off <= bar { Some(x) } else { kept_at.map(|(_, y)| y) }
}

/// How many steps of `nearest` are taken before the steps' rows are kept as cuts, and how many
/// cuts are kept (the latest).
const UNSETTLED: usize = 4;
const CUTS: usize = 24;

/// The most steps `nearest` takes: each whole, and in part.
const STEPS: [usize; 2] = [80, 640];

/// How many steps taken in part may pass, none half the shortest before them, till they are ended.
const STALLED: usize = 40;

/// The least part of a step `nearest` takes: the part that lands is the radius of the set over that
/// and how far the point is off it.
const SLOWEST: f64 = 1.0 / 4096.0;

/// The nearest point to `p` of `{y : a·y ≤ b}` (`= b` where marked), at most three rows active:
/// each choice of active rows solved exactly, the one keeping every row with non-negative
/// multipliers kept (the convex program's one answer).
fn project(p: V, rows: &[(V, f64, bool)], tol: f64) -> Option<V> {
    let m = rows.len();
    let eqs: Vec<usize> = (0..m).filter(|&i| rows[i].2).collect();
    let ineqs: Vec<usize> = (0..m).filter(|&i| !rows[i].2).collect();
    let mut fallback: Option<(f64, V)> = None;
    // a choice keeping every row with no multiplier of an inequality below nothing is the
    // program's one answer (it is convex), so the first found is taken: the rest are not tried
    let mut choose = |active: &[usize]| -> Option<V> {
        let (y, lambda) = onto(p, rows, active)?;
        // (the active ones held as equalities too: where two are one plane but for their last digits
        // the solve is nearly singular, and may give a point on neither that breaks no row)
        let keeps = rows.iter().enumerate().all(|(i, (a, b, eq))| {
            let v = dot(*a, y) - b;
            let bar = tol * (1.0 + norm(*a)) * 1e3;
            if *eq || active.contains(&i) { v.abs() <= bar } else { v <= bar }
        });
        if !keeps {
            return None;
        }
        if active.iter().zip(&lambda).all(|(&i, &l)| rows[i].2 || l >= -1e-12) {
            return Some(y);
        }
        let d = norm(sub(y, p));
        if fallback.is_none_or(|(e, _)| d < e) {
            fallback = Some((d, y));
        }
        None
    };
    if eqs.len() > 3 {
        return None;
    }
    // every choice of at most three rows: every equality, and inequalities beside them, each
    // set of them once — among all of them, so a row is never left out of the choice (held on the
    // stack: this runs thousands of times a field query)
    let free = 3 - eqs.len();
    let mut active = [0usize; 3];
    active[..eqs.len()].copy_from_slice(&eqs);
    let k = eqs.len();
    if let Some(y) = choose(&active[..k]) {
        return Some(y);
    }
    // An answer other than the point nearest under the equalities alone holds as an equality some
    // inequality that point breaks (keeping all of those it holds so, that point would be nearer),
    // so choices of rows it keeps every one of are read only where no other is the answer
    let free_of = onto(p, rows, &active[..k]).map(|(y, _)| y);
    let broken = |i: usize| free_of.is_none_or(|y| dot(rows[i].0, y) - rows[i].1 > 0.0);
    // (as many of them as are free to stand beside the equalities)
    let upto = |f: usize| if free >= f { ineqs.len() } else { 0 };
    for held in [false, true] {
        let read = |set: &[usize]| set.iter().any(|&i| broken(i)) != held;
        for (i, &first) in ineqs.iter().enumerate().take(upto(1)) {
            active[k] = first;
            if let Some(y) = read(&active[k..k + 1]).then(|| choose(&active[..k + 1])).flatten() {
                return Some(y);
            }
            for (j, &second) in ineqs.iter().enumerate().skip(i + 1).take(upto(2)) {
                active[k + 1] = second;
                if let Some(y) = read(&active[k..k + 2]).then(|| choose(&active[..k + 2])).flatten() {
                    return Some(y);
                }
                for &third in ineqs.iter().skip(j + 1).take(upto(3)) {
                    active[k + 2] = third;
                    if let Some(y) = read(&active[k..k + 3]).then(|| choose(&active[..k + 3])).flatten() {
                        return Some(y);
                    }
                }
            }
        }
    }
    fallback.map(|(_, y)| y)
}

/// `p` projected onto the rows `active` (at most three) held as equalities: the point and its
/// multipliers.
fn onto(p: V, rows: &[(V, f64, bool)], active: &[usize]) -> Option<(V, [f64; 3])> {
    let k = active.len();
    if k == 0 {
        return Some((p, [0.0; 3]));
    }
    let a: [V; 3] = std::array::from_fn(|i| if i < k { rows[active[i]].0 } else { [0.0; 3] });
    let r: [f64; 3] = std::array::from_fn(|i| if i < k { dot(rows[active[i]].0, p) - rows[active[i]].1 } else { 0.0 });
    // the Gram matrix G λ = r
    let mut g = [[0.0; 3]; 3];
    for i in 0..k {
        for j in 0..k {
            g[i][j] = dot(a[i], a[j]);
        }
    }
    let lambda = solve(&g, &r, k)?;
    let mut y = p;
    for i in 0..k {
        y = sub(y, scale(a[i], lambda[i]));
    }
    Some((y, lambda))
}

/// A small symmetric system by elimination with partial pivoting; `None` where singular.
fn solve(g: &[[f64; 3]; 3], r: &[f64; 3], k: usize) -> Option<[f64; 3]> {
    let mut m = [[0.0; 4]; 3];
    let size = (0..k).map(|i| g[i][i].abs()).fold(0.0, f64::max).max(1e-300);
    for i in 0..k {
        for j in 0..k {
            m[i][j] = g[i][j];
        }
        m[i][3] = r[i];
    }
    for c in 0..k {
        let piv = (c..k).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
        if m[piv][c].abs() <= 1e-12 * size {
            return None;
        }
        m.swap(c, piv);
        for i in 0..k {
            if i != c {
                let f = m[i][c] / m[c][c];
                for j in c..4 {
                    m[i][j] -= f * m[c][j];
                }
            }
        }
    }
    Some(std::array::from_fn(|i| if i < k { m[i][3] / m[i][i] } else { 0.0 }))
}

/// **The rest of a meeting** (#183 F2): `distance(p, E) <= distance(p, M)`, `E` the points on
/// faces' patches and `M` on their surfaces, holds where `p`'s nearest point of `M` is on `E` —
/// everywhere there `distance(p, M)` *is* `distance(p, E)`, so the difference is nothing where it
/// holds, and no field reads a region from that.  The same set is where `distance(p, E)` is at
/// most the distance from the rest of `M`, its points off `E` (closed): where `E` ends, `M`'s
/// nearest point when that is off `E`, and the nearest `M` comes going on past an end (`past`).
/// So a sum `c·distance(p, E) − c·distance(p, M)` is read as `c·distance(p, E) − c·distance(p,
/// rest)`, negative inside: the same points.  `M` may be cut where an edge ends (`q inside
/// E.ends`): its nearest point is then the nearest within the cut, and an end of `E` is the rest's
/// only where `M` carries on past it within the cut.  Where `M` leaves the cut past an end and comes
/// back within it further on, what lies there is the rest's too, followed once (`back`): no step
/// from `p` need find it, and a tilted lid's rim round a post, two of its points as near `p` as
/// each other, was found or missed by the last digit, the round read there in blades a hundredth
/// thick (#1731).
pub struct Rest {
    pub meeting: SetDistance,
    pub edge: SetDistance,
    /// Each end, with the unit direction the meeting carries on past it.
    pub ends: Vec<(V, V)>,
    /// Each stretch of the meeting back within the cut past an end (`stretches`).
    pub back: Vec<Stretch>,
    /// The ends the region's ball goes on past (`BodyFaces::runs_out`, #1969): the meeting on from there is
    /// the edge's own, as its `ends` leave it.
    pub out: Vec<V>,
}

impl Rest {
    /// The rest of meeting `m` past edge `e`, where `e`'s terms are on the patches of the faces
    /// `m`'s are on the surfaces of (and `m`'s others say where an edge ends); `None` otherwise.
    /// `edge` and `meeting` are the two sets' distances, read already, and `reach` the section the region
    /// those are measured for rounds its edge by.
    pub fn of(sk: &Sketch, e: &[RegionTerm], m: &[RegionTerm], edge: &SetDistance,
              meeting: &SetDistance, reach: Option<SectionSize>, read: &mut Read) -> Option<Rest> {
        let fe = e.iter().map(|t| on_face(t, sk).filter(|(_, s)| !s).map(|(f, _)| patch(&f)))
            .collect::<Option<Vec<_>>>()?;
        // `m` on surfaces, and cut only where an edge ends: a cut each run lies within by how its
        // sides are chosen (`end_faces`), so `E` stays within `M`
        let (mut fm, mut within) = (Vec::new(), Vec::new());
        for t in m {
            match on_face(t, sk) {
                Some((f, true)) => fm.push(patch(&f)),
                None if matches!(t.shape, RegionShape::Ends { .. }) => {
                    within.extend(conditions(sk, t, read, &Sides { within: &[], beyond: &[], over: Default::default() }, None).ok()??)
                }
                _ => return None,
            }
        }
        // (one face alone: its patch within its surface, which comes to an end all round it)
        if fe.is_empty() || fe.len() != fm.len() || !fe.iter().all(|f| fm.contains(f)) {
            return None;
        }
        let (edge, meeting) = (edge.clone(), meeting.clone());
        let (mut ends, mut back, mut past) = (Vec::new(), Vec::<Stretch>::new(), Vec::new());
        if let SetDistance::Edges { body, edges, .. } = &edge {
            let all: Vec<(V, V)> = body.run_ends(edges).into_iter().map(|(v, d, _)| (v, scale(d, -1.0))).collect();
            let (lo, hi) = body.bounds();
            let size = norm(sub(hi, lo));
            // (with nothing cutting it, the meeting is all one with the edge, and leaves nothing)
            for &(v, out) in all.iter().filter(|_| !within.is_empty()) {
                let mut k = 0;
                meeting.each(&mut |cs| {
                    for points in stretches(cs, v, out, &all, size) {
                        // (followed from the edge's other end too, the other way)
                        let (a, z) = (points[0], points[points.len() - 1]);
                        let bar = 1e-6 * (1.0 + norm(a));
                        if !back.iter().any(|b| b.of == k && norm(sub(b.points[b.points.len() - 1], a)) < bar
                                                && norm(sub(b.points[0], z)) < bar) {
                            back.push(Stretch { of: k, points });
                        }
                    }
                    k += 1;
                });
            }
            past = body.runs(edges).iter().flat_map(|run| body.runs_out(run, reach)).map(|(v, _, _)| v).collect();
            // where the meeting carries on past the end within the cut
            ends = all.into_iter().filter(|(v, _)| !past.contains(v))
                .filter(|&(v, out)| within.iter().all(|c| (c.f)(along_run(v, out, 1.0)).0 <= 0.0)).collect();
        }
        Some(Rest { meeting, edge, ends, back, out: past })
    }

    /// The distance from the meeting's points off the edge: its nearest point where that is off
    /// the edge, each end, where the meeting comes nearer going on past an end, the nearest it
    /// comes (`past`), and the nearest of each stretch of it back within the cut (`Stretch`).  Its nearest point is sought once, from `p`, and may be the edge's own where
    /// the meeting comes near `p` twice, on the edge and past its end.
    pub fn distance(&self, p: V) -> f64 {
        let mut best = self.ends.iter().map(|(v, _)| norm(sub(p, *v))).fold(f64::INFINITY, f64::min);
        for b in &self.back {
            let mut k = 0;
            self.meeting.each(&mut |cs| {
                if k == b.of { best = b.distance(cs, p, best) }
                k += 1;
            });
        }
        // (whether a point is off the edge is a search of its own, asked of one nearer than the rest)
        let mut off = |q: V| {
            let d = norm(sub(p, q));
            if d >= best { return }
            // (past an end the ball goes on past, where the edge is no nearer than that end: the edge's own)
            let (e, bar) = (self.edge.distance(q), 1e-7 * (1.0 + norm(q)));
            if e > bar && !self.out.iter().any(|&v| norm(sub(q, v)) <= e + bar) { best = d }
        };
        self.meeting.nearest(p).map(&mut off);
        for &(v, out) in &self.ends {
            self.meeting.each(&mut |cs| if let Some(q) = past(cs, p, v, out) { off(q) });
        }
        best
    }
}

/// The point a curve of two surfaces (`cs`' equalities, within its other conditions) comes nearest
/// `p` at, going on from its point `v` the way `out` while it comes nearer: `None` where it goes
/// away from `p` there, or `v` is not of it.  Walked in steps of a tenth of the distance from `p`,
/// each set back on the two surfaces in the plane square to it, and a step past the nearest, out
/// of the conditions or off the curve is taken again shorter.  Where the walk does not settle, the
/// last point it stood on: of the curve and within the conditions, so no nearer than the nearest.
fn past(cs: &[Cond], p: V, v: V, out: V) -> Option<V> {
    let eqs = <[&Cond; 2]>::try_from(cs.iter().filter(|c| c.eq).collect::<Vec<_>>()).ok()?;
    let far = norm(sub(p, v));
    let tol = 1e-9 * (1.0 + norm(v));
    // the way the curve goes on at a point of it, and how much nearer `p` that is
    let along = |x: V, way: V| going(eqs, x, way).map(|t| (t, dot(t, sub(p, x))));
    if eqs.iter().any(|c| (c.f)(v).0.abs() > 1e-7 * (1.0 + norm(v))) {
        return None;
    }
    let (mut t, mut nearer) = along(v, out)?;
    if nearer <= tol {
        return None;
    }
    let (mut x, mut step) = (v, WALKED * far);
    for _ in 0..WALKS {
        let on = stepped(eqs, x, t, step, tol)
            .filter(|&y| cs.iter().all(|c| c.eq || (c.f)(y).0 <= 0.0));
        // (a step the curve turns far on in is no step along it)
        let there = on.and_then(|y| Some((y, along(y, t)?))).filter(|(_, (u, _))| dot(*u, t) > 0.8);
        match there {
            Some((y, (_, n))) if n.abs() <= tol => return Some(y),
            Some((y, (u, n))) if n > 0.0 => (x, t, nearer) = (y, u, n),
            // past the nearest: back to where the two readings say it is
            Some((_, (_, n))) => step *= (nearer / (nearer - n)).clamp(0.1, 0.9),
            None => step *= 0.5,
        }
        if step <= tol {
            break;
        }
    }
    (x != v).then_some(x)
}

/// The way a curve of two surfaces goes on at its point `x`, on the side `way` is.
fn going(eqs: [&Cond; 2], x: V, way: V) -> Option<V> {
    let [a, b] = eqs.map(|c| (c.f)(x).1);
    normalised(cross(a, b)).map(|t| if dot(t, way) < 0.0 { scale(t, -1.0) } else { t })
}

/// The point of a curve of two surfaces `step` on from its point `x` the way `t`: set back on the two
/// in the plane square to `t` there.
fn stepped(eqs: [&Cond; 2], x: V, t: V, step: f64, tol: f64) -> Option<V> {
    let from = add(x, scale(t, step));
    crate::roots::newton_onto::<3>(from, step, |y| {
        let [a, b] = eqs.map(|c| (c.f)(y));
        Some([(a.1, a.0), (b.1, b.0), (t, dot(t, sub(y, from)))])
    }, |at| at.iter().all(|(_, m)| m.abs() <= 1e-3 * tol))
}

/// **A stretch of a meeting within what cuts it**, past an end of the edge along it: which of the
/// meeting's sets of conditions it is of (`SetDistance::each`), and points along it from one end to
/// the other, a step of `stretches` apart or less.
pub struct Stretch {
    of: usize,
    points: Vec<V>,
}

impl Stretch {
    /// The distance from the stretch, `cs` its conditions, where it is under `best`, else `best`: from
    /// the nearest of its points, refined between those beside it to where the way to `p` is
    /// square to it.
    fn distance(&self, cs: &[Cond], p: V, best: f64) -> f64 {
        let n = self.points.len();
        let off = |x: V| norm(sub(p, x));
        let Some(k) = (0..n).min_by(|&a, &b| off(self.points[a]).total_cmp(&off(self.points[b]))) else { return best };
        let (a, z) = (self.points[k.saturating_sub(1)], self.points[(k + 1).min(n - 1)]);
        let near = off(self.points[k]);
        if near - norm(sub(z, a)) >= best {
            return best;
        }
        let best = best.min(near);
        let Ok(eqs) = <[&Cond; 2]>::try_from(cs.iter().filter(|c| c.eq).collect::<Vec<_>>()) else { return best };
        // from `a` toward `z` along the tangent there: how much nearer `p` the curve is getting
        let Some(t) = going(eqs, a, sub(z, a)) else { return best };
        let tol = 1e-9 * (1.0 + norm(a));
        let at = |l: f64| -> Option<(V, f64)> {
            let x = if l == 0.0 { a } else { stepped(eqs, a, t, l, tol)? };
            Some((x, dot(going(eqs, x, t)?, sub(p, x))))
        };
        let (mut l0, mut l1) = (0.0, dot(sub(z, a), t));
        let (Some((_, mut n0)), Some((_, mut n1))) = (at(l0), at(l1)) else { return best };
        if !(n0 > 0.0 && n1 < 0.0) {
            return best;
        }
        let mut best = best;
        for _ in 0..30 {
            let l = (l0 * n1 - l1 * n0) / (n1 - n0);
            let Some((x, m)) = at(l) else { break };
            best = best.min(off(x));
            // (off by the square of what is left)
            if m.abs() <= 1e-6 * (1.0 + near) || l1 - l0 <= tol {
                break;
            }
            // (the end that stays put counts for half, that both close in)
            if m > 0.0 { (l0, n0, n1) = (l, m, 0.5 * n1) } else { (l1, n1, n0) = (l, m, 0.5 * n0) }
        }
        best
    }
}

/// **Where a curve of two surfaces comes back within the conditions that cut it** (`cs`: its
/// equalities and those), followed from its point `v`, an end of an edge along it, the way `out`:
/// points along each stretch of it within them, but for one `v` itself is on.  Followed until it
/// comes to one of the edge's `ends`, or four times `size`, the body's, from `v`, in steps of a
/// hundredth of `size` or shorter where it turns more than some ten degrees in one; a stretch
/// shorter than a step is not seen.
fn stretches(cs: &[Cond], v: V, out: V, ends: &[(V, V)], size: f64) -> Vec<Vec<V>> {
    let mut found: Vec<Vec<V>> = Vec::new();
    let Ok(eqs) = <[&Cond; 2]>::try_from(cs.iter().filter(|c| c.eq).collect::<Vec<_>>()) else { return found };
    let tol = 1e-9 * (1.0 + norm(v));
    if eqs.iter().any(|c| (c.f)(v).0.abs() > 1e-7 * (1.0 + norm(v))) {
        return found;
    }
    let holds = |x: V| cs.iter().all(|c| c.eq || (c.f)(x).0 <= 0.0);
    let Some(mut t) = going(eqs, v, out) else { return found };
    let (mut x, mut step) = (v, FOLLOWED * size);
    // whether `x` is within them (at `v` that is the end's own rounding), and the stretch it is on
    let (mut within, mut on): (Option<bool>, Option<Vec<V>>) = (None, None);
    for _ in 0..FOLLOWS {
        let next = stepped(eqs, x, t, step, tol).and_then(|y| Some((y, going(eqs, y, t)?)));
        let Some((y, u)) = next.filter(|(_, u)| dot(*u, t) > 0.985) else {
            step *= 0.5;
            if step <= tol { break }
            continue;
        };
        // come to an end of the edge: between `x` and `y`, or at either
        let come = ends.iter().find(|&&(e, _)| {
            let (w, l) = (sub(e, x), dot(sub(e, x), t));
            (x != v || norm(w) > tol) && l > -tol && l <= step + tol && norm(sub(w, scale(t, l))) < 0.2 * step
        });
        if let Some(&(e, _)) = come {
            if let Some(points) = &mut on { points.push(e) }
            break;
        }
        if norm(sub(y, v)) > 4.0 * size { break }
        let now = holds(y);
        if within.is_some_and(|was| was != now) {
            // halved to where it crosses, on the side within
            let (mut a, mut b) = (0.0, step);
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                let Some(q) = stepped(eqs, x, t, m, tol) else { break };
                if holds(q) == now { b = m } else { a = m }
            }
            let l = if now { b } else { a };
            let q = if l == 0.0 { x } else { stepped(eqs, x, t, l, tol).unwrap_or(if now { y } else { x }) };
            if now { on = Some(vec![q]) } else if let Some(mut points) = on.take() {
                points.push(q);
                found.push(points);
            }
        }
        if now { if let Some(points) = &mut on { points.push(y) } }
        within = Some(now);
        (x, t) = (y, u);
        step = (1.5 * step).min(FOLLOWED * size);
    }
    found.extend(on);
    found
}

/// The part of the body's size a step of `stretches` goes, and the most steps it takes.
const FOLLOWED: f64 = 0.01;
const FOLLOWS: usize = 4000;

/// The part of the distance from the point a step of `past` goes, and the most steps it takes.
const WALKED: f64 = 0.1;
const WALKS: usize = 100;

/// **Where an edge ends** (#183 F7): for each end of the run of edges a set on two faces is,
/// each other face at that end, and which side of it the edge runs on (`-1` its material
/// side): the region within all of them, `max σ·side`.  A closed run ends nowhere.  Where the
/// edges are in several runs (#881: a crease a slot cuts across), a point is within the ends of
/// the run nearest it (`EndRuns`).
pub fn ends(set: &SetDistance, reach: Option<SectionSize>) -> Result<impl Fn(V) -> f64 + Send + Sync, String> {
    let runs = EndRuns::of(set, reach)?;
    Ok(move |p: V| {
        runs.nearest(p).into_iter().flatten().map(|(c, sign)| sign * runs.body.end_side(&c, p).0)
            .fold(f64::NEG_INFINITY, f64::max)
    })
}

/// The rims of each of the two faces an edge is on (`Rims`), however far from it.
fn rims_of(sk: &Sketch, edge: &Target, read: &mut Read) -> Result<Vec<Rims>, String> {
    let Target::Set { terms, .. } = edge else {
        return Err("how far an edge's faces reach is read of a set".to_string());
    };
    let faces = terms.iter().map(|t| on_face(t, sk).map(|(f, _)| f)).collect::<Option<Vec<_>>>()
        .ok_or("how far an edge's faces reach is read of an edge: a set on two faces")?;
    faces.into_iter().map(|f| {
        let f = crate::model::FaceRef { smooth: true, ..f };
        Rims::of(sk, edge, &f, None, read)
    }).collect()
}

/// **How far past where an edge's faces reach a point stands** (#1931, `RegionShape::Reach`): the
/// farthest past a rim of either, `None` short of them all.
pub fn past_reach(sk: &Sketch, edge: &Target, read: &mut Read)
    -> Result<impl Fn(V) -> Option<f64> + Send + Sync, String> {
    let rims = rims_of(sk, edge, read)?;
    Ok(move |p: V| rims.iter().filter_map(|r| r.past(p).map(|(q, way)| dot(sub(p, q), way))).reduce(f64::max))
}

/// **The rims of a face beside an edge of it** (#1931): the convex edges at which the face, or one
/// going on from it tangent (`chain`), ends with nothing beyond, across the run — not the edge itself,
/// nor where the run ends, which cuts a round off there (`BodyFaces::end_faces`).  Past one of them
/// the face's surface goes on and no material does: a ball rolled along the edge outside the two faces
/// is held by the rim there.  A rim cut off by a face the run ends on is read on past it, as the run
/// is, the kernel's own reading of a lip (`brep::fillet::rim_foot`) — along that piece of the face alone:
/// a slot through a gusset leaves two, and the tall one's top is no rim of the other.
struct Rims {
    body: Arc<BodyFaces>,
    chain: Vec<usize>,
    /// The chain's pieces that have a rim.
    pieces: Vec<RimPiece>,
    /// The faces beyond a rim a ball held by it goes on over, past an end its own edge runs out at
    /// (`BodyFaces::runs_out`, #1969).
    over: Vec<usize>,
}

/// One connected piece of the chain (`Rims`): its faces, its rims, each with the ends it is read on past
/// (`brep::fillet::rim_runs_on`), and its edges where the run ends, past which its rims are read on.
struct RimPiece {
    faces: Vec<usize>,
    rims: Vec<(usize, [bool; 2])>,
    ending: Vec<u32>,
}

impl Rims {
    /// The rims of `face` beside `edge`, those a ball of radius `off` rolled along it may touch where
    /// it is given: no farther from the edge than twice its touch.
    fn of(sk: &Sketch, edge: &Target, face: &crate::model::FaceRef, off: Option<f64>, read: &mut Read)
        -> Result<Rims, String> {
        let Target::Set { terms, .. } = edge else {
            return Err("how far an edge's faces reach is read of a set".to_string());
        };
        let SetDistance::Edges { body, edges: crease, faces } = SetDistance::of(sk, terms, read)? else {
            return Err("how far an edge's faces reach is read of an edge: a set on two faces".to_string());
        };
        let chain = super::faces::reading(sk, face, read)?.faces;
        let both: Vec<usize> = chain.iter().copied().chain(body.smooth(&faces)).collect();
        let ball = off.map(|size| SectionSize { size, ball: true });
        let mut ends: Vec<usize> = body.end_faces(&crease, &faces, ball).into_iter()
            .filter_map(|(by, _, _)| match by { super::faces::EndBy::Face(f) => Some(f), _ => None }).collect();
        // (a face the ball goes on over ends no rim: its own is read on past the run's end, as where a face
        // that ends the run cuts it off)
        let out: Vec<(u32, usize)> = body.runs(&crease).iter().flat_map(|run| body.runs_out(run, ball))
            .filter(|(_, _, [f, _])| chain.contains(f)).map(|(_, v, [_, g])| (v, g)).collect();
        let over: Vec<usize> = out.iter().map(|&(_, g)| g).collect();
        ends.retain(|g| !over.contains(g));
        let (b, mm, _) = body.brep();
        // (read by samples, each standing for the stretch of its edge half way to the next)
        const SAMPLES: usize = 16;
        let samples = |e: u32| {
            let ed = &b.edges()[e as usize];
            let at = |i: usize| ed.point(ed.t[0] + (ed.t[1] - ed.t[0]) * i as f64 / SAMPLES as f64, b.vertices());
            let at: Vec<V> = (0..=SAMPLES).map(at).collect();
            let apart = at.windows(2).map(|w| distance(w[0], w[1])).fold(0.0, f64::max);
            (at, apart)
        };
        // how far from the edge the ball touches the two faces, at most
        let touch = off.map(|off| crease.iter().flat_map(|&e| {
            let [f, g] = *body.faces_of(e) else { return Vec::new() };
            samples(e).0.into_iter().map(|q| {
                let (m, n) = (b.faces()[f].outward_gradient(q), b.faces()[g].outward_gradient(q));
                let (m, n) = (scale(m, 1.0 / norm(m)), scale(n, 1.0 / norm(n)));
                off * (norm(sub(m, n)) / norm(add(m, n))).max(1.0)
            }).collect()
        }).fold(0.0, f64::max) * mm);
        let near = |e: u32| touch.is_none_or(|touch| {
            let (at, apart) = samples(e);
            at.into_iter().any(|q| body.nearest_edge(&crease, body.back(q))
                .is_some_and(|(_, _, d)| d * mm <= 2.0 * touch + apart))
        });
        let mut pieces: Vec<RimPiece> = Vec::new();
        for &start in &chain {
            if pieces.iter().any(|piece| piece.faces.contains(&start)) { continue }
            let faces = body.connected(start, &chain);
            let (mut rims, mut ending) = (Vec::new(), Vec::new());
            for &f in &faces {
                for &e in body.face_edges(f) {
                    let Some(&g) = body.faces_of(e).iter().find(|&&g| g != f) else { continue };
                    if ends.contains(&g) {
                        ending.push(e);
                    } else if !crease.contains(&e) && !both.contains(&g) && !body.seam(e) && !body.same_surface(f, g)
                        && body.convex(e) == Some(true) && near(e) {
                        let past = crate::brep::fillet::rim_runs_on(b, e as usize, &ends);
                        let out = b.edges()[e as usize].v.map(|w| out.iter().any(|&(v, h)| h == g && w.raw() == v));
                        rims.push((e as usize, [past[0] || out[0], past[1] || out[1]]));
                    }
                }
            }
            pieces.push(RimPiece { faces, rims, ending });
        }
        pieces.retain(|piece| !piece.rims.is_empty());
        Ok(Rims { body, chain, pieces, over })
    }

    /// Where `p` stands past a rim, the patches' nearest point to it on one or on an edge the run ends at:
    /// the rim's point nearest it, and the way past the rim from the face there.
    fn past(&self, p: V) -> Option<(V, V)> {
        self.foot(p).map(|(q, way, _)| (q, way))
    }

    /// How far `p` stands off what holds a ball past a rim, and the way off it: the rim's nearest point, or
    /// the face beyond where the ball has gone on over it (`over`).
    fn off(&self, p: V) -> Option<(f64, V)> {
        let (q, _, over) = self.foot(p)?;
        if let Some(g) = over {
            return Some(self.body.side_grad(g, p));
        }
        let w = sub(p, q);
        let d = norm(w);
        Some((d, if d > 0.0 { scale(w, 1.0 / d) } else { [0.0; 3] }))
    }

    /// Whether a ball about `p` has gone on over the face beyond a rim.
    fn gone_over(&self, p: V) -> bool {
        self.foot(p).is_some_and(|(_, _, over)| over.is_some())
    }

    /// `past`, and the face beyond the rim where `p` stands over it and a ball there has gone on over it.
    fn foot(&self, p: V) -> Option<(V, V, Option<usize>)> {
        let (b, mm, origin) = self.body.brep();
        if self.pieces.is_empty() {
            return None;
        }
        let f = if let [f] = self.chain[..] { f } else { self.body.nearest_face(&self.chain, p, &[])? };
        let piece = self.pieces.iter().find(|piece| piece.faces.contains(&f))?;
        let (e, _, _) = self.body.carried_past(f, p).0?;
        if !piece.ending.contains(&e) && !piece.rims.iter().any(|&(r, _)| r == e as usize) {
            return None;
        }
        let (e, q, tangent) = crate::brep::fillet::rim_foot(b, &piece.rims, scale(sub(p, origin), mm))?;
        let of = self.body.faces_of(e as u32);
        let f = *of.iter().find(|f| self.chain.contains(f))?;
        let g = *of.iter().find(|&&g| g != f)?;
        let way = normalised(cross(b.faces()[f].outward_gradient(q), tangent))?;
        // (the face beyond a convex edge looks the way past it)
        let way = if dot(way, b.faces()[g].outward_gradient(q)) < 0.0 { scale(way, -1.0) } else { way };
        let over = self.over.contains(&g)
            && !crate::brep::fillet::rim_rests(b, [f, g], (q, tangent), scale(sub(p, origin), mm));
        let q = self.body.back(q);
        (dot(sub(p, q), way) > 0.0).then_some((q, way, over.then_some(g)))
    }
}

/// **Where each run of a set's edges ends** (#881): the faces each run (`BodyFaces::runs`) ends
/// on, each with the side the run is on (`-1` its material side), a closed run's none.  A crease
/// a slot cuts across is in runs, and the runs on either side of the slot end on its sides,
/// facing each other: within every run's ends at once is within none, and within any run's is
/// too much — a run ending on a post's side goes on past the next post.  A point is read against
/// the run nearest it, the run whose edge the round beside it is built along (`lowering`'s
/// pieces, a run each, each carried on past its own ends and cut off there); where the runs end
/// alike (on the posts' sides, kept outside every post), the same as within all their ends.
struct EndRuns {
    body: Arc<BodyFaces>,
    runs: Vec<EndRun>,
}

/// One run's edges, the faces it ends on (`BodyFaces::end_runs`), each with the side the run is on,
/// and of one the run goes across again farther on, the stretch of the run it bounds
/// (`BodyFaces::about_end`, #1871).
struct EndRun {
    edges: Vec<u32>,
    sides: Vec<(super::faces::EndBy, f64)>,
    about: Vec<Option<Vec<(V, bool)>>>,
}

impl EndRuns {
    fn of(set: &SetDistance, reach: Option<SectionSize>) -> Result<EndRuns, String> {
        let SetDistance::Edges { body, edges, faces } = set else {
            return Err("where a set ends is read of an edge: a set on two faces".to_string());
        };
        let runs = body.end_runs(edges, faces, reach).into_iter().map(|(edges, sides)| {
            let about = sides.iter().map(|(by, sign)| body.about_end(&edges, by, *sign)).collect();
            EndRun { edges, sides, about }
        }).collect();
        Ok(EndRuns { body: body.clone(), runs })
    }

    /// The faces the run nearest `p` ends on, and the side it runs on of each (none where the set
    /// has no edge; the first of runs equally near); `None` in place of one that bounds the run
    /// about its other stretches alone.
    fn nearest(&self, p: V) -> Vec<Option<(super::faces::EndBy, f64)>> {
        let run = match &self.runs[..] {
            [] => return Vec::new(),
            [one] => one,
            runs => match runs.iter().filter_map(|run| Some((self.body.nearest_edge(&run.edges, p)?.2, run)))
                .min_by(|a, b| a.0.total_cmp(&b.0)) {
                Some((_, run)) => run,
                None => return Vec::new(),
            },
        };
        if run.about.iter().all(Option::is_none) {
            return run.sides.iter().map(|&side| Some(side)).collect();
        }
        let foot = self.body.nearest_edge(&run.edges, p).map_or(p, |(_, q, _)| self.body.back(q));
        run.sides.iter().zip(&run.about).map(|(&side, about)| {
            let bounds = about.as_ref().is_none_or(|at| at.iter()
                .min_by(|a, b| distance(a.0, foot).total_cmp(&distance(b.0, foot))).is_none_or(|x| x.1));
            bounds.then_some(side)
        }).collect()
    }
}
