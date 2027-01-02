//! **A region in general position** (§6.21, #183): a region solid whose terms do not share an axis
//! — so no meridian folds them (`solid::region`) — read point by point, each term the exact signed
//! distance from its surface turned to its side, the region their largest (an intersection).  Each
//! term is one-Lipschitz, so the field is, and a box's enclosure is the value at its centre widened
//! by its half-diagonal: conservative, never sampled.  The measured terms that read a body's faces
//! (`solid::measured`) are leaves of the same kind.
use super::{Error, I, V};
use crate::fmath::Det;
use crate::space::{cross, dot, norm, sub};
use crate::vocab::Cmp;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

type P3 = [f64; 3];

/// What a term measures at a point: one-Lipschitz, or a cone's angle from its axis (read through
/// the cone's signed distance once its half is known).
#[derive(Clone, Debug)]
pub enum Measure {
    /// The distance from a point.
    Point(P3),
    /// The distance from the line through `a` along the unit `d`.
    Line { a: P3, d: P3 },
    /// The angle from the unit axis `d` seen from the apex `a`.
    Cone { a: P3, d: P3 },
    /// The ordinate along the unit `n` from `o`.
    Ordinate { o: P3, n: P3 },
    /// Anything else that is one-Lipschitz and signed: negative within (`Cmp::Le` 0 holds there).
    Signed(Signed),
}

impl Measure {
    /// The distance from the point, the line or the plane measured from (`NaN` for a cone or a
    /// signed measure, which measure no distance).
    pub fn distance(&self, p: P3) -> f64 {
        match self {
            Measure::Point(c) => norm(sub(p, *c)),
            Measure::Line { a, d } => {
                let q = sub(p, *a);
                let along = dot(q, *d);
                (dot(q, q) - along * along).max(0.0).sqrt()
            }
            Measure::Ordinate { o, n } => dot(sub(p, *o), *n).abs(),
            Measure::Cone { .. } | Measure::Signed(_) => f64::NAN,
        }
    }
}

/// A one-Lipschitz signed measure read by a closure (`solid::measured`).
#[derive(Clone)]
pub struct Signed(pub Arc<dyn Fn(P3) -> f64 + Send + Sync>, Option<Under>);

/// The measure at a point as far as whether it is under a number is asked: itself, or where it is
/// under the number any value from it up to there.
type Under = Arc<dyn Fn(P3, f64) -> f64 + Send + Sync>;

impl Signed {
    pub fn new(f: Arc<dyn Fn(P3) -> f64 + Send + Sync>) -> Signed { Signed(f, None) }
    /// The measure read by a search that may stop where it is known to be under a number (`Under`).
    pub fn stopped(f: Arc<dyn Fn(P3) -> f64 + Send + Sync>, under: Under) -> Signed { Signed(f, Some(under)) }
}

impl std::fmt::Debug for Signed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str("Signed") }
}

/// One term: a measure held to its number (`lo`, and `hi` for an interval), a cone's grown by
/// `grow`.
#[derive(Clone, Debug)]
pub struct Term {
    pub measure: Measure,
    pub cmp: Cmp,
    pub lo: f64,
    pub hi: Option<f64>,
    pub grow: f64,
}

impl Term {
    /// The signed distance from the surface where the measure reads `v`, positive where it reads
    /// more (outside a ball, a cylinder, a cone; past a plane along its normal).
    pub fn from_surface(&self, p: P3, v: f64) -> f64 {
        match &self.measure {
            Measure::Point(_) | Measure::Line { .. } => self.measure.distance(p) - v,
            Measure::Cone { a, d } => {
                // the cone's signed distance: the generator nearest, or the apex past a quarter
                let q = sub(p, *a);
                let rho = norm(q);
                if rho == 0.0 {
                    return 0.0;
                }
                let phi = (dot(q, *d) / rho).clamp(-1.0, 1.0).dacos();
                rho * (phi - v).clamp(-FRAC_PI_2, FRAC_PI_2).dsin()
            }
            Measure::Ordinate { o, n } => dot(sub(p, *o), *n) - v,
            Measure::Signed(f) => (f.0)(p) - v,
        }
    }
    /// The term at `p`, or where that is past `past` any number past it that is no more: what a
    /// search says of it stopped as soon as it is outside.
    fn value_past(&self, p: P3, past: f64) -> f64 {
        match (&self.measure, self.cmp) {
            (Measure::Signed(Signed(_, Some(under))), Cmp::Ge) => {
                self.grow + self.lo - under(p, self.grow + self.lo - past)
            }
            _ => self.value(p),
        }
    }
    /// The term at `p`: negative where it holds.
    pub fn value(&self, p: P3) -> f64 {
        match self.cmp {
            Cmp::Le => self.from_surface(p, self.lo) - self.grow,
            Cmp::Ge => self.grow - self.from_surface(p, self.lo),
            Cmp::In => {
                let hi = self.from_surface(p, self.hi.unwrap_or(self.lo));
                hi.max(-self.from_surface(p, self.lo))
            }
        }
    }
}

/// A region in general position: its terms, and a box holding its material where one is known.
#[derive(Clone, Debug)]
pub struct RegionField {
    /// Holds nowhere (#183): a set over faces that never meet.
    empty: bool,
    terms: Vec<Term>,
    support: Option<[[f64; 2]; 3]>,
    /// The size of what it reads: a rounding allowance for enclosures.
    size: f64,
}

impl RegionField {
    /// The region of `terms`, its support the box `support` (or none known).
    pub fn new(terms: Vec<Term>, support: Option<[[f64; 2]; 3]>) -> Self {
        let size = support.map_or(1.0, |b| b.iter().fold(1.0f64, |m, [a, z]| m.max(a.abs()).max(z.abs())));
        Self { empty: false, terms, support, size }
    }
    /// The region that holds nowhere.
    pub fn empty() -> Self {
        let never = Term { measure: Measure::Signed(Signed::new(Arc::new(|_| 1e30))), cmp: Cmp::Le, lo: 0.0,
                           hi: None, grow: 0.0 };
        Self { empty: true, terms: vec![never], support: None, size: 1.0 }
    }
    /// The region that is all of space (#1968), with no end to say.
    pub fn everywhere() -> Self {
        let always = Term { measure: Measure::Signed(Signed::new(Arc::new(|_| -1e30))), cmp: Cmp::Le, lo: 0.0,
                            hi: None, grow: 0.0 };
        Self { empty: false, terms: vec![always], support: None, size: 1.0 }
    }
    pub fn is_empty(&self) -> bool { self.empty }
    /// The box the region lies within (`polytope_box`), where one is known.
    pub fn support(&self) -> Option<[[f64; 2]; 3]> { self.support }
    pub fn value(&self, p: P3) -> f64 { self.value_piece(p).0 }
    /// **A number with the field's sign at `p`**: its value within, and outside the first term found
    /// to put it there, the rest unread — the closed forms first, then the searches (`searched`).  A
    /// point outside a region is mostly outside a face's side, and what a round reads after it, how
    /// far a face's offsets are, is a search over the whole chain.
    pub fn sign(&self, p: P3) -> f64 { self.settled(p, 0.0).0 }
    /// The field at `p` enclosed as far as its sign asks (`sign`, `bounds`' rounding allowance): a
    /// point one term puts outside, however far outside the rest put it.
    pub fn side_bounds(&self, p: P3) -> [f64; 2] {
        let slack = 1e-12 * self.size;
        let (v, whole) = self.settled(p, slack);
        [v - slack, if whole { v + slack } else { f64::INFINITY }]
    }
    /// The field at `p`, every term read, or the first of them past `past`, no farther than it is.
    fn settled(&self, p: P3, past: f64) -> (f64, bool) {
        let mut best = f64::NEG_INFINITY;
        for searched in [false, true] {
            for t in self.terms.iter().filter(|t| matches!(t.measure, Measure::Signed(_)) == searched) {
                let v = t.value_past(p, past);
                if v > past { return (v, false); }
                if v > best { best = v; }
            }
        }
        (best, true)
    }
    /// The field at `p` where it is under `hi`, and else a number from `hi` up to it: the terms in
    /// closed form first, then the searches, none read past the first at `hi` or over it.
    pub fn value_under(&self, p: P3, hi: f64) -> f64 { self.settled(p, hi).0 }
    /// The value and the term that decides it.
    pub fn value_piece(&self, p: P3) -> (f64, usize) {
        let mut best = (f64::NEG_INFINITY, 0);
        for (k, t) in self.terms.iter().enumerate() {
            let v = t.value(p);
            if v > best.0 {
                best = (v, k);
            }
        }
        best
    }
    /// Whether a term of it is read by a search rather than in closed form (`Measure::Signed`: a
    /// distance from a body's faces or a set of them, a hull, a carried section): each value then
    /// costs a nearest-point search over what it reads, where every other measure costs a few
    /// operations, and a mesher reads it from an adaptive distance field (`SpatialField::cached`).
    pub fn searched(&self) -> bool {
        !self.empty && self.terms.iter().any(|t| matches!(t.measure, Measure::Signed(_)))
    }
    pub fn piece_count(&self) -> usize { self.terms.len() }
    pub fn carrier(&self, p: P3, piece: usize) -> Option<f64> { self.terms.get(piece).map(|t| t.value(p)) }
    pub fn support_bounds(&self) -> Result<Option<V>, Error> {
        let Some(b) = self.support else { return Ok(None) };
        Ok(Some([I::new(b[0][0], b[0][1])?, I::new(b[1][0], b[1][1])?, I::new(b[2][0], b[2][1])?]))
    }
    /// The field over a box: its value at the centre within the half-diagonal (one-Lipschitz),
    /// widened by a rounding allowance.
    pub fn bounds(&self, p: V) -> Result<I, Error> {
        let (c, diagonal) = crate::space::box_centre_diagonal(&p);
        let half = 0.5 * diagonal;
        let v = self.value(c);
        let slack = 1e-12 * self.size;
        I::new(v - half - slack, v + half + slack)
    }
}

/// A box holding every point the planes' sides `n · x <= d` hold in common, where they close
/// one: the corners where three meet that all hold, if any three meet and every direction is
/// bounded (checked by the corners' box holding the region's every corner, which a bounded
/// polyhedron's corners do).
pub fn polytope_box(planes: &[(P3, f64)]) -> Option<[[f64; 2]; 3]> {
    let k = planes.len();
    if k < 4 {
        return None;
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for i in 0..k {
        for j in i + 1..k {
            for m in j + 1..k {
                let (a, b, c) = (planes[i], planes[j], planes[m]);
                let det = dot(a.0, cross(b.0, c.0));
                if det.abs() < 1e-12 {
                    continue;
                }
                // Cramer's rule by the triple products
                let x = [
                    cross(b.0, c.0), cross(c.0, a.0), cross(a.0, b.0),
                ];
                let corner: P3 = std::array::from_fn(|q| (a.1 * x[0][q] + b.1 * x[1][q] + c.1 * x[2][q]) / det);
                let tol = 1e-9 * (1.0 + norm(corner));
                if planes.iter().all(|(n, d)| dot(*n, corner) <= d + tol) {
                    for q in 0..3 {
                        lo[q] = lo[q].min(corner[q]);
                        hi[q] = hi[q].max(corner[q]);
                    }
                }
            }
        }
    }
    if !lo.iter().chain(&hi).all(|x| x.is_finite()) {
        return None;
    }
    // bounded only where no direction escapes: no ray `v` with every `n · v <= 0` — the cone of
    // such rays, if it is more than the origin, has an edge where two planes' bounding lines meet
    for i in 0..k {
        for j in i + 1..k {
            let line = cross(planes[i].0, planes[j].0);
            let l = norm(line);
            if l < 1e-12 {
                continue;
            }
            for s in [1.0, -1.0] {
                let v: P3 = std::array::from_fn(|q| s * line[q] / l);
                if planes.iter().all(|(n, _)| dot(*n, v) <= 1e-12) {
                    return None;
                }
            }
        }
    }
    Some(std::array::from_fn(|q| [lo[q], hi[q]]))
}
