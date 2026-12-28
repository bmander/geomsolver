//! **Tolerant topology** (#735 A3; tolerant modelling, Jackson 1995): one model of when two
//! features are the same. Every vertex and edge carries the tolerance it was built to — the
//! farthest any point merged into a vertex stood from it, the largest gap measured between an
//! edge's curve, its pcurves' images and its vertices (`topo::Edge::tol`) — and features within
//! each other's tolerance are merged in one place, by one rule, at one time: the rules below, which
//! an arrangement (`boolean`) applies phase by phase, faces sewn (`sew`) in the same order, and
//! nothing else.
//!
//! **The rules**, each against the arrangement's tolerance `tol` (a length) or a feature's own
//! where that is larger:
//! - **a point onto a vertex** (`Pool::at`): within `tol` of it, or of any point already merged
//!   there — so a vertex is where its first point stood, and its tolerance how far the others were;
//! - **a surface onto a surface** (`meeting::Shared::index_over`, #961): two faces' surfaces within
//!   `8 tol` of each other over the part of space both faces' boxes hold are one surface, whatever
//!   angle they lean apart at elsewhere — so two faces bounded by one edge and leaving it one way
//!   are one face of the complex, and a piece lying on the other's face is on it (its partner,
//!   read before its place in the other solid); read face by face for every two faces of an
//!   arrangement before any phase asks, each class of faces so joined one surface whatever order
//!   they come in (`boolean`'s `Arrangement::classed`, #994), and two curves on it crossing where
//!   they come within that reach (`query::crossings_in`);
//! - **a vertex onto an edge** (`on_stretch`): within `8 tol` of the edge's curve inside its stretch
//!   and clear of its ends by as much: the edge is cut there; within `8 tol` of an end, it is that
//!   end (`onto_edge`), the two one vertex (#994);
//! - **a point onto a meeting** (`on_meeting`): within `8 tol / sin θ` of the curve two surfaces
//!   meet in at an angle `θ` — a point within `tol` of both stands that far off their meeting;
//! - **a span onto a boundary** (`along_boundary`): a span of a meeting standing within `8 tol` of
//!   a face's boundary at every eighth of it lies along that boundary, and is on the face — the
//!   edge it lies along, which an edge onto an edge merges it into, unless phase 1 laid that edge
//!   in the other face's surface as it is (`boolean`'s `kept`, #994): one edge, never a second a
//!   hair beside it;
//! - **a root met flatly onto a crossing** (`FLAT`): a root of an edge's distance from a surface
//!   known only as the stretch within `16 tol` of it is the crossing found exactly inside that
//!   stretch;
//! - **an edge onto an edge** (`same_edge`): two pieces between the same vertices, the middle of one
//!   within `8 tol` of the other's curve inside its stretch, are one edge;
//! - **a sliver into its edge**: a piece of a face with no inside — no point of it read inside its
//!   outline drawn as fine as it goes — bounds nothing, and goes;
//! - **a crossing onto a shallow meeting**: two meetings on a face are crossed where they come
//!   within the reach of the shallower (`on_meeting` at the point), and where two of the three
//!   surfaces touch there, at the third's root along their curve or the vertex already in the
//!   stretch the two tangent meetings stay within reach of each other (`boolean`'s `touch_point`,
//!   `crossing_in_touch`); an edge touching a surface its own face touches, at its crossing with
//!   their touch curve (`boolean`'s `on_known`).
//!
//! Each is applied once, in that order, so the same two features are never merged by one rule in
//! one call and parted by another in the next.
use crate::util::part;
use super::geom::{around,Box3,Curve,Surface,V};
use crate::util::space::{distance,dot,Grid};

/// **A surface onto a surface** (the rule's own reading, #961, #994): whether the surfaces `a` and
/// `b` of two faces filling the boxes `box_a` and `box_b` are one surface — the same surface, or,
/// where the boxes share some of space, within `ON_CURVE tol` of each other over what they share
/// and as far past it as a point near both is read onto their meeting at the least sine
/// (`on_meeting` at `LEAST_SINE`); where they share none, the same to `tol` (`ssi::same`). What a
/// Boolean joins faces into one class by (`boolean`'s `Arrangement::classed`) and what a ball
/// rolls on as one side of it and the field reads as one surface (`fillet::one_surface`) are this,
/// so faces a Boolean made one surface are one surface to what reads its result.
pub(crate) fn one_surface(a: &Surface,box_a: Box3,b: &Surface,box_b: Box3,tol: Tol) -> bool {
    if a == b { return true }
    let region = super::meeting::common(box_a,box_b,tol.sharing());
    if !(0..3).all(|k| region.0[k] <= region.1[k]) { return super::ssi::same_within(a,b,tol) }
    let past = tol.on_meeting(LEAST_SINE);
    let around = (region.0.map(|x| x-past),region.1.map(|x| x+past));
    super::ssi::same_over(a,b,tol.on_curve(),around)
}

/// **An arrangement's tolerance** (#1082): the length within which two points are one, made once
/// at the door — from the size of what is built (`Tol::of_size`) or as the caller gives it
/// (`Tol::new`) — and passed in to every reading of it, which asks it for the reach a rule names
/// rather than writing a multiple of it out again by hand.  It is a length and nothing else: every
/// reach below is a named part of it or a named number of it (the constants after it), each with
/// the rule it is the reach of, and each read as that number times the length, so a reach is the
/// same bits as the product it replaced.
#[derive(Clone,Copy,Debug,PartialEq,PartialOrd)]
pub struct Tol(f64);

impl Tol {
    /// The tolerance `length` (mm), as given.
    pub const fn new(length: f64) -> Tol { Tol(length) }
    /// The tolerance of what has the size `size` (`geom::tolerance_over`), never under `floor`.
    pub fn of_size(size: f64,floor: f64) -> Tol { Tol(super::geom::tolerance_over(size,floor)) }
    /// The length itself: within it, two points are one (`Pool::at`).
    pub const fn length(self) -> f64 { self.0 }
    /// This tolerance or `other`, the larger (a feature's own, where it was built to more).
    pub fn max(self,other: f64) -> Tol { Tol(self.0.max(other)) }
    /// **A vertex onto a curve, an edge onto an edge** (`ON_CURVE`): the reach of the rules a curve
    /// is read by (the module's account).
    pub fn on_curve(self) -> f64 { ON_CURVE*self.0 }
    /// **A root met flatly** (`FLAT`): the reach of the rule of a root known only as a stretch, and
    /// of a point read on two surfaces at once where they meet shallowly.
    pub fn flat(self) -> f64 { FLAT*self.0 }
    /// **A point onto a meeting at the sine `sine`** (`on_meeting`).
    pub fn on_meeting(self,sine: f64) -> f64 { on_meeting(self.0,sine) }
    /// **Two points each within the tolerance of a third** (`BOTH`): within this of each other.
    pub fn both(self) -> f64 { BOTH*self.0 }
    /// **A box or a cell padded** (`PAD`): what holds a point holds a point within the tolerance
    /// of it read from either side, and a step leans off a line by this over its length.
    pub fn pad(self) -> f64 { PAD*self.0 }
    /// **Clear of a point** (`CLEAR`): a step, a probe or a stretch this far from a point is no
    /// longer read as at it, whatever reach a rule above gives it.
    pub fn clear(self) -> f64 { CLEAR*self.0 }
    /// **Near a point already found** (`NEAR`): a seed, a singular point or a touch within this of
    /// one found is that one, and a search from a point reaches this far onto what it seeks.
    pub fn near(self) -> f64 { NEAR*self.0 }
    /// **Landed near the start** (`LANDED`): how far a search from a point onto a touch may land
    /// from where it started, a touch being found at a tangent's slow approach.
    pub fn landed(self) -> f64 { LANDED*self.0 }
    /// **The result checked** (`CHECKED`): the gap a Boolean's result is held to, every edge's
    /// curve against its faces and vertices.
    pub fn checked(self) -> f64 { CHECKED*self.0 }
    /// **What two faces' boxes share, read for one surface** (`HALF` of `ON_CURVE`): two faces within
    /// `ON_CURVE` tolerances of each other have boxes no farther apart than that, so each box is
    /// widened by half of it before what they share is read — wherever one surface is read over
    /// what two faces' boxes share (`one_surface`, `Surfaces::one`, `Shared::index_over`,
    /// `Shared::one`), at the reach `ssi::same_over` is then given. Widened by the tolerance alone, two
    /// parallel planes a few tolerances apart — flat boxes with no thickness across them — shared
    /// nothing and were read as two surfaces, though an edge of either lies within the reach of the
    /// other and was laid as one edge with it (brep-bench's `tangent/boxes-a-hair-apart-united`).
    pub(crate) fn sharing(self) -> f64 { HALF*ON_CURVE*self.0 }
    /// **A curve fitted** (`FIT`): a curve fitted through points of a meeting stands within this
    /// of them, so a point of it stands within the tolerance of both surfaces.
    pub fn fit(self) -> f64 { FIT*self.0 }
    /// **Within half** (`HALF`): an enclosure certified within this is certified within the
    /// tolerance from either of its ends.
    pub fn half(self) -> f64 { HALF*self.0 }
    /// **A root bracketed** (`BRACKET`): the width a root of a closed form is bracketed to before
    /// it is polished.
    pub fn bracket(self) -> f64 { BRACKET*self.0 }
    /// **A root read** (`ROOT`): the width a root is isolated to, and a residual a search counts
    /// as nought — so a root found is within the tolerance however it is read again.
    pub fn root(self) -> f64 { ROOT*self.0 }
    /// **A search converged** (`CONVERGED`): the residual a Newton search onto a meeting stops at.
    pub fn converged(self) -> f64 { CONVERGED*self.0 }
}

/// Two points within the tolerance of a third, of each other: twice it.
pub const BOTH: f64 = 2.;

/// A box, a cell or a lean padded: four tolerances.
pub const PAD: f64 = 4.;

/// Clear of a point: sixty-four tolerances, beyond every reach of a rule but `FLAT`'s and a
/// meeting's.
pub const CLEAR: f64 = 64.;

/// Near a point already found: a thousand tolerances — still a micrometre at a tolerance of a
/// nanometre, far below any feature the kernel builds.
pub const NEAR: f64 = 1e3;

/// Landed near the start of a search onto a touch: ten thousand tolerances.
pub const LANDED: f64 = 1e4;

/// The result checked to ten tolerances.
pub const CHECKED: f64 = 10.;

/// A curve fitted to within a quarter of the tolerance.
pub const FIT: f64 = 0.25;

/// Within half the tolerance.
pub const HALF: f64 = 0.5;

/// A root bracketed to a hundredth of the tolerance.
pub const BRACKET: f64 = 1e-2;

/// A root read to a thousandth of the tolerance.
pub const ROOT: f64 = 1e-3;

/// A search converged to a millionth of the tolerance.
pub const CONVERGED: f64 = 1e-6;

/// A vertex onto a curve, and an edge onto an edge: within this many tolerances.
pub const ON_CURVE: f64 = 8.;

/// A root met flatly is the crossing within this many tolerances of the surface along its edge.
pub const FLAT: f64 = 16.;

/// A piece every point of which reads on a face it was cut apart from is on the side of it the
/// point standing farthest off it is, where that is at least this part of the tolerance.
pub const SIDED: f64 = 0.1;

/// The least sine of the angle two surfaces meet at that `on_meeting` widens its reach for: below
/// it, a point near both is read no farther than at it.
pub(crate) const LEAST_SINE: f64 = 1e-4;

/// How far off the curve two surfaces meet in, at an angle whose sine is `sine`, a point within
/// `tol` of both may stand, and still be a point of it.
pub fn on_meeting(tol: f64,sine: f64) -> f64 { ON_CURVE*tol/sine.max(LEAST_SINE) }

/// **The least sine of a turn at which two meetings are told apart** (#962): a round tangent to
/// one face meets a curved face of `radius`, turned `θ` from it, at their corner and again
/// `2 radius sin θ` on round it, and a point within `tol` of both surfaces is read as on their
/// meeting as far as `on_meeting(tol, sin θ)` off it either way — so the two meetings are two only
/// where `radius sin θ` is more than that: `sin² θ > ON_CURVE tol / radius`, or, where that sine
/// is under `LEAST_SINE`, `sin θ > ON_CURVE tol / (radius LEAST_SINE)`.
pub fn least_sine_apart(radius: f64,tol: f64) -> f64 {
    let k = ON_CURVE*tol/radius;
    if k.sqrt() >= LEAST_SINE { k.sqrt() } else { k/LEAST_SINE }
}

/// **A vertex onto an edge** (the second rule): the parameter at which the point `p` stands on the
/// stretch `t` of `c` (a closed curve's read from the stretch's start), where it stands within
/// `ON_CURVE tol` of the curve inside the stretch and no nearer either end than that; the edge is
/// cut there.
pub(crate) fn on_stretch(c: &Curve,t: [f64;2],p: V,tol: Tol) -> Option<f64> { stretch_at(c,t,p,tol.on_curve())?.1 }

/// Where `p` stands along the stretch `t` of `c`: the curve's inverse of it (a closed curve's read
/// from the stretch's start), and that parameter again where it stands within `reach` of the curve
/// inside the stretch, and of neither end: where the edge is cut at it. None where the curve comes
/// nowhere so near.
fn stretch_at(c: &Curve,t: [f64;2],p: V,reach: f64) -> Option<(f64,Option<f64>)> {
    let mut s = c.inverse_within(p,reach)?;
    if let Some(period) = c.period() { s = around(s,t[0],period); }
    // a vertex at the edge's end in all but the pool's labelling is its end
    let near = |q: V| distance(q,p) <= reach;
    let inside = s > t[0] && s < t[1] && near(c.point(s))
        && !near(c.point(t[0])) && !near(c.point(t[1]));
    Some((s,inside.then_some(s)))
}

/// Where a vertex stands on an edge (`onto_edge`): inside its stretch, at a parameter the edge is
/// cut at, or at one of its ends.
#[derive(Clone,Copy,Debug,PartialEq)]
pub(crate) enum Onto { Stretch(f64),End(usize) }

/// **A vertex onto an edge, its ends too** (#994): the parameter at which `p` stands on the
/// stretch `t` of `c` where `on_stretch` reads one; else the end of the stretch it stands at —
/// within `ON_CURVE tol` of that end and of the curve there, the vertex `on_stretch` does not cut
/// the edge at, being its end in all but the pool's labelling. `None` where it stands on neither.
/// The curve's inverse is read once for both.
///
/// `own` is how far the vertex was itself measured off (0 where nothing was): the edge is cut at it
/// from that and a tolerance where that is farther, as `same_edge` reaches its `off`. An end is taken
/// for it from `ON_CURVE tol` alone: what a vertex was measured off says where an edge passes it, not
/// that another vertex is this one. (The end is the curve's, read at `t`: the edge's own vertex there
/// may stand off it, and is not what is measured to.)
pub(crate) fn onto_edge(c: &Curve,t: [f64;2],p: V,own: f64,tol: Tol) -> Option<Onto> {
    let reach = tol.on_curve().max(own+tol.length());
    let (s,stretch) = stretch_at(c,t,p,reach)?;
    if let Some(s) = stretch { return Some(Onto::Stretch(s)) }
    let near = |q: V| distance(q,p) <= tol.on_curve();
    if !near(c.point(s.clamp(t[0],t[1]))) { return None }
    (0..2).find(|&k| near(c.point(t[k]))).map(Onto::End)
}

/// **An edge onto an edge** (the fifth rule): the piece of `a` over its stretch `ta`, between the
/// vertices `va`, is the piece of `b` over `tb` between the same vertices where the middle of each
/// stands within `ON_CURVE tol` of the other inside its stretch; and then whether they run the
/// same way round — the same first vertex, or (closed) tangents agreeing there. An edge known to lie
/// off its own faces by more, `off` (the greater of the two's tolerances), reaches as far as that
/// (#976): the plane a pocket was clipped by, met again by a groove's side on it, ran beside the
/// clip's own edge 1.39e-6 off that plane, two edges between the same two vertices.
///
/// Of each, since an edge a few tolerances long has its middle by the end of every edge between its
/// two vertices: a rim a file left open by 1.6 nm, and closed with an edge that long, was taken for
/// that edge (#993, CADGenBench 217).
pub(crate) fn same_edge(a: &Curve,ta: [f64;2],va: [u32;2],b: &Curve,tb: [f64;2],vb: [u32;2],off: f64,tol: Tol) -> Option<bool> {
    let reach = tol.on_curve().max(off+tol.length());
    let ma = 0.5*(ta[0]+ta[1]);
    let mid = a.point(ma);
    let mut t = b.inverse_within(mid,reach)?;
    if let Some(period) = b.period() { t = around(t,tb[0],period); }
    if t < tb[0]-part::PARAM_SLACK || t > tb[1]+part::PARAM_SLACK || distance(b.point(t),mid) > reach { return None }
    // (`b`'s middle by an end of `a` is on it too: two short edges a reach apart run past one another)
    let other = b.point(0.5*(tb[0]+tb[1]));
    let mut s = a.inverse(other);
    if let Some(period) = a.period() { s = around(s,ta[0],period); }
    let inside = (s >= ta[0] && s <= ta[1]).then_some(s);
    if !inside.into_iter().chain(ta).any(|s| distance(a.point(s),other) <= reach) { return None }
    Some(if va[0] != va[1] { va[0] == vb[0] } else { dot(a.tangent(ma),b.tangent(t)) > 0. })
}

/// **A span along a boundary** (#994): the stretch `t` of a curve two faces meet in lies along a
/// face's boundary where it stands within `ON_CURVE tol` of it (`off`, a point's distance from
/// the nearest of the boundary's edges) at every `ALONG`th of its stretch — the reach at which a
/// vertex is on an edge (`on_stretch`), read along the span. Unlike an edge onto an edge
/// (`same_edge`), whose two pieces share their vertices and so are read at the middle alone, the
/// span shares none with the edge it lies along (its ends are where the meeting crosses others),
/// and a span crossing the boundary near its middle is not one lying along it: so it is read along
/// its stretch.
pub(crate) fn along_boundary(c: &Curve,t: [f64;2],tol: Tol,off: impl Fn(V) -> f64) -> bool {
    (1..ALONG).all(|j| off(c.point(t[0]+(t[1]-t[0])*j as f64/ALONG as f64)) <= tol.on_curve())
}

/// The parts a span is read at along its stretch, for whether it lies along a boundary
/// (`along_boundary`): at its every eighth.
const ALONG: usize = 8;

/// **Points merged where they come within the tolerance of one another** (the first rule), each
/// vertex keeping how far the farthest point merged into it stood (its tolerance).
#[derive(Clone,Debug)]
pub(crate) struct Pool {
    pub pts: Vec<V>,
    /// Each vertex's tolerance: the farthest a point merged into it stood from it (0 alone).
    pub tols: Vec<f64>,
    /// The farthest point merged into each vertex (itself when alone), so `topo` measures `tol`.
    pub farthest: Vec<V>,
    /// An already-measured operand vertex whose tolerance exceeds the distance merged here, if any.
    carried: Vec<Option<super::topo::Vertex>>,
    pub tol: Tol,
    grid: Grid,
    /// The points of its halves inverted onto their faces (`boolean`'s `uv_at`), kept for the
    /// arrangement the pool is and nothing else.
    pub(crate) inverted: Inverted,
}

/// How many inverted points a pool keeps (`Inverted`) before it forgets them all.
const INVERTED_MOST: usize = 1 << 21;

/// **Each point of a half inverted onto its face**, by the face, the point and the seed: the
/// inversion itself, which those decide (read once a point: an outline drawn finer halves the same
/// fractions again, and a piece's outline is drawn for each of its readings).  One arrangement's,
/// shared by the threads that read its pieces.
#[derive(Debug,Default)]
pub(crate) struct Inverted(std::sync::RwLock<std::collections::BTreeMap<[u64;6],[f64;2]>>);

/// A clone starts empty, as what `util::kept` keeps does: the inversions are read again.
impl Clone for Inverted {
    fn clone(&self) -> Inverted { Inverted::default() }
}

impl Inverted {
    /// The inversion kept at `key`, `make` of it where none is.
    pub(crate) fn get(&self,key: [u64;6],make: impl FnOnce() -> [f64;2]) -> [f64;2] {
        if let Some(&uv) = self.0.read().unwrap_or_else(|e| e.into_inner()).get(&key) { return uv }
        let uv = make();
        let mut m = self.0.write().unwrap_or_else(|e| e.into_inner());
        if m.len() >= INVERTED_MOST { m.clear() }
        m.insert(key,uv);
        uv
    }
}

impl Pool {
    pub(crate) fn new(tol: Tol) -> Pool {
        Pool {pts:Vec::new(),tols:Vec::new(),farthest:Vec::new(),carried:Vec::new(),tol,grid:Grid::new(tol.pad()),inverted:Inverted::default()}
    }
    /// The vertex `p` is: the first within the tolerance of it, else a new one there.
    pub(crate) fn at(&mut self,p: V) -> u32 {
        assert!(p.iter().all(|x| x.is_finite() && x.abs() < part::FARTHEST),"a vertex at {p:?}");
        let mut found = None;
        let pts = &self.pts;
        let tol = self.tol;
        self.grid.around(p,|i| if found.is_none() { let d = distance(pts[i as usize],p); if d <= tol.length() { found = Some((i,d)) } });
        if let Some((i,d)) = found {
            let t = &mut self.tols[i as usize];
            if d > *t { *t = d; self.farthest[i as usize] = p; }
            return i
        }
        self.pts.push(p);
        self.tols.push(0.);
        self.farthest.push(p);
        self.carried.push(None);
        let i = (self.pts.len()-1) as u32;
        self.grid.insert(p,i);
        i
    }
    /// Add an existing operand vertex `v`, carrying its already-measured tolerance onto the pooled vertex.
    pub(crate) fn at_vertex(&mut self,v: &super::topo::Vertex) -> u32 {
        let i = self.at(v.p) as usize;
        if v.tol() > self.tols[i] {
            self.tols[i] = v.tol();
            self.carried[i] = Some(*v);
        }
        i as u32
    }
    /// Record that vertex `v` was collapsed into vertex `r`, measuring `distance(pts[r], pts[v])`
    /// and carrying any existing tolerance from `v`.
    pub(crate) fn merge_into(&mut self,r: usize,v: usize) {
        if r == v { return }
        let p = self.pts[v];
        let d = distance(self.pts[r],p);
        if d > self.tols[r] { self.tols[r] = d; self.farthest[r] = p; }
        if let Some(cv) = self.carried[v] {
            if cv.tol() > self.tols[r] { self.tols[r] = cv.tol(); self.carried[r] = Some(cv); }
        }
    }
    /// Vertex `i` with its measured or carried tolerance.
    pub(crate) fn vertex(&self,i: usize) -> super::topo::Vertex {
        let mut vt = super::topo::Vertex::merged(self.pts[i],self.farthest[i]);
        if let Some(ref c) = self.carried[i] { vt.carry_tol(c); }
        vt
    }
    /// The vertices, each with its tolerance measured from its farthest merged point.
    pub(crate) fn vertices(&self) -> Vec<super::topo::Vertex> {
        (0..self.pts.len()).map(|i| self.vertex(i)).collect()
    }
}
