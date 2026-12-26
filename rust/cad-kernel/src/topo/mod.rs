//! A boundary representation: vertices, edges on curves, faces on surfaces bounded by loops of
//! oriented edge uses, each use carrying its curve in the face's parameters (a pcurve). Indices,
//! never pointers; identity is shared by construction, never found by proximity.
//!
//! **Orientation.** A face's material normal is its surface's `S_u × S_v`, or the opposite where
//! `reversed`; walking any loop with that normal up, the face lies on the left. So in the face's
//! parameters an unreversed face's outer loop runs counter-clockwise and its holes clockwise, a
//! reversed face's the other way round — which is what lets the volume be read off the loops alone
//! (`props`). A closed shell uses every edge twice, once each way, except a degenerate edge (a
//! pole or apex), which its one face uses once.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{include,second,solved,widen,Box3,Curve,Rigid,Surface,Uv,V,EMPTY};
use super::affine::{Affine,MappedCurve,UvMap};
use std::sync::Arc;
use crate::util::space::{add,distance,dot,norm,normalised,scale,segment_distance,sub};

mod editor;
mod id;
mod provenance;
mod shell;
pub use editor::Editor;
pub use id::{EdgeId,FaceId,ShellId,VertexId};
pub use provenance::{FaceOrigin,FaceSource};
pub use shell::{Lump,Shell};

/// A point of the boundary, and the tolerance it was built to (#735 A3): the farthest any point
/// merged into it stood, or any edge's curve ends from it (`Editor::measure_tolerances`); 0 for a
/// vertex built exact. `check` reads an edge's end against it as against the edge's own.
#[derive(Clone,Copy,Debug)]
pub struct Vertex { pub p: V,tol: f64 }

impl Vertex {
    /// An exact vertex at `p` (zero tolerance).
    pub fn new(p: V) -> Vertex { Vertex {p,tol:0.} }
    /// A vertex at `p` that merged a point at `farthest` (tolerance measured as `distance(p, farthest)`).
    /// Crate-only: `farthest` is a point the kernel merged (`tolerant`), never a caller's number.
    pub(crate) fn merged(p: V,farthest: V) -> Vertex { Vertex {p,tol:distance(p,farthest)} }
    /// The vertex's position in space.
    pub fn point(&self) -> V { self.p }
    /// The vertex's measured tolerance: the farthest a point merged into it or an edge's curve
    /// end stood from it.
    pub fn tol(&self) -> f64 { self.tol }
    /// Carry an already-measured tolerance from another [`Vertex`] onto this one.
    pub(crate) fn carry_tol(&mut self,from: &Vertex) { self.tol = self.tol.max(from.tol); }
}

/// What an edge lies on: a curve, or — for a surface's pole or apex, a point its face's
/// parameters stretch into a line — nothing but its vertex.
#[derive(Clone,Debug)]
pub enum EdgeCurve { Curve(Curve),Degenerate }

impl EdgeCurve {
    /// Its curve's kind, or "degenerate", for what the kernel says of it.
    pub fn kind(&self) -> &'static str { match self { EdgeCurve::Curve(c) => c.kind(),EdgeCurve::Degenerate => "degenerate" } }
}

/// A stretch of a curve from `t[0]` at `v[0]` to `t[1]` at `v[1]` (`t[0] < t[1]`; a closed edge
/// has one vertex at both ends).
#[derive(Clone,Debug)]
pub struct Edge {
    pub curve: EdgeCurve,
    pub t: [f64;2],
    pub v: [VertexId;2],
    /// The largest gap measured between the edge's curve and its pcurves' images, and its ends
    /// and its vertices (0 for an edge built exact here): what `check` holds it to, beside the
    /// tolerance it is asked for. Never widened to make a check pass.
    tol: f64,
}

impl Edge {
    /// An exact edge over `curve` from `t[0]` at `v[0]` to `t[1]` at `v[1]` (zero tolerance).
    pub fn new(curve: EdgeCurve,t: [f64;2],v: [VertexId;2]) -> Edge { Edge {curve,t,v,tol:0.} }
    pub fn point(&self,t: f64,vertices: &[Vertex]) -> V {
        match &self.curve { EdgeCurve::Curve(c) => c.point(t),EdgeCurve::Degenerate => vertices[self.v[0].index()].p }
    }
    pub fn closed(&self) -> bool { self.v[0] == self.v[1] }
    /// The edge's measured tolerance.
    pub fn tol(&self) -> f64 { self.tol }
}

/// An edge's curve in a face's parameters, as a function of the edge's own parameter.
#[derive(Clone,Debug)]
pub enum Pcurve {
    /// `a` at the edge's first parameter, `b` at its last, linear between.
    Line { a: Uv,b: Uv },
    /// The edge's curve inverted onto the surface; on a periodic surface the branch is the one
    /// nearest the line from `a` to `b` (each end's parameters, unwrapped).
    Inverse { a: Uv,b: Uv },
    /// A curve of its own in the face's parameters (its z is 0), read at the edge's parameter
    /// itself: what a native kernel hands over (`brep::json`).
    Curve(std::sync::Arc<Curve>),
}

impl Pcurve {
    /// The same reading with its edge's ends taken the other way round; none for a curve of its own,
    /// read at the edge's parameter itself.
    pub(crate) fn turned(&self) -> Option<Pcurve> {
        match *self {
            Pcurve::Line {a,b} => Some(Pcurve::Line {a:b,b:a}),
            Pcurve::Inverse {a,b} => Some(Pcurve::Inverse {a:b,b:a}),
            Pcurve::Curve(_) => None,
        }
    }
    /// Whether the edge's image in the face's parameters is a straight segment, each point of it
    /// an affine function of the edge's parameter: a line given so, or a line in space inverted
    /// onto a plane. A loop of such is the polygon of its corners (#589).
    pub(crate) fn straight(&self,edge: &Edge,surface: &Surface) -> bool {
        match self {
            Pcurve::Line {..} => true,
            Pcurve::Inverse {..} => matches!((surface,&edge.curve),(Surface::Plane(_),EdgeCurve::Curve(Curve::Line {..}))),
            Pcurve::Curve(_) => false,
        }
    }
    /// The parameters at the edge's parameter `t` of `edge`, on `surface`.
    pub fn at(&self,t: f64,edge: &Edge,surface: &Surface,vertices: &[Vertex]) -> Uv {
        match *self {
            Pcurve::Curve(ref c) => { let p = c.point(t); [p[0],p[1]] }
            Pcurve::Line {a,b} => along(a,b,fraction(t,edge)),
            Pcurve::Inverse {a,b} => inverse_from(a,b,t,edge.point(t,vertices),edge,surface,None,reach(t,edge,vertices)),
        }
    }
    /// `d(u, v)/dt` at `t`.
    pub fn derivative(&self,t: f64,edge: &Edge,surface: &Surface,vertices: &[Vertex]) -> Uv {
        match *self {
            Pcurve::Curve(ref c) => { let d = c.tangent(t); [d[0],d[1]] }
            Pcurve::Line {a,b} => {
                let l = edge.t[1]-edge.t[0];
                [(b[0]-a[0])/l,(b[1]-a[1])/l]
            }
            Pcurve::Inverse {..} => inverse_derivative(self.at(t,edge,surface,vertices),t,edge,surface),
        }
    }
    /// `at` and `derivative` at `t`: an inverse curve's point found on the surface once for both.
    pub(crate) fn at_and_derivative(&self,t: f64,edge: &Edge,surface: &Surface,vertices: &[Vertex]) -> (Uv,Uv) {
        let uv = self.at(t,edge,surface,vertices);
        match self {
            Pcurve::Inverse {..} => (uv,inverse_derivative(uv,t,edge,surface)),
            _ => (uv,self.derivative(t,edge,surface,vertices)),
        }
    }
    /// `at_and_derivative`, an inverse curve's point sought from `seed` where one is given — a
    /// point near it on the curve, carried along by its rate (`props`, reading an edge's nodes in
    /// order) — and not from the line between its ends, its branch on a periodic surface still the
    /// one nearest that line. Newton's method from the line took some ten steps a node on a fitted
    /// sheet's curved edge.
    pub fn at_and_derivative_from(&self,t: f64,edge: &Edge,surface: &Surface,vertices: &[Vertex],seed: Option<Uv>) -> (Uv,Uv) {
        match *self {
            Pcurve::Inverse {a,b} => {
                let uv = inverse_from(a,b,t,edge.point(t,vertices),edge,surface,seed,reach(t,edge,vertices));
                (uv,inverse_derivative(uv,t,edge,surface))
            }
            _ => self.at_and_derivative(t,edge,surface,vertices),
        }
    }
    /// The same curve with its `u` negated: what it is on its face's surface placed so that its
    /// `u` runs the other way (`Frame::rehanded`, a revolution's). Negating a coordinate is linear,
    /// so a rational curve's weights are unchanged.
    pub(crate) fn u_negated(&self) -> Pcurve {
        let neg = |p: Uv| [-p[0],p[1]];
        let neg3 = |p: V| [-p[0],p[1],p[2]];
        let frame = |f: super::geom::Frame| super::geom::Frame {o:neg3(f.o),x:neg3(f.x),y:neg3(f.y),z:f.z};
        match self {
            Pcurve::Line {a,b} => Pcurve::Line {a:neg(*a),b:neg(*b)},
            Pcurve::Inverse {a,b} => Pcurve::Inverse {a:neg(*a),b:neg(*b)},
            Pcurve::Curve(c) => Pcurve::Curve(std::sync::Arc::new(match &**c {
                Curve::Line {p,d} => Curve::Line {p:neg3(*p),d:neg3(*d)},
                Curve::BSpline(b) => Curve::BSpline(std::sync::Arc::new(((**b).clone()).with_poles(b.poles.iter().map(|&p| neg3(p)).collect()))),
                Curve::Circle(f,r) => Curve::Circle(frame(*f),*r),
                Curve::Ellipse(f,a,b) => Curve::Ellipse(frame(*f),*a,*b),
                other => other.clone(),
            })),
        }
    }
}

/// **A use's pcurve read at many parameters of its edge, each foot found once** (`Pcurve::Inverse`):
/// a fit or a measure reads one edge's feet in hundreds of places, a cubic's ends among them both
/// as points and for their rates, and each inverse foot is a Newton search. Each is `Pcurve::at`'s
/// own, from the line between the ends, kept by its parameter and read again where it is asked
/// again. (Sought from a foot found beside it instead, a face read on its sheet's rows — the
/// crumpled corner's — had a pcurve written 3.4e-3 off its edge.) Any other pcurve is read as it is.
pub(crate) struct Feet<'a> { pcurve: &'a Pcurve,edge: &'a Edge,surface: &'a Surface,vertices: &'a [Vertex],
    found: std::cell::RefCell<std::collections::BTreeMap<u64,Uv>> }

impl<'a> Feet<'a> {
    pub(crate) fn new(pcurve: &'a Pcurve,edge: &'a Edge,surface: &'a Surface,vertices: &'a [Vertex]) -> Feet<'a> {
        Feet {pcurve,edge,surface,vertices,found:Default::default()}
    }
    /// `Pcurve::at`.
    pub(crate) fn at(&self,t: f64) -> Uv {
        let Pcurve::Inverse {..} = self.pcurve else { return self.pcurve.at(t,self.edge,self.surface,self.vertices) };
        if let Some(&uv) = self.found.borrow().get(&t.to_bits()) { return uv }
        let uv = self.pcurve.at(t,self.edge,self.surface,self.vertices);
        self.found.borrow_mut().insert(t.to_bits(),uv);
        uv
    }
    /// `Pcurve::derivative`, at the foot `at` finds.
    pub(crate) fn derivative(&self,t: f64) -> Uv {
        match self.pcurve {
            Pcurve::Inverse {..} => inverse_derivative(self.at(t),t,self.edge,self.surface),
            _ => self.pcurve.derivative(t,self.edge,self.surface,self.vertices),
        }
    }
    /// `Pcurve::at_and_derivative`.
    pub(crate) fn at_and_derivative(&self,t: f64) -> (Uv,Uv) { (self.at(t),self.derivative(t)) }
}

/// The point the fraction `s` of the way along the line from `a` to `b`.
fn along(a: Uv,b: Uv,s: f64) -> Uv { [a[0]+s*(b[0]-a[0]),a[1]+s*(b[1]-a[1])] }

/// How far the edge's parameter `t` is along its span, 0 at its first and 1 at its last.
fn fraction(t: f64,edge: &Edge) -> f64 { if edge.t[1] > edge.t[0] { (t-edge.t[0])/(edge.t[1]-edge.t[0]) } else { 0. } }

/// An inverse curve's parameters at `t` (`Pcurve::Inverse {a, b}`), the edge's point there given as
/// `x`: `Pcurve::at`, for what reads the edge's curve some other way (`props`, a traced edge read
/// across planes) — sought first from `seed` where one is given, a foot found just behind along
/// the edge, and again from the line between the ends where that stands off the surface, the
/// nearer kept (`inverse_from`).
pub(crate) fn inverse_carried(a: Uv,b: Uv,t: f64,x: V,edge: &Edge,surface: &Surface,seed: Option<Uv>) -> Uv {
    inverse_from(a,b,t,x,edge,surface,seed,0.)
}

/// How far from a pole an inverse curve's end at `t` is read as on it: its vertex's tolerance
/// there (a file's curve may pass its vertex at a pole on the pole's far side, #993), none
/// between its ends.
fn reach(t: f64,edge: &Edge,vertices: &[Vertex]) -> f64 {
    match fraction(t,edge) { 0. => vertices[edge.v[0].index()].tol,1. => vertices[edge.v[1].index()].tol,_ => 0. }
}

/// `inverse_at`, the point sought from `seed` where one is given (finite) and not from the line
/// between the ends, its branch on a periodic surface still the one nearest that line.
///
/// A foot carried from a seed that stands farther from the edge's point than the edge's own gap
/// (`Edge::tol`) is sought again from the line, and the nearer kept: a carried seed can leave the
/// curve where it bends away from its rate — the thin tumbling torus's double curve dipping below
/// a swallowtail point's row, its foot carried onto the face's top row and held there by the
/// domain's edge, 1.7e-3 of the roll off, and the face's flux read 0.22 of itself wrong. An end is
/// on a pole within the edge's tolerance or `reach`, its vertex's there (`near_pole`).
fn inverse_from(a: Uv,b: Uv,t: f64,x: V,edge: &Edge,surface: &Surface,seed: Option<Uv>,reach: f64) -> Uv {
    let s = fraction(t,edge);
    let near = along(a,b,s);
    let from = seed.filter(|q| q.iter().all(|x| x.is_finite())).unwrap_or(near);
    let mut uv = unwrap(surface.inverse_near(x,from),near,surface.periods());
    if from != near {
        let off = |uv: Uv| crate::util::space::distance(surface.point(uv),x);
        let carried = off(uv);
        if carried > edge.tol {
            let again = unwrap(surface.inverse_near(x,near),near,surface.periods());
            if off(again) < carried { uv = again }
        }
    }
    if s == 0. || s == 1. { on_pole(surface,uv,near,edge.tol.max(reach)) } else { uv }
}

/// `d(u, v)/dt` of the curve of points of `surface` nearest the edge's, at its point's parameters
/// `uv`: the rate of the foot itself. The foot holds `(S − x)·S_u = (S − x)·S_v = 0`; differentiated
/// along the edge, `J (du, dv)/dt = (x′·S_u, x′·S_v)` with `J = [S_i·S_j + (S − x)·S_ij]` — the
/// metric, and the surface's second derivatives weighed by the gap `S − x`. On the surface (an
/// edge built exact, a gap within a billionth of the point's size) the gap's term is nought and
/// the rate is the edge's tangent by least squares in `[S_u S_v]` (`solved`); off it (a file's
/// edge within its tolerance of its faces, #993) the feet run at another rate, which the gap's
/// term gives, its second derivatives the differences of the exact first a millionth of a
/// parameter apart (their error weighed by the gap, some 1e-12 of the rate) — smooth along the
/// edge, as a difference of the feet themselves was not (a rule settling on it refined it to its
/// noise).
///
/// Where the two derivatives are parallel there and neither vanishes — a fan's pinch, where its
/// sheet's parameters fold — the least squares has no answer, and the rate is the chord of the
/// curve's own feet either side of `t`, along the edge (#942 T1d-cube: a rim 2e-6 long at the
/// pinch where a fan's crossing with itself is born gave the solid's volume as NaN); where one
/// vanishes (a spline's collapsed row), `solved`'s answer of least norm.
fn inverse_derivative(uv: Uv,t: f64,edge: &Edge,surface: &Surface) -> Uv {
    let EdgeCurve::Curve(c) = &edge.curve else { return [0.;2] };
    let (x,d) = c.d1(t);
    // (the two rates read once, for the solve and its fold)
    let (p,su,sv) = surface.d1(uv);
    let gap = sub(p,x);
    if norm(gap) > 1e-9*(1.+norm(x)) { if let Some(rate) = off_surface(uv,gap,su,sv,d,surface) { return rate } }
    let r = solved(su,sv,d);
    if r.iter().all(|x| x.is_finite()) && (!folded(su,sv) || dot(su,su)*dot(sv,sv) == 0.) { return r }
    let h = 1e-3*(edge.t[1]-edge.t[0]);
    let (lo,hi) = ((t-h).max(edge.t[0]),(t+h).min(edge.t[1]));
    if !(hi > lo) { return [0.;2] }
    let [a,b] = [lo,hi].map(|x| surface.inverse_near(c.point(x),uv));
    [(b[0]-a[0])/(hi-lo),(b[1]-a[1])/(hi-lo)]
}

/// `inverse_derivative` of a foot standing `gap` off the edge's point, `J`'s solve; none where it
/// has no finite answer.
fn off_surface(uv: Uv,gap: V,su: V,sv: V,d: V,surface: &Surface) -> Option<Uv> {
    let (suu,suv,svv) = second(surface,uv);
    let (a11,a12,a22) = (dot(su,su)+dot(gap,suu),dot(su,sv)+dot(gap,suv),dot(sv,sv)+dot(gap,svv));
    let (b1,b2) = (dot(su,d),dot(sv,d));
    // a foot held on a spline sheet's domain edge, the nearest point of the sheet past it (an edge
    // standing off a face whose own edge it runs along: the gap not square to the sheet there):
    // that parameter stays on the edge, and the other runs alone (CADGenBench 246's face #11343, its
    // sheet's whole domain, read 6.5e-4 over it where the rate across the edge was the free foot's)
    if let Surface::BSpline(_,n) = surface {
        let dom = n.domain();
        let held: Vec<usize> = (0..2).filter(|&k| {
            let [lo,hi] = dom[k];
            let s = [su,sv][k];
            (uv[k] <= lo || uv[k] >= hi) && dot(gap,s).abs() > 1e-6*norm(gap)*norm(s)
        }).collect();
        match held[..] {
            [k] => { let mut r = [0.;2]; r[1-k] = if k == 0 { b2/a22 } else { b1/a11 }; if r[1-k].is_finite() { return Some(r) } }
            [_,_] => return Some([0.;2]),
            _ => {}
        }
    }
    let det = a11*a22-a12*a12;
    let rate = [(a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det];
    (det != 0. && rate.iter().all(|r| r.is_finite())).then_some(rate)
}

/// **Whether a surface's two rates `su`, `sv` at a place stand one way to half the digits**
/// (`HALF_READ`): the square of the sine between them — the least squares' determinant over the
/// product of its diagonal — below the part of its scale a value read by cancellation keeps unread,
/// so the solve in parameters loses half its digits (#942 T1d-tori: beside a swept sheet's swallowtail point,
/// the sine 7.5e-5, an edge's rate in `v` read −0.997 against its feet's −5e-6).
fn folded(su: V,sv: V) -> bool {
    let (a11,a12,a22) = (dot(su,su),dot(su,sv),dot(sv,sv));
    a11*a22-a12*a12 <= crate::util::fmath::HALF_READ*a11*a22
}

/// `d` in `surface`'s parameters at `uv`: the least-squares `[S_u S_v] x = d` (not finite where the
/// two derivatives are parallel and neither vanishes).
pub(crate) fn in_parameters(surface: &Surface,uv: Uv,d: V) -> Uv {
    let (_,su,sv) = surface.d1(uv);
    solved(su,sv,d)
}

/// `uv` moved by whole periods to be nearest `near`.
pub(crate) fn unwrap(mut uv: Uv,near: Uv,periods: [Option<f64>;2]) -> Uv {
    for k in 0..2 {
        if let Some(p) = periods[k] { uv[k] += ((near[k]-uv[k])/p).round()*p; }
    }
    uv
}

/// `uv` with a parameter the surface's chart collapses there (a pole's or an apex's: every value of
/// it the one point) taken from `near` instead: where an inverse curve ends on a pole, the surface's
/// inverse of the point says nothing of which value the curve arrives along (a cone's apex reads
/// `u = 0` whatever the generator), and the end its pcurve is given there does (#797) — an end
/// within the edge's tolerance `tol` of the pole being at it (`near_pole`).
pub(crate) fn on_pole(surface: &Surface,uv: Uv,near: Uv,tol: f64) -> Uv {
    let mut out = uv;
    if let Some(k) = near_pole(surface,uv,tol) { out[k] = near[k]; }
    out
}

/// **The parameter the chart of `surface` collapses along where the point at `uv` stands within
/// `tol` of the pole** (or the apex) in space — never under a part in 10⁹ of its distance from the
/// origin, the rounding a pole's own point is read to — the one reading of "at a pole" (#996):
/// an inverse pcurve's end (`on_pole`, the edge's tolerance), the corner a loop is closed at by a
/// pole edge (`Brep::close_poles`, the vertex's and its edges'), and in a Boolean an edge's end
/// laid across a face (the arrangement's) and a half's points (its edge's gap and its vertices').
/// A use ending within that tolerance of a pole stands off the axis by no more, and half a turn of
/// the collapsed parameter moves it by no more than π times it (`pole_at`'s reach): read on the
/// surface's own inverse instead, a leg's circle standing for a turn's rim a tolerance outside it,
/// ending across the turn's axis from its pole by as much, came out half a turn round — the loop
/// broke in its parameters ("loop 0 breaks in parameters"), its piece read as a hole, or, closed,
/// enclosed the wrong side (a union 2.6 times the solid).
pub(crate) fn near_pole(surface: &Surface,uv: Uv,tol: f64) -> Option<usize> {
    let p = surface.point(uv);
    pole_at(surface,uv,(std::f64::consts::PI*tol).max(1e-9*(1.+norm(p))))
}

/// The parameter (0 for `u`, 1 for `v`) the chart of `surface` collapses along at `uv` — the
/// surface's derivative along it so small that half a turn of it moves the point less than
/// `within` (a cone's apex, a sphere's pole) — if any.
pub(crate) fn pole_at(surface: &Surface,uv: Uv,within: f64) -> Option<usize> {
    let (_,su,sv) = surface.d1(uv);
    let (lu,lv) = (norm(su),norm(sv));
    if lu*std::f64::consts::PI <= within && lv > lu { Some(0) }
    else if lv*std::f64::consts::PI <= within && lu > lv { Some(1) }
    else { None }
}

/// Whether the pole at `uv` (its collapsed parameter `along`) is a cusp: the surface's derivative
/// across it one line whatever the collapsed parameter's value — read at three values a third of
/// its span apart — so that no tangent plane is there and a curve's tangent arriving says nothing
/// of the value it arrives along (a horn torus's middle; a net whose collapsed row's neighbour is
/// one point too). A sphere's pole and a cone's apex are none.
pub(crate) fn cusp(surface: &Surface,uv: Uv,along: usize) -> bool {
    let span = match (surface.periods()[along],surface) {
        (Some(p),_) => p,
        (None,Surface::BSpline(_,n)) => { let [lo,hi] = n.domain()[along]; hi-lo }
        _ => return false,
    };
    let across = |x: f64| { let mut q = uv; q[along] = x; let (_,su,sv) = surface.d1(q); if along == 0 { sv } else { su } };
    let d: Vec<V> = (0..3).map(|i| across(uv[along]+span*i as f64/3.)).collect();
    let sizes: Vec<f64> = d.iter().map(|x| norm(*x)).collect();
    if sizes.iter().any(|&s| !(s > 0.)) { return false }
    (0..3).all(|i| norm(crate::util::space::cross(d[i],d[(i+1)%3])) <= 1e-9*sizes[i]*sizes[(i+1)%3])
}

/// Whether `surface` is one no chart of which collapses anywhere, so it has no pole: a plane, a
/// cylinder, an extrusion, a ring torus — one whose hole is wider than a millionth of its radius —
/// and a tube thinner than its curve bends.
/// A ring torus narrower in the hole is a horn torus to every tolerance a pole is read at
/// (`pole_at`), so its middle is read as a pole: a horn torus built where the platform's `sin`
/// rounds a bit lower is one (coin's slab on CI, its minor radius 1.9999999999999998 of 2,
/// `step_roundtrip::a_use_ending_at_a_horn_toruss_pole_a_bit_open_reads_back`).
pub(crate) fn poleless(surface: &Surface) -> bool {
    match *surface {
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Extrusion(..) => true,
        Surface::Torus(_,big,small) => big-small.abs() > 1e-6*big,
        // a tube thinner than its curve bends, as a ring torus is
        Surface::Tube(_,ref c,r) => super::geom::tube_regular(super::geom::tube_bend(c),r),
        _ => false,
    }
}

/// **The value of a pole's collapsed parameter a curve sets out from it along** (#797): the
/// parameter `along` (`pole_at`) of the point a hair out from the pole `p` along `d` (the curve's
/// tangent there, pointing into it), read beside `near` on its branch of the periods. A curve on
/// the surface through its pole is tangent to it there, so that point's foot is the curve's own to
/// first order: the value the curve's parameters tend to as it reaches the pole, which the
/// surface's inverse of the pole itself leaves undefined. None where the curve has no direction.
pub(crate) fn leaving_pole(surface: &Surface,p: V,d: V,near: Uv,along: usize) -> Option<f64> {
    let d = normalised(d)?;
    let out = add(p,scale(d,1e-6*(1.+norm(p))));
    Some(unwrap(surface.inverse_near(out,near),near,surface.periods())[along])
}

/// **The one rule a closed chain of curves' area in a face's parameters is read by**
/// (`Brep::loop_area`, a Boolean's cycles' `fine_area`): Green's theorem by Simpson's rule over
/// `count` uses — each sampled at `n` steps (`sample(use, j, n)`, the `j`th from its start; a
/// `straight` one by its two ends alone, its chord exact), the chords, the gap from each use's
/// last point to the next's first among them, and each pair of steps' bulge past its chord taken as a parabola's, four
/// thirds of the triangle through its middle — read at `n` and, from every other sample, at `n/2`,
/// `n` doubled from 32 until the two agree to a thousandth (the finer's error a fifteenth of their
/// difference), or 4096 steps a use. A polygon's own area misses each arc's segments, and a
/// crescent between two arcs a hair apart — a turn's cap's rim, 308° of one use, and a leg's circle
/// in two uses inside it — read so, turned the wrong way (#996). The quadrature is kept for every
/// curve: a line's chord is already exact, and a circle's closed form in a plane's parameters
/// would ask each pcurve which it is.
pub(crate) fn green_area(count: usize,straight: &dyn Fn(usize) -> bool,sample: &dyn Fn(usize,usize,usize) -> Uv) -> f64 {
    let cross = |a: Uv,b: Uv| a[0]*b[1]-a[1]*b[0];
    let area = |uses: &[Vec<Uv>],stride: usize| -> f64 {
        let mut twice = 0.;
        for (k,pts) in uses.iter().enumerate() {
            let next = uses[(k+1)%uses.len()][0];
            twice += cross(*pts.last().unwrap(),next);
            if pts.len() == 2 { twice += cross(pts[0],pts[1]); continue }
            for j in (0..pts.len()-1).step_by(2*stride) {
                let (a,m,b) = (pts[j],pts[j+stride],pts[j+2*stride]);
                twice += cross(a,b)+4./3.*cross([m[0]-a[0],m[1]-a[1]],[b[0]-a[0],b[1]-a[1]]);
            }
        }
        twice/2.
    };
    let mut n = 32;
    // each use's samples, kept as `n` doubles: the new ones read between the old (`j / n` is
    // `2j / 2n` to the last bit, so the samples are those read afresh)
    let mut uses: Vec<Vec<Uv>> = (0..count).map(|i| {
        if straight(i) { vec![sample(i,0,1),sample(i,1,1)] } else { (0..=n).map(|j| sample(i,j,n)).collect() }
    }).collect();
    loop {
        let (coarse,fine) = (area(&uses,2),area(&uses,1));
        if (fine-coarse).abs() <= 1e-3*fine.abs() || n >= 1 << 12 { return fine }
        for (i,pts) in uses.iter_mut().enumerate() {
            if pts.len() == 2 { continue }
            *pts = (0..=2*n).map(|j| if j%2 == 0 { pts[j/2] } else { sample(i,j,2*n) }).collect();
        }
        n *= 2;
    }
}

/// One use of an edge by a face's loop: along the edge (`!reversed`) or against it.
#[derive(Clone,Debug)]
pub struct Coedge { pub edge: EdgeId,pub reversed: bool,pub pcurve: Pcurve }

/// A loop's uses walked the other way round: in reverse order, each against its edge.
pub fn reverse_loop(l: Vec<Coedge>) -> Vec<Coedge> {
    l.into_iter().rev().map(|c| Coedge {reversed:!c.reversed,..c}).collect()
}

/// A face: a surface, which side is material, its loops (the first outer), and its structured origin.
#[derive(Clone,Debug)]
pub struct Face { pub surface: Surface,pub reversed: bool,pub loops: Vec<Vec<Coedge>>,pub name: FaceOrigin }

impl Face {
    /// The face's outward normal at `p` (on its surface, or near it): its surface's, turned where
    /// the face is the reversed side; none at a point where the surface has none (a pole).
    pub fn outward(&self,p: V) -> Option<V> {
        let n = self.surface.normal(self.surface.inverse(p))?;
        Some(if self.reversed { n.map(|x| -x) } else { n })
    }
    /// The face's outward gradient at `p`: its surface's `gradient` (of `implicit`, read anywhere,
    /// not only on the surface), turned where the face is the reversed side.
    pub fn outward_gradient(&self,p: V) -> V {
        scale(self.surface.gradient(p),if self.reversed { -1. } else { 1. })
    }
    /// The edges this face uses twice, once each side: its seams, which bound nothing.
    pub fn seams(&self) -> std::collections::BTreeSet<EdgeId> {
        let mut seen = std::collections::BTreeSet::new();
        self.loops.iter().flatten().filter(|c| !seen.insert(c.edge)).map(|c| c.edge).collect()
    }
}

/// How many edges or faces a boundary is read on every core from (`par::over`).
const MANY: usize = 32;

/// How `Brep::check` opens a refusal of an edge used as often each way, but more than once: the
/// boundary is no manifold there (two pieces touching along it, or a face kept twice).
const NOT_MANIFOLD: &str = "not a manifold: ";
/// And of one used more often one way than the other, or by no face: the boundary is open there
/// (a face of it missing, or one too many).
const OPEN: &str = "not closed: ";

/// One use of an edge in a [`Brep`]: the face id, the loop index within that face, and the
/// coedge index within that loop.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord,Hash)]
pub struct EdgeUse { pub face: FaceId,pub lp: usize,pub at: usize }

/// A solid's boundary: one or more closed shells, its faces in any order; and **the meetings of
/// its surfaces with others known by construction** (`given`, `topo::Given`): a round's canal
/// touching each face it rounds along its contact. Each is the whole meeting of its two surfaces,
/// whatever faces lie on them, so every Boolean the solid goes through lays it with no search for
/// it and hands it on with its result.
#[derive(Default)]
pub struct Brep {
    vertices: Vec<Vertex>,
    edges: Vec<Edge>,
    faces: Vec<Face>,
    given: Vec<Given>,
    shells: Vec<Shell>,
    lumps: Vec<Lump>,
    history: Vec<FaceSource>,
    uses: std::sync::OnceLock<Vec<Vec<EdgeUse>>>,
    /// The same boundary with each face on an affine image or a family's own net put on that net
    /// (`fit::on_nets`), read once and kept as `uses` is (none where it is this one), every copy's too.
    nets: std::sync::Arc<std::sync::OnceLock<Option<Box<Brep>>>>,
    /// The balls rolled along its creases, every copy's too.
    rolls: Rolls,
    /// Its box (`bounds`), read once, every copy's too: a slot given it as an `Editor` finishes it
    /// and taken from it as it is changed (`unshare`), so one being changed is read as it stands.
    boxed: Option<std::sync::Arc<std::sync::OnceLock<Box3>>>,
}

/// **What was made of a boundary once and kept** (`Brep::kept_of`), by all that was asked: the ball
/// rolled along a whole smooth crease (`fillet::roll_whole`: a rim over fourteen walls is fourteen
/// runs, each its stretch of the one roll), each run's finished piece (`recipe::rolled_run`: its
/// gate reads the piece the body built of it takes), a corner's.  Shared by the boundary's copies,
/// being the same boundary, until one is changed (`Brep::forget`); two threads making one at once
/// make it alike.
#[derive(Clone,Default)]
struct Rolls(std::sync::Arc<std::sync::Mutex<Vec<(String,Kept)>>>);

/// One thing kept, whatever a layer above made it.
type Kept = std::sync::Arc<dyn std::any::Any+Send+Sync>;

impl Clone for Brep {
    fn clone(&self) -> Brep {
        Brep {
            vertices:self.vertices.clone(),
            edges:self.edges.clone(),
            faces:self.faces.clone(),
            given:self.given.clone(),
            shells:self.shells.clone(),
            lumps:self.lumps.clone(),
            history:self.history.clone(),
            uses:std::sync::OnceLock::new(),
            nets:self.nets.clone(),
            rolls:self.rolls.clone(),
            boxed:self.boxed.clone(),
        }
    }
}

impl std::fmt::Debug for Brep {
    fn fmt(&self,f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Brep")
            .field("vertices",&self.vertices)
            .field("edges",&self.edges)
            .field("faces",&self.faces)
            .field("given",&self.given)
            .field("shells",&self.shells)
            .field("lumps",&self.lumps)
            .field("history",&self.history)
            .finish()
    }
}

impl std::ops::Index<VertexId> for Brep {
    type Output = Vertex;
    #[inline] fn index(&self,id: VertexId) -> &Vertex { &self.vertices[id.index()] }
}
impl std::ops::Index<EdgeId> for Brep {
    type Output = Edge;
    #[inline] fn index(&self,id: EdgeId) -> &Edge { &self.edges[id.index()] }
}
impl std::ops::Index<FaceId> for Brep {
    type Output = Face;
    #[inline] fn index(&self,id: FaceId) -> &Face { &self.faces[id.index()] }
}
impl std::ops::Index<ShellId> for Brep {
    type Output = Shell;
    #[inline] fn index(&self,id: ShellId) -> &Shell { &self.shells[id.index()] }
}

/// What a face's parameters, read at points of its loops, are widened by (`Brep::parameters`).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub(crate) enum Margin {
    /// Nothing: as read.
    None,
    /// The largest step between two of the points, so a range read off an inverted pcurve is not
    /// short: what a surface is boxed over (`Brep::face_bounds`).
    Step,
    /// To hold the face though a pcurve bulges between points: a sixteenth of each side, or to a
    /// whole period where that comes near one. What a meeting is sought over.
    Whole,
}

/// The box `reached` by a face's loops on `s` (`Margin::None`), widened by `Margin::Whole`.
pub(crate) fn holding(s: &Surface,reached: [[f64;2];2]) -> [[f64;2];2] {
    let periods = s.periods();
    std::array::from_fn(|k| {
        let [lo,hi] = reached[k];
        let grow = (hi-lo)/16.+crate::util::part::PART*(1.+lo.abs().max(hi.abs()));
        match periods[k] {
            Some(p) if hi-lo+2.*grow >= p => [lo,lo+p],
            _ => [lo-grow,hi+grow],
        }
    })
}

impl Brep {
    /// Start building a new [`Brep`] with an [`Editor`].
    pub fn editor() -> Editor { Editor::new() }
    /// Open this [`Brep`] for editing through an [`Editor`].
    pub fn edit(self) -> Editor { Editor::from_brep(self) }
    /// The boundary's vertices.
    pub fn vertices(&self) -> &[Vertex] { &self.vertices }
    /// The boundary's edges.
    pub fn edges(&self) -> &[Edge] { &self.edges }
    /// The boundary's faces.
    pub fn faces(&self) -> &[Face] { &self.faces }
    /// The surface meetings known by construction on this boundary.
    pub fn given(&self) -> &[Given] { &self.given }
    /// The certified shells of this boundary (empty when not certified, e.g. for an open sheet).
    pub fn shells(&self) -> &[Shell] { &self.shells }
    /// The certified solid lumps of this boundary (empty when not certified).
    pub fn lumps(&self) -> &[Lump] { &self.lumps }
    /// Per-face derivation history from the operation that produced this boundary (empty when none
    /// was recorded, or one entry per face matching `faces()`).
    pub fn history(&self) -> &[FaceSource] { &self.history }
    /// Derivation source of face `id`, if history was recorded.
    #[inline] pub fn face_source(&self,id: FaceId) -> Option<&FaceSource> { self.history.get(id.index()) }
    /// Look up vertex `id`.
    #[inline] pub fn vertex(&self,id: VertexId) -> &Vertex { &self.vertices[id.index()] }
    /// Look up edge `id`.
    #[inline] pub fn edge(&self,id: EdgeId) -> &Edge { &self.edges[id.index()] }
    /// Look up face `id`.
    #[inline] pub fn face(&self,id: FaceId) -> &Face { &self.faces[id.index()] }
    /// Look up shell `id`.
    #[inline] pub fn shell(&self,id: ShellId) -> &Shell { &self.shells[id.index()] }
    /// Iterator over all vertex identifiers in table order.
    pub fn vertex_ids(&self) -> impl ExactSizeIterator<Item = VertexId> { (0..self.vertices.len()).map(VertexId::new) }
    /// Iterator over all edge identifiers in table order.
    pub fn edge_ids(&self) -> impl ExactSizeIterator<Item = EdgeId> { (0..self.edges.len()).map(EdgeId::new) }
    /// Iterator over all face identifiers in table order.
    pub fn face_ids(&self) -> impl ExactSizeIterator<Item = FaceId> { (0..self.faces.len()).map(FaceId::new) }
    /// Iterator over all certified shell identifiers in table order.
    pub fn shell_ids(&self) -> impl ExactSizeIterator<Item = ShellId> { (0..self.shells.len()).map(ShellId::new) }
    /// The faces' connected components by shared edges, numbered in order of their first faces.
    pub fn connected_shells(&self) -> Vec<Vec<FaceId>> { shell::connected_shells(self) }
    /// Drop cached per-edge adjacency (called by [`Editor`] whenever edges or loops change).
    pub(super) fn invalidate_uses(&mut self) { self.uses.take(); self.rolls = Rolls::default(); }
    /// Forgets what was kept of this boundary (`uses`, `nets`, `rolls`, `boxed`): it is being
    /// changed in place.
    pub(super) fn forget(&mut self) { self.uses.take(); self.unshare(); }
    /// A copy to be changed in place: it shares nothing kept of this boundary, being another.
    fn apart(&self) -> Brep { let mut b = self.clone(); b.unshare(); b }
    /// Parts it from what its copies keep of the boundary they share with it (`nets`, `rolls`,
    /// `boxed`): it is being changed, its adjacency not.
    pub(super) fn unshare(&mut self) { self.nets = Default::default(); self.rolls = Rolls::default(); self.boxed = None; }
    /// Its change done: what is kept of it from here on is of it as it stands.
    pub(super) fn settle(&mut self) { self.unshare(); self.boxed = Some(Default::default()); }
    /// What is `asked` of this boundary (`Rolls`), made the first time it is asked; a refusal is not
    /// kept, and says who asked. Made from no warm start (`warm::fresh`): whichever thread asks
    /// first, after whatever it was asked before, makes the same to the last bit, and is left as one
    /// that finds it made.
    pub(crate) fn kept_of<T: std::any::Any+Send+Sync>(&self,asked: String,make: impl FnOnce() -> Result<T,KernelError>)
        -> Result<std::sync::Arc<T>,KernelError> {
        let held = || self.rolls.0.lock().unwrap_or_else(|e| e.into_inner());
        let found = held().iter().find(|(k,_)| *k == asked).map(|(_,kept)| kept.clone());
        if let Some(Ok(kept)) = found.map(|k| k.downcast::<T>()) { return Ok(kept) }
        let made = std::sync::Arc::new(crate::util::warm::fresh(make)?);
        held().push((asked,made.clone()));
        Ok(made)
    }
    /// This boundary on its nets (`fit::on_nets`), `read` the first time it is asked: `None` where
    /// it is this one.
    pub(crate) fn on_nets_kept(&self,read: impl FnOnce() -> Option<Brep>) -> Option<&Brep> {
        self.nets.get_or_init(|| crate::util::warm::fresh(read).map(Box::new)).as_deref()
    }
    /// Update each face's origin in place without altering topology or geometry.
    pub fn rename_faces(&mut self,mut f: impl FnMut(FaceId,&mut FaceOrigin)) {
        // (its box is what it was: no point of it moves)
        let boxed = self.boxed.take();
        self.unshare();
        self.boxed = boxed;
        for (i,face) in self.faces.iter_mut().enumerate() { f(FaceId::new(i),&mut face.name); }
    }
    /// A boundary holding only the faces listed in `faces` (in that order), compacted to the edges
    /// and vertices they use.
    pub fn sub(&self,faces: &[FaceId]) -> Brep {
        let mut used = vec![false;self.edges.len()];
        for c in faces.iter().flat_map(|&f| self.faces[f.index()].loops.iter().flatten()) { used[c.edge.index()] = true; }
        let mut held = vec![false;self.vertices.len()];
        for (e,_) in self.edges.iter().zip(&used).filter(|x| *x.1) { for v in e.v { held[v.index()] = true; } }
        let at = |kept: &[bool]| -> Vec<u32> { let mut k = 0; kept.iter().map(|&x| if x { k += 1; k-1 } else { u32::MAX }).collect() };
        let (edge_at,vertex_at) = (at(&used),at(&held));
        let vertices = self.vertices.iter().zip(&held).filter(|x| *x.1).map(|(v,_)| *v).collect();
        let edges = self.edges.iter().zip(&used).filter(|x| *x.1).map(|(e,_)| Edge {v:e.v.map(|v| VertexId(vertex_at[v.index()])),..e.clone()}).collect();
        let kept_faces = faces.iter().map(|&f| {
            let mut f = self.faces[f.index()].clone();
            for c in f.loops.iter_mut().flatten() { c.edge = EdgeId(edge_at[c.edge.index()]); }
            f
        }).collect();
        let history = if self.history.len() == self.faces.len() {
            faces.iter().map(|&f| self.history[f.index()].clone()).collect()
        } else { Vec::new() };
        Brep {vertices,edges,faces:kept_faces,given:Vec::new(),shells:Vec::new(),lumps:Vec::new(),history,uses:std::sync::OnceLock::new(),nets:Default::default(),rolls:Rolls::default(),boxed:Some(Default::default())}
    }
    /// A boundary holding only the faces matching `keep`, compacted to the edges and vertices they
    /// use (keeping any known meetings).
    pub fn filter_faces(&self,mut keep: impl FnMut(FaceId,&Face) -> bool) -> Brep {
        let indices: Vec<FaceId> = self.faces.iter().enumerate()
            .filter(|&(i,f)| keep(FaceId::new(i),f)).map(|(i,_)| FaceId::new(i)).collect();
        let mut out = self.sub(&indices);
        out.given = self.given.clone();
        out
    }
    /// The faces of `self` and of `other` as one B-rep, sharing nothing (two sheets to split by at once).
    pub fn joined(&self,other: &Brep) -> Brep {
        let mut ed = self.clone().edit();
        ed.join(other);
        ed.finish()
    }
    /// Each edge's uses across the boundary's faces, cached on first read and dropped when edited.
    pub fn uses(&self) -> &[Vec<EdgeUse>] {
        self.uses.get_or_init(|| {
            let mut uses = vec![Vec::new();self.edges.len()];
            for (fi,f) in self.faces.iter().enumerate() {
                for (li,l) in f.loops.iter().enumerate() {
                    for (ci,c) in l.iter().enumerate() { uses[c.edge.index()].push(EdgeUse {face:FaceId::new(fi),lp:li,at:ci}); }
                }
            }
            uses
        })
    }
    /// The uses of edge `e` across the boundary's faces.
    pub fn edge_uses(&self,e: EdgeId) -> &[EdgeUse] { &self.uses()[e.index()] }
    /// Each edge's uses counted `(along, against)`, read off the kept adjacency (`uses`): what
    /// `check` and certification judge closure by, as `Editor` keeps them while it edits.
    pub(crate) fn use_counts(&self) -> Vec<(usize,usize)> {
        self.uses().iter().map(|us| us.iter().fold((0,0),|(a,b),u| {
            if self.faces[u.face.index()].loops[u.lp][u.at].reversed { (a,b+1) } else { (a+1,b) }
        })).collect()
    }
    /// Whether every face has a loop and every edge is used as a closed manifold's are (a curve's
    /// once each way, a degenerate edge once), by `use_counts`.
    pub(crate) fn closed(&self) -> bool {
        self.faces.iter().all(|f| !f.loops.is_empty() && f.loops.iter().all(|l| !l.is_empty()))
            && self.edges.iter().zip(self.use_counts()).all(|(e,u)| match e.curve {
                EdgeCurve::Degenerate => u.0+u.1 == 1,
                EdgeCurve::Curve(_) => u == (1,1),
            })
    }
    /// The first and last point of a use of an edge, in the use's direction.
    pub(crate) fn ends(&self,c: &Coedge) -> [VertexId;2] {
        let e = &self.edges[c.edge.index()];
        if c.reversed { [e.v[1],e.v[0]] } else { e.v }
    }
    /// The parameters at the start and end of a use, in its direction.
    pub fn uv_ends(&self,face: &Face,c: &Coedge) -> [Uv;2] {
        let e = &self.edges[c.edge.index()];
        let ends = [c.pcurve.at(e.t[0],e,&face.surface,&self.vertices),c.pcurve.at(e.t[1],e,&face.surface,&self.vertices)];
        if c.reversed { [ends[1],ends[0]] } else { ends }
    }
    /// The parameters of one end of a use, in the use's direction: its first (`last` false) or its last.
    fn uv_end(&self,face: &Face,c: &Coedge,last: bool) -> Uv {
        let e = &self.edges[c.edge.index()];
        c.pcurve.at(e.t[(last != c.reversed) as usize],e,&face.surface,&self.vertices)
    }
    /// Attach verified shells and lumps in place without dropping cached adjacency (crate-internal;
    /// callers outside the crate use [`Editor::set_shells`]).
    pub(crate) fn set_certified_shells(&mut self,shells: Vec<Shell>,lumps: Vec<Lump>) {
        // (its box is what it was: no point of it moves)
        let boxed = self.boxed.take();
        self.unshare();
        self.boxed = boxed;
        // (what the kernel computed: one that does not hold is left uncertified, never recorded)
        if shell::verify_shells(self,&shells,&lumps).is_err() { debug_assert!(false,"shells computed inconsistently"); return }
        self.shells = shells;
        self.lumps = lumps;
    }
    /// Close loops passing through surface poles (internal; callers use [`Editor::close_poles`]).
    /// Returns true if any non-poleless face was visited and may have changed.
    pub(super) fn close_poles_inner(&mut self) -> bool {
        self.unshare();
        let mut touched = false;
        for fi in 0..self.faces.len() {
            if poleless(&self.faces[fi].surface) { continue }
            touched = true;
            for li in 0..self.faces[fi].loops.len() {
                // (the loop grows where an edge is laid, which the next corner then passes by)
                let mut k = 0;
                while k < self.faces[fi].loops[li].len() {
                    self.close_pole_after(fi,li,k);
                    k += 1;
                }
            }
        }
        if touched { self.invalidate_uses(); }
        touched
    }

    /// `close_poles` at the corner after use `k` of face `fi`'s loop `li`.
    fn close_pole_after(&mut self,fi: usize,li: usize,k: usize) {
        let l = &self.faces[fi].loops[li];
        let n = l.len();
        let degenerate = |c: &Coedge| matches!(self.edges[c.edge.index()].curve,EdgeCurve::Degenerate);
        if degenerate(&l[k]) { return }
        // the use leaving the pole, past the pole edge already there, if one is
        let pole = degenerate(&l[(k+1)%n]).then_some((k+1)%n);
        let j = (k+1+pole.is_some() as usize)%n;
        // (a loop of one use leaves the pole it arrives at: a meeting from a cone's apex round to
        // it, the cone lying on a torus with its apex on the torus's top circle, the piece inside
        // it bounded by that one edge and the apex's stretch between its two ends)
        let alone = n == 1;
        if (j == k && !alone) || degenerate(&l[j]) { return }
        let (c,next) = (l[k].clone(),l[j].clone());
        let v = self.ends(&c)[1];
        let f = &self.faces[fi];
        let vertex = self.vertices[v.index()];
        // (at it within its vertex's tolerance or its edges', `near_pole`: a turn's pole and a leg's
        // rim crossing the axis 2e-8 from it, merged, the rim's end read 2e-8 off the axis, its
        // loop was closed there by no pole edge)
        // (an edge's tolerance no farther than this end of it stands off the vertex: a cut let a tenth out
        // at its other end, where a file's edge stood so, passed 0.027 beside a ball's pole and was
        // closed as though through it, #993)
        let standing = |c: &Coedge,at_end: bool| {
            let e = &self.edges[c.edge.index()];
            let end = (at_end != c.reversed) as usize;
            let EdgeCurve::Curve(curve) = &e.curve else { return e.tol };
            e.tol.min(distance(curve.point(e.t[end]),vertex.p).max(distance(f.surface.point(self.uv_end(f,c,at_end)),vertex.p)))
        };
        let reach = vertex.tol.max(standing(&c,true)).max(standing(&next,false));
        // (how far half a turn of the collapsed parameter moves a point there: `near_pole`'s reach,
        // within which two ends on the pole are one place)
        let within = (1e-9*(1.+norm(vertex.p))).max(std::f64::consts::PI*reach);
        let a = self.uv_end(f,&c,true);
        let Some(along) = near_pole(&f.surface,a,reach) else { return };
        let b = self.uv_end(f,&next,false);
        // each use's end there: an inverse's at the value it arrives along, any other's its own
        let arriving = |c: &Coedge,at_end: bool| -> Option<(Pcurve,Uv)> {
            let e = &self.edges[c.edge.index()];
            let (EdgeCurve::Curve(curve),Pcurve::Inverse {a:from,b:to}) = (&e.curve,&c.pcurve) else { return None };
            // the end of the edge at the pole (0 its first, 1 its last), and the way along the edge
            // from it into the face, a step out along which the value it arrives along is read
            let end = (at_end != c.reversed) as usize;
            let into = if end == 0 { 1. } else { -1. };
            // beside the use's own value a little way in, on its branch of the periods
            let inner = c.pcurve.at(e.t[end]+into*1e-3*(e.t[1]-e.t[0]),e,&f.surface,&self.vertices);
            // (from the curve's own end, which a vertex read from a file need not be: a step
            // out from a vertex on the far side of the pole reads the meridian opposite, #993)
            // The value the use's own feet tend to, which its pcurve reads up to its end: their
            // limit extrapolated from three steps in, `x(h) = x₀ + a h + b h²`. The tangent's
            // value (#797) where the two agree to a millionth, exact to the bit on a solid built
            // here; the feet's at a cusp (a horn torus's middle, a net's row collapsed with its
            // neighbour, every curve arriving along one line, its tangent saying nothing of the
            // value); and where a file's curve stands off its face near the pole within its
            // tolerance (its tangent not the surface's, its foot a step along it reading the pole's
            // far side as soon as the near), neither, the tangent's having left the use leaping
            // along the pole at its end
            let x = |h: f64| c.pcurve.at(e.t[end]+into*h*(e.t[1]-e.t[0]),e,&f.surface,&self.vertices)[along];
            let feet = { let (x1,x2,x4) = (x(1e-3),x(5e-4),x(2.5e-4)); (8.*x4-6.*x2+x1)/3. };
            let tangent = if cusp(&f.surface,a,along) { None }
                else { leaving_pole(&f.surface,curve.point(e.t[end]),scale(curve.tangent(e.t[end]),into),inner,along) };
            let limit = match tangent {
                Some(t) if (t-feet).abs() <= 1e-6 => t,
                None => feet,
                // (neither to be trusted — a file's curve standing off its face near the pole,
                // its feet swinging round it within the gap — its foot a hundredth of its span
                // in, where the gap is small beside the pole's distance on the files read)
                Some(_) => x(1e-2),
            };
            if !limit.is_finite() { return None }
            let mut ends = [*from,*to];
            // (an end already there, to a hair, is kept as it was)
            if (ends[end][along]-limit).abs() <= 1e-9 { return None }
            ends[end][along] = limit;
            let pcurve = Pcurve::Inverse {a:ends[0],b:ends[1]};
            let uv = pcurve.at(e.t[end],e,&f.surface,&self.vertices);
            Some((pcurve,uv))
        };
        let into = arriving(&c,true);
        // (one use alone: its far end read from its pcurve with its near end already set there, the
        // one written last carrying both)
        let next = match &into { Some((p,_)) if alone => Coedge {pcurve:p.clone(),..next},_ => next };
        let from = arriving(&next,false);
        let a = into.as_ref().map_or(a,|x| x.1);
        let b = from.as_ref().map_or(b,|x| x.1);
        let gap = (b[along]-a[along]).abs();
        // the two ends one place on the pole: nothing to lay
        let apart = gap > 1e-9 && distance(f.surface.point(a),f.surface.point(b)) <= within;
        let old = pole.map(|at| self.uv_ends(f,&self.faces[fi].loops[li][at]));
        if let Some((p,_)) = into { self.faces[fi].loops[li][k].pcurve = p; }
        if let Some((p,_)) = from { self.faces[fi].loops[li][j].pcurve = p; }
        if let (Some(at),Some([p,q])) = (pole,old) {
            // the pole edge there runs from the one's end to the other's start (where it does
            // already, it is left as it was)
            let moved = |x: Uv,y: Uv| (x[0]-y[0]).abs().max((x[1]-y[1]).abs()) > 1e-12;
            if !moved(p,a) && !moved(q,b) { return }
            let e = self.faces[fi].loops[li][at].edge.index();
            self.edges[e].t = [0.,gap.max(1e-12)];
            let co = &mut self.faces[fi].loops[li][at];
            co.reversed = false;
            co.pcurve = Pcurve::Line {a,b};
            self.measure_pole(fi,li,at);
        } else if apart {
            self.edges.push(Edge {curve:EdgeCurve::Degenerate,t:[0.,gap],v:[v,v],tol:0.});
            let e = EdgeId::new(self.edges.len()-1);
            self.faces[fi].loops[li].insert(k+1,Coedge {edge:e,reversed:false,pcurve:Pcurve::Line {a,b}});
            self.measure_pole(fi,li,k+1);
        }
    }

    /// The pole edge at `at` of face `fi`'s loop `li`, laid or moved along its pole, off its vertex as
    /// measured (`standing`): a file's sheet collapses there only to its own tolerance (#993).
    fn measure_pole(&mut self,fi: usize,li: usize,at: usize) {
        let use_ = self.faces[fi].loops[li][at].clone();
        let gap = self.standing(FaceId::new(fi),&use_);
        let e = &mut self.edges[use_.edge.index()];
        e.tol = e.tol.max(gap);
    }
    /// Where a placement by `m` puts it: moved, or reflected where `m` reflects (`Rigid::reflects`).
    pub fn placed(&self,m: &Rigid) -> Result<Brep,KernelError> {
        if m.reflects() { self.reflected(m) } else { Ok(self.moved(m)) }
    }
    /// Every geometric position moved by `m`.
    pub fn moved(&self,m: &Rigid) -> Brep {
        let mut b = self.apart();
        for v in &mut b.vertices { v.p = m.point(v.p); }
        for e in &mut b.edges { if let EdgeCurve::Curve(c) = &mut e.curve { *c = c.moved(m); } }
        for f in &mut b.faces { f.surface = f.surface.moved(m); }
        // (what is known of its surfaces' meetings moved with them)
        for g in &mut b.given {
            g.surfaces = g.surfaces.clone().map(|s| s.moved(m));
            for c in &mut g.curves { *c = c.moved(m); }
            for p in &mut g.touches { *p = m.point(*p); }
        }
        b
    }
    /// **Every geometric position reflected by the improper motion `m`** (#578): what a mirrored
    /// instance's solid is, its body's own B-rep moved. Each face's surface is reflected and placed
    /// right-handed again (`Surface::reflected`); a reflection turns which way a loop walks about
    /// the material, so every loop is walked the other way round, and the sense a face's
    /// material normal has against its surface's `S_u × S_v` — which the reflection turns, and a
    /// surface of revolution's `u` running the other way turns back — follows, its pcurves'
    /// `u` negated where it runs so. Every edge is still used once each way.
    pub fn reflected(&self,m: &Rigid) -> Result<Brep,KernelError> {
        let mut b = self.apart();
        for v in &mut b.vertices { v.p = m.point(v.p); }
        for e in &mut b.edges { if let EdgeCurve::Curve(c) = &mut e.curve { *c = c.reflected(m)?; } }
        for f in &mut b.faces {
            let (surface,flip) = f.surface.reflected(m)?;
            f.surface = surface;
            f.reversed = f.reversed == flip;
            for l in &mut f.loops {
                let mut walked = reverse_loop(std::mem::take(l));
                if flip {
                    for c in &mut walked { c.pcurve = c.pcurve.u_negated(); }
                }
                *l = walked;
            }
        }
        for g in &mut b.given {
            g.surfaces = [g.surfaces[0].reflected(m)?.0,g.surfaces[1].reflected(m)?.0];
            for c in &mut g.curves { *c = c.reflected(m)?; }
            for p in &mut g.touches { *p = m.point(*p); }
        }
        Ok(b)
    }
    /// A box about every point of the boundary, never smaller than it and exact where its geometry
    /// is analytic: its vertices, each edge's `Curve::bounds`, and where a face may bulge past its
    /// edges, its surface's `bounds_over` the parameters its loops reach. What a `through:` cutter
    /// spans and a tool is culled by, so a sample between a curve's extremes is never its edge.
    /// Read once (`boxed`): its size is asked by every Boolean, round and check it goes through.
    pub fn bounds(&self) -> Box3 {
        let read = || {
            let mut b = self.edge_bounds();
            let faces = crate::util::par::over(MANY,&self.faces,|f| if f.loops.is_empty() { EMPTY } else { f.surface.bounds_over(|| self.parameters(f,Margin::Step)) });
            for f in faces { widen(&mut b,f); }
            b
        };
        match &self.boxed { Some(b) => *b.get_or_init(read),None => read() }
    }
    /// A box about the boundary's vertices and edges (`bounds` less what a face's surface bulges
    /// past them): read in a pass over the edges' own curves, never a surface inverted — what a
    /// scale is picked by (how fine to mesh), where `bounds`' every point is not wanted and a
    /// read file of thousands of faces would pay seconds for it. Empty where there is no vertex.
    pub fn edge_bounds(&self) -> Box3 {
        let mut b = EMPTY;
        for v in &self.vertices { include(&mut b,v.p); }
        for e in &self.edges { if let EdgeCurve::Curve(c) = &e.curve { widen(&mut b,c.bounds(e.t)); } }
        b
    }
    /// **A box about every point of one face**, never smaller than it (`bounds`, face by face): its
    /// edges' `Curve::bounds` grown by their tolerances, and where it may bulge past them its
    /// surface's `bounds_over` the parameters its loops reach — so a face wound round an axis many
    /// times, a thread's flank, is boxed whole, where samples a turn apart along its edges miss its
    /// sides (a ray from inside a thread read no crossing of a flank whose box stood short of it).
    pub(crate) fn face_bounds(&self,f: &Face) -> Box3 {
        let mut b = EMPTY;
        for c in f.loops.iter().flatten() {
            let e = &self.edges[c.edge.index()];
            for v in e.v { include(&mut b,self.vertices[v.index()].p); }
            if let EdgeCurve::Curve(cv) = &e.curve {
                let (lo,hi) = cv.bounds(e.t);
                widen(&mut b,(lo.map(|x| x-e.tol),hi.map(|x| x+e.tol)));
            }
        }
        if !f.loops.is_empty() { widen(&mut b,f.surface.bounds_over(|| self.parameters(f,Margin::Step))); }
        b
    }
    /// **The parameters a face's loops (one or more) reach** (#63): the one reading of them, at 17
    /// points along each use, widened by `margin` for what a pcurve reaches between two of them.
    pub(crate) fn parameters(&self,f: &Face,margin: Margin) -> [[f64;2];2] {
        const N: usize = 16;
        let (mut lo,mut hi,mut step) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2],[0f64;2]);
        for c in f.loops.iter().flatten() {
            let e = &self.edges[c.edge.index()];
            let mut last: Option<Uv> = None;
            for j in 0..=N {
                let uv = c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/N as f64,e,&f.surface,&self.vertices);
                for k in 0..2 {
                    lo[k] = lo[k].min(uv[k]); hi[k] = hi[k].max(uv[k]);
                    if let Some(l) = last { step[k] = step[k].max((uv[k]-l[k]).abs()); }
                }
                last = Some(uv);
            }
        }
        match margin {
            Margin::None => {}
            Margin::Step => for k in 0..2 { lo[k] -= step[k]; hi[k] += step[k]; },
            Margin::Whole => return holding(&f.surface,[[lo[0],hi[0]],[lo[1],hi[1]]]),
        }
        [[lo[0],hi[0]],[lo[1],hi[1]]]
    }
    /// The diagonal of `bounds`, the scale tolerances are taken against.
    pub fn size(&self) -> f64 {
        let (lo,hi) = self.bounds();
        if lo[0].is_finite() { norm(sub(hi,lo)) } else { 0. }
    }

    /// Everything the representation promises, checked, to `tol` (a length) or an edge's own
    /// measured tolerance where that is larger: every loop closed
    /// in space and in its face's parameters; every edge's ends on its curve; every use's pcurve
    /// on its surface along the edge; every face's loops turning the way its sense says; every
    /// non-degenerate edge used twice, once each way, and every degenerate one once. An edge used
    /// as often each way, more than once, is a `Kind::NotManifold` refusal (`NOT_MANIFOLD` opens
    /// what it says); one used more often one way, or never, is `Kind::Open` (`OPEN`).
    pub fn check(&self,tol: f64) -> Result<(),super::KernelError> { self.check_settled(tol,&[]) }

    /// The same boundary less every edge no face uses and every vertex no edge does, the rest
    /// numbered again in order: what faces glued away inside a solid leave (`boolean::glued`
    /// keeps every edge, and one whose faces all went bounds nothing).
    pub fn compacted(mut self) -> Brep {
        // the items `used` marks, and where each old one went
        fn kept<T>(items: Vec<T>,used: &[bool]) -> (Vec<T>,Vec<u32>) {
            let mut at = vec![u32::MAX;items.len()];
            let kept = items.into_iter().enumerate().filter(|(i,_)| used[*i]).enumerate()
                .map(|(k,(i,x))| { at[i] = k as u32; x }).collect();
            (kept,at)
        }
        let mut used = vec![false;self.edges.len()];
        for c in self.faces.iter().flat_map(|f| f.loops.iter().flatten()) { used[c.edge.index()] = true; }
        let (edges,edge_at) = kept(std::mem::take(&mut self.edges),&used);
        let mut held = vec![false;self.vertices.len()];
        for e in &edges { for v in e.v { held[v.index()] = true; } }
        let (vertices,vertex_at) = kept(std::mem::take(&mut self.vertices),&held);
        let edges = edges.into_iter().map(|e| Edge {v:e.v.map(|v| VertexId(vertex_at[v.index()])),..e}).collect();
        for c in self.faces.iter_mut().flat_map(|f| f.loops.iter_mut().flatten()) { c.edge = EdgeId(edge_at[c.edge.index()]); }
        Brep {vertices,edges,faces:self.faces,given:self.given,shells:self.shells,lumps:self.lumps,history:self.history,uses:std::sync::OnceLock::new(),nets:Default::default(),rolls:Rolls::default(),boxed:Some(Default::default())}
    }

    /// **Every place `check` would refuse at `tol` by its measures, and by how much** (#942): each
    /// vertex off an edge's curve (`vertex_off`), each corner where a loop's two pcurves part
    /// (`corner_apart`), and each pcurve off its edge (`pcurve_readings`, the most of its readings) —
    /// read to the end, not the first; each `(what, the measure, the tolerance it is held to)`. What
    /// the edges' and vertices' own tolerances allow is said beside it, as `check` allows it.
    pub fn misfits(&self,tol: f64) -> Vec<(String,f64,f64)> {
        let mut out = Vec::new();
        for (i,e) in self.edges.iter().enumerate() {
            for k in 0..2 {
                let Some((d,held)) = self.vertex_off(e,k,tol) else { continue };
                if d > held { out.push((format!("edge {i} ({}): its {} vertex {:?} off its curve",e.curve.kind(),["first","last"][k],
                    self.vertices[e.v[k].index()].p),d,held)) }
            }
        }
        for (fi,f) in self.faces.iter().enumerate() {
            for l in &f.loops {
                for (k,c) in l.iter().enumerate() {
                    let next = &l[(k+1)%l.len()];
                    let (_,d,corner,parted) = self.corner_apart(f,c,next,tol);
                    if parted { out.push((format!("face {fi} ({}): its loop parts between edges {} and {} at {:?}",f.surface.kind(),c.edge,next.edge,
                        self.vertices[self.ends(c)[1].index()].p),d,corner)) }
                    let e = &self.edges[c.edge.index()];
                    let most = self.pcurve_readings(f,c).map(|(_,on,of)| distance(on,of)).fold(0f64,f64::max);
                    if most > tol.max(e.tol) { out.push((format!("face {fi} ({}): edge {} ({})'s pcurve off it",f.surface.kind(),c.edge,e.curve.kind()),most,tol.max(e.tol))) }
                }
            }
        }
        out
    }

    /// **Edge `e`'s vertex at its end `k` off its curve** (`check`'s measure): how far, and the
    /// most it may be at `tol` — the edge's and the vertex's own tolerances allowing more, each a gap
    /// as measured, read again here (`regap`: a solid moved has its coordinates rounded again). None
    /// for a degenerate edge.
    fn vertex_off(&self,e: &Edge,k: usize,tol: f64) -> Option<(f64,f64)> {
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        let v = &self.vertices[e.v[k].index()];
        Some((distance(c.point(e.t[k]),v.p),tol.max(regap(e.tol.max(v.tol),v.p))))
    }

    /// **Where use `c` of a loop of face `f` meets the next, `next`** (`check`'s measure): the two
    /// pcurves' ends there, how far apart they put the corner in space, the most that may be at
    /// `tol`, and whether they part — farther apart than that, or on another branch of the
    /// surface's periods. Each pcurve's end stands within twice its edge's tolerance of the vertex
    /// (its image to the curve, the curve's end to the vertex), so two ends within twice the sum (or
    /// twice the vertex's own, the farthest a point merged into it stood).
    fn corner_apart(&self,f: &Face,c: &Coedge,next: &Coedge,tol: f64) -> ([Uv;2],f64,f64,bool) {
        let (a,b) = (self.uv_ends(f,c)[1],self.uv_ends(f,next)[0]);
        let at = self.vertices[self.ends(c)[1].index()].tol;
        let corner = tol.max(2.*(self.edges[c.edge.index()].tol+self.edges[next.edge.index()].tol)).max(2.*at);
        let d = distance(f.surface.point(a),f.surface.point(b));
        // on the same branch: within a thousandth in parameters, or within what the corner's
        // tolerance spans there where that is more (a file's edges standing their tolerance off
        // their faces, #993)
        let spans = { let (_,su,sv) = f.surface.d1(a); let least = norm(su).min(norm(sv)); if least > 0. { 2.*corner/least } else { 0. } };
        ([a,b],d,corner,d > corner || (a[0]-b[0]).abs().max((a[1]-b[1]).abs()) > spans.max(1e-3))
    }

    /// **Use `c` of face `f` read against its edge** (`check`'s measure): each place as a share of the
    /// edge, with the pcurve's point there and the edge's. First the edge's eighths — a line on a
    /// plane, straight in its parameters, at its ends alone, where it is off it most — and then,
    /// where those are not enough to refuse it, the marks of its curve and of its pcurve's
    /// (`Curve::marks`): two splines through the same places agree at every even step and part
    /// between them, 3.1e-5 off at a tolerance of 4.2e-8 where a mill's two cutters met (#993). A
    /// meeting as traced is corrected onto both its surfaces wherever it is asked, and has none.
    fn pcurve_readings<'b>(&'b self,f: &'b Face,c: &'b Coedge) -> impl Iterator<Item = (f64,V,V)>+'b {
        let e = &self.edges[c.edge.index()];
        let flat = matches!((&f.surface,&e.curve),(Surface::Plane(_),EdgeCurve::Curve(Curve::Line {..})))
            && c.pcurve.straight(e,&f.surface);
        let read = move |s: f64| { let t = e.t[0]+(e.t[1]-e.t[0])*s;
            (s,f.surface.point(c.pcurve.at(t,e,&f.surface,&self.vertices)),e.point(t,&self.vertices)) };
        let marks = move || -> Vec<f64> {
            if flat { return Vec::new() }
            let mut ts = Vec::new();
            if let EdgeCurve::Curve(k) = &e.curve { if !matches!(k,Curve::Traced(_)) { ts.extend(k.marks(e.t)) } }
            if let Pcurve::Curve(k) = &c.pcurve { ts.extend(k.marks(e.t)) }
            ts.into_iter().map(|(t,_)| (t-e.t[0])/(e.t[1]-e.t[0])).collect()
        };
        (0..=8).filter(move |&j| !flat || j%8 == 0).map(|j| j as f64/8.)
            .chain(std::iter::once(()).flat_map(move |()| marks())).map(read)
    }

    /// **A fold of its sheet inside face `f`**, farther from the face's edges than they are held to:
    /// where, in its parameters, and how far from the edge it was sought from. A face lies on one
    /// leaf of its sheet, so its region in the sheet's parameters holds no place where the sheet
    /// turns back on itself. An edge laid on the wrong one of two leaves that cross there is on the
    /// surface and joins its neighbours, and its loop turns the right way; two folds lie between the
    /// leaves, so neither the sheet's normal at the edge nor the way into the face tells them apart,
    /// and only the region is wrong, by the tongue between them (#880: a torus's sweep read 0.054
    /// for 0.696). So the sheet's normal is read from the middle of each edge into the region, at
    /// steps doubled from a millionth of the face's box: a tongue however small beside its face
    /// stands from the edge that let it in at its own size, its folds nearer and farther than one of
    /// the steps. Two normals facing apart are halved between until they stand opposite, which a
    /// fold's do and a bend's or a crease's do not.
    fn folded_within(&self,f: &Face,tol: f64) -> Option<(Uv,f64)> {
        let folds = |s: &Surface| matches!(s,Surface::BSpline(..) | Surface::Offset(..) | Surface::Defined(..) | Surface::Tube(..));
        if !folds(&f.surface) && !matches!(&f.surface,Surface::Affine(m) if folds(&m.of)) { return None }
        // each use's places in its loop's order, `n` steps to a use
        let walked = |n: usize| -> Vec<Vec<(Uv,V)>> {
            f.loops.iter().map(|l| l.iter().flat_map(|c| {
                let e = &self.edges[c.edge.index()];
                (0..n).map(move |j| { let k = if c.reversed { n-j } else { j };
                    let t = e.t[0]+(e.t[1]-e.t[0])*k as f64/n as f64;
                    (c.pcurve.at(t,e,&f.surface,&self.vertices),e.point(t,&self.vertices)) })
            }).collect()).collect()
        };
        let holds = |loops: &[Vec<(Uv,V)>],p: Uv| loops.iter().fold(false,|within,l| (0..l.len()).fold(within,|within,i| {
            let (a,b) = (l[i].0,l[(i+1)%l.len()].0);
            within != ((a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0]+(p[1]-a[1])/(b[1]-a[1])*(b[0]-a[0]))
        }));
        let coarse = walked(8);
        let side = [0,1].map(|k| { let (lo,hi) = coarse.iter().flatten().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),p| (l.min(p.0[k]),h.max(p.0[k]))); hi-lo });
        if !(side[0] > 0. && side[1] > 0.) { return None }
        let turn = if f.reversed { -1. } else { 1. };
        for (li,l) in f.loops.iter().enumerate() { for i in 0..l.len() {
            let at = |j: usize| coarse[li][8*i+j];
            let (o,from) = at(4);
            let along = [0,1].map(|k| (at(5).0[k]-at(3).0[k])/side[k]);
            let len = along[0].hypot(along[1]);
            if !(len > 0.) { continue }
            let into = [-turn*along[1]/len*side[0],turn*along[0]/len*side[1]];
            let place = |h: f64| [o[0]+h*into[0],o[1]+h*into[1]];
            let mut last: Option<(f64,V)> = None;
            for k in 0..=20 {
                let h = 0.5f64.powi(20-k);
                if !holds(&coarse,place(h)) { break }
                let Some(n) = f.surface.normal(place(h)) else { continue };
                if let Some((mut a,mut na)) = last { if dot(na,n) < 0. {
                    let (mut b,mut nb) = (h,n);
                    for _ in 0..48 {
                        let m = 0.5*(a+b);
                        let Some(nm) = f.surface.normal(place(m)) else { break };
                        if dot(na,nm) >= dot(nb,nm) { a = m; na = nm } else { b = m; nb = nm }
                    }
                    let (p,x) = (place(a),f.surface.point(place(a)));
                    // (its loops read finely, only here: the fold within them, and off every edge
                    // of theirs by more than an edge may stand off the face)
                    let held = l.iter().map(|c| self.edges[c.edge.index()].tol).fold(tol,f64::max);
                    if dot(na,nb) < -FACING && distance(x,from) > FOLD_CLEAR*held {
                        let fine = walked(64);
                        let near = fine.iter().flat_map(|l| (0..l.len()).map(move |i| crate::util::space::segment_distance(x,l[i].1,l[(i+1)%l.len()].1))).fold(f64::INFINITY,f64::min);
                        if near > FOLD_CLEAR*held && holds(&fine,p) { return Some((p,near)) }
                    }
                } }
                last = Some((h,n));
            }
        } }
        None
    }

    /// **Two edges of face `f` that cross away from their ends** (`check`): which, and where. A face's
    /// boundary is simple, so one edge of it runs along one side of another all the way. A mill's
    /// rim cut from a wheel of its own radius left a face between the wheel's circle and the
    /// cutter's fit to it, which strayed 1e-5 from the circle and crossed it 18 times: each edge on
    /// the plane, each corner closed, the loop turning the right way, and no boundary of anything.
    ///
    /// Each edge is walked by its marks (`Curve::marks`) against its nearest place on every other
    /// whose box it comes to, and the side it stands on carried from mark to mark, turning as the
    /// other turns, a mark nearer than both may stand off the face saying nothing. Where the side changes, the stretch between
    /// is halved down to the change: they cross where the two come together there, in space and at
    /// one place of the sheet's parameters, and not where one passes over the other on another part
    /// of a sheet that comes back beside itself.
    fn crossed_within(&self,f: &Face,tol: f64) -> Option<([EdgeId;2],V)> {
        let uses: Vec<(&Coedge,&Edge,&Curve,Box3)> = f.loops.iter().flatten().filter_map(|c| {
            let e = &self.edges[c.edge.index()];
            let EdgeCurve::Curve(k) = &e.curve else { return None };
            Some((c,e,k,k.bounds(e.t)))
        }).collect();
        let apart = |b: &Box3,p: V| norm(std::array::from_fn(|i| (b.0[i]-p[i]).max(p[i]-b.1[i]).max(0.)));
        for (i,&(c,e,k,box_c)) in uses.iter().enumerate() {
            let mut walked: Option<Vec<(f64,V)>> = None;
            for &(d,g,h,box_d) in uses.iter().enumerate().filter(|&(j,u)| j != i && u.0.edge != c.edge).map(|(_,u)| u) {
                let held = tol.max(e.tol)+tol.max(g.tol);
                // (two straight edges meet once, at a corner of theirs, or run along one another)
                if matches!((k,h),(Curve::Line {..},Curve::Line {..})) { continue }
                if !(0..3).all(|x| box_c.0[x] <= box_d.1[x]+held && box_d.0[x] <= box_c.1[x]+held) { continue }
                let walked = walked.get_or_insert_with(|| {
                    let mut at: Vec<f64> = (0..=8).map(|j| e.t[0]+(e.t[1]-e.t[0])*j as f64/8.).collect();
                    at.extend(k.marks(e.t).into_iter().map(|m| m.0));
                    at.sort_by(f64::total_cmp);
                    at.dedup();
                    at.into_iter().map(|t| (t,k.point(t))).collect()
                });
                // the edge's place `p` against the other: its nearest place there, inside its ends, and
                // the way from it to `p`
                let foot = |p: V| {
                    let (x,gap) = nearest_on(&g.curve,g.t,p,p);
                    let hair = 1e-9*(g.t[1]-g.t[0]);
                    (x > g.t[0]+hair && x < g.t[1]-hair).then(|| (x,sub(p,h.point(x)),gap))
                };
                // the last mark standing clear of the other, on its side of it
                let mut last: Option<(f64,V,V)> = None;
                for (n,&(t,p)) in walked.iter().enumerate() {
                    let step = [n.checked_sub(1),(n+1 < walked.len()).then_some(n+1)].into_iter().flatten()
                        .map(|m| distance(walked[m].1,p)).fold(0.,f64::max);
                    if apart(&box_d,p) > step+held { last = None; continue }
                    let Some((x,way,gap)) = foot(p) else { last = None; continue };
                    let q = h.point(x);
                    // (the side square to the other's way here, as it was to its way before)
                    if let (Some((_,side,_)),Some(along)) = (&mut last,normalised(h.tangent(x))) {
                        *side = sub(*side,scale(along,dot(*side,along)));
                    }
                    if gap <= held { if let Some(l) = &mut last { (l.0,l.2) = (t,q); } continue }
                    if let Some((from,side,stood)) = last { if dot(side,way) < 0. && distance(stood,q) <= CROSSING_STEPS*(distance(k.point(from),p)+gap) {
                        // halved between, the side read against where it was
                        let (mut a,mut b,mut side) = (from,t,side);
                        let mut met = true;
                        for _ in 0..52 {
                            let m = 0.5*(a+b);
                            if !(m > a && m < b) { break }
                            let Some((_,w,_)) = foot(k.point(m)) else { met = false; break };
                            if dot(side,w) < 0. { b = m } else { a = m; if norm(w) > 0. { side = w } }
                        }
                        let p = k.point(b);
                        if let (true,Some((x,_,gap))) = (met,foot(p)) { if gap <= held {
                            let [u,v] = [(c,e,b),(d,g,x)].map(|(c,e,t)| c.pcurve.at(t,e,&f.surface,&self.vertices));
                            let between = f.surface.point([0.5*(u[0]+v[0]),0.5*(u[1]+v[1])]);
                            if distance(between,p) <= 4.*held { return Some(([c.edge,d.edge],p)) }
                        } }
                    } }
                    last = Some((t,way,q));
                }
            }
        }
        None
    }

    /// `check`, each face `settled` marks (one carried whole from a solid checked before, #589)
    /// read for its loops' ends and its edges' uses alone: its geometry is what was checked.
    pub(crate) fn check_settled(&self,tol: f64,settled: &[bool]) -> Result<(),super::KernelError> {
        // (the edges' ends and the faces read on every core, the first refusal in order the check's)
        let off = crate::util::par::over(MANY,&self.edges,|e| [0,1].map(|k| self.vertex_off(e,k,tol)));
        for (i,e) in self.edges.iter().enumerate() {
            if let EdgeCurve::Curve(_) = &e.curve {
                for k in 0..2 {
                    let Some((d,held)) = off[i][k] else { continue };
                    if d > held { return Err(KernelError::failed(format!("edge {i}: its {} vertex is {d:e} off its curve",["first","last"][k]))) }
                }
                if !(e.t[1] > e.t[0]) { return Err(KernelError::failed(format!("edge {i}: its parameters do not increase"))) }
            }
        }
        let faces: Vec<(usize,&Face)> = self.faces.iter().enumerate().collect();
        crate::util::par::over(MANY,&faces,|&(fi,f)| {
            if f.loops.is_empty() { return Err(KernelError::failed(format!("face {fi} ({}) has no loop",f.name))) }
            let settled = settled.get(fi) == Some(&true);
            for (li,l) in f.loops.iter().enumerate() {
                if l.is_empty() { return Err(KernelError::failed(format!("face {fi} ({}): loop {li} is empty",f.name))) }
                for (k,c) in l.iter().enumerate() {
                    let next = &l[(k+1)%l.len()];
                    if self.ends(c)[1] != self.ends(next)[0] {
                        return Err(KernelError::failed(format!("face {fi} ({}): loop {li} breaks after use {k}",f.name)))
                    }
                    if settled { continue }
                    // the same place, reached on the same branch of the surface's periods
                    let ([a,b],_,corner,parted) = self.corner_apart(f,c,next,tol);
                    if parted {
                        if crate::debug() {
                            let at = self.vertices[self.ends(c)[1].index()].tol;
                            let kind = |c: &Coedge| self.edges[c.edge.index()].curve.kind();
                            eprintln!("topo: face {fi} breaks between edge {} ({}, tol {:e}) and edge {} ({}, tol {:e}) at vertex {:?} (tol {at:e}): {:?} and {:?} apart {:e}, corner {corner:e}",
                                c.edge,kind(c),self.edges[c.edge.index()].tol,next.edge,kind(next),self.edges[next.edge.index()].tol,self.vertices[self.ends(c)[1].index()].p,
                                f.surface.point(a),f.surface.point(b),distance(f.surface.point(a),f.surface.point(b)));
                            for x in [c,next] {
                                let e = &self.edges[x.edge.index()];
                                let (what,ends) = match &e.curve {
                                    EdgeCurve::Curve(cv) => (match cv {
                                        super::geom::Curve::Defined(d) if let Some(r) = d.of::<crate::family::Rail>() =>
                                            format!("a rail at u {} of a wall {:p} over {:?}",r.u,std::sync::Arc::as_ptr(&r.sheet),r.sheet.span()),
                                        _ => cv.kind().to_string(),
                                    },[cv.point(e.t[0]),cv.point(e.t[1])]),
                                    EdgeCurve::Degenerate => (String::new(),[[0.;3];2]),
                                };
                                let users: Vec<(usize,String)> = self.faces.iter().enumerate().filter(|(_,g)| g.loops.iter().flatten().any(|y| y.edge == x.edge))
                                    .map(|(gi,g)| (gi,g.name.joined())).collect();
                                eprintln!("topo:   edge {} {what} over {:?}, its ends {:?}, its pcurve {:?}, used by {users:?}",x.edge,e.t,ends,x.pcurve);
                            }
                        }
                        return Err(KernelError::failed(format!("face {fi} ({}): loop {li} breaks in parameters after use {k}: {a:?} to {b:?}",f.name)))
                    }
                    let e = &self.edges[c.edge.index()];
                    // (the edge's tolerance its gap as measured, `standing`, each foot there sought from
                    // the one before: read again here from the line between its ends, `regap`)
                    for (s,on,of) in self.pcurve_readings(f,c) {
                        let d = distance(on,of);
                        if d > tol.max(regap(e.tol,of)) {
                            let kind = e.curve.kind();
                            if crate::debug() {
                                let pk = match &c.pcurve { Pcurve::Line {..} => "line",Pcurve::Inverse {..} => "inverse",Pcurve::Curve(_) => "curve" };
                                eprintln!("topo: face {fi} ({}) edge {} ({kind} over {:?}) its {pk} pcurve ends {:?}: at {s} {on:?} against {of:?}",f.surface.kind(),c.edge,e.t,
                                    self.uv_ends(f,c));
                            }
                            return Err(KernelError::failed(format!("face {fi} ({}): edge {}'s pcurve is {d:e} off it, at {s} of its {kind}",f.name,c.edge)))
                        }
                    }
                }
                if settled { continue }
                if let Some(area) = self.turned(FaceId::new(fi),li,tol) {
                    return Err(KernelError::failed(format!("face {fi} ({}): loop {li} turns the wrong way ({area:e} in its parameters)",f.name)))
                }
            }
            if !settled { if let Some((at,off)) = self.folded_within(f,tol) {
                return Err(KernelError::failed(format!("face {fi} ({}): its sheet folds back inside it, at {at:?} in its parameters, {off:e} from its edges",f.name)))
            } }
            if !settled { if let Some(([a,b],p)) = self.crossed_within(f,tol) {
                return Err(KernelError::failed(format!("face {fi} ({}): its edges {a} and {b} cross near {:?}",f.name,p.map(|x| (x*1e4).round()/1e4))))
            } }
            Ok(())
        }).into_iter().collect::<Result<(),_>>()?;
        // (the uses counted off the kept adjacency, as an editor keeps them)
        let uses = self.use_counts();
        for (i,(e,u)) in self.edges.iter().zip(&uses).enumerate() {
            match e.curve {
                EdgeCurve::Degenerate => if u.0+u.1 != 1 { return Err(KernelError::failed(format!("degenerate edge {i} used {} times",u.0+u.1))) },
                EdgeCurve::Curve(_) => if *u != (1,1) {
                    let (kind,says) = if u.0 == u.1 && u.0 > 1 { (super::Kind::NotManifold,NOT_MANIFOLD) } else { (super::Kind::Open,OPEN) };
                    if super::debug() {
                        for (fi,f) in self.faces.iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|c| c.edge.index() == i)) {
                            eprintln!("check: edge {i} used by face {fi} ({}, {}, reversed {}), its edges {:?}, this one {}",f.name,f.surface.kind(),f.reversed,
                                f.loops.iter().flatten().map(|c| c.edge).collect::<Vec<_>>(),
                                f.loops.iter().flatten().find(|c| c.edge.index() == i).map_or(String::new(),|c| format!("reversed {}, from {:?} to {:?}",c.reversed,
                                    c.pcurve.at(self.edges[i].t[0],&self.edges[i],&f.surface,&self.vertices),c.pcurve.at(self.edges[i].t[1],&self.edges[i],&f.surface,&self.vertices))));
                        }
                        let m = e.point(0.5*(e.t[0]+e.t[1]),&self.vertices);
                        let ends = e.v.map(|v| self.vertices[v.index()].p);
                        eprintln!("check: edge {i} from {:?} to {:?}",ends[0],ends[1]);
                        for (j,g) in self.edges.iter().enumerate().filter(|&(j,_)| j != i) {
                            let EdgeCurve::Curve(c) = &g.curve else { continue };
                            let (_,d) = nearest_on(&g.curve,g.t,self.vertices[g.v[0].index()].p,m);
                            if d > 1e-4 { continue }
                            let users: Vec<String> = self.faces.iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|c| c.edge.index() == j))
                                .map(|(fi,f)| format!("{fi} ({})",f.name)).collect();
                            eprintln!("check:   edge {j} ({}) passes {d:e} from its middle, from {:?} to {:?}, used by {users:?}",c.kind(),
                                self.vertices[g.v[0].index()].p,self.vertices[g.v[1].index()].p);
                        }
                    }
                    let mid = e.point(0.5*(e.t[0]+e.t[1]),&self.vertices);
                    return Err(super::KernelError::new(kind,
                        format!("{says}edge {i} ({}) near {:?} used {} times along and {} against",
                        if let EdgeCurve::Curve(c) = &e.curve { c.kind() } else { "" },
                        mid.map(|x| (x*1e4).round()/1e4),u.0,u.1))
                        .at(super::Witness::Point(mid)).of(super::About::Edge(i)))
                }
            }
        }
        Ok(())
    }

    /// The boundary of a solid touching itself along lines, each held as two edges on one curve:
    /// where an edge is used twice each way (two pieces of material meeting along it and nowhere
    /// else near), its four faces sorted round it, each paired with its neighbour across the
    /// material between them — one along, one against — and the second pair given an edge of its
    /// own. Its ends are then pinches (`pinches`). How many edges it split, or `Err` where four
    /// uses pair no way a solid can (faces meeting tangent there, or material on both sides of one).
    pub(crate) fn unpinched(&mut self) -> Result<usize,KernelError> {
        self.unshare();
        let uses = self.uses().to_vec();
        let mut split = 0;
        for e in 0..self.edges.len() {
            if uses[e].len() != 4 { continue }
            let EdgeCurve::Curve(curve) = &self.edges[e].curve else { continue };
            let along = uses[e].iter().filter(|&&u| !self.faces[u.face.index()].loops[u.lp][u.at].reversed).count();
            if along != 2 { continue }
            let t = 0.5*(self.edges[e].t[0]+self.edges[e].t[1]);
            let d = curve.tangent(t);
            let Some(d) = crate::util::space::normalised(d) else { return Err(KernelError::failed(format!("edge {e} has no direction"))) };
            let (a,b) = crate::util::space::across(d);
            // each use's face: the way into it from the edge (left of the use, its material normal
            // up) as an angle about the edge, and whether its material lies on from there
            let mut round: Vec<(f64,bool,usize)> = Vec::new();
            for (k,&u) in uses[e].iter().enumerate() {
                let face = &self.faces[u.face.index()];
                let co = &face.loops[u.lp][u.at];
                let uv = co.pcurve.at(t,&self.edges[e],&face.surface,&self.vertices);
                let Some(n) = face.surface.normal(uv) else { return Err(KernelError::failed(format!("edge {e}: a face with no normal"))) };
                let n = if face.reversed { crate::util::space::scale(n,-1.) } else { n };
                let way = if co.reversed { crate::util::space::scale(d,-1.) } else { d };
                let into = crate::util::space::cross(n,way);
                let angle = dot(into,b).datan2(dot(into,a));
                // turning on about `d` from `into`, the material (against `n`) lies ahead or behind
                let on = dot(crate::util::space::scale(n,-1.),crate::util::space::cross(d,into)) > 0.;
                round.push((angle,on,k));
            }
            round.sort_by(|x,y| x.0.total_cmp(&y.0));
            let gap = (0..4).map(|i| { let g = round[(i+1)%4].0-round[i].0; if i == 3 { g+std::f64::consts::TAU } else { g } })
                .fold(f64::INFINITY,f64::min);
            if gap < 1e-6 { return Err(KernelError::failed(format!("edge {e}: faces meeting tangent along it, used twice each way"))) }
            // the material wedges: from a face whose material lies on to the next, which must have
            // it behind
            let start = (0..4).find(|&i| round[i].1).ok_or_else(|| KernelError::failed(format!("edge {e}: no material beside it")))?;
            let pairs = [[round[start].2,round[(start+1)%4].2],[round[(start+2)%4].2,round[(start+3)%4].2]];
            let alternate = (0..4).all(|i| round[(start+i)%4].1 == (i % 2 == 0));
            let opposed = pairs.iter().all(|&[x,y]| {
                let r = |k: usize| { let u = uses[e][k]; self.faces[u.face.index()].loops[u.lp][u.at].reversed };
                r(x) != r(y)
            });
            if !alternate || !opposed { return Err(KernelError::failed(format!("edge {e}: four uses that pair no way a solid can"))) }
            let twin = self.edges[e].clone();
            self.edges.push(twin);
            let new = EdgeId::new(self.edges.len()-1);
            for k in pairs[1] { let u = uses[e][k]; self.faces[u.face.index()].loops[u.lp][u.at].edge = new; }
            split += 1;
        }
        if split > 0 { self.invalidate_uses(); }
        Ok(split)
    }

    /// Where the solid touches itself along a line (`unpinched`): two edges between the same
    /// vertices along one curve, within `tol` at their middles; each line's ends.
    pub fn self_touching(&self,tol: f64) -> Vec<[V;2]> {
        self.self_touching_edges(tol).into_iter()
            .map(|[e,_]| self.edges[e.index()].v.map(|v| self.vertices[v.index()].p)).collect()
    }

    /// `self_touching`'s lines by their edges: each edge with another between the same vertices
    /// after it whose middle is its own, within `tol` or either edge's tolerance — the first such —
    /// in the edges' order. Two edges one after the other in a loop are a face's two sides, the
    /// face between them however thin (a lune of two edges, as real files hold between tangent
    /// rounds: CADGenBench 246's, 248's and 250's, 3e-2 mm wide and less), never two pieces of
    /// material meeting along a line.
    pub fn self_touching_edges(&self,tol: f64) -> Vec<[EdgeId;2]> {
        // (the pairs of edges one after the other in a loop, the lower first: read once a twin is
        // near, which most solids never have)
        let paired = std::cell::OnceCell::new();
        let sides = || paired.get_or_init(|| {
            let mut sides: std::collections::BTreeSet<[EdgeId;2]> = Default::default();
            for l in self.faces.iter().flat_map(|f| &f.loops) {
                for (k,c) in l.iter().enumerate() {
                    let next = l[(k+1)%l.len()].edge;
                    if next != c.edge { sides.insert([c.edge.min(next),c.edge.max(next)]); }
                }
            }
            sides
        });
        // the edges between each pair of vertices, then each against the ones after it there
        let mut between: std::collections::BTreeMap<[VertexId;2],Vec<usize>> = Default::default();
        for (i,e) in self.edges.iter().enumerate() {
            if !matches!(e.curve,EdgeCurve::Curve(_)) { continue }
            between.entry([e.v[0].min(e.v[1]),e.v[0].max(e.v[1])]).or_default().push(i);
        }
        let mid = |e: &Edge| e.point(0.5*(e.t[0]+e.t[1]),&self.vertices);
        let mut out = Vec::new();
        for (_,list) in between {
            if list.len() < 2 { continue }
            let mids: Vec<V> = list.iter().map(|&i| mid(&self.edges[i])).collect();
            for (j,&i) in list.iter().enumerate() {
                let a = &self.edges[i];
                let twin = (j+1..list.len()).find(|&k| distance(mids[j],mids[k]) <= tol.max(a.tol).max(self.edges[list[k]].tol)
                    && !sides().contains(&[EdgeId::new(i.min(list[k])),EdgeId::new(i.max(list[k]))]));
                if let Some(k) = twin { out.push([EdgeId::new(i),EdgeId::new(list[k])]); }
            }
        }
        // in the edges' order, as found before
        out.sort_by_key(|&[i,_]| i);
        out
    }

    /// Where the solid pinches: vertices whose faces fall into more than one fan — joined round
    /// the vertex only through the edges that end there — so the solid touches itself at a point
    /// (a bore whose end is tangent to another's wall). A valid boundary, but not a manifold one.
    pub fn pinches(&self) -> Vec<V> {
        let mut out = Vec::new();
        for (vi,v) in self.vertices.iter().enumerate() {
            let vi = VertexId::new(vi);
            let faces: Vec<usize> = (0..self.faces.len()).filter(|&f| self.faces[f].loops.iter().flatten()
                .any(|c| self.edges[c.edge.index()].v.contains(&vi))).collect();
            if faces.len() < 2 { continue }
            // union the faces sharing an edge that ends at the vertex
            let mut root: Vec<usize> = (0..faces.len()).collect();
            fn find(r: &mut Vec<usize>,i: usize) -> usize { if r[i] == i { i } else { let j = find(r,r[i]); r[i] = j; j } }
            for (ei,e) in self.edges.iter().enumerate() {
                if !e.v.contains(&vi) || matches!(e.curve,EdgeCurve::Degenerate) { continue }
                let using: Vec<usize> = faces.iter().enumerate().filter(|(_,&f)| self.faces[f].loops.iter().flatten()
                    .any(|c| c.edge.index() == ei)).map(|(k,_)| k).collect();
                for w in using.windows(2) { let (a,b) = (find(&mut root,w[0]),find(&mut root,w[1])); root[a] = b; }
            }
            let mut roots: Vec<usize> = (0..faces.len()).map(|i| find(&mut root,i)).collect();
            roots.sort(); roots.dedup();
            if roots.len() > 1 { out.push(v.p); }
        }
        out
    }

    /// **Whether loop `li` of face `fi` turns against the face's sense** (`check`'s rule, and the
    /// reader's, `step_read::sound`): the outer loop counter-clockwise in the face's parameters
    /// about its sense, each hole clockwise, by the signed area it encloses there (`loop_area`) —
    /// that area where it turns the other way and is no `sliver`, else `None`.
    pub fn turned(&self,fi: FaceId,li: usize,tol: f64) -> Option<f64> {
        let f = &self.faces[fi.index()];
        let l = &f.loops[li];
        let area = self.loop_area(f,l);
        ((li == 0) != ((area > 0.) != f.reversed) && !self.sliver(f,l,area,tol)).then_some(area)
    }

    /// **Whether a loop is a sliver its edges' tolerance cannot orient** (#993): a face thinner
    /// than its edges stand off their vertices, as a file's sloppy edges leave one, which turns
    /// whichever way they stray. Thin by its area: the area it encloses in its face's parameters
    /// (`area`), carried into space at its first corner, no more than its length times the largest
    /// tolerance among its edges and vertices, or the one the check is asked for. Or thin across
    /// (`thin`): every point of each of its uses within twice that of another of them — two
    /// edges of a strip narrower than their tolerance, each standing off it by as much, are no
    /// farther apart — where its area in its parameters is no measure (CADGenBench 242's face
    /// #75264, a spline's strip some 1e-5 mm wide whose feet wander along its narrow way, its
    /// area read 1.7e-3 there and -9.8e-3 off the same edges written again). Never one built
    /// exact and checked exactly, whose tolerances are nought.
    fn sliver(&self,f: &Face,l: &[Coedge],area: f64,tol: f64) -> bool {
        let widest = l.iter().map(|c| { let e = &self.edges[c.edge.index()]; e.v.iter().map(|&v| self.vertices[v.index()].tol).fold(e.tol,f64::max) })
            .fold(tol,f64::max);
        if !(widest > 0.) { return false }
        let Some(c) = l.first() else { return false };
        let (_,su,sv) = f.surface.d1(self.uv_ends(f,c)[0]);
        let mut length = 0.;
        for c in l {
            let e = &self.edges[c.edge.index()];
            let pts: Vec<V> = (0..=8).map(|j| e.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/8.,&self.vertices)).collect();
            length += pts.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>();
        }
        area.abs()*norm(crate::util::space::cross(su,sv)) <= length*widest || self.thin(l,2.*widest)
    }

    /// **Whether every point of a loop's uses lies within `bar` of another of its uses** (`sliver`):
    /// each use's edge read at its sixteenths in space, each point against the polylines of the
    /// others so read. A loop of one use, or whose uses are all degenerate, is never thin by it.
    pub(crate) fn thin(&self,l: &[Coedge],bar: f64) -> bool {
        let lines: Vec<(EdgeId,Vec<V>)> = l.iter().filter(|c| matches!(self.edges[c.edge.index()].curve,EdgeCurve::Curve(_))).map(|c| {
            let e = &self.edges[c.edge.index()];
            (c.edge,(0..=16).map(|j| e.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/16.,&self.vertices)).collect())
        }).collect();
        if lines.len() < 2 { return false }
        lines.iter().enumerate().all(|(i,(_,pts))| pts.iter().all(|&p| lines.iter().enumerate()
            .any(|(k,(_,q))| k != i && q.windows(2).any(|w| segment_distance(p,w[0],w[1]) <= bar))))
    }

    /// The signed area a loop encloses in its face's parameters (counter-clockwise positive), by
    /// `green_area` over its uses — a straight image its chord.
    pub(crate) fn loop_area(&self,f: &Face,l: &[Coedge]) -> f64 {
        let straight = |i: usize| l[i].pcurve.straight(&self.edges[l[i].edge.index()],&f.surface);
        // the `j`th of `n` steps along the use, from where it starts (an edge walked against from
        // its last parameter)
        green_area(l.len(),&straight,&|i: usize,j: usize,n: usize| {
            let (c,e) = (&l[i],&self.edges[l[i].edge.index()]);
            let k = if c.reversed { n-j } else { j };
            c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*k as f64/n as f64,e,&f.surface,&self.vertices)
        })
    }

    /// **How far an edge stands off a face that uses it** (millimetres): the most its points stand
    /// from the face's at the use `u` of face `fi`, its curve in the face's parameters, at 64
    /// points along it and at every break of either curve, and halfway between each two of those
    /// — its tolerance there as a reader measures one (`measure_tolerances`), measured afresh
    /// rather than taken from the edge (a solid's tolerances are not kept up to date through every
    /// operation). What `step::write` states and `tests/step_roundtrip.rs` holds a file to.
    pub fn standing(&self,fi: FaceId,u: &Coedge) -> f64 {
        let (f,e) = (&self.faces[fi.index()],&self.edges[u.edge.index()]);
        let mut ts: Vec<f64> = (0..=64).map(|k| e.t[0]+(e.t[1]-e.t[0])*k as f64/64.).collect();
        // (a pole's edge read against its vertex: a file's sheet may collapse there only to 1e-5)
        if let EdgeCurve::Curve(c) = &e.curve { ts.extend(c.breaks(e.t)); }
        if let Pcurve::Curve(pc) = &u.pcurve { ts.extend(pc.breaks(e.t)); }
        // (and where `check` reads it, its curves' marks and its eighths)
        ts.extend(self.pcurve_readings(f,u).map(|(s,..)| e.t[0]+(e.t[1]-e.t[0])*s));
        // (and halfway between each two: an edge may stand off its face at a spike between its
        // knots, `creased.sv`'s 2e-5 where its knots read 4e-6)
        ts.sort_by(f64::total_cmp);
        let halves: Vec<f64> = ts.windows(2).map(|w| 0.5*(w[0]+w[1])).collect();
        ts.extend(halves);
        let feet = Feet::new(&u.pcurve,e,&f.surface,&self.vertices);
        ts.iter().map(|&t| distance(f.surface.point(feet.at(t)),e.point(t,&self.vertices))).fold(0.,f64::max)
    }

    /// Each edge's tolerance: the largest gap between its curve and each use's pcurve image, read
    /// as a reader reads it (`standing`: 64 places, its knots and ends, and halfway between each
    /// two), and between its curve's ends and its vertices; and each vertex's, the largest gap
    /// between it and the ends of the curves there. Read at 33 places, a swept sheet's rim stated a
    /// gap of 1.1e-5 where its pcurve stood 1.5e-5 off between two of them (#1013), and a piece of
    /// it in a Boolean's result failed `check`.
    pub(super) fn measure_tolerances_inner(&mut self) {
        self.unshare();
        // (each face's uses read apart, on every core where the faces are many: the largest gap is
        // the same whichever order they are read in — a pattern's thirty copies read each copy's
        // own, its pcurves no exact turn of the first's: shared, a helical gear's stood 4e-8 off)
        let read = |fi: usize| -> Vec<(usize,f64)> {
            self.faces[fi].loops.iter().flatten().map(|c| (c.edge.index(),self.standing(FaceId::new(fi),c))).collect()
        };
        let n = self.faces.len();
        let gaps_of: Vec<Vec<(usize,f64)>> = if n >= SPREAD_FACES { crate::util::par::indices(n,read) } else { (0..n).map(read).collect() };
        let mut gaps = vec![0_f64;self.edges.len()];
        for (e,gap) in gaps_of.into_iter().flatten() { gaps[e] = gaps[e].max(gap); }
        let mut at_vertex = vec![0_f64;self.vertices.len()];
        for (e,gap) in self.edges.iter_mut().zip(gaps) {
            let ends = match &e.curve {
                EdgeCurve::Curve(c) => (0..2).map(|k| {
                    let d = distance(c.point(e.t[k]),self.vertices[e.v[k].index()].p);
                    at_vertex[e.v[k].index()] = at_vertex[e.v[k].index()].max(d);
                    d
                }).fold(0.,f64::max),
                EdgeCurve::Degenerate => 0.,
            };
            e.tol = gap.max(ends);
        }
        for (v,d) in self.vertices.iter_mut().zip(at_vertex) { v.tol = v.tol.max(d); }
    }
}

/// How many faces a solid has before `measure_tolerances` reads them on every core (fewer, the
/// threads cost more than they spare).
const SPREAD_FACES: usize = 32;

/// **A gap read twice differs by its feet's rounding** (`check`): a foot on a sheet sought from
/// other seeds lands elsewhere by its rounding, and the gap read there with it — by the rounding of
/// the point's coordinates, and a share of the gap (`FOOT_ROUNDING`, which a file's tolerances
/// carry as measured, `Editor::measure_step_tolerances`). The most a gap measured as `gap` reads
/// again at the point `x`. Benchy's well floor's ring, a section arc's gap to the canal measured
/// 2.6455313802e-6 and read again 7e-16 more, was refused; and a vertex's gap to its curve's end,
/// the solid moved, 9e-16 more (`vertex_off`).
fn regap(gap: f64,x: V) -> f64 { gap*(1.+FOOT_ROUNDING)+1e-14*(1.+norm(x)) }
/// The share of a gap its feet's rounding moves it by, read again (`regap`).
pub(crate) const FOOT_ROUNDING: f64 = 1e-9;

/// How nearly opposite two normals either side of a fold stand once halved between: the cosine less
/// than which they face apart as a fold's do (`folded_within`), a crease's keeping its angle.
const FACING: f64 = 0.99;
/// How many times as far as an edge ran, and stood off, between two marks its nearest place on another
/// may have moved for the two to be read as one side and then the other of it (`crossed_within`),
/// and not of two parts of it passing by.
const CROSSING_STEPS: f64 = 4.;
/// How many times what an edge may stand off its face a fold must stand from every edge to be
/// inside the face and not its own edge's (`folded_within`): a face may end along its sheet's fold.
const FOLD_CLEAR: f64 = 8.;

/// The point of an edge's stretch `t` of `curve` nearest `p`: its parameter and distance (a
/// closed curve read on the representative nearest the stretch; a degenerate edge is its `pole`).
/// **The nearest of the stretch, not the whole curve's nearest held to it** (#699): where the whole
/// curve's lies in the stretch it is the stretch's too, and where it lies past an end the stretch is
/// searched for a nearer place than its ends (`nearest_within`). Clamped alone, half an ellipse from
/// one end of its longer axis to the other, 6 by 3, gave a point 0.1 past its centre an end of its
/// own 6.0008 off, where it passes the point at 3.1.
pub(crate) fn nearest_on(curve: &EdgeCurve,t: [f64;2],pole: V,p: V) -> (f64,f64) {
    let EdgeCurve::Curve(curve) = curve else { return (t[0],distance(p,pole)) };
    let mut s = curve.inverse(p);
    if let Some(period) = curve.period() {
        let mid = (t[0]+t[1])/2.;
        s += ((mid-s)/period).round()*period;
    }
    let mut best = (s.clamp(t[0],t[1]),0.);
    best.1 = distance(p,curve.point(best.0));
    for end in t { let d = distance(p,curve.point(end)); if d < best.1 { best = (end,d); } }
    if s >= t[0] && s <= t[1] { return best }
    // (a line or an arc draws nearer to `p` all the way to the end its foot is past; and nothing in
    // the stretch is nearer than the whole curve's foot, so an end as near as that is the nearest: a
    // point at the edge's own vertex, its foot a rounding past it)
    if matches!(curve,Curve::Line {..} | Curve::Circle(..)) || best.1 <= distance(p,curve.point(s))+slack(best.1,p) { return best }
    nearest_within(curve,t,p,best)
}

/// How much nearer than the nearest found a place must be to be sought (`nearest_within`): a
/// billionth of its distance, and the rounding of the point's own coordinates.
fn slack(d: f64,p: V) -> f64 { 1e-9*d+1e-14*(1.+norm(p)) }

/// The most stretches `nearest_within` halves: a point about which the curve bends for a while (an
/// arc's centre, the arc a spline) is as near all of it, and no halving tells its places apart.
const HALVED: usize = 256;

/// **The place of `curve` over `t` nearest `p`, `best` a place of it known** (its parameter and
/// distance; #699): stretches are read nearest first, each by the curve's enclosure over it
/// (`enclose`). One whose `(C − p)·C'` has one sign draws nearer all the way to an end, which is
/// read; one nowhere nearer than `best`, by its box or by how fast the distance can fall from its
/// middle's, is dropped; any other is halved, its middle read and followed down by Newton's method
/// where it is the nearest yet. So the place found is the nearest to `slack` once every stretch is
/// read or dropped, and the nearest found where `HALVED` run out first. A traced curve is enclosed
/// by a proof through both its surfaces, too dear to ask at every point: its chords over the stretch
/// are read instead, as its whole foot's are (`Curve::inverse`), and the nearest few followed down.
fn nearest_within(curve: &Curve,t: [f64;2],p: V,mut best: (f64,f64)) -> (f64,f64) {
    use crate::enclose::{c3,dot3,sub3,Enclosed};
    if let Curve::Traced(c) = curve {
        // (each of its points held, not projected onto its surfaces again)
        let mut at = vec![(t[0],c.at(t[0]))];
        at.extend(c.points_within(t).into_iter().map(|(x,i)| (x,c.pts[i])));
        at.push((t[1],c.at(t[1])));
        let chords: Vec<(f64,f64)> = at.windows(2).map(|w| {
            let ([(a,q),(z,r)],along) = ([w[0],w[1]],sub(w[1].1,w[0].1));
            let f = (dot(sub(p,q),along)/dot(along,along).max(1e-300)).clamp(0.,1.);
            (segment_distance(p,q,r),a+(z-a)*f)
        }).collect();
        // (each chord nearer than those beside it: a place of its own to come near)
        let n = chords.len();
        let mut near: Vec<(f64,f64)> = (0..n).filter(|&k| (k == 0 || chords[k].0 <= chords[k-1].0) && (k == n-1 || chords[k].0 <= chords[k+1].0))
            .map(|k| chords[k]).collect();
        near.sort_by(|a,b| a.0.total_cmp(&b.0));
        for &(d,x) in near.iter().take(4) {
            if d >= best.1 { break }
            let to = curve.settled(p,t,(x,distance(p,curve.point(x))));
            if to.1 < best.1 { best = to }
        }
        return best
    }
    let mut left: Vec<(f64,[f64;2])> = vec![(0.,t)];
    for _ in 0..HALVED {
        // the stretch that may come nearest
        let Some(k) = (0..left.len()).min_by(|&a,&b| left[a].0.total_cmp(&left[b].0)) else { break };
        let (least,[a,z]) = left.swap_remove(k);
        if least >= best.1-slack(best.1,p) { break }
        let e = curve.enclose([[a,z]]);
        let r = sub3(e.at,c3(p));
        let gap = norm(r.map(|x| x.bounds().map_or(0.,|[lo,hi]| lo.max(-hi).max(0.))));
        let ends = |best: &mut (f64,f64)| for x in [a,z] { let d = distance(p,curve.point(x)); if d < best.1 { *best = (x,d) } };
        let fall = dot3(r,e.d[0]).bounds();
        if fall.is_some_and(|[lo,hi]| lo > 0. || hi < 0.) { ends(&mut best); continue }
        let m = 0.5*(a+z);
        if !(a < m && m < z) { ends(&mut best); continue }
        let d = distance(p,curve.point(m));
        if d < best.1 { best = curve.settled(p,t,(m,d)) }
        // (half the square of the distance falls no faster than `fall` over half the stretch)
        let least = fall.map_or(0.,|[lo,hi]| (d*d-(z-a)*lo.abs().max(hi.abs())).max(0.).sqrt()).max(gap).max(least);
        for half in [[a,m],[m,z]] { left.push((least,half)) }
    }
    best
}

/// **A meeting known before any is sought** (#810, #780 R5: a touch given by construction): curves
/// lying on both `surfaces`, surfaces of two of an arrangement's operands' faces — whole curves, as
/// a closed form's are (a line unbounded, a closed curve whole) — that are the two surfaces' whole
/// meeting, laid as an edge of both with no search for it. What a sweep knows of its candidates'
/// touches (a contact's path where it crosses a smooth seam into a neighbour's contact, along which
/// the two contacts' swept sheets touch) is handed in so, not sought where a search would read a
/// touch as a crossing or miss it. Its curves may end on one another (a ring's sheet touching the
/// ring where it starts along its rim and crossing into it beside, read in its own domain,
/// `swept::rings::traces`).
///
/// **And the points where the two touch** (#942 F3, `touches`): known by construction (a tool's
/// face at an end pose meeting the sheet its neighbour's contact sweeps only where that contact
/// crosses into it), the rest of their meeting, with the curves. An edge of either read against the
/// other is read off both — where it crosses the curves, and where it passes through a touch point,
/// touching — with no search: a touch is a double root, which no search proves by a change of sign.
#[derive(Clone,Debug,PartialEq)]
pub struct Given { pub surfaces: [Surface;2],pub curves: Vec<Curve>,pub touches: Vec<V> }

/// Whether surfaces `a` and `b` are one, a sheet's net read first by where it is held: a canal's
/// is the one `Arc` every face and meeting cut from it shares, compared pole by pole only where not.
pub(crate) fn same_surface(a: &Surface,b: &Surface) -> bool {
    match (a,b) {
        (Surface::BSpline(fa,na),Surface::BSpline(fb,nb)) => fa == fb && (std::sync::Arc::ptr_eq(na,nb) || na == nb),
        _ => a == b,
    }
}

impl Given {
    /// Whether `other` gives the same meeting: its surfaces (`same_surface`), then its curves and
    /// touches.
    fn same(&self,other: &Given) -> bool {
        let curve = |a: &Curve,b: &Curve| match (a,b) {
            (Curve::BSpline(x),Curve::BSpline(y)) => std::sync::Arc::ptr_eq(x,y) || x == y,
            _ => a == b,
        };
        self.touches == other.touches && same_surface(&self.surfaces[1],&other.surfaces[1])
            && self.curves.len() == other.curves.len() && self.curves.iter().zip(&other.curves).all(|(a,b)| curve(a,b))
            && same_surface(&self.surfaces[0],&other.surfaces[0])
    }
}

/// `to` with each of `more` it does not hold already: the meetings two solids know, as one.
pub(crate) fn give_all(to: &mut Vec<Given>,more: &[Given]) {
    for g in more { if !to.iter().any(|t| t.same(g)) { to.push(g.clone()) } }
}

impl Brep {
    /// **Every geometric position carried by the affine map `a`** (`a` invertible): each vertex
    /// mapped, each edge's curve its image (`Curve::mapped`) run over its image's parameters, each
    /// face's surface its image (`Surface::mapped`) with its pcurves carried onto the parameters
    /// that image is read in. A map reversing space turns which way a loop walks about the material,
    /// so every loop is walked the other way round; and a face's sense against its surface's normal
    /// follows where the normal's image (`M⁻ᵀ`, times the sign of `det M` and of the parameters'
    /// map) points the other way. Every edge is still used once each way, and tolerances grow by
    /// the greatest stretch.
    pub fn mapped(&self,a: &Affine) -> Brep {
        let mut b = self.apart();
        // (what was known of its surfaces' meetings left behind: an image is searched for)
        b.given.clear();
        let grow = a.stretches()[2];
        for v in &mut b.vertices { v.p = a.point(v.p); v.tol *= grow; }
        let mut runs = vec![[1.,0.];b.edges.len()];
        for (k,e) in b.edges.iter_mut().enumerate() {
            e.tol *= grow;
            if let EdgeCurve::Curve(c) = &e.curve {
                let (c,mut run) = c.mapped(a);
                // a closed curve's edge started within its first period, as the kernel reads one
                if let Some(per) = c.period() { run[1] -= per*((run[0]*e.t[0]+run[1])/per).floor(); }
                e.curve = EdgeCurve::Curve(c);
                e.t = e.t.map(|t| run[0]*t+run[1]);
                runs[k] = run;
            }
        }
        let reversing = a.det() < 0.;
        for f in &mut b.faces {
            let (surface,phi) = f.surface.mapped(a);
            f.surface = surface;
            if reversing != (phi.det() < 0.) { f.reversed = !f.reversed; }
            for l in &mut f.loops {
                for c in l.iter_mut() {
                    c.pcurve = match &c.pcurve {
                        Pcurve::Line {a,b} => Pcurve::Line {a:phi.apply(*a),b:phi.apply(*b)},
                        Pcurve::Inverse {a,b} => Pcurve::Inverse {a:phi.apply(*a),b:phi.apply(*b)},
                        Pcurve::Curve(pc) => Pcurve::Curve(Arc::new(rerun(pc,&phi,runs[c.edge.index()]))),
                    };
                }
                if reversing { *l = reverse_loop(std::mem::take(l)); }
            }
        }
        b
    }
}

/// A pcurve's curve with its points carried by `phi` and read at its edge's new parameter
/// `α t + β`: `C'(α t + β) = φ(C(t))`. The image of its points (`Curve::mapped`) run anew, exactly
/// where it is a spline (its knots moved) or needs no running anew, else wrapped.
fn rerun(pc: &Curve,phi: &UvMap,[al,be]: [f64;2]) -> Curve {
    let (c,[a1,b1]) = pc.mapped(&phi.spatial());
    // `C'(t') = c(r₀ t' + r₁)`
    let (r0,r1) = (a1/al,b1-a1*be/al);
    if (r0-1.).abs() <= 1e-15 && r1.abs() <= 1e-15*(1.+be.abs()) { return c }
    match c {
        Curve::BSpline(ref b) => Curve::BSpline(Arc::new(((**b).clone()).with_knots(b.knots.iter().map(|k| (k-r1)/r0).collect()))),
        // `m.map(m.of((r₀ t' + r₁ − β₀) / α₀))`
        Curve::Affine(ref m) => Curve::Affine(Arc::new(MappedCurve::new(m.map,m.of.clone(),[m.at[0]/r0,(m.at[1]-r1)/r0]))),
        other => Curve::Affine(Arc::new(MappedCurve::new(Affine::IDENTITY,other,[1./r0,-r1/r0]))),
    }
}
