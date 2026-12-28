//! **Enclosures, one per kind of geometry** (#814 P2): each `Curve` and `Surface` kind encloses,
//! once, its point and its first derivatives over a box of its parameters in outward-rounded
//! intervals (`util::interval::Iv`), so every curve–surface pair has a certified reading by
//! construction (`query`'s general reading, by the Krawczyk operator `util::isolate`), and no
//! reading needs a bound written by hand for a pair of types — each of which restated its
//! surface's geometry and could contradict it (#812).
//!
//! The boundary is `Enclosed<P>`: a point set of `P` parameters (1 a curve, 2 a surface) answering
//! `enclose(box)` with a `Patch` — its point and its `P` partial derivatives, each an interval
//! vector holding every value they take over the box. What encloses each kind:
//!
//! * **Non-rational B-splines of a degree below `BEZIER`** (`BSpline`, `Net`) over a box within
//!   their domain and a few spans: each span's Bézier form restricted to the box, its control points
//!   blossoms of the poles at the box's ends, and the derivative's the difference poles' alike — the
//!   hull of each, widened by a bound on its rounding. Tighter than de Boor in intervals, which
//!   loses the blending's dependence on the one parameter, and read in floats.
//! * **Rational nets of a degree below `BEZIER`** over a box within their domain: the same Bézier
//!   forms in homogeneous coordinates, each pole read from a point among them and times its weight
//!   (`Net::restricted_rational`); the point in the hull of the control points over their weights,
//!   its partials `(A' − P W') / W` from the hulls of each term's, which close about the patch as
//!   the box narrows — a fillet's canal, its every section its exact arc, read as tightly as a
//!   polynomial net, where de Boor in intervals left a contact along it unproved.
//! * **B-splines, rational too** (`BSpline`, `Net`, a face family's spline run): over each knot span
//!   the box reaches, de Boor's algorithm read in intervals — its blending ratios held to `[0, 1]`,
//!   each step in its coefficients' hull — for the homogeneous point and for the derivative, a
//!   B-spline whose coefficients are the differences; the hull over the spans. At a knot of any
//!   multiplicity the box straddling it gets the hull of both one-sided derivatives, which is what
//!   the mean-value inclusion needs (#812's kink costs nothing). A rational one's point and
//!   derivative are its homogeneous form's quotients (its weights are positive).
//! * **Lines, conics, quadrics, the torus, revolutions, extrusions, blends and their carries, a
//!   face family's line and round runs**: their own formulas in intervals, the angles through
//!   `Interval::sin_cos_periodic`.
//! * **Affine images**: the preimage's enclosure carried through the map.
//! * **A sheet's offset** (`Surface::Offset`, `offset_enclosed`): the sheet's point and its unit
//!   normal from the sheet's partials, and its partials by Weingarten's from the net's second
//!   (`Net::second_partials`); beside a pole the normal read off the net divided by its collapse
//!   (`pole_normal`), its partials unread there, and within `|d|` of the sheet where neither holds.
//! * **Turned and slid contacts** (`turned::Exact`): their own jets read in intervals.
//! * **A plane's cut of a screwed sheet** (`SheetCut`): `u = −α/β` and its rate in intervals, and
//!   beside a ruling the plane holds — where both vanish — the divided differences `α/δ`, `β/δ`
//!   enclosed by the mean value of `α'`, `β'` (and their rates by `α''/2`, `β''/2`), so the curve is
//!   enclosed through that point as anywhere.
//! * **A curve carried along its surface's normal** (`parallel::Parallel`): `q + d N(q)` and its
//!   rate, the unit normal of a plane, cylinder, cone, sphere or torus a closed form of the point
//!   (`normal_at`); on a sheet, through the face's pcurve and the surfaces' enclosures — a curve
//!   closed on itself on the turn its foot is written over, a stretch across the turn's end as
//!   its two pieces; within `|d|` of `q`, its rate unread, where neither is known.
//! * **Traced curves** (`Traced`, #1034): a trace is the meeting of two surfaces, whose tangent
//!   `∇a × ∇b` is a closed form of the point: over a piece of it, the ball its arc cannot leave
//!   and the cone its tangent cannot leave, from how fast each surface's normal turns
//!   (`ssi::curvature_bound`), proved by the arc's climb along its chord (`traced_piece`); where one
//!   is a sheet, whose turning has no such bound, from both surfaces' enclosures over a box of
//!   their parameters shown to hold that one arc (`sheets`). Where the two all but touch, or a
//!   sheet's own enclosure is not proved, its own error bound — its points over the stretch, grown
//!   by the chords between them — measured, not proved, and said so (`Patch::proved` false), so a
//!   reading through it is profiled as measured.
#[allow(unused_imports)]
use crate::util::fmath::Det;
pub(crate) mod sheets;
pub(crate) mod tiles;
use crate::geom::{Carry,Curve,Frame,Surface,Traced,V};
use crate::blend::{Blend,SheetCut};
use crate::geom::{include,widen,Box3,EMPTY};
use crate::nurbs::{blossoms,span,Ratios,BSpline,Net,MAX_DEGREE};
use crate::util::interval::{Iv,Jet,Num};

/// Three intervals: a point or a vector enclosed.
pub(crate) type I3 = [Iv;3];

/// **What a point set of `P` parameters holds over a box of them**: its point and its partial
/// derivatives, enclosed, and whether the enclosure is proved (`false` for a measured one, a
/// trace's).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Patch<const P: usize> { pub at: I3,pub d: [I3;P],pub proved: bool }

impl<const P: usize> Patch<P> {
    /// Nothing known: every number.
    pub(crate) const ANY: Patch<P> = Patch {at:[Iv::ANY;3],d:[[Iv::ANY;3];P],proved:true};
    /// The least patch holding both (over two boxes side by side).
    pub(crate) fn hull(self,b: Patch<P>) -> Patch<P> {
        Patch {at:hull3(self.at,b.at),d:std::array::from_fn(|k| hull3(self.d[k],b.d[k])),proved:self.proved && b.proved}
    }
    /// Whether every interval of it is one (none left its domain).
    pub fn bounded(&self) -> bool { self.at.iter().chain(self.d.iter().flatten()).all(|x| x.0.is_some()) }
}

/// **The boundary** (#814): a point set of `P` parameters encloses its point and first derivatives
/// over any box of them.
pub trait Enclosed<const P: usize> {
    fn enclose(&self,over: [[f64;2];P]) -> Patch<P>;
    /// **Its point alone over the box**, `enclose`'s to the bit: what a reader of the value asks,
    /// a kind whose partials cost it more than its point reading none.
    fn place(&self,over: [[f64;2];P]) -> I3 { self.enclose(over).at }
}

// ---------------------------------------------------------------------------------------------
// Interval vectors

pub(crate) fn c3(x: V) -> I3 { x.map(Iv::point) }
pub(crate) fn add3(a: I3,b: I3) -> I3 { std::array::from_fn(|i| a[i]+b[i]) }
pub(crate) fn sub3(a: I3,b: I3) -> I3 { std::array::from_fn(|i| a[i]-b[i]) }
pub(crate) fn scale3(a: I3,k: Iv) -> I3 { a.map(|x| x*k) }
pub(crate) fn dot3(a: I3,b: I3) -> Iv { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
pub(crate) fn cross3(a: I3,b: I3) -> I3 { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
pub(crate) fn hull3(a: I3,b: I3) -> I3 { std::array::from_fn(|i| a[i].hull(b[i])) }
pub(crate) fn meet3(a: I3,b: I3) -> I3 { std::array::from_fn(|i| a[i].meet(b[i])) }
/// A frame's point at local coordinates `l`.
pub(crate) fn frame_at(f: &Frame,l: I3) -> I3 { add3(c3(f.o),frame_dir(f,l)) }
/// A frame's direction at local components `l`.
pub(crate) fn frame_dir(f: &Frame,l: I3) -> I3 { std::array::from_fn(|i| Iv::point(f.x[i])*l[0]+Iv::point(f.y[i])*l[1]+Iv::point(f.z[i])*l[2]) }
/// A point's local coordinates in a frame.
pub(crate) fn frame_local(f: &Frame,p: I3) -> I3 { let q = sub3(p,c3(f.o)); [dot3(q,c3(f.x)),dot3(q,c3(f.y)),dot3(q,c3(f.z))] }
/// A vector's local components in a frame.
pub(crate) fn frame_dir_local(f: &Frame,d: I3) -> I3 { [dot3(d,c3(f.x)),dot3(d,c3(f.y)),dot3(d,c3(f.z))] }
/// `w` turned about the unit `k` by the angle whose sine and cosine are `(s, c)` (Rodrigues).
pub(crate) fn turn3(k: V,(s,c): (Iv,Iv),w: I3) -> I3 {
    let k = c3(k);
    add3(add3(scale3(w,c),scale3(cross3(k,w),s)),scale3(k,dot3(k,w)*(Iv::point(1.)-c)))
}
/// The interval `[a, b]` either way round.
pub(crate) fn iv([a,b]: [f64;2]) -> Iv { Iv::new(a,b) }

// ---------------------------------------------------------------------------------------------
// B-splines

/// The hull of some interval vectors.
fn hull_k<const K: usize>(c: &[[Iv;K]]) -> [Iv;K] {
    std::array::from_fn(|k| c.iter().skip(1).fold(c[0][k],|h,x| h.hull(x[k])))
}

/// **De Boor's algorithm in intervals** over span `s` of `knots` (degree `p`), `coeffs` the `p + 1`
/// coefficients reaching it, at `t` within the span: each blending ratio held to `[0, 1]` (the
/// parameter is within the span, so every ratio is), each step's result within its two
/// coefficients' hull — so the whole within theirs.
fn deboor<const K: usize>(p: usize,knots: &[f64],s: usize,coeffs: &[[Iv;K]],t: Iv) -> [Iv;K] {
    let mut d = [[Iv::ANY;K];MAX_DEGREE+1];
    d[..=p].copy_from_slice(&coeffs[..=p]);
    let unit = Iv::new(0.,1.);
    for r in 1..=p {
        for j in (r..=p).rev() {
            let (k0,k1) = (knots[s+j-p],knots[s+1+j-r]);
            let alpha = ((t-Iv::point(k0))/(Iv::point(k1)-Iv::point(k0))).meet(unit);
            let (a,b) = (d[j-1],d[j]);
            d[j] = std::array::from_fn(|c| (a[c]+alpha*(b[c]-a[c])).meet(a[c].hull(b[c])));
        }
    }
    d[p]
}

/// The coefficients of a spline's derivative reaching span `s`: `p (c_{i+1} − c_i) / (t_{i+p+1} −
/// t_{i+1})` for `i` in `s − p .. s` (the span is not empty, so neither is any gap).
fn differences<const K: usize>(p: usize,knots: &[f64],s: usize,c: &[[Iv;K]]) -> [[Iv;K];MAX_DEGREE] {
    std::array::from_fn(|j| if j >= p { [Iv::ANY;K] } else { difference(p,knots,s-p+j,c[j],c[j+1]) })
}

/// The `i`th coefficient of a spline's derivative, `p (c₁ − c₀) / (t_{i+p+1} − t_{i+1})`, `c₀` and
/// `c₁` its `i`th and next coefficients.
fn difference<const K: usize>(p: usize,knots: &[f64],i: usize,c0: [Iv;K],c1: [Iv;K]) -> [Iv;K] {
    let gap = Iv::point(knots[i+p+1])-Iv::point(knots[i+1]);
    std::array::from_fn(|k| (c1[k]-c0[k])*Iv::point(p as f64)/gap)
}

/// **A spline's value and derivative over `[a, b]`, enclosed** (the module's): `coeff(i)` its
/// `i`th coefficient (a homogeneous point, say), `count` of them. Read span by span over the spans
/// the stretch reaches, by `deboor` (its derivative over the differences, a spline of a degree less
/// on the knots but the first and last), and the hull taken; over more than `WIDE` spans, the hull
/// of the coefficients and of their differences, which hold the spline and its derivative too. A
/// stretch past the domain is clamped, as the spline's own reading is, its derivative there the
/// hull with nought. Its derivative read only where `rate` asks (`Iv::ANY` where not).
const WIDE: usize = 4;
fn spline<const K: usize>(p: usize,knots: &[f64],count: usize,coeff: &dyn Fn(usize) -> [Iv;K],[a,b]: [f64;2],rate: bool) -> ([Iv;K],[Iv;K]) {
    let (lo,hi) = (knots[p],knots[count]);
    let past = a < lo || b > hi;
    let (a,b) = (a.clamp(lo,hi),b.clamp(lo,hi));
    let (s0,s1) = (span(p,knots,count,a),span(p,knots,count,b));
    let reach = (s0..=s1).filter(|&s| knots[s] < knots[s+1] && knots[s] <= b && knots[s+1] >= a);
    let coeffs: Vec<[Iv;K]> = (s0-p..=s1).map(coeff).collect();
    let hull = |h: Option<[Iv;K]>,x: [Iv;K]| Some(h.map_or(x,|h| std::array::from_fn(|k| h[k].hull(x[k]))));
    let (mut value,mut slope): (Option<[Iv;K]>,Option<[Iv;K]>) = (None,None);
    if reach.clone().count() > WIDE {
        value = Some(hull_k(&coeffs));
        // (the differences of neighbouring coefficients, each once: the spans `s0 ..= s1` reach
        // the differences `s0 − p .. s1`, every one `p` spans' — the hull of `differences` span by
        // span, each read once rather than `p` times)
        if rate && p > 0 {
            for (j,w) in coeffs.windows(2).enumerate() { slope = hull(slope,difference(p,knots,s0-p+j,w[0],w[1])) }
        }
    } else {
        for s in reach {
            let (v,d) = on_span(p,knots,s,&coeffs[s-s0..=s-s0+p],Iv::new(a.max(knots[s]),b.min(knots[s+1])),rate);
            value = hull(value,v);
            if let Some(d) = d { slope = hull(slope,d) }
        }
    }
    let rate = slope;
    let (v,mut d) = (value.unwrap_or([Iv::ANY;K]),rate.unwrap_or([Iv::ANY;K]));
    if past { d = d.map(|x| x.hull(Iv::point(0.))) }
    (v,d)
}

/// A spline's value over `t` within span `s`, `c` the coefficients reaching it, and its derivative
/// where `rate` asks: by `deboor`, within their hulls.
fn on_span<const K: usize>(p: usize,knots: &[f64],s: usize,c: &[[Iv;K]],t: Iv,rate: bool) -> ([Iv;K],Option<[Iv;K]>) {
    let (v,hc) = (deboor(p,knots,s,c,t),hull_k(c));
    let v = std::array::from_fn(|k| v[k].meet(hc[k]));
    if !rate { return (v,None) }
    let dc = differences(p,knots,s,c);
    let d = if p == 1 { dc[0] } else { deboor(p-1,&knots[1..],s-1,&dc[..p],t) };
    let hd = hull_k(&dc[..p]);
    (v,Some(std::array::from_fn(|k| d[k].meet(hd[k]))))
}

/// A homogeneous point `[w x, w y, w z, w]` read from `about` (`lift`) and its derivative carried
/// to the point and its derivative: `P = A / W`, `P' = (A' − P W') / W`, the point carried back
/// from `about`.
fn quotient(a: [Iv;4],d: [Iv;4],about: V) -> (I3,I3) {
    let w = a[3];
    let p: I3 = std::array::from_fn(|k| a[k]/w);
    (add3(p,c3(about)),std::array::from_fn(|k| (d[k]-p[k]*d[3])/w))
}

/// A pole and its weight, homogeneous, enclosed — the pole **read from `about`**, a point among
/// the spline's own poles, which the quotient is carried back from (#1002). `A' − P W'` cancels
/// only as far as its terms are enclosed: a pole read from the world's origin makes each as wide as
/// the spline stands far from it, so a rational sheet ten times its size off was enclosed in rates
/// ten times too wide, no box of a ray's reading against it proved, and a ball of such a net could
/// not be cut by a plane there. Read from a point among the poles, the terms are as wide as the
/// poles' own spread, wherever they stand.
fn lift(q: I3,about: V,w: f64) -> [Iv;4] {
    let (d,w) = (sub3(q,c3(about)),Iv::point(w));
    [d[0]*w,d[1]*w,d[2]*w,w]
}

impl Enclosed<1> for BSpline {
    fn enclose(&self,t: [[f64;2];1]) -> Patch<1> { self.enclosed_with(t,None) }
}

impl BSpline {
    /// The second derivative on one spline span. Differentiate the
    /// homogeneous difference net and apply A = W P twice.
    pub(crate) fn acceleration(&self,t: [f64;2],p: I3,d: I3) -> Option<I3> {
        let (n,k) = (self.poles.len(),self.degree);
        let [lo,hi] = self.domain();
        if t[0] < lo || t[1] > hi || k == 0 { return None }
        let pole = |i: usize| lift(c3(self.poles[i]),[0.;3],self.weights.as_ref().map_or(1.,|w| w[i]));
        let diff = |i| difference(k,&self.knots,i,pole(i),pole(i+1));
        let (v,_) = spline(k,&self.knots,n,&pole,t,false);
        let (dv,dd) = spline(k-1,&self.knots[1..],n-1,&diff,t,k > 1);
        let dd = if k == 1 { [Iv::point(0.);4] } else { dd };
        Some(std::array::from_fn(|i| (dd[i]-p[i]*dd[3]-d[i]*dv[3].times(2.))/v[3]))
    }

    /// `enclose`, its whole spans' Bézier forms read from `forms` where given (`span_forms`).
    fn enclosed_with(&self,[t]: [[f64;2];1],forms: Option<&SpanForms>) -> Patch<1> {
        // (a periodic spline's stretch leaving its domain is the same points moved back onto it by
        // whole turns, or across its seam its own spline: never the domain's end, clamped)
        if let Some((moved,_)) = self.on_domain(t).filter(|_| self.leaves(t)) {
            return if self.leaves(moved) { self.segment(t).enclosed_with([t],None) } else { self.enclosed_with([moved],forms) }
        }
        let [lo,hi] = self.domain();
        let (a,b) = (t[0].min(t[1]),t[0].max(t[1]));
        // (a stretch past the domain read as the curve is there, clamped: its point the end's, its
        // derivative nought — the stretch within, and nought with its derivative. A blend's edge read
        // over its whole `u` asks `[0, 1]` grown outward by a rounding, past the domain by an ulp,
        // which de Boor's hull in intervals read over every span, looser and slower)
        if self.weights.is_none() && self.degree < BEZIER && b >= lo && a <= hi {
            if let Some(mut p) = self.restricted([a.max(lo),b.min(hi)],forms) {
                if a < lo || b > hi { p.d[0] = p.d[0].map(|x| x.hull(Iv::point(0.))) }
                return p
            }
        }
        let w = |i: usize| self.weights.as_ref().map_or(1.,|w| w[i]);
        // (a curve keeps within its poles' hull: its weights are positive)
        let poles = self.poles_over(t);
        let hull: I3 = std::array::from_fn(|k| Iv::of_all(poles.iter().map(|q| q[k])));
        let about = hull.map(Iv::mid);
        let lifted = |i: usize| lift(c3(self.poles[i]),about,w(i));
        // a rational one's stretch across a few spans: each span's own quotient, and then the hull.
        // Where a knot is as many times over as the degree the homogeneous rates step, though the
        // curve's own does not (an ellipse's four quarters): the hull of `A'` and of `W'` over both
        // sides, divided after, held rates no point there has, however short the stretch
        let (p,knots,n) = (self.degree,&self.knots,self.poles.len());
        if self.weights.is_some() && p > 0 && a >= lo && b <= hi {
            let (s0,s1) = (span(p,knots,n,a),span(p,knots,n,b));
            let reach = (s0..=s1).filter(|&s| knots[s] < knots[s+1] && knots[s] <= b && knots[s+1] >= a);
            if (2..=WIDE).contains(&reach.clone().count()) {
                let each = reach.map(|s| {
                    let c: Vec<[Iv;4]> = (s-p..=s).map(lifted).collect();
                    let (v,d) = on_span(p,knots,s,&c,Iv::new(a.max(knots[s]),b.min(knots[s+1])),true);
                    let (at,d) = quotient(v,d.unwrap_or([Iv::ANY;4]),about);
                    Patch {at:meet3(at,hull),d:[d],proved:true}
                });
                if let Some(q) = each.reduce(Patch::hull) { return q }
            }
        }
        let (a,d) = spline(p,knots,n,&lifted,[a,b],true);
        let (at,d) = quotient(a,d,about);
        Patch {at:meet3(at,hull),d:[d],proved:true}
    }
}

/// Whether more than `WIDE + 1` of the spans `first ..= last` are not empty: a knot repeated leaves
/// empty spans between.
fn many(knots: &[f64],first: usize,last: usize) -> bool {
    last-first > WIDE && (first..=last).filter(|&s| knots[s] < knots[s+1]).nth(WIDE+1).is_some()
}

/// Recent position and derivative hulls of one net. The inclusive pole rectangle and
/// both clamping flags determine every input to `hulled` on this net. In particular, the
/// parameter endpoints *within* a span do not enter the calculation.
pub(crate) type Hulls = crate::util::kept::Held<([[usize;2];2],(bool,bool)),Patch<2>,32>;

impl Enclosed<2> for Net {
    fn enclose(&self,over: [[f64;2];2]) -> Patch<2> { self.enclosed(over,true) }
    fn place(&self,over: [[f64;2];2]) -> I3 { self.enclosed(over,false).at }
}

impl Net {
    /// `enclose`, its partials read only where `rates` asks for them (`Iv::ANY` otherwise, where
    /// they are not read on the way to the point).
    fn enclosed(&self,[u,v]: [[f64;2];2],rates: bool) -> Patch<2> {
        let (u,v) = ([u[0].min(u[1]),u[0].max(u[1])],[v[0].min(v[1]),v[0].max(v[1])]);
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        let w = |i: usize,j: usize| self.weights.as_ref().map_or(1.,|w| w[i][j]);
        // each row along `v` read over `v`, then the rows read along `u`: the point and `S_v` from
        // the rows' values, `S_u` from their values' differences
        // (only the rows the box's `u` reaches: a fitted net has hundreds)
        let clamp = |x: f64| x.clamp(self.uknots[self.du],self.uknots[nu]);
        let (first,last) = (span(self.du,&self.uknots,nu,clamp(u[0]))-self.du,span(self.du,&self.uknots,nu,clamp(u[1])));
        let vclamp = |x: f64| x.clamp(self.vknots[self.dv],self.vknots[nv]);
        let (vfirst,vlast) = (span(self.dv,&self.vknots,nv,vclamp(v[0]))-self.dv,span(self.dv,&self.vknots,nv,vclamp(v[1])));
        // a box over many spans either way, of a net not rational: the hull of its poles, and of
        // its difference nets' (`hulled`), which hold its point and partials there as de Boor's
        // steps would, at a fraction of the cost. The spans are counted, never the knots between:
        // a quintic wall's knots stand five times over, and counted by them a box a hair wide
        // across one was held by the hull of both its patches, which no halving narrows (#1633)
        let past = (u[0] < self.uknots[self.du] || u[1] > self.uknots[nu],v[0] < self.vknots[self.dv] || v[1] > self.vknots[nv]);
        if self.weights.is_none() && (many(&self.uknots,first+self.du,last) || many(&self.vknots,vfirst+self.dv,vlast)) {
            let rect = [[first,last],[vfirst,vlast]];
            let scan = || self.hulled(rect[0],rect[1],past.0,past.1);
            // Skip short scans. Keep the largest rectangles separately so subdivision into
            // small boxes cannot evict the expensive bounds the next edge will need.
            let count = (last-first+1)*(vlast-vfirst+1);
            if count < 1024 { return scan() }
            let recent = self.kept().hulls[usize::from(count >= 32768)].get(Box::default);
            return recent.get((rect,past),scan)
        }
        // a box meeting the domain, of a degree below `BEZIER`: its spans' Bézier patches restricted
        // to its part within (`restricted`, by blossoms) — the net read past its domain as it is
        // there, clamped: its point the edge's, and its partial across that edge nought, held with
        // it. A search's box rounded outward a hair past the domain (a run read along a sheet's
        // rim, `query`'s `Meeting::piece`) fell to de Boor in intervals, looser and many times slower
        let ([u0,u1],[v0,v1]) = ([self.uknots[self.du],self.uknots[nu]],[self.vknots[self.dv],self.vknots[nv]]);
        if self.du < BEZIER && self.dv < BEZIER && u[1] >= u0 && u[0] <= u1 && v[1] >= v0 && v[0] <= v1 {
            let (u,v) = ([u[0].max(u0),u[1].min(u1)],[v[0].max(v0),v[1].min(v1)]);
            let restricted = self.restricted_either(u,v,None,rates);
            if let Some(mut p) = restricted {
                for (k,past) in [past.0,past.1].into_iter().enumerate() {
                    if past { p.d[k] = p.d[k].map(|x| x.hull(Iv::point(0.))) }
                }
                return p
            }
        }
        let hull: I3 = std::array::from_fn(|k| Iv::of_all(self.poles_over(u,v).map(|q| q[k])));
        let about = hull.map(Iv::mid);
        let rows: Vec<([Iv;4],[Iv;4])> = (first..=last).map(|i| spline(self.dv,&self.vknots,nv,&|j| lift(c3(self.poles[i][j]),about,w(i,j)),v,true)).collect();
        let (a,au) = spline(self.du,&self.uknots,nu,&|i| rows[i-first].0,u,true);
        let (av,_) = spline(self.du,&self.uknots,nu,&|i| rows[i-first].1,u,false);
        let (s,su) = quotient(a,au,about);
        let (_,sv) = quotient(a,av,about);
        Patch {at:meet3(s,hull),d:[su,sv],proved:true}
    }
}

/// **A span's Bézier form over a stretch of it** (`BSpline::span_form`): the boxes of its point's
/// control points and its rate's, its poles' largest coordinate `m`, its difference poles' `md`,
/// and the least knot gap a difference is divided by.
#[derive(Clone,Copy,Debug)]
struct Whole { at: Box3,d: Box3,m: f64,md: f64,gap: f64 }

/// **A curve's spans' Bézier forms, each over its whole span** (`BSpline::restricted`): indexed by
/// the span's knot less the degree, `None` for a span with a difference's knot gap empty.
pub(crate) struct SpanForms { spans: Vec<Option<Whole>> }

/// The fewest spans a curve has for its whole spans' forms to be kept (`span_forms`): fewer are
/// read as cheaply.
const FORMED_SPANS: usize = 4*WIDE;

/// **`b`'s spans' whole Bézier forms, blossomed once for the curve and kept in it**
/// (`nurbs::CurveKept`): a
/// stretch across many spans — a sheet's section, read at every box of a ray's or an edge's search
/// — reads each span it covers whole off them, and blossoms only the two it ends in. The same forms
/// `restricted` blossoms (`BSpline::span_form`), so the same enclosure.
fn span_forms(b: &BSpline) -> &SpanForms {
    b.kept().forms.get(|| SpanForms {spans:(b.degree..b.poles.len())
        .map(|k| if b.knots[k] < b.knots[k+1] { b.span_form(k,[b.knots[k],b.knots[k+1]]) } else { None }).collect()})
}

/// One more than the highest degree enclosed by restricted Bézier forms (`Net::restricted`,
/// `BSpline::restricted`): the work arrays' size, past the quintic a ring's tubes are fitted with. A
/// higher degree is read by de Boor in intervals.
pub(crate) const BEZIER: usize = 8;

/// How many of a Bézier form's control points over `x` differ, of degree `deg`: one over a point.
fn points(x: [f64;2],deg: usize) -> usize { if x[0] == x[1] { 1 } else { deg+1 } }

/// `b` grown by `w` each way, as intervals (`Iv::ANY` where it is not finite).
fn grown(b: Box3,w: f64) -> I3 {
    std::array::from_fn(|c| if b.0[c].is_finite() && b.1[c].is_finite() && w.is_finite() { Iv::new(b.0[c]-w,b.1[c]+w) } else { Iv::ANY })
}

/// **What rounding may move a restricted Bézier form's control points by**: blossoming is
/// `deg` rounds of convex combinations, each a few units in the last place of the largest
/// coordinate `m` it combines, and the ratios' own rounding as much again — for both ways of a net
/// `deg` the sum of its degrees. Generous, and far below any tolerance read through it.
fn rounding(deg: usize,m: f64) -> f64 { 64.*(deg+1) as f64*f64::EPSILON*m+f64::MIN_POSITIVE }

/// One way of a tensor spline's span: its knots, its degree, the span, and the stretch it is
/// restricted to.
type Way<'a> = (&'a [f64],usize,usize,[f64;2]);
/// A span's poles, or a difference net's, each of `L` coordinates, by row and place along it.
type Grid<const L: usize,const M: usize> = [[[f64;L];M];M];
/// De Boor's ratios one way of a span, and how many control points of its stretch differ.
type Across<'a,const M: usize> = (&'a Ratios<M>,usize);

/// **A tensor spline's span restricted to a box, its control points each handed to `each`** in one
/// order whatever the poles: `poles[i][j]` (`i ≤ du`, `j ≤ dv`) those reaching it, each row carried
/// to its Bézier points over the box's second side, then each column of those over its first — the
/// patch over the box lies in their hull.
#[inline(always)]
fn tensor<const L: usize,const M: usize>(poles: &Grid<L,M>,du: usize,(ru,nu): Across<M>,(rv,nv): Across<M>,mut each: impl FnMut([f64;L])) {
    let mut rows = [[[0.;L];M];M];
    for i in 0..=du { rv.blossoms(&poles[i],&mut rows[i][..nv]) }
    let mut out = [[0.;L];M];
    for j in 0..nv {
        let col: [[f64;L];M] = std::array::from_fn(|i| rows[i][j]);
        ru.blossoms(&col,&mut out[..nu]);
        for &q in &out[..nu] { each(q) }
    }
}

/// `tensor` of the poles `pole(i, j)`, the ratios each way read for it.
fn tensor_each(each: &mut dyn FnMut(V),pole: &dyn Fn(usize,usize) -> V,(uk,du,k,a): Way,(vk,dv,l,b): Way) {
    let poles: Grid<3,BEZIER> = std::array::from_fn(|i| std::array::from_fn(|j| if i <= du && j <= dv { pole(i,j) } else { [0.;3] }));
    let (ru,rv) = (Ratios::new(uk,k,du,a),Ratios::new(vk,l,dv,b));
    tensor(&poles,du,(&ru,points(a,du)),(&rv,points(b,dv)),each)
}

/// The largest coordinate of `poles[i][j]` over `i ≤ di`, `j ≤ dj`.
fn most<const L: usize,const M: usize>(poles: &Grid<L,M>,di: usize,dj: usize) -> f64 {
    let mut x = 0f64;
    for row in &poles[..=di] { for q in &row[..=dj] { for y in q { x = x.max(y.abs()) } } }
    x
}

/// The knot gaps a difference of degree `deg` on `knots` at span `at` divides by, one past the
/// last of them; `None` where one is empty.
fn gaps<const M: usize>(knots: &[f64],at: usize,deg: usize) -> Option<[f64;M]> {
    let g: [f64;M] = std::array::from_fn(|i| if i < deg { knots[at+i+1]-knots[at-deg+i+1] } else { 1. });
    g.iter().all(|x| *x > 0.).then_some(g)
}

/// The least of the gaps a difference of degree `deg` divides by.
fn narrowest(gaps: &[f64],deg: usize) -> f64 { gaps[..deg].iter().fold(f64::INFINITY,|x,&y| x.min(y)) }

/// **The difference net along `u` (`way` 0) or `v`** of a span's poles, `deg` its degree that way
/// and `gap` the knot gaps there: its poles `deg (P' − P) / gap`, those past `[di, dj]` nought.
#[inline(always)]
fn net_differences<const L: usize,const M: usize>(poles: &Grid<L,M>,way: usize,deg: usize,gap: &[f64;M],[di,dj]: [usize;2]) -> Grid<L,M> {
    let mut out = [[[0.;L];M];M];
    for i in 0..=di {
        for j in 0..=dj {
            let (x,y,g) = if way == 0 { (poles[i+1][j],poles[i][j],gap[i]) } else { (poles[i][j+1],poles[i][j],gap[j]) };
            out[i][j] = std::array::from_fn(|c| deg as f64*(x[c]-y[c])/g);
        }
    }
    out
}

impl BSpline {
    /// **A non-rational curve's point and rate over `[a, b]` within its domain, by its pieces'
    /// Bézier forms restricted to the stretch**: over each knot span the stretch reaches, the
    /// blossoms at its ends (`blossom`) — the piece over the stretch lies in their hull — and its
    /// rate's, a spline of a degree less on the poles' differences; each hull widened by its
    /// rounding (`rounding`). `None` where a difference's knot gap is empty. A span the stretch
    /// covers whole read from `forms` where given: the same Bézier points, blossomed once for the
    /// curve (`span_forms`).
    fn restricted(&self,[a,b]: [f64;2],forms: Option<&SpanForms>) -> Option<Patch<1>> {
        let (p,n) = (self.degree,self.poles.len());
        let (k0,k1) = (span(p,&self.knots,n,a),span(p,&self.knots,n,b));
        let (mut at,mut d) = (EMPTY,EMPTY);
        let (mut m,mut md,mut ed) = (0f64,0f64,0f64);
        for k in k0..=k1 {
            if !(self.knots[k] < self.knots[k+1]) { continue }
            let t = [a.max(self.knots[k]),b.min(self.knots[k+1])];
            if !(t[0] <= t[1]) { continue }
            let whole = t == [self.knots[k],self.knots[k+1]];
            let w = match forms.filter(|_| whole) { Some(forms) => forms.spans[k-p]?,None => self.span_form(k,t)? };
            // (each difference's rounding `4 p ε m / gap`, `m` read so far, greatest at the least
            // gap)
            m = m.max(w.m);
            widen(&mut at,w.at);
            widen(&mut d,w.d);
            if p == 0 { continue }
            md = md.max(w.md);
            ed = ed.max(4.*p as f64*f64::EPSILON*m/w.gap);
        }
        Some(Patch {at:grown(at,rounding(p,m)),d:[grown(d,rounding(p,md)+ed)],proved:true})
    }
    /// **Span `k`'s Bézier form restricted to `t`** (`restricted`, `span_forms`): the boxes of its
    /// point's control points over `t` (blossoms of its poles at `t`'s ends) and its rate's, a
    /// spline of a degree less on the poles' differences; its poles' largest coordinate, its
    /// difference poles', and the least knot gap a difference is divided by. `None` where one is
    /// empty.
    fn span_form(&self,k: usize,t: [f64;2]) -> Option<Whole> {
        let p = self.degree;
        let poles = &self.poles[k-p..=k];
        let m = poles.iter().flatten().fold(0f64,|x,y| x.max(y.abs()));
        let (mut at,mut d) = (EMPTY,EMPTY);
        let mut out = [[0.;3];MAX_DEGREE+1];
        let n = points(t,p);
        blossoms(&self.knots,poles,k,p,t,&mut out[..n]);
        for &q in &out[..n] { include(&mut at,q) }
        if p == 0 { include(&mut d,[0.;3]); return Some(Whole {at,d,m,md:0.,gap:f64::INFINITY}) }
        let (mut q,mut md,mut gap) = ([[0.;3];BEZIER],0f64,f64::INFINITY);
        for j in 0..p {
            let g = self.knots[k+j+1]-self.knots[k-p+j+1];
            if !(g > 0.) { return None }
            q[j] = std::array::from_fn(|c| p as f64*(poles[j+1][c]-poles[j][c])/g);
            md = md.max(q[j].iter().fold(0f64,|x,y| x.max(y.abs())));
            gap = gap.min(g);
        }
        let n = points(t,p-1);
        blossoms(&self.knots[1..],&q[..p],k-1,p-1,t,&mut out[..n]);
        for &x in &out[..n] { include(&mut d,x) }
        Some(Whole {at,d,m,md,gap})
    }
}

impl Net {
    /// One smooth contact patch up to and including its upper knot.
    /// Select the polynomial piece from the parent rectangle, even for a
    /// point query on its rim. Keep the original blossom arguments, so
    /// no sliver is lost at a repeated knot. Ordinary enclosures still
    /// take the hull of all spans touched by the closed query box.
    pub(crate) fn contact_span(&self,chart: [[f64;2];2],[u,v]: [[f64;2];2]) -> Option<(Patch<2>,[usize;2])> {
        if self.du >= BEZIER || self.dv >= BEZIER { return None }
        let piece = |p: usize,kn: &[f64],n: usize,[a,b]: [f64;2],[l,h]: [f64;2]| {
            let i = span(p,kn,n,a);
            (kn[i] <= a && a < b && b <= kn[i+1] && a <= l && l <= h && h <= b)
                .then_some((i,h == kn[i+1] && i+1 < n))
        };
        let (k,ku) = piece(self.du,&self.uknots,self.poles.len(),chart[0],u)?;
        let (l,lv) = piece(self.dv,&self.vknots,self.poles[0].len(),chart[1],v)?;
        if !(ku || lv) { return None }
        let at = Some([k,l]);
        let q = self.restricted_either(u,v,at,true)?;
        Some((q,[k,l]))
    }

    /// **Its second partials `S_uu`, `S_uv`, `S_vv` over a box within its domain** (its sides in
    /// order), rational or not, by its spans' Bézier forms restricted to the box (`tensor_each`),
    /// as `restricted` and `restricted_rational` read its point and first partials: in homogeneous
    /// coordinates `(A, W)` read from `about` (a point among the box's poles), the difference nets
    /// taken twice — along `u` twice, along each way once, along `v` twice — each hull widened by a
    /// bound on its rounding; then `S_uu = (A_uu − 2 S_u W_u − S W_uu) / W`, `S_uv = (A_uv − S_u
    /// W_v − S_v W_u − S W_uv) / W` and `S_vv` alike, `S`, `S_u`, `S_v` the box's own enclosure `s`
    /// (`S` less `about`); a polynomial net's `W` is one, its differences nought. What a sheet's
    /// offset's partials are read from (Weingarten's, `offset_enclosed`). `None` where a degree
    /// reaches `BEZIER`, a weight is not positive, or a difference's knot gap is empty.
    pub(crate) fn second_partials(&self,u: [f64;2],v: [f64;2],s: &Patch<2>) -> Option<[I3;3]> {
        self.second_in_spans(u,v,s,None)
    }

    pub(crate) fn second_in_spans(&self,u: [f64;2],v: [f64;2],s: &Patch<2>,piece: Option<[usize;2]>) -> Option<[I3;3]> {
        let (du,dv) = (self.du,self.dv);
        if !(du < BEZIER && dv < BEZIER) { return None }
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        let (uk,vk) = (&self.uknots,&self.vknots);
        let ((k0,k1),(l0,l1)) = match piece {
            Some([k,l]) => ((k,k),(l,l)),
            None => ((span(du,uk,nu,u[0]),span(du,uk,nu,u[1])),(span(dv,vk,nv,v[0]),span(dv,vk,nv,v[1]))),
        };
        let about: V = std::array::from_fn(|k| Iv::of_all(self.poles_over(u,v).map(|q| q[k])).mid());
        let rational = self.weights.is_some();
        let wt = |i: usize,j: usize| self.weights.as_ref().map_or(1.,|w| w[i][j]);
        // the hulls of `W` and its first differences, and of `A`'s and `W`'s second
        let (mut w,mut wu,mut wv) = (EMPTY,EMPTY,EMPTY);
        let (mut auu,mut wuu,mut auv,mut wuv,mut avv,mut wvv) = (EMPTY,EMPTY,EMPTY,EMPTY,EMPTY,EMPTY);
        let (mut most,mut read) = (0f64,false);
        for k in k0..=k1 {
            if !(uk[k] < uk[k+1]) { continue }
            let ua = [u[0].max(uk[k]),u[1].min(uk[k+1])];
            if !(ua[0] <= ua[1]) { continue }
            // the knot gaps a difference of degree `deg` on `kn` at span `at` divides by, and its
            // second's (on `kn[1..]` at `at − 1`): none empty
            let gaps = |kn: &[f64],at: usize,deg: usize| -> Option<[f64;BEZIER]> {
                let g: [f64;BEZIER] = std::array::from_fn(|i| if i < deg { kn[at+i+1]-kn[at+i+1-deg] } else { 1. });
                g.iter().all(|x| *x > 0.).then_some(g)
            };
            let (gu,guu) = (gaps(uk,k,du)?,if du >= 2 { gaps(&uk[1..],k-1,du-1)? } else { [1.;BEZIER] });
            for l in l0..=l1 {
                if !(vk[l] < vk[l+1]) { continue }
                let vb = [v[0].max(vk[l]),v[1].min(vk[l+1])];
                if !(vb[0] <= vb[1]) { continue }
                let (gv,gvv) = (gaps(vk,l,dv)?,if dv >= 2 { gaps(&vk[1..],l-1,dv-1)? } else { [1.;BEZIER] });
                read = true;
                let lifted = |i: usize,j: usize| -> V { let (p,x) = (self.poles[k-du+i][l-dv+j],wt(k-du+i,l-dv+j));
                    std::array::from_fn(|c| x*(p[c]-about[c])) };
                let lone = |i: usize,j: usize| -> V { [wt(k-du+i,l-dv+j),0.,0.] };
                // `deg (q_{i+1} − q_i) / gap_i` along `u`, and along `v` with `j`
                let along_u = |q: &dyn Fn(usize,usize) -> V,deg: usize,g: [f64;BEZIER],i: usize,j: usize| -> V {
                    let (x,y) = (q(i+1,j),q(i,j)); std::array::from_fn(|c| deg as f64*(x[c]-y[c])/g[i]) };
                let along_v = |q: &dyn Fn(usize,usize) -> V,deg: usize,g: [f64;BEZIER],i: usize,j: usize| -> V {
                    let (x,y) = (q(i,j+1),q(i,j)); std::array::from_fn(|c| deg as f64*(x[c]-y[c])/g[j]) };
                let mut each = |q: &dyn Fn(usize,usize) -> V,h: &mut Box3,a: Way,b: Way| {
                    tensor_each(&mut |x| { most = most.max(x.iter().fold(0f64,|m,c| m.max(c.abs()))); include(h,x) },q,a,b)
                };
                let (ways_u,ways_v) = ((uk.as_slice(),du,k,ua),(vk.as_slice(),dv,l,vb));
                if rational {
                    each(&lone,&mut w,ways_u,ways_v);
                    if du >= 1 { each(&|i,j| along_u(&lone,du,gu,i,j),&mut wu,(&uk[1..],du-1,k-1,ua),ways_v) }
                    if dv >= 1 { each(&|i,j| along_v(&lone,dv,gv,i,j),&mut wv,ways_u,(&vk[1..],dv-1,l-1,vb)) }
                }
                let families: &[(&dyn Fn(usize,usize) -> V,usize)] = if rational { &[(&lifted,0),(&lone,1)] } else { &[(&lifted,0)] };
                for &(q,f) in families {
                    let (huu,huv,hvv) = if f == 0 { (&mut auu,&mut auv,&mut avv) } else { (&mut wuu,&mut wuv,&mut wvv) };
                    let qu = |i: usize,j: usize| along_u(q,du,gu,i,j);
                    let qv = |i: usize,j: usize| along_v(q,dv,gv,i,j);
                    if du >= 2 { each(&|i,j| along_u(&qu,du-1,guu,i,j),huu,(&uk[2..],du-2,k-2,ua),ways_v) }
                    if du >= 1 && dv >= 1 { each(&|i,j| along_v(&qu,dv,gv,i,j),huv,(&uk[1..],du-1,k-1,ua),(&vk[1..],dv-1,l-1,vb)) }
                    if dv >= 2 { each(&|i,j| along_v(&qv,dv-1,gvv,i,j),hvv,ways_u,(&vk[2..],dv-2,l-2,vb)) }
                }
            }
        }
        if !read { return None }
        // each hull widened by its rounding: blossoms, and two differences over the knot gaps; a
        // hull nothing was put in (a degree too low to differ so) holds nought
        let r = rounding(du+dv,most)*(1.+(du*dv) as f64)*64.;
        let g = |b: Box3| -> I3 { if b == EMPTY { [Iv::point(0.);3] } else { grown(b,r) } };
        let (wt,wu,wv,wuu,wuv,wvv) = if rational {
            (g(w)[0],g(wu)[0],g(wv)[0],g(wuu)[0],g(wuv)[0],g(wvv)[0])
        } else { (Iv::point(1.),Iv::point(0.),Iv::point(0.),Iv::point(0.),Iv::point(0.),Iv::point(0.)) };
        if !(wt.lo() > 0.) { return None }
        let (p,su,sv) = (sub3(s.at,c3(about)),s.d[0],s.d[1]);
        let (auu,auv,avv) = (g(auu),g(auv),g(avv));
        let two = Iv::point(2.);
        let suu: I3 = std::array::from_fn(|c| (auu[c]-two*su[c]*wu-p[c]*wuu)/wt);
        let suv: I3 = std::array::from_fn(|c| (auv[c]-su[c]*wv-sv[c]*wu-p[c]*wuv)/wt);
        let svv: I3 = std::array::from_fn(|c| (avv[c]-two*sv[c]*wv-p[c]*wvv)/wt);
        let out = [suu,suv,svv];
        out.iter().flatten().all(|x| x.0.is_some()).then_some(out)
    }

    /// `restricted`, or a rational net's `restricted_rational`, in tables the size of its degrees.
    fn restricted_either(&self,u: [f64;2],v: [f64;2],piece: Option<[usize;2]>,rates: bool) -> Option<Patch<2>> {
        match (self.weights.is_none(),self.du < 4 && self.dv < 4) {
            (true,true) => self.restricted::<4>(u,v,piece,rates),
            (true,false) => self.restricted::<BEZIER>(u,v,piece,rates),
            (false,true) => self.restricted_rational::<4>(u,v,piece,rates),
            (false,false) => self.restricted_rational::<BEZIER>(u,v,piece,rates),
        }
    }

    /// **The span pairs a box within its domain reaches** — `piece` alone where it is given — each
    /// handed to `each` with the box's part in it, an empty one passed over, until one answers
    /// `None`.
    #[inline(always)]
    fn over_spans(&self,u: [f64;2],v: [f64;2],piece: Option<[usize;2]>,mut each: impl FnMut(usize,usize,[f64;2],[f64;2]) -> Option<()>) -> Option<()> {
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        let (uk,vk) = (&self.uknots,&self.vknots);
        let ((k0,k1),(l0,l1)) = match piece {
            Some([k,l]) => ((k,k),(l,l)),
            None => ((span(self.du,uk,nu,u[0]),span(self.du,uk,nu,u[1])),(span(self.dv,vk,nv,v[0]),span(self.dv,vk,nv,v[1]))),
        };
        for k in k0..=k1 {
            if !(uk[k] < uk[k+1]) { continue }
            let a = [u[0].max(uk[k]),u[1].min(uk[k+1])];
            if !(a[0] <= a[1]) { continue }
            for l in l0..=l1 {
                if !(vk[l] < vk[l+1]) { continue }
                let b = [v[0].max(vk[l]),v[1].min(vk[l+1])];
                if !(b[0] <= b[1]) { continue }
                each(k,l,a,b)?;
            }
        }
        Some(())
    }

    /// **A non-rational net's point and partials over a box within its domain, by its spans'
    /// Bézier patches restricted to it**: over each span pair the box reaches, the patch's control
    /// points over the box (`tensor`) and `S_u`'s, `S_v`'s alike over the difference nets each way,
    /// splines a degree less; each hull widened by its rounding (`rounding`). Tighter than de Boor
    /// read in intervals, which loses the blending's dependence on the one parameter, and read in
    /// floats. `None` where a difference's knot gap is empty. Its partials `Iv::ANY`, unread, where
    /// `rates` does not ask for them; `M` past both its degrees.
    fn restricted<const M: usize>(&self,u: [f64;2],v: [f64;2],piece: Option<[usize;2]>,rates: bool) -> Option<Patch<2>> {
        let (du,dv) = (self.du,self.dv);
        let mut at = EMPTY;
        let mut d = [EMPTY;2];
        // the largest coordinate of its poles, and of its difference nets', and what rounding moved
        // those by (a subtraction and a division each)
        let (mut m,mut md,mut e) = (0f64,[0f64;2],[0f64;2]);
        self.over_spans(u,v,piece,|k,l,a,b| {
            let mut poles = [[[0.;3];M];M];
            for i in 0..=du { poles[i][..=dv].copy_from_slice(&self.poles[k-du+i][l-dv..=l]) }
            m = m.max(most(&poles,du,dv));
            let (ru,rv) = (Ratios::<M>::new(&self.uknots,k,du,a),Ratios::<M>::new(&self.vknots,l,dv,b));
            let (nu,nv) = (points(a,du),points(b,dv));
            tensor(&poles,du,(&ru,nu),(&rv,nv),|q| include(&mut at,q));
            // `S_u`, `S_v`: the difference nets along `u` and along `v` (a degree less, on the
            // knots but the first)
            for (way,deg,knots,s) in [(0,du,&self.uknots,k),(1,dv,&self.vknots,l)] {
                if deg == 0 { include(&mut d[way],[0.;3]); continue }
                let gap = gaps::<M>(knots,s,deg)?;
                if !rates { continue }
                let [di,dj] = if way == 0 { [du-1,dv] } else { [du,dv-1] };
                let q = net_differences(&poles,way,deg,&gap,[di,dj]);
                md[way] = md[way].max(most(&q,di,dj));
                e[way] = e[way].max(4.*deg as f64*f64::EPSILON*m/narrowest(&gap,deg));
                let each = |q| include(&mut d[way],q);
                if way == 0 { tensor(&q,di,(&ru.rate(),points(a,di)),(&rv,nv),each) } else { tensor(&q,di,(&ru,nu),(&rv.rate(),points(b,dj)),each) }
            }
            Some(())
        })?;
        let deg = du+dv;
        let d = std::array::from_fn(|k| if rates { grown(d[k],rounding(deg,md[k])+e[k]) } else { [Iv::ANY;3] });
        Some(Patch {at:grown(at,rounding(deg,m)),d,proved:true})
    }

    /// **A rational net's point and partials over a box within its domain, by its spans' Bézier
    /// patches restricted to it, in homogeneous coordinates** (`restricted`'s, for a canal whose
    /// every section is its arc exactly, `fillet::canal_fitted`): each pole read from `about`, a
    /// point among the poles over the box (`lift`), times its weight, and the weight fourth; the
    /// patch's control points over the box blossomed so (`tensor`), and those of the difference
    /// nets each way. With every weight positive the patch lies in the hull of its control points
    /// carried to their points (each over its own weight); its partials are `(A' − P W') / W`, each
    /// term the hull of its control points, which close about the patch as the box narrows where
    /// de Boor's algorithm read in intervals does not. `None` where a weight over the box is not
    /// positive or a difference's knot gap is empty. `rates` and `M` are `restricted`'s.
    fn restricted_rational<const M: usize>(&self,u: [f64;2],v: [f64;2],piece: Option<[usize;2]>,rates: bool) -> Option<Patch<2>> {
        let weights = self.weights.as_ref()?;
        let (du,dv) = (self.du,self.dv);
        // (across a few spans, each one's own and then the hull: where a knot is as many times over
        // as the degree the homogeneous partials step though the net's own do not, as a rational
        // curve's rate does, `BSpline::enclosed_with`)
        if piece.is_none() && rates {
            let mut cells: Vec<[usize;2]> = Vec::new();
            self.over_spans(u,v,None,|k,l,_,_| { cells.push([k,l]); Some(()) })?;
            if (2..=WIDE).contains(&cells.len()) {
                return cells.into_iter().map(|c| self.restricted_rational::<M>(u,v,Some(c),rates)).reduce(|x,y| Some(x?.hull(y?)))?
            }
        }
        let hull: I3 = {
            let mut h = EMPTY;
            for q in self.poles_over(u,v) { include(&mut h,q) }
            std::array::from_fn(|k| Iv::new(h.0[k],h.1[k]))
        };
        let about = hull.map(Iv::mid);
        // the point's control points carried over their weights, the homogeneous ones' hull and the
        // weights', and the difference nets' each way
        let (mut at,mut a) = (EMPTY,([f64::INFINITY;4],[f64::NEG_INFINITY;4]));
        let mut d = [a;2];
        let take = |h: &mut ([f64;4],[f64;4]),q: [f64;4]| for c in 0..4 { h.0[c] = h.0[c].min(q[c]); h.1[c] = h.1[c].max(q[c]); };
        let (mut m,mut md,mut e) = (0f64,0f64,0f64);
        self.over_spans(u,v,piece,|k,l,ua,vb| {
            let mut poles = [[[0.;4];M];M];
            for i in 0..=du {
                let (row,ws) = (&self.poles[k-du+i][l-dv..=l],&weights[k-du+i][l-dv..=l]);
                for j in 0..=dv {
                    let (p,x) = (row[j],ws[j]);
                    poles[i][j] = [x*(p[0]-about[0]),x*(p[1]-about[1]),x*(p[2]-about[2]),x];
                }
            }
            m = m.max(most(&poles,du,dv));
            let (ru,rv) = (Ratios::<M>::new(&self.uknots,k,du,ua),Ratios::<M>::new(&self.vknots,l,dv,vb));
            let (nu,nv) = (points(ua,du),points(vb,dv));
            let mut positive = true;
            tensor(&poles,du,(&ru,nu),(&rv,nv),|q| {
                positive &= q[3] > 0.;
                take(&mut a,q);
                include(&mut at,[q[0]/q[3],q[1]/q[3],q[2]/q[3]]);
            });
            if !positive { return None }
            for (way,deg,knots,s) in [(0,du,&self.uknots,k),(1,dv,&self.vknots,l)] {
                if deg == 0 { take(&mut d[way],[0.;4]); continue }
                let gap = gaps::<M>(knots,s,deg)?;
                if !rates { continue }
                let [di,dj] = if way == 0 { [du-1,dv] } else { [du,dv-1] };
                let q = net_differences(&poles,way,deg,&gap,[di,dj]);
                md = md.max(most(&q,di,dj));
                e = e.max(4.*deg as f64*f64::EPSILON*m/narrowest(&gap,deg));
                let each = |q| take(&mut d[way],q);
                if way == 0 { tensor(&q,di,(&ru.rate(),points(ua,di)),(&rv,nv),each) } else { tensor(&q,di,(&ru,nu),(&rv.rate(),points(vb,dj)),each) }
            }
            Some(())
        })?;
        // a hull's point and its weight, grown
        let parted = |h: ([f64;4],[f64;4]),by: f64| -> (I3,Iv) {
            let xyz = |x: [f64;4]| [x[0],x[1],x[2]];
            let w = |x: [f64;4]| [x[3],0.,0.];
            (grown((xyz(h.0),xyz(h.1)),by),grown((w(h.0),w(h.1)),by)[0])
        };
        let deg = du+dv;
        let (r,rd) = (rounding(deg,m),rounding(deg,md)+e);
        let (a,wt) = parted(a,r);
        if !(wt.lo() > 0.) { return None }
        // (each carried control point moved by its terms' rounding over the least weight)
        let moved = r/wt.lo()*(1.+a.iter().fold(0f64,|x,c| x.max(c.lo().abs()).max(c.hi().abs()))/wt.lo());
        let p: I3 = meet3(grown(at,moved),std::array::from_fn(|c| a[c]/wt));
        let d = d.map(|h| if rates { let (da,dw) = parted(h,rd); std::array::from_fn(|c| (da[c]-p[c]*dw)/wt) } else { [Iv::ANY;3] });
        Some(Patch {at:meet3(add3(p,c3(about)),hull),d,proved:true})
    }

    /// **A net's point and partials over the poles `rows × cols` reach, by hulls** (not rational):
    /// its point in its poles' hull, `S_u` in the hull of `p (P_{i+1,j} − P_{i,j}) / (u_{i+p+1} −
    /// u_{i+1})` over those poles, `S_v` likewise — each difference read in floats and widened by
    /// its rounding (a subtraction and a division, a few units in its last place), the hull's ends
    /// exact. A box past the domain, where the net is read clamped, holds nought in that partial too.
    fn hulled(&self,[i0,i1]: [usize;2],[j0,j1]: [usize;2],past_u: bool,past_v: bool) -> Patch<2> {
        let widened = |lo: f64,hi: f64| {
            let e = 8.*f64::EPSILON;
            Iv::new(lo-e*lo.abs()-f64::MIN_POSITIVE,hi+e*hi.abs()+f64::MIN_POSITIVE)
        };
        let mut at = [(f64::INFINITY,f64::NEG_INFINITY);3];
        let (mut su,mut sv) = ([(f64::INFINITY,f64::NEG_INFINITY);3],[(f64::INFINITY,f64::NEG_INFINITY);3]);
        let take = |h: &mut [(f64,f64);3],x: V| for k in 0..3 { h[k].0 = h[k].0.min(x[k]); h[k].1 = h[k].1.max(x[k]); };
        for i in i0..=i1 {
            for j in j0..=j1 {
                let q = self.poles[i][j];
                take(&mut at,q);
                if i < i1 {
                    let gap = self.uknots[i+self.du+1]-self.uknots[i+1];
                    if gap > 0. { let r = self.poles[i+1][j]; take(&mut su,std::array::from_fn(|k| self.du as f64*(r[k]-q[k])/gap)) }
                }
                if j < j1 {
                    let gap = self.vknots[j+self.dv+1]-self.vknots[j+1];
                    if gap > 0. { let r = self.poles[i][j+1]; take(&mut sv,std::array::from_fn(|k| self.dv as f64*(r[k]-q[k])/gap)) }
                }
            }
        }
        let iv = |h: (f64,f64),past: bool| if h.0 <= h.1 { let x = widened(h.0,h.1); if past { x.hull(Iv::point(0.)) } else { x } } else { Iv::point(0.) };
        Patch {at:at.map(|h| Iv::new(h.0,h.1)),d:[su.map(|h| iv(h,past_u)),sv.map(|h| iv(h,past_v))],proved:true}
    }
}

// ---------------------------------------------------------------------------------------------
// Curves

impl Enclosed<1> for Curve {
    fn enclose(&self,[t]: [[f64;2];1]) -> Patch<1> {
        let tv = iv(t);
        let conic = |f: &Frame,a: f64,b: f64| { let (at,d) = conic_at(f,a,b,tv); Patch {at,d:[d],proved:true} };
        match self {
            Curve::Line {p,d} => Patch {at:add3(c3(*p),scale3(c3(*d),tv)),d:[c3(*d)],proved:true},
            Curve::Circle(f,r) => conic(f,*r,*r),
            Curve::Ellipse(f,a,b) => conic(f,*a,*b),
            Curve::BSpline(b) => {
                // (a long curve's whole spans' forms kept for it, where the stretch is wide: wider
                // than `WIDE` of its spans on average — counted by its knots instead, a narrow
                // stretch over dense knots of a curve read once had its every span blossomed for
                // nothing, and the coin turned about its rim judged a sixth slower)
                let n = b.poles.len()-b.degree;
                let wide = n >= FORMED_SPANS && b.weights.is_none() && b.degree < BEZIER && {
                    let [lo,hi] = b.domain();
                    (t[1]-t[0]).abs() > WIDE as f64*(hi-lo)/n as f64
                };
                b.enclosed_with([t],wide.then(|| span_forms(b)))
            }
            Curve::Traced(c) => c.enclose([t]),
            Curve::Affine(m) => {
                // the preimage's parameter `(t − b)/a`, and the derivative over `a`
                let (a,b) = (Iv::point(m.at[0]),Iv::point(m.at[1]));
                let Some(local) = ((tv-b)/a).bounds() else { return Patch::ANY };
                let p = m.of.enclose([local]);
                Patch {at:affine_point(&m.map,p.at),d:[scale3(affine_vector(&m.map,p.d[0]),Iv::point(1.)/a)],proved:p.proved}
            }
            Curve::Defined(d) => d.enclose(t),
        }
    }
}

/// **The unit normal of an analytic surface at a point of it, and its rate along a curve on it**:
/// `N(q)` along `S_u × S_v` and `N'(q) q'`, enclosed from the point's and the rate's enclosures —
/// a plane's `z`; a cylinder's `ρ̂` and a cone's `cos α ρ̂ − sin α z`, `ρ̂` the unit direction from
/// the axis, its rate `(q' − ρ̂ (ρ̂ · q'))/ρ` in the frame's plane; a sphere's `(q − o)/r`; a
/// ring torus's `(q − c)/r`, `c = big ρ̂` the middle circle's point nearest. `None` for any other
/// kind (a lemon's middle circle crosses its axis), and where `ρ` may be nothing.
pub(crate) fn normal_at(s: &Surface,q: I3,dq: I3) -> Option<(I3,I3)> {
    use crate::util::fmath::Det;
    if !matches!(*s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) { return None }
    let f = *s.frame();
    let (l,dl) = (frame_local(&f,q),frame_dir_local(&f,dq));
    let zero = Iv::point(0.);
    // the unit direction from the axis in the frame's plane, and its rate
    let radial = || -> Option<([Iv;2],[Iv;2])> {
        let rho = (l[0].square()+l[1].square()).sqrt();
        if !(rho.lo() > 0.) { return None }
        let e = [l[0]/rho,l[1]/rho];
        let along = e[0]*dl[0]+e[1]*dl[1];
        Some((e,[(dl[0]-e[0]*along)/rho,(dl[1]-e[1]*along)/rho]))
    };
    let (n,dn) = match *s {
        Surface::Plane(_) => ([zero,zero,Iv::point(1.)],[zero;3]),
        Surface::Cylinder(..) => { let (e,de) = radial()?; ([e[0],e[1],zero],[de[0],de[1],zero]) }
        Surface::Cone(_,_,a) => {
            let (sa,ca) = a.dsin_cos();
            let (e,de) = radial()?;
            let c = Iv::point(ca);
            ([c*e[0],c*e[1],Iv::point(-sa)],[c*de[0],c*de[1],zero])
        }
        Surface::Sphere(_,r) => { let k = Iv::point(1.)/Iv::point(r); (l.map(|x| x*k),dl.map(|x| x*k)) }
        Surface::Torus(_,big,r) if big >= r => {
            let (e,de) = radial()?;
            let (b,k) = (Iv::point(big),Iv::point(1.)/Iv::point(r));
            ([(l[0]-b*e[0])*k,(l[1]-b*e[1])*k,l[2]*k],[(dl[0]-b*de[0])*k,(dl[1]-b*de[1])*k,dl[2]*k])
        }
        _ => return None,
    };
    Some((frame_dir(&f,n),frame_dir(&f,dn)))
}

/// An affine map's image of a point, enclosed.
pub(crate) fn affine_point(a: &crate::affine::Affine,p: I3) -> I3 { add3(affine_vector(a,p),c3(a.t)) }
/// An affine map's image of a vector, enclosed.
pub(crate) fn affine_vector(a: &crate::affine::Affine,v: I3) -> I3 { std::array::from_fn(|i| dot3(c3(a.m[i]),v)) }

/// A curve read exactly in a frame (`turned::Exact`), its jets in intervals: over a stretch where
/// a reading leaves its domain (a root of an interval reaching below nought, a quotient by one
/// holding it — an interval's overestimate over a wide stretch), its halves, eight times at most,
/// and their hull.
pub(crate) fn exact(c: &dyn ExactJets,t: [f64;2]) -> Patch<1> { exact_within(c,[t[0].min(t[1]),t[0].max(t[1])],8) }

fn exact_within(c: &dyn ExactJets,[a,b]: [f64;2],depth: usize) -> Patch<1> {
    let (l,f) = c.jets(Iv::new(a,b));
    let p = Patch {at:frame_at(&f,l[0]),d:[frame_dir(&f,l[1])],proved:true};
    if p.bounded() || depth == 0 || !(b > a) { return p }
    let m = 0.5*(a+b);
    let (x,y) = (exact_within(c,[a,m],depth-1),exact_within(c,[m,b],depth-1));
    x.hull(y)
}

/// What `exact` reads of a `turned::Exact` curve (its generic `local` is not object safe).
pub(crate) trait ExactJets { fn jets(&self,t: Iv) -> ([I3;2],Frame); }
impl<E: crate::turned::Exact> ExactJets for E {
    fn jets(&self,t: Iv) -> ([I3;2],Frame) {
        let l = self.local(Jet::at(t));
        ([l.map(|j| j.v),l.map(|j| j.d)],*self.frame())
    }
}

impl Enclosed<1> for Traced {
    /// **A trace's stretch, proved** (#1034, the module's): a stretch within one of its stretches
    /// between points by its own certificate (`traced_piece`), one reaching across points the hull
    /// of its two end pieces and the whole stretches between (each certified once,
    /// `traced_wholes`); any piece no certificate holds read by the trace's own error bound
    /// (`traced_measured`), and the whole then said measured (`proved` false). On a sheet, proved
    /// whole (`sheet_stretch`) or measured whole.
    fn enclose(&self,[t]: [[f64;2];1]) -> Patch<1> {
        let (a,b) = (t[0].min(t[1]),t[0].max(t[1]));
        let m = self.pts.len()-1;
        if m == 0 || !(a.is_finite() && b.is_finite()) { return traced_measured(self,[a,b]) }
        // (on a sheet a stretch some piece of which is not proved is measured whole, not piece by
        // piece: a sheet's point costs a foot searched)
        if on_sheet(self) { return sheet_stretch(self,[a,b]).unwrap_or_else(|| traced_measured(self,[a,b])) }
        // a closed trace's stretch reaching once round or more is every stretch
        if self.closed && b-a >= m as f64 {
            return *self.read().whole.get_or_init(|| traced_wholes(self).iter().copied().reduce(Patch::hull).unwrap())
        }
        // the pieces: `[a, b]` cut at the points between (an open trace's parameter runs on past
        // its ends on its end stretches: no cut there), the end pieces each within one stretch,
        // the whole stretches between
        let mut points = self.points_within([a,b]);
        if !self.closed { points.retain(|&(_,j)| j > 0 && j < m) }
        let piece = |w: [f64;2]| traced_piece(self,w,None,4).unwrap_or_else(|| traced_measured(self,w));
        let (Some(&(first,_)),Some(&(last,_))) = (points.first(),points.last()) else { return piece([a,b]) };
        let ends = piece([a,first]).hull(piece([last,b]));
        if points.len() < 2 { return ends }
        let wholes = traced_wholes(self);
        points[..points.len()-1].iter().fold(ends,|out,&(_,j)| out.hull(wholes[j]))
    }
}

/// Whether a trace lies on a surface whose normals' turning has no bound in closed form
/// (`curvature_bounded`): one certified in both surfaces' parameters (`sheets`).
fn on_sheet(tr: &Traced) -> bool { !curvature_bounded(&tr.a) || !curvature_bounded(&tr.b) }

/// **A stretch of a trace on a sheet, proved**: cut at the trace's points as any trace's is, each
/// whole stretch between two certified once, when first reached, and an end piece in as many halves
/// as a whole one where the stretch it lies in is proved, at once or not at all where it is not (a
/// touch's, whose every piece would be halved to the last). `None` where some piece is not proved.
fn sheet_stretch(tr: &Traced,[a,b]: [f64;2]) -> Option<Patch<1>> {
    let r = tr.read();
    let m = tr.pts.len()-1;
    let proofs = r.proofs.get_or_init(|| (0..m).map(|_| std::sync::OnceLock::new()).collect());
    let whole = |i: usize| *proofs[i].get_or_init(|| traced_piece(tr,[r.at[i],r.at[i+1]],Some((r.nodes[i],r.nodes[i+1])),4));
    if tr.closed && b-a >= m as f64 { return (0..m).map(whole).reduce(|x,y| Some(x?.hull(y?)))? }
    let mut points = tr.points_within([a,b]);
    if !tr.closed { points.retain(|&(_,j)| j > 0 && j < m) }
    let piece = |w: [f64;2]| traced_piece(tr,w,None,if whole(tr.locate(w[0]).0).is_some() { 4 } else { 0 });
    let (Some(&(first,_)),Some(&(last,_))) = (points.first(),points.last()) else { return piece([a,b]) };
    let mut out = piece([a,first])?.hull(piece([last,b])?);
    for &(_,j) in &points[..points.len()-1] { out = out.hull(whole(j)?) }
    Some(out)
}

/// Each whole stretch of a trace between two of its points, enclosed once (`traced_piece` from its
/// points as the trace holds them, `traced::Read::nodes`), its measured bound where no certificate
/// holds.
fn traced_wholes(tr: &Traced) -> &Vec<Patch<1>> {
    let r = tr.read();
    r.wholes.get_or_init(|| (0..tr.pts.len()-1).map(|i| {
        let w = [r.at[i],r.at[i+1]];
        traced_piece(tr,w,Some((r.nodes[i],r.nodes[i+1])),4).unwrap_or_else(|| traced_measured(tr,w))
    }).collect())
}

/// **A surface's unit normal at `p` and how far it can turn within `r` of `p`**: the unit gradient
/// of its signed distance there, and the bound on that distance's Hessian over the ball
/// (`ssi::curvature_bound`: a plane, a cylinder, a cone, a sphere, a torus, a quadric's affine
/// image) times `r` — by the mean value, no gradient within the ball stands farther from it.
/// `None` on any other surface, or where the ball reaches an axis, a centre or a focus.
fn turn_within(s: &Surface,p: V,r: f64) -> Option<(V,f64)> {
    let k = curvature_bound(s,p,r)?;
    let n = crate::util::space::normalised(s.side(p).1)?;
    let w = k*r+4.*f64::EPSILON;
    w.is_finite().then_some((n,w))
}

/// **A piece `[a, b]` of a trace within one stretch between its points, proved** (#1034): its
/// ends `p₀ = C(a)` and `p₁ = C(b)` read, `u` the unit chord between, and an arc length `ℓ`
/// guessed. Within `ℓ` of `p₀` each surface's gradient stands within `δ = κ ℓ` of its unit
/// normal at `p₀` (`turn_within`), so their cross product `W` within `ε = δ_a + δ_b + δ_a δ_b` of
/// `W₀ = n_a × n_b`, `|W₀| = sin θ₀`: the meeting's tangent `T = W / |W|` there is within the
/// angle `φ = asin(ε / sin θ₀)` of `T₀`, and turned to `u`, `u · T ≥ c = cos(∠(u, T₀) + φ)`. Where
/// `c > 0` no two gradients there stand square to `u` — the system of both surfaces and a plane
/// square to `u` has a Jacobian no point of the ball makes singular, and holds one solution in it
/// at most — and the meeting run from `p₀` along `T` climbs `u` at a rate of `c` at least while it
/// is within `ℓ` of `p₀`, so it reaches `u · x = u · p₁` within `|p₁ − p₀| / c` of arc; where that
/// is at most `ℓ` it never left the ball on the way, and the point it reached is `p₁`, the one
/// solution there. So the arc from `p₀` to `p₁` is no longer than `ℓ`, lies within `ℓ` of both,
/// and by the mean value in `p₀ + [0, ℓ] T` and `p₁ − [0, ℓ] T`, `T` within `2 sin(φ/2)` of `T₀`;
/// its rate is `T` times the guess's speed along it, `T · g'`, `g'` the guess's rate enclosed over
/// the piece (`traced::Read::rate_over`). Each is grown by what the two ends stand off the
/// surfaces over the sine between them, and the rate by a part in 10⁸ for the projection's own turn
/// off `T Tᵀ`. A piece whose chord is lost in rounding is no longer than its rate over it
/// allows, and lies that near either end. On a sheet the arc and the two normals' spread are
/// `sheets::arc`'s, over a box of both surfaces' parameters, and the rest is read alike. Halved,
/// `depth` times at most, where `ℓ` is not shown; `None` where it is not shown then, or where the
/// two stand within `traced::CLEAR` of tangent (its rate there is differenced: `Traced::d1`).
fn traced_piece(tr: &Traced,[a,b]: [f64;2],ends: Option<(V,V)>,depth: usize) -> Option<Patch<1>> {
    use crate::util::space::{cross,distance,dot,norm,scale,sub};
    let (i,f0) = tr.locate(a);
    let f1 = f0+(b-a)/tr.read().span(i);
    let (p0,p1) = ends.unwrap_or_else(|| (tr.at(a),tr.at(b)));
    let chord = distance(p0,p1);
    let scale_of = p0.iter().chain(p1.iter()).fold(0f64,|m,x| m.max(x.abs()));
    let round = 16.*f64::EPSILON*(1.+scale_of);
    let split = |depth: usize| -> Option<Patch<1>> {
        if depth == 0 || !(b > a) { return None }
        let (m,pm) = (0.5*(a+b),tr.at(0.5*(a+b)));
        Some(traced_piece(tr,[a,m],Some((p0,pm)),depth-1)?.hull(traced_piece(tr,[m,b],Some((pm,p1)),depth-1)?))
    };
    let ball = |p: V,r: f64| grown((p,p),r);
    // the guess's rate over the piece, and the longest arc it can run along: what a piece too short
    // for a chord of its own (a point, or a rounding or two of the parameter across a point of the
    // trace) lies within of either end
    let g = tr.read().rate_over(tr,i,[f0,f1]);
    let run = 2.*norm(g.map(|y| y.mag()))*(b-a)+round;
    // the piece's own arc from the two surfaces' normals `(n, δ)` over a set holding it: its point
    // and rate, `along` its chord's direction where it has one, within `len` of either end, `off`
    // what the ends stand off the surfaces and `margin` off the arc
    let read = |[(na,da),(nb,db)]: [(V,f64);2],along: Option<V>,len: &dyn Fn(f64) -> Option<f64>,off: f64,margin: f64,within: Option<I3>| -> Option<Patch<1>> {
        let w0 = cross(na,nb);
        let sin0 = norm(w0);
        let eps = da+db+da*db+4.*f64::EPSILON;
        // (the two surfaces clear of tangent all over the set: the rate is read in closed form)
        if !(sin0-eps >= crate::traced::CLEAR) { return None }
        let phi = (eps/sin0).dasin()*(1.+1e-12);
        let t0 = scale(w0,if along.is_some_and(|u| dot(w0,u) < 0.) { -1./sin0 } else { 1./sin0 });
        let c = along.map_or(1.,|u| (dot(u,t0).clamp(-1.,1.).dacos()*(1.+1e-12)+phi).dcos());
        if !(c > 0.) { return None }
        let len = len(c)?;
        let t = ball(t0,2.*(0.5*phi).dsin()+4.*f64::EPSILON);
        let margin = round+margin+2.*off/(sin0-eps);
        let reach = Iv::new(0.,len);
        let mut at = meet3(ball(p0,len),ball(p1,len));
        if along.is_some() { at = meet3(at,meet3(add3(c3(p0),scale3(t,reach)),sub3(c3(p1),scale3(t,reach)))) }
        if let Some(w) = within { at = meet3(at,w) }
        let at = at.map(|x| widened(x,margin));
        // the rate: `T (T · g')`
        let d = scale3(t,dot3(t,g)).map(|x| widened(x,1e-8*x.mag()+round*norm(g.map(|y| y.mag()))));
        let p = Patch {at,d:[d],proved:true};
        p.bounded().then_some(p)
    };
    if on_sheet(tr) {
        let charts = tr.read().charts.get_or_init(|| sheets::charts(tr,&tr.read().nodes));
        let near: [Option<_>;2] = { let [p,q] = if f0 <= 0.5 { [charts[i],charts[i+1]] } else { [charts[i+1],charts[i]] }; std::array::from_fn(|k| p[k].or(q[k])) };
        let surfaces = [&tr.a,&tr.b];
        let mut feet = [[[0.;2];2];2];
        for k in 0..2 {
            feet[0][k] = sheets::foot(surfaces[k],p0,Some(near[k]?))?;
            feet[1][k] = sheets::foot(surfaces[k],p1,Some(feet[0][k]))?;
        }
        // (a sheet's point is known to its foot's rounding: a chord no longer than a few of them says
        // nothing of the way the arc runs, and the meeting's own tangent does)
        let off = (0..2).flat_map(|k| [distance(surfaces[k].point(feet[0][k]),p0),distance(surfaces[k].point(feet[1][k]),p1)]).fold(round,f64::max);
        let short = chord <= 256.*off;
        let u = if short {
            let n = |k: usize| { let (_,u,v) = surfaces[k].d1(feet[0][k]); cross(u,v) };
            crate::util::space::normalised(cross(n(0),n(1)))?
        } else { scale(sub(p1,p0),1./chord) };
        let run = run.max(chord)+2.*off;
        let Some(arc) = sheets::arc(surfaces,[p0,p1],feet,u,if short { run } else { 0. }) else { return split(depth) };
        // (climbing `u` at `c` at least, it is no longer than what it climbs over `c`)
        let len = |c: f64| Some(if short { run } else { (chord+2.*arc.margin)/c*(1.+1e-12)+round });
        return read(arc.normals,(!short).then_some(u),&len,off,arc.margin,(!short).then_some(arc.at)).or_else(|| split(depth))
    }
    let off = [p0,p1].iter().map(|&p| tr.a.implicit(p).abs().max(tr.b.implicit(p).abs())).fold(0.,f64::max);
    let (along,mut len) = if chord > round { (Some(scale(sub(p1,p0),1./chord)),chord*(1.+1e-9)+round) } else { (None,run.max(chord)) };
    for _ in 0..6 {
        let (Some(na),Some(nb)) = (turn_within(&tr.a,p0,len),turn_within(&tr.b,p0,len)) else { return None };
        // (grown past what it needs by twice what `c` falls short of one: the ball grows with it,
        // and `c` falls with the ball by about as much again)
        let grow = std::cell::Cell::new(None);
        let held = |c: f64| if chord/c > len && along.is_some() { grow.set(Some(chord/c*(1.+2.*(1.-c))+round)); None } else { Some(len) };
        if let Some(p) = read([na,nb],along,&held,off,0.,None) { return Some(p) }
        match grow.get() { Some(l) => len = l,None => return split(depth) }
    }
    split(depth)
}

/// **A trace's own error bound**, where no certificate holds (`traced_piece`): its points at five
/// places across the stretch and its own points within it (each already on both surfaces), hulled
/// and grown by the longest chord between them — what a curve between two points pulled onto both
/// surfaces can stray by — and its derivative the hull of its rates at those five places and, over
/// a stretch reaching past one segment, of the chords of every segment it reaches, grown by twice
/// their spread. Measured: `proved` false.
fn traced_measured(tr: &Traced,[a,b]: [f64;2]) -> Patch<1> {
    let m = tr.pts.len().saturating_sub(1);
    if m == 0 { return Patch {proved:false,..Patch::ANY} }
    // (a point read once: its five places are one)
    let samples: Vec<(f64,(V,V))> = (0..if b > a { 5 } else { 1 }).map(|k| a+(b-a)*k as f64/4.).map(|s| (s,tr.d1(s))).collect();
    let mut pts: Vec<(f64,V)> = samples.iter().map(|e| (e.0,e.1.0)).collect();
    let within = tr.points_within([a,b]);
    pts.extend(within.iter().map(|&(t,j)| (t,tr.pts[j])));
    pts.sort_by(|x,y| x.0.total_cmp(&y.0));
    // the rates: at the five places, and each chord's mean rate over the stretches reached
    let mut rates: Vec<V> = samples.iter().map(|e| e.1.1).collect();
    if !within.is_empty() {
        let read = tr.read();
        let first = tr.locate(a).0;
        for i in std::iter::once(first).chain(within.iter().filter_map(|&(_,j)| (j < m).then_some(j))) {
            rates.push(crate::util::space::scale(crate::util::space::sub(tr.pts[i+1],tr.pts[i]),1./read.span(i)));
        }
    }
    let chord = pts.windows(2).map(|w| crate::util::space::distance(w[0].1,w[1].1)).fold(0.,f64::max);
    let scale = pts.iter().map(|p| p.1.iter().fold(0f64,|m,x| m.max(x.abs()))).fold(0.,f64::max);
    // (a point of it its projected point, to a few units of the coordinates' rounding: a wider
    // margin, read through a quartic's cancelling terms, proved no sign anywhere near nought)
    let at: I3 = std::array::from_fn(|k| widened(Iv::of_all(pts.iter().map(|p| p.1[k])),chord+16.*f64::EPSILON*(1.+scale)));
    let d: I3 = std::array::from_fn(|k| {
        let h = Iv::of_all(rates.iter().map(|r| r[k]));
        widened(h,(2.*(h.hi()-h.lo())).max(1e-9*h.mag()))
    });
    Patch {at,d:[d],proved:false}
}

/// `x` widened by `by` either way.
fn widened(x: Iv,by: f64) -> Iv { Iv::new(x.lo()-by,x.hi()+by) }

/// How far from a held ruling, in radians of the screw's turn, a cut is read by its divided
/// differences there (`SheetCut::u_held`), and the terms of their series read: past the last of
/// them stands less than a double's rounding.
const HELD: f64 = 0.1;
const SERIES: usize = 10;

/// How finely `SheetCut::on_patch` halves the cut's parameter: to `2^-40` of it.
const ON_PATCH_DEPTH: usize = 40;

impl Enclosed<1> for SheetCut {
    /// `C(v) = S(u(v), v)`, `C' = S_u u' + S_v`, `u = −α/β` (the module's).
    fn enclose(&self,[t]: [[f64;2];1]) -> Patch<1> {
        let (a,b) = (t[0].min(t[1]),t[0].max(t[1]));
        let Some((u,du)) = self.u_enclosed([a,b]) else { return Patch::ANY };
        let Some(us) = u.bounds() else { return Patch::ANY };
        let s = self.blend.enclose([us,[a,b]]);
        Patch {at:s.at,d:[add3(scale3(s.d[0],du),s.d[1])],proved:s.proved}
    }
}

impl SheetCut {
    /// `α` and `β` at the jet `v`: `α = n·S(0, v) − h`, `β = n·S_u(v)` (`coefficients`), written
    /// once over `Num`.
    pub(crate) fn alpha_beta<T: Num>(&self,v: Jet<T>) -> (Jet<T>,Jet<T>) {
        let l = self.line();
        let (k,n) = (l.axis,self.n);
        let (s,c) = v.times(l.angle).sin_cos();
        // `n · R(θ) w` for a fixed `w`: `n·w c + n·(k × w) s + (n·k)(k·w)(1 − c)`
        let turned = |w: V| -> Jet<T> {
            let (nw,nkw,nk,kw) = (crate::util::space::dot(n,w),crate::util::space::dot(n,crate::util::space::cross(k,w)),
                crate::util::space::dot(n,k),crate::util::space::dot(k,w));
            c.times(nw)+s.times(nkw)+(Jet::of(1.)-c).times(nk*kw)
        };
        let alpha = turned(crate::util::space::sub(l.p0,l.centre))+Jet::of(crate::util::space::dot(n,l.centre)-self.h)
            +v.times(crate::util::space::dot(n,k)*l.rise);
        (alpha,turned(l.run))
    }
    /// **`α` and `β` over `[a, b]` with their rates, each the tighter of its natural enclosure and
    /// its Taylor form about the middle `m`**: `α ∈ α(m) + α'(m) δ + α''([a, b]) δ²/2` and
    /// `α' ∈ α'(m) + α''([a, b]) δ`, `δ ∈ [a, b] − m` (Taylor's theorem with Lagrange's remainder),
    /// likewise `β`; with the jets at the middle, and `δ`. The natural enclosure overestimates by the
    /// stretch's width, the Taylor form by its cube: beside a double root of `β` (a ruling that
    /// turns parallel to the plane and back, `β` growing as the square of the way from it) the
    /// natural one held nought over a stretch as wide as the square root of its own width, and
    /// `on_patch` halved twice as many stretches every second level down — a tetrahedron screwed a
    /// turn and a half read 2.4 million at its finest, nine seconds for one plane's cut.
    fn centred(&self,[a,b]: [f64;2]) -> ((Jet<Iv>,Jet<Iv>),(Jet<Iv>,Jet<Iv>),Iv) {
        let (al,be) = self.alpha_beta(Jet::at(Iv::new(a,b)));
        let m = 0.5*(a+b);
        let (am,bm) = self.alpha_beta(Jet::at(Iv::point(m)));
        let off = Iv::new(a,b)-Iv::point(m);
        let half = Iv::point(0.5)*off.square();
        let tight = |w: Jet<Iv>,c: Jet<Iv>| Jet {v:w.v.meet(c.v+c.d*off+w.dd*half),d:w.d.meet(c.d+w.dd*off),dd:w.dd};
        ((tight(al,am),tight(be,bm)),(am,bm),off)
    }
    /// **`u` and its rate over `[a, b]`, enclosed**: `−α/β` and `−(α'β − αβ')/β²` read in intervals;
    /// beside a held ruling `r` — where `α` and `β` both vanish and the quotient is the limit `−α'/β'`
    /// — the divided differences `A = α/(v − r)` and `B = β/(v − r)` over the hull of the stretch
    /// and `r`: `A ∈ α'`, `A' ∈ α''/2` there (Taylor's theorem with the mean value), likewise `B`,
    /// so `u = −A/B` and `u' = −(A'B − AB')/B²`. `None` where `β` (or `B`) may vanish: the curve
    /// runs off to infinity there.
    pub(crate) fn u_enclosed(&self,[a,b]: [f64;2]) -> Option<(Iv,Iv)> { self.u_within([a,b],8) }
    /// `u_enclosed`, a stretch whose `β` is not proved off nought (an interval's overestimate over a
    /// wide one, or a pole) read as its halves, `depth` times at most, and their hull taken.
    fn u_within(&self,[a,b]: [f64;2],depth: usize) -> Option<(Iv,Iv)> {
        if let Some(e) = self.u_once([a,b]) { return Some(e) }
        if depth == 0 || !(b > a) { return None }
        let m = 0.5*(a+b);
        let ((u0,d0),(u1,d1)) = (self.u_within([a,m],depth-1)?,self.u_within([m,b],depth-1)?);
        Some((u0.hull(u1),d0.hull(d1)))
    }
    /// **The stretches of `[0, 1]` where the cut may stand on its sheet's `u` within `[lo, hi]`**:
    /// `[0, 1]` halved where `u` enclosed over a stretch (`u_once`) reaches past `[lo, hi]` without
    /// lying clear of it, or is not enclosed (a pole, where `β` vanishes) unless proved past it
    /// however near nought `β` comes (`beyond`), to a width of `2^-ON_PATCH_DEPTH` at the finest — a
    /// stretch that fine and still unsettled kept — and the stretches kept side by side joined.
    /// However narrow the cut's stretch on its patch is (beside a pole, where its ruling runs nearly
    /// parallel to the plane), it is among them.
    pub fn on_patch(&self,[lo,hi]: [f64;2]) -> Vec<[f64;2]> {
        let mut out: Vec<[f64;2]> = Vec::new();
        let mut stack = vec![([0.,1.],0usize)];
        while let Some(([a,b],depth)) = stack.pop() {
            match self.u_once([a,b]) {
                Some((u,_)) if u.hi() < lo || u.lo() > hi => continue,
                Some((u,_)) if u.lo() >= lo && u.hi() <= hi => {}
                None if self.beyond([a,b],lo.abs().max(hi.abs())) => continue,
                _ if depth < ON_PATCH_DEPTH => {
                    let m = 0.5*(a+b);
                    // (the right half popped after the left, so the stretches come out in order)
                    stack.push(([m,b],depth+1));
                    stack.push(([a,m],depth+1));
                    continue
                }
                _ => {}
            }
            match out.last_mut() {
                Some(last) if last[1] == a => last[1] = b,
                _ => out.push([a,b]),
            }
        }
        out
    }
    /// **Whether `|u|` is proved past `bound` all over `[a, b]`, `β` enclosing nought or not**: the
    /// least `|α|` over the most `|β|` past it, so `u` is, or the cut runs off to infinity — a
    /// stretch beside a pole off the patch either way. Within a few hundred-millionths of a double
    /// root of `β` (a ruling turning parallel to the plane and back) `β` is below its own rounding,
    /// nought in every enclosure however narrow the stretch, where `α` is far from it: halved for
    /// that alone, every stretch there was halved on to `on_patch`'s finest. Not where `α` may
    /// vanish too: a held ruling's, read by its limit (`u_once`).
    fn beyond(&self,[a,b]: [f64;2],bound: f64) -> bool {
        let ((al,be),..) = self.centred([a,b]);
        if al.v.has_zero() { return false }
        let least = al.v.lo().abs().min(al.v.hi().abs());
        Iv::point(be.v.mag()).times(bound).hi() < least
    }
    /// `u` and its two rates over `[a, b]`, the second from `α″ + 2 u′ β′ + u β″ + u″ β = 0`; none where
    /// `β` may vanish.
    pub(crate) fn u_second(&self,t: [f64;2]) -> Option<(Iv,Iv,Iv)> {
        if let Some(all) = self.u_held(t) { return Some(all) }
        let (u,du) = self.u_once(t)?;
        let ((al,be),..) = self.centred(t);
        if be.v.has_zero() { return None }
        Some((u,du,-((al.dd+(du*be.d).times(2.)+u*be.dd)/be.v)))
    }
    /// **How far off the cut stands over `[a, b]`, told where it runs off**, to infinity it may be,
    /// where nothing encloses it: `|u|` is at least `|α|` over `|β|`, so many lengths of the ruling from its start —
    /// the ruling's start boxed, and that. None where `α` may vanish too.
    pub(crate) fn runs_off(&self,[a,b]: [f64;2]) -> Option<(I3,f64)> {
        let ((al,be),..) = self.centred([a,b]);
        if al.v.has_zero() || !be.v.has_zero() { return None }
        let least = al.v.lo().abs().min(al.v.hi().abs());
        Some((self.blend.enclose([[0.;2],[a,b]]).at,least/be.v.mag()*self.run()*(1.-1e-12)))
    }
    /// **`u` and its two rates over `[a, b]` beside a held ruling `r`**, whether the stretch holds it or
    /// not; none where it reaches past `HELD` of a turn's radian from it, or `B` may vanish. `α` and `β`
    /// vanish at `r`, so read there as they are, `−α/β` and its rates divide their rounding by the way
    /// from `r` and its square: a millionth off, `u` was told to a ten-billionth and its rate to no
    /// better than a ten-thousandth, however short the stretch. Their divided differences by `δ = v − r`
    /// have no such floor: `A = α/δ` has `A⁽ʲ⁾ = ∫₀¹ sʲ α⁽ʲ⁺¹⁾(r + sδ) ds`, and with `α`'s series about
    /// `r` in it, `Σ α⁽ʲ⁺ᵐ⁺¹⁾(r) δᵐ/(m! (j+m+1))`, what is past `SERIES` terms bounded by `α`'s rates'
    /// most. `B = β/δ` likewise, and `u = −A/B`.
    fn u_held(&self,[a,b]: [f64;2]) -> Option<(Iv,Iv,Iv)> {
        use crate::util::space::{cross,dot,norm};
        let l = self.line();
        let mid = 0.5*(a+b);
        let r = self.held.iter().copied().min_by(|x,y| (x-mid).abs().total_cmp(&(y-mid).abs()))?;
        let turn = l.angle.abs();
        if !((a-r).abs().max((b-r).abs())*turn <= HELD) { return None }
        // `n·Rw`'s rates at `r` by `v`: `ωᵏ n·Jᵏw`, `J` the turn by a right angle about the axis,
        // and the rise's in the first; each to its rounding
        let (start,run) = l.turned(r);
        let rates = |w: V,rise: f64| -> ([Iv;SERIES+2],f64) {
            let n = self.n;
            let most = norm(n)*norm(w);
            let slip = 16.*f64::EPSILON*(1.+(r*l.angle).abs())*most;
            let (k,kw) = (l.axis,cross(l.axis,w));
            let ways = [dot(n,kw),dot(n,cross(k,kw))];
            let mut power = Iv::point(1.);
            (std::array::from_fn(|i| {
                power = power*Iv::point(l.angle);
                let way = widened(Iv::point(if i%4 < 2 { ways[i%2] } else { -ways[i%2] }),slip);
                let rate = way*power;
                if i == 0 { rate+Iv::point(dot(n,k))*Iv::point(rise) } else { rate }
            }),most*(1.+1e-12))
        };
        let (al,be) = (rates(start,l.rise),rates(run,0.));
        // the divided difference and its two rates over `d`
        let over = |(rate,most): &([Iv;SERIES+2],f64),d: Iv| -> [Iv;3] {
            std::array::from_fn(|j| {
                let mut sum = Iv::point(0.);
                for m in (0..SERIES).rev() {
                    // (Horner's: each term's `δ` over its own `m`)
                    sum = rate[j+m]/Iv::point((j+m+1) as f64)+if m+1 < SERIES { sum*d/Iv::point((m+1) as f64) } else { Iv::point(0.) };
                }
                let past = (0..=j).fold(*most,|x,_| x*turn)*(1..=SERIES).fold(1.+1e-12,|x,m| x*(d.mag()*turn)/m as f64);
                widened(sum,past)
            })
        };
        let read = |d: Iv| -> Option<(Iv,Iv,Iv)> {
            let ([a0,a1,a2],[b0,b1,b2]) = (over(&al,d),over(&be,d));
            if b0.has_zero() { return None }
            let u = -(a0/b0);
            let du = -((a1+u*b1)/b0);
            let ddu = -((a2+(du*b1).times(2.)+u*b2)/b0);
            (u.0.is_some() && du.0.is_some() && ddu.0.is_some()).then_some((u,du,ddu))
        };
        let from = Iv::point(r);
        let (u,du,ddu) = read(Iv::new(a,b)-from)?;
        // (each the tighter of that and its mean value about the middle)
        let (um,dm,_) = read(Iv::point(mid)-from)?;
        let off = Iv::new(a,b)-Iv::point(mid);
        let du = du.meet(dm+ddu*off);
        Some((u.meet(um+du*off),du,ddu))
    }
    /// `u_enclosed` over the stretch at once, or `None`. `u` is the tighter of the quotient and its
    /// mean value about the middle, `u(m) + u'([a, b]) δ` (`centred`'s `δ`): beside a crossing of
    /// `u` with `on_patch`'s bounds the two are alike, beside a touch of them the quotient's
    /// overestimate is the stretch's width where `u` stands from them by the square of the way.
    fn u_once(&self,[a,b]: [f64;2]) -> Option<(Iv,Iv)> {
        if let Some((u,du,_)) = self.u_held([a,b]) { return Some((u,du)) }
        let ((al,be),(am,bm),off) = self.centred([a,b]);
        if !be.v.has_zero() {
            let du = -((al.d*be.v-al.v*be.d)/(be.v*be.v));
            let u = (-(al.v/be.v)).meet(-(am.v/bm.v)+du*off);
            return (u.0.is_some() && du.0.is_some()).then_some((u,du))
        }
        // (only a held ruling within the stretch's reach is read so: beside a far one, halve)
        let r = self.held.iter().copied().min_by(|x,y| (x-0.5*(a+b)).abs().total_cmp(&(y-0.5*(a+b)).abs()))
            .filter(|&r| (r-0.5*(a+b)).abs() <= (b-a).max(1e-9))?;
        let (al,be) = self.alpha_beta(Jet::at(Iv::new(a.min(r),b.max(r))));
        let (big_a,big_b) = (al.d,be.d);
        let half = Iv::point(0.5);
        let (da,db) = (al.dd*half,be.dd*half);
        if big_b.has_zero() { return None }
        let u = -(big_a/big_b);
        let du = -((da*big_b-big_a*db)/(big_b*big_b));
        (u.0.is_some() && du.0.is_some()).then_some((u,du))
    }
}

// ---------------------------------------------------------------------------------------------
// Surfaces

impl Enclosed<2> for Surface {
    fn place(&self,over: [[f64;2];2]) -> I3 {
        match self {
            Surface::BSpline(_,n) => n.place(over),
            Surface::Affine(m) => affine_point(&m.map,m.of.place(over)),
            _ => self.enclose(over).at,
        }
    }
    fn enclose(&self,[u,v]: [[f64;2];2]) -> Patch<2> {
        let (uv,vv) = (iv(u),iv(v));
        let zero = Iv::point(0.);
        let p = |f: &Frame,l: I3,du: I3,dv: I3| Patch {at:frame_at(f,l),d:[frame_dir(f,du),frame_dir(f,dv)],proved:true};
        match self {
            Surface::Plane(f) => p(f,[uv,vv,zero],[Iv::point(1.),zero,zero],[zero,Iv::point(1.),zero]),
            Surface::Cylinder(f,r) => {
                let (s,c) = uv.sin_cos();
                let r = Iv::point(*r);
                p(f,[r*c,r*s,vv],[-(r*s),r*c,zero],[zero,zero,Iv::point(1.)])
            }
            Surface::Cone(f,r,a) => {
                use crate::util::fmath::Det;
                let (sa,ca) = a.dsin_cos();
                let (s,c) = uv.sin_cos();
                let q = Iv::point(*r)+vv*Iv::point(sa);
                p(f,[q*c,q*s,vv*Iv::point(ca)],[-(q*s),q*c,zero],[Iv::point(sa)*c,Iv::point(sa)*s,Iv::point(ca)])
            }
            Surface::Sphere(f,r) => {
                let ((su,cu),(sv,cv)) = (uv.sin_cos(),vv.sin_cos());
                let r = Iv::point(*r);
                p(f,[r*cv*cu,r*cv*su,r*sv],[-(r*cv*su),r*cv*cu,zero],[-(r*sv*cu),-(r*sv*su),r*cv])
            }
            Surface::Torus(f,big,r) => {
                let ((su,cu),(sv,cv)) = (uv.sin_cos(),vv.sin_cos());
                let r = Iv::point(*r);
                let q = Iv::point(*big)+r*cv;
                p(f,[q*cu,q*su,r*sv],[-(q*su),q*cu,zero],[-(r*sv*cu),-(r*sv*su),r*cv])
            }
            Surface::Extrusion(f,c) => {
                let e = c.enclose([u]);
                Patch {at:add3(e.at,scale3(c3(f.z),vv)),d:[e.d[0],c3(f.z)],proved:e.proved}
            }
            Surface::Revolution(f,c) => {
                // the meridian's point and rate in the frame, turned by `u`
                let e = c.enclose([v]);
                let (q,dq) = (frame_local(f,e.at),frame_dir_local(f,e.d[0]));
                let (s,cs) = uv.sin_cos();
                let turn = |q: I3| [q[0]*cs-q[1]*s,q[0]*s+q[1]*cs,q[2]];
                let r = turn(q);
                Patch {at:frame_at(f,r),d:[frame_dir(f,[-r[1],r[0],zero]),frame_dir(f,turn(dq))],proved:e.proved}
            }
            Surface::Defined(_,d) => d.enclose([u,v]),
            Surface::BSpline(_,n) => n.enclose([u,v]),
            Surface::Offset(_,n,d) => offset_enclosed(n,*d,[u,v]),
            // a conic's tube in closed form on the conic's own frame, its plane's normal the tube's
            // either way; about any other curve nothing is known
            Surface::Tube(f,c,r) => {
                let (h,ab) = match **c { Curve::Circle(h,a) => (h,[a,a]),Curve::Ellipse(h,a,b) => (h,[a,b]),_ => return Patch::ANY };
                let along = crate::util::space::dot(h.z,f.z);
                if (along.abs()-1.).abs() > 1e-12 { return Patch::ANY }
                tube_enclosed(&h,ab,along.signum(),*r,[uv,vv])
            }
            Surface::Affine(m) => {
                let e = m.of.enclose([u,v]);
                Patch {at:affine_point(&m.map,e.at),d:e.d.map(|d| affine_vector(&m.map,d)),proved:e.proved}
            }
        }
    }
}

/// **A curve's second rate over a stretch it is smooth on**, `e` what `enclose` reads there: a line's
/// nought, a conic's and a spline's in closed form, any other's by its series (`jets::curve`) where
/// it has one.
pub(crate) fn curve_second(c: &Curve,t: [f64;2],e: &Patch<1>) -> Option<I3> {
    match c {
        Curve::Line {..} => Some(c3([0.;3])),
        Curve::Circle(f,_) | Curve::Ellipse(f,..) => Some(sub3(c3(f.o),e.at)),
        Curve::BSpline(b) => b.acceleration(t,e.at,e.d[0]),
        Curve::Affine(_) | Curve::Traced(_) | Curve::Defined(_) => {
            let x = crate::jets::curve::<Iv>(c,crate::jets::J::var(0,iv(t)))?;
            Some(x.map(|x| x.c[4].times(2.)))
        }
    }
}

/// **A surface's second partials `[S_uu, S_uv, S_vv]` over a box it is smooth on**, enclosed: in
/// closed form where its point is a curve's carried — the quadrics, the torus, an extrusion, a
/// revolution, a blend — any other's by its series (`jets::surface`), a dozen times the work;
/// `None` where it has neither.
pub(crate) fn surface_second(s: &Surface,[u,v]: [[f64;2];2]) -> Option<[I3;3]> {
    let zero = Iv::point(0.);
    // `(q₀, q₁, q₂)` in the frame turned by `u`: its rates by `u` the quarter turns of it
    let turned = |f: &Frame,(q,d,dd): (I3,I3,I3)| {
        let (sn,cs) = iv(u).sin_cos();
        let turn = |q: I3| [q[0]*cs-q[1]*sn,q[0]*sn+q[1]*cs,q[2]];
        let (r,rd) = (turn(q),turn(d));
        [frame_dir(f,[-r[0],-r[1],zero]),frame_dir(f,[-rd[1],rd[0],zero]),frame_dir(f,turn(dd))]
    };
    match s {
        Surface::Cone(f,r,a) => {
            use crate::util::fmath::Det;
            let sa = Iv::point(a.dsin());
            Some(turned(f,([Iv::point(*r)+iv(v)*sa,zero,zero],[sa,zero,zero],[zero;3])))
        }
        Surface::Torus(f,big,r) => {
            let (sv,cv) = iv(v).sin_cos();
            let r = Iv::point(*r);
            Some(turned(f,([Iv::point(*big)+r*cv,zero,zero],[-(r*sv),zero,zero],[-(r*cv),zero,-(r*sv)])))
        }
        Surface::Extrusion(_,c) => Some([curve_second(c,u,&c.enclose([u]))?,[zero;3],[zero;3]]),
        Surface::Revolution(f,c) => {
            let e = c.enclose([v]);
            let dd = curve_second(c,v,&e)?;
            Some(turned(f,(frame_local(f,e.at),frame_dir_local(f,e.d[0]),frame_dir_local(f,dd))))
        }
        Surface::BSpline(_,n) => n.second_partials(u,v,&n.enclose([u,v])),
        Surface::Defined(_,d) if d.of::<Blend>().is_some() => d.of::<Blend>().unwrap().second_over([u,v]),
        _ => {
            use crate::jets::J;
            let x = crate::jets::surface::<Iv>(s,J::var(0,iv(u)),J::var(1,iv(v)))?;
            Some([(4,2.),(5,1.),(7,2.)].map(|(i,k)| x.map(|x| x.c[i].times(k))))
        }
    }
}

/// **A tube about a conic over a box** (`Surface::Tube`): the conic `(a cos u, b sin u)` on the
/// frame `h`, the tube's plane's normal `σ z` (`σ` ±1), its normal in the plane `σ (b cos u, a sin
/// u) / L` with `L = √(a² sin² u + b² cos² u)` the conic's speed, and that normal's rate by the
/// quotient's, `L' = (a² − b²) sin u cos u / L`; the point `C + r (cos v n + sin v σ z)` and its
/// partials as `geom::tube_d1` reads them. Nothing known where the speed may be nought.
fn tube_enclosed(h: &Frame,[a,b]: [f64;2],sigma: f64,r: f64,[u,v]: [Iv;2]) -> Patch<2> {
    let ((s,c),(sv,cv)) = (u.sin_cos(),v.sin_cos());
    let (a,b,r,sg,zero) = (Iv::point(a),Iv::point(b),Iv::point(r),Iv::point(sigma),Iv::point(0.));
    // (`a² sin² u + b² cos² u` read as `b² + (a² − b²) sin² u`, so that `sin² + cos² = 1` is kept:
    // over a box holding both a quarter turn and a half, where each square reads nought, the sum
    // would read its least as nought, the speed unknown)
    let len = (b*b+(a*a-b*b)*s.square()).sqrt();
    if !(len.lo() > 0.) { return Patch::ANY }
    let dlen = (a*a-b*b)*s*c/len;
    let n = [sg*b*c/len,sg*a*s/len];
    let dn = [sg*(-(b*s)/len-b*c*dlen/(len*len)),sg*(a*c/len-a*s*dlen/(len*len))];
    let (rc,rs) = (r*cv,r*sv);
    let at = [a*c+rc*n[0],b*s+rc*n[1],rs*sg];
    let du = [-(a*s)+rc*dn[0],b*c+rc*dn[1],zero];
    let dv = [-(rs*n[0]),-(rs*n[1]),rc*sg];
    Patch {at:frame_at(h,at),d:[frame_dir(h,du),frame_dir(h,dv)],proved:true}
}

/// **A sheet's offset over a box** (`Surface::Offset`, `S + d N`): the sheet's point, and its unit
/// normal `N = n / |n|` (`n = S_u × S_v`) from the sheet's partials' enclosures where `|n|` stays
/// off nought over the box — and there its partials by Weingarten's, from the net's second
/// partials (`Net::second_partials`); beside a row of the net collapsed to a point (a pole, where
/// `n` is nought) the normal read off the net divided by its collapse (`pole_normal`) and its
/// partials unread, so a box there is excluded and never certified; else every unit vector, each
/// component within `[−1, 1]`, so the point never farther than `|d|` from the sheet's (what
/// `query`'s `Meeting::excluded` reads past, `|C − S|² = d²` at a meeting). Past the net's domain
/// nothing is known.
fn offset_enclosed(n: &Net,d: f64,over: [[f64;2];2]) -> Patch<2> {
    // (past the domain the offset is read on the sheet carried on, `Net::d2_continued`, which the
    // net's enclosure, clamped there, does not hold — but a box past it by a rounding, a foot
    // read in intervals along the domain's edge, is read at the edge, as the net's own is)
    let Some(over) = net_box(n,over) else { return Patch::ANY };
    let s = n.enclose(over);
    let unit = Iv::new(-1.,1.);
    let raw = cross3(s.d[0],s.d[1]);
    let len = dot3(raw,raw).sqrt();
    let at = |normal: I3| add3(s.at,scale3(normal,Iv::point(d)));
    if !(len.lo() > 0.) {
        return Patch {at:at(pole_normal(n,over).unwrap_or([unit;3])),d:[[Iv::ANY;3];2],proved:s.proved}
    }
    let normal = raw.map(|x| (x/len).meet(unit));
    // its partials by Weingarten's: `N_u` the part of `n_u / |n|` square to `N`, `n_u = S_uu × S_v
    // + S_u × S_uv` (and `n_v` alike), where the net's second partials are read
    let Some([suu,suv,svv]) = n.second_partials(over[0],over[1],&s) else {
        return Patch {at:at(normal),d:[[Iv::ANY;3];2],proved:s.proved}
    };
    let turn = |nd: I3| -> I3 { let w = nd.map(|x| x/len); let along = dot3(normal,w); std::array::from_fn(|c| w[c]-normal[c]*along) };
    let nu = turn(add3(cross3(suu,s.d[1]),cross3(s.d[0],suv)));
    let nv = turn(add3(cross3(suv,s.d[1]),cross3(s.d[0],svv)));
    let dd = Iv::point(d);
    Patch {at:at(normal),d:[add3(s.d[0],scale3(nu,dd)),add3(s.d[1],scale3(nv,dd))],proved:s.proved}
}

/// The box `over` of a net's parameters within its domain, either way round: past it by no more
/// than a part in 10⁹ of the domain's width (a rounding), held to it; `None` past it farther.
pub(crate) fn net_box(n: &Net,over: [[f64;2];2]) -> Option<[[f64;2];2]> {
    let mut out = over;
    for (k,d) in n.domain().into_iter().enumerate() {
        let (a,b) = (over[k][0].min(over[k][1]),over[k][0].max(over[k][1]));
        let slack = 1e-9*(d[1]-d[0]);
        if a < d[0]-slack || b > d[1]+slack { return None }
        out[k] = [a.max(d[0]),b.min(d[1])];
    }
    Some(out)
}

/// **A sheet's unit normal beside a row of its net collapsed to a point** (a pole: an ellipsoid's
/// net at its ends), where `S_u × S_v` is nought on the row and its enclosure holds nought over any
/// box touching it.  Over the end span of `v` beside the row, a Bézier form in `v` (`Net::segment`)
/// whose poles on the row are all the one point `P`, the sheet less `P` is exactly `τ R`: `τ` the
/// fraction of the span from the row, `(v − v₀) / Δ`, and `R` a rational net of the same weights,
/// its homogeneous poles `wᵢⱼ (Pᵢⱼ − P)` divided by the factor each Bernstein polynomial of the
/// row's side holds (`B_j / t = (n / j) B_{j−1}` of degree `n − 1`; at the far row `B_j / (1 − t) =
/// (n / (n − j)) B_j`), raised to degree `n` again.  So `S_u × S_v = τ m`, `m = R_u × R / Δ + τ R_u
/// × R_v` (`−R_u × R / Δ + τ R_u × R_v` at the far row, `τ` there `(v₁ − v) / Δ`), and `N` is
/// `m`'s direction — which `R`'s enclosure bounds off nought at the pole itself, where the sheet's
/// partials cannot.  `None` where the box is not within an end span whose row is one point, or `m`
/// is not bounded off nought over it.
fn pole_normal(n: &Net,[u,v]: [[f64;2];2]) -> Option<I3> {
    let (lo,hi) = (v[0].min(v[1]),v[0].max(v[1]));
    let last = n.poles[0].len()-1;
    let [_,[v0,v1]] = n.domain();
    for far in [false,true] {
        let row = if far { last } else { 0 };
        let p = n.poles[0][row];
        if !n.poles.iter().all(|r| r[row] == p) { continue }
        // the end span beside the row: the box within it
        let inner = if far { n.vknots.iter().rev().copied().find(|&k| k < v1)? } else { n.vknots.iter().copied().find(|&k| k > v0)? };
        let span = if far { [inner,v1] } else { [v0,inner] };
        if !(lo >= span[0] && hi <= span[1]) { continue }
        // (the whole of `u`: a box of none, a foot along a seam, would leave no net)
        let seg = n.segment(n.domain()[0],span);
        let deg = seg.dv;
        if seg.poles[0].len() != deg+1 { continue }
        let w = |i: usize,j: usize| seg.weights.as_ref().map_or(1.,|w| w[i][j]);
        let mut poles = Vec::with_capacity(seg.poles.len());
        for (i,r) in seg.poles.iter().enumerate() {
            // the divided form's coefficients, of degree `n − 1`, homogeneous
            let c: Vec<V> = (0..deg).map(|m| {
                let (j,k) = if far { (m,deg as f64/(deg-m) as f64) } else { (m+1,deg as f64/(m+1) as f64) };
                std::array::from_fn(|x| k*w(i,j)*(r[j][x]-p[x]))
            }).collect();
            // raised to degree `n`, `e_k = (k / n) c_{k−1} + (1 − k / n) c_k`, over the weights
            poles.push((0..=deg).map(|k| {
                let f = k as f64/deg as f64;
                let e: V = std::array::from_fn(|x| if k > 0 { f*c[k-1][x] } else { 0. }+if k < deg { (1.-f)*c[k][x] } else { 0. });
                e.map(|x| x/w(i,k))
            }).collect());
        }
        let r = seg.with_poles(poles).enclose([u,v]);
        let delta = span[1]-span[0];
        let tau = if far { (Iv::point(span[1])-Iv::new(lo,hi))/Iv::point(delta) } else { (Iv::new(lo,hi)-Iv::point(span[0]))/Iv::point(delta) };
        let along = scale3(cross3(r.d[0],r.at),Iv::point(if far { -1. } else { 1. }/delta));
        let m = add3(along,scale3(cross3(r.d[0],r.d[1]),tau));
        let len = dot3(m,m).sqrt();
        if len.lo() > 0. { return Some(m.map(|x| (x/len).meet(Iv::new(-1.,1.)))) }
    }
    None
}

impl Enclosed<2> for Blend {
    /// `S = carry_v((1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb))` and its partials, each edge enclosed
    /// over the stretch `u` reaches of it and the carry read in intervals.
    fn enclose(&self,[u,v]: [[f64;2];2]) -> Patch<2> {
        let over = |t: [f64;2]| (Iv::point(t[0])+iv(u)*(Iv::point(t[1])-Iv::point(t[0]))).bounds();
        let (Some(ta),Some(tb)) = (over(self.ta),over(self.tb)) else { return Patch::ANY };
        self.enclosed_by([self.a.enclose([ta]),self.b.enclose([tb])],v)
    }
}

/// A part of a blend's sections (`Blend::cells`): the stretch between breaks it is of, its own
/// stretch, and its box.
#[derive(Clone,Copy)]
pub(crate) struct Cell(pub(crate) usize,pub(crate) [f64;2],pub(crate) I3);

impl Blend {
    /// Its point and rates between its edges as they are enclosed, `v` over `v`.
    fn enclosed_by(&self,[a,b]: [Patch<1>;2],v: [f64;2]) -> Patch<2> {
        let vv = iv(v);
        let [da,db] = [self.ta,self.tb].map(|t| Iv::point(t[1])-Iv::point(t[0]));
        let one = Iv::point(1.);
        // the point between the sections' **read from a point between them** (#1002): `(1 − v) A +
        // v B` over a stretch of `v` is as wide as `A` and `B` stand far from where they are read
        // from, so read from the world's origin a patch far from it was enclosed in a box as wide
        // as that distance times the stretch — a canal ten thousand times its size off, cut 700
        // times slower. From a point between them it is as wide as the sections stand apart
        let about = c3(hull3(a.at,b.at).map(Iv::mid));
        let p = add3(about,add3(scale3(sub3(a.at,about),one-vv),scale3(sub3(b.at,about),vv)));
        let pu = add3(scale3(a.d[0],da*(one-vv)),scale3(b.d[0],db*vv));
        let pv = sub3(b.at,a.at);
        let proved = a.proved && b.proved;
        let carried = Carried::new(&self.carry,vv);
        let q = carried.at(p);
        Patch {at:q,d:[carried.dir(pu),add3(carried.dir(pv),carried.rate(q))],proved}
    }
    /// **Its edges' stretches over a stretch of `u` that lies between two of its breaks**, held
    /// between them too: a break of an edge is read back through `u` to a rounding, and a stretch
    /// that begins on one, rounded outward past it, encloses the rates on both its sides however
    /// short it is. What is left out is a last bit of the parameter, inside what a point is read to.
    pub(crate) fn stretches(&self,u: [f64;2]) -> [[f64;2];2] {
        let edge = |c: &Curve,t: [f64;2]| {
            let [a,b] = u.map(|u| t[0]+u*(t[1]-t[0]));
            let (lo,hi) = (a.min(b),a.max(b));
            let near = 8.*f64::EPSILON*(t[0].abs()+t[1].abs());
            // (a break inside, a rounding from an end, is that end)
            c.breaks([lo-near,hi+near]).into_iter().fold([lo,hi],|[l,h],x| {
                if (x-lo).abs() <= near { [l.max(x),h.max(x)] } else if (x-hi).abs() <= near { [l,h.min(x)] } else { [l,h] }
            })
        };
        [edge(&self.a,self.ta),edge(&self.b,self.tb)]
    }
    /// Its point and rates over a box between two of its breaks (`stretches`).
    pub(crate) fn enclosed_between(&self,[u,v]: [[f64;2];2]) -> Patch<2> { self.enclosed_by(self.edges_over(u),v) }
    /// **Its sections boxed, uncarried**: over each of `CELLS` parts of each of the stretches of `u`
    /// `between` its breaks, a box both sections lie in, and so every point between them.
    pub(crate) fn cells(&self,between: &[[f64;2]]) -> Vec<Cell> {
        /// The parts one stretch is boxed in.
        const CELLS: usize = 4;
        let mut out = Vec::new();
        for (k,w) in between.iter().enumerate() {
            let at = |i: usize| if i == CELLS { w[1] } else { w[0]+(w[1]-w[0])*i as f64/CELLS as f64 };
            for i in 0..CELLS {
                let u = [at(i),at(i+1)];
                let [ta,tb] = self.stretches(u);
                out.push(Cell(k,u,hull3(self.a.enclose([ta]).at,self.b.enclose([tb]).at)));
            }
        }
        out
    }
    /// `S_uu`, `S_uv`, `S_vv` over a box, enclosed: the sections' point `P = (1 − v) A + v B` carried,
    /// `ω` the carry's turn and `c` its centre — `carry_v(P_uu)`, `carry_v(P_uv) + ω × carry_v(P_u)`
    /// and `2 ω × carry_v(P_v) + ω × (ω × (S − c))` (`P_vv` nought, the advance even).
    pub(crate) fn second_over(&self,[u,v]: [[f64;2];2]) -> Option<[I3;3]> {
        let (vv,one) = (iv(v),Iv::point(1.));
        let ([a,b],[aa,bb]) = (self.edges_over(u),self.edges_bent(u)?);
        let [da,db] = [self.ta,self.tb].map(|t| Iv::point(t[1])-Iv::point(t[0]));
        let puu = add3(scale3(aa,da*da*(one-vv)),scale3(bb,db*db*vv));
        let pu = add3(scale3(a.d[0],da*(one-vv)),scale3(b.d[0],db*vv));
        let puv = sub3(scale3(b.d[0],db),scale3(a.d[0],da));
        let pv = sub3(b.at,a.at);
        let carried = Carried::new(&self.carry,vv);
        let Carry::Screw {center,axis,angle,..} = self.carry else { return Some([puu,puv,c3([0.;3])]) };
        let turn = |d: I3| scale3(cross3(c3(axis),d),Iv::point(angle));
        let about = turn(carried.dir(add3(a.at,sub3(scale3(pv,vv),c3(center)))));
        Some([carried.dir(puu),add3(carried.dir(puv),turn(carried.dir(pu))),add3(scale3(turn(carried.dir(pv)),Iv::point(2.)),turn(about))])
    }

    /// **Its second partials `S_uu`, `S_uv`, `S_vv` over a box**, where its edges are lines, circles or
    /// a spline's one span: with `p` the point between the edges and `ω` the carry's turn a unit of
    /// `v`, `C p_uu`, `C p_uv + ω × C p_u` and `2 ω × C p_v + ω × (ω × (S − o))`.
    pub(crate) fn second_partials(&self,[u,v]: [[f64;2];2]) -> Option<[I3;3]> {
        let (uv,vv) = (iv(u),iv(v));
        // each edge's point, rate and rate's rate a unit of `u`
        let edge = |c: &Curve,t: [f64;2]| -> Option<[I3;3]> {
            let (t0,dt) = (Iv::point(t[0]),Iv::point(t[1])-Iv::point(t[0]));
            let over = (t0+uv*dt).bounds()?;
            let e = c.enclose([over]);
            let second = match c {
                Curve::Line {..} => [Iv::point(0.);3],
                Curve::Circle(f,_) => sub3(c3(f.o),e.at),
                Curve::BSpline(b) if b.knots.partition_point(|&k| k <= over[0]) == b.knots.partition_point(|&k| k < over[1]) =>
                    b.acceleration(over,e.at,e.d[0])?,
                _ => return None,
            };
            e.proved.then_some([e.at,scale3(e.d[0],dt),scale3(second,dt.square())])
        };
        let ([a,au,auu],[b,bu,buu]) = (edge(&self.a,self.ta)?,edge(&self.b,self.tb)?);
        let one = Iv::point(1.);
        let mix = |a: I3,b: I3| add3(scale3(a,one-vv),scale3(b,vv));
        let carried = Carried::new(&self.carry,vv);
        let (puu,puv) = (carried.dir(mix(auu,buu)),carried.dir(sub3(bu,au)));
        let (pu,pv) = (carried.dir(mix(au,bu)),carried.dir(sub3(b,a)));
        let out = match self.carry {
            Carry::Line {..} => [puu,puv,[Iv::point(0.);3]],
            Carry::Screw {center,axis,angle,..} => {
                let turned = |x: I3| scale3(cross3(c3(axis),x),Iv::point(angle));
                // (the arm from the axis: the point turned, its rise along the axis turning nothing)
                let arm = carried.dir(sub3(mix(a,b),c3(center)));
                [puu,add3(puv,turned(pu)),add3(scale3(turned(pv),Iv::point(2.)),turned(turned(arm)))]
            }
        };
        out.iter().flatten().all(|x| x.0.is_some()).then_some(out)
    }
}

/// Interval data for one piece of a ruled sheet, independent of the
/// ruling fraction. Only the last affine step depends on u. Keep the
/// station interval, its derivatives and its centre together so a hit
/// preserves both the direct and mean-value enclosures.
struct LinePiece {
    j: usize, span: [f64;2], n: [Iv;6], dn: [Iv;6], centre: [Iv;6],
}

impl LinePiece {
    fn read(sheet: &crate::family::Sheet,j: usize,span: [f64;2],t: Iv,tm: Iv,half: Iv) -> Self {
        let coeff = sheet.coefficients(j);
        let values = |x: Iv| std::array::from_fn(|i| coeff[i].iter().rev().fold(Iv::point(0.),|acc,&a| acc*x+a));
        let n = values(t);
        let centre = if tm == t { n } else { values(tm) };
        let dn = std::array::from_fn(|i| (1..6).rev().fold(Iv::point(0.),|acc,k| acc*t+coeff[i][k].times(k as f64))/half);
        Self {j,span,n,dn,centre}
    }

    fn at(&self,u: Iv,um: Iv) -> (Patch<2>,I3) {
        let p = run_enclosed(&crate::family::Run::Line,&self.n,&self.dn,u);
        let [a,b,c,d,e,f] = self.centre;
        let x = [a,b,c];
        (p,add3(x,scale3(sub3([d,e,f],x),um)))
    }
}

/// Bounded and local to a single interval search. A rim reuses one
/// station at every subdivision. A sheet also reuses stations whenever
/// the solver splits either of the other two parameters.
pub(crate) struct LineWindow<'a> {
    sheet: &'a crate::family::Sheet,
    recent: std::cell::RefCell<Vec<LinePiece>>,
}

impl<'a> LineWindow<'a> {
    pub(crate) fn new(sheet: &'a crate::family::Sheet) -> Option<Self> {
        matches!(sheet.run,crate::family::Run::Line).then(|| Self {sheet,recent:Default::default()})
    }

    pub(crate) fn over(&self,bx: [[f64;2];2]) -> Patch<2> {
        self.sheet.enclosed_with(bx,Some(&mut self.recent.borrow_mut()))
    }
}

impl Enclosed<2> for crate::family::Sheet {
    /// The edge's numbers over the stations' pieces the box reaches — each piece's polynomial in
    /// its own variable read by Horner's rule in intervals, with its rate — and the edge read with
    /// them (`Run`'s line, round or spline), the hull over the pieces.
    fn enclose(&self,bx: [[f64;2];2]) -> Patch<2> { self.enclosed_with(bx,None) }
}

impl crate::family::Sheet {
    fn enclosed_with(&self,[u,s]: [[f64;2];2],mut recent: Option<&mut Vec<LinePiece>>) -> Patch<2> {
        let (s0,s1) = (s[0].min(s[1]),s[0].max(s[1]));
        let uv = iv(u);
        let st = &self.stations;
        let mut out: Option<Patch<2>> = None;
        // Keep both pieces at a join, and the first or last for
        // extrapolation. Point queries need only the incident pieces.
        let first = st.spans.partition_point(|sp| sp[1] < s0).min(st.spans.len()-1);
        for (j,sp) in st.spans.iter().enumerate().skip(first) {
            if j > 0 && s1 < sp[0] { break }
            let last = j+1 == st.spans.len();
            // the end pieces take what lies past them
            let (lo,hi) = (if j == 0 { s0 } else { s0.max(sp[0]) },if last { s1 } else { s1.min(sp[1]) });
            if lo > hi { continue }
            let (mid,half) = (Iv::point(0.5)*(Iv::point(sp[0])+Iv::point(sp[1])),Iv::point(0.5)*(Iv::point(sp[1])-Iv::point(sp[0])));
            let t = (Iv::new(lo,hi)-mid)/half;
            let (um,sm) = (0.5*(u[0]+u[1]),0.5*(lo+hi));
            let (mut p,c) = if matches!(self.run,crate::family::Run::Line) {
                let read = || LinePiece::read(self,j,[lo,hi],t,(Iv::point(sm)-mid)/half,half);
                let centre = Iv::point(um);
                if let Some(pieces) = recent.as_deref_mut() {
                    if let Some(piece) = pieces.iter().rev().find(|p| p.j == j && p.span == [lo,hi]) {
                        piece.at(uv,centre)
                    } else {
                        if pieces.len() == 16 { pieces.clear() }
                        pieces.push(read());
                        pieces.last().unwrap().at(uv,centre)
                    }
                } else { read().at(uv,centre) }
            } else {
                let read = |t: Iv| -> (Vec<Iv>,Vec<Iv>) { self.coefficients(j).iter().map(|&a| {
                    // the number's coefficients in `t` (kept), then Horner's rule for it and its rate
                    let value = a.iter().rev().fold(Iv::point(0.),|acc,&x| acc*t+x);
                    let rate = (1..6).rev().fold(Iv::point(0.),|acc,k| acc*t+a[k]*Iv::point(k as f64))/half;
                    (value,rate)
                }).unzip() };
                let (n,dn) = read(t);
                let p = run_enclosed(&self.run,&n,&dn,uv);
                // (the point also by the mean value form about the box's middle, its rates the box's: a
                // pose's turn read in intervals widens a point far from its origin by its distance
                // times the turn, which the form does not)
                // (a contact's middle is the sheet's own point there — its root polished, exact to its
                // rounding — not its series read in intervals: those stand off the root by the
                // coefficients' hold and the series' miss, which along a strip running a turn and a
                // half up a thread's flank was 1.7e-6 for a box of any size, thirty times the
                // kernel's tolerance, and a rail touching a wall was left a box no search could part)
                let c = match self.run {
                    crate::family::Run::Contact(_) if sm >= st.spans[0][0] && sm <= st.spans[st.spans.len()-1][1] => {
                        let x = crate::geom::SurfaceDefinition::d1(self,[um,sm]).0;
                        let pad = 1e-13*(1.+x.iter().fold(0f64,|a,v| a.max(v.abs())));
                        x.map(|v| Iv::new(v-pad,v+pad))
                    }
                    _ => { let (nm,dnm) = read((Iv::point(sm)-mid)/half); run_enclosed(&self.run,&nm,&dnm,Iv::point(um)).at }
                };
                (p,c)
            };
            let (du,ds) = (uv-Iv::point(um),Iv::new(lo,hi)-Iv::point(sm));
            p.at = std::array::from_fn(|k| p.at[k].meet(c[k]+p.d[0][k]*du+p.d[1][k]*ds));
            out = Some(match out { None => p,Some(h) => h.hull(p) });
        }
        out.unwrap_or(Patch::ANY)
    }
}

impl crate::family::Sheet {
    /// **Its second partials `S_uu`, `S_us`, `S_ss` over a box within one piece of its stations**,
    /// where its edge is a line or a round: the piece's polynomials' second rates by Horner's rule,
    /// and the edge's form differenced with them. `None` over a joint, or for any other edge.
    pub(crate) fn second_partials(&self,[u,s]: [[f64;2];2]) -> Option<[I3;3]> {
        use crate::family::Run;
        let j = self.stations.spans.iter().position(|sp| sp[0] <= s[0] && s[1] <= sp[1])?;
        if !matches!(self.run,Run::Line | Run::Round) { return None }
        let sp = self.stations.spans[j];
        let (mid,half) = (Iv::point(0.5)*(Iv::point(sp[0])+Iv::point(sp[1])),Iv::point(0.5)*(Iv::point(sp[1])-Iv::point(sp[0])));
        let t = (iv(s)-mid)/half;
        // each number, its rate and its rate's
        let read = |order: usize,scale: Iv| -> Vec<Iv> { self.coefficients(j).iter().map(|a| {
            let fall = |k: usize| (0..order).map(|i| (k-i) as f64).product::<f64>();
            (order..6).rev().fold(Iv::point(0.),|acc,k| acc*t+a[k].times(fall(k)))/scale
        }).collect() };
        let (n,dn,ddn) = (read(0,Iv::point(1.)),read(1,half),read(2,half*half));
        let v3 = |n: &[Iv],i: usize| -> I3 { [n[i],n[i+1],n[i+2]] };
        let (u,nought) = (iv(u),[Iv::point(0.);3]);
        let out = if matches!(self.run,Run::Line) {
            let (da,db,dda,ddb) = (v3(&dn,0),v3(&dn,3),v3(&ddn,0),v3(&ddn,3));
            [nought,sub3(db,da),add3(dda,scale3(sub3(ddb,dda),u))]
        } else {
            let (w,dw,ddw) = (n[9],dn[9],ddn[9]);
            let (sn,cs) = (u*w).sin_cos();
            // the radius vectors read along the round and square to it, as they stand and as they move
            let radial = |n: &[Iv]| add3(scale3(v3(n,3),cs),scale3(v3(n,6),sn));
            let along = |n: &[Iv]| add3(scale3(v3(n,3),-sn),scale3(v3(n,6),cs));
            let turned = u*dw;
            [scale3(radial(&n),-w.square()),
             add3(scale3(along(&n),dw),scale3(sub3(along(&dn),scale3(radial(&n),turned)),w)),
             add3(add3(v3(&ddn,0),radial(&ddn)),add3(scale3(along(&dn),turned.times(2.)),
                sub3(scale3(along(&n),u*ddw),scale3(radial(&n),turned.square()))))]
        };
        out.iter().flatten().all(|x| x.0.is_some()).then_some(out)
    }
}

/// A face family's edge with numbers `n` (running at `dn`) at the fraction `u` of its run,
/// enclosed: its point, `∂/∂u` and `∂/∂s` (`family::Run::at` and `Sheet::rate`).
pub(crate) fn run_enclosed(run: &crate::family::Run,n: &[Iv],dn: &[Iv],u: Iv) -> Patch<2> {
    use crate::family::Run;
    let v3 = |n: &[Iv],i: usize| -> I3 { [n[i],n[i+1],n[i+2]] };
    match run {
        Run::Line => {
            let (a,b,da,db) = (v3(n,0),v3(n,3),v3(dn,0),v3(dn,3));
            Patch {at:add3(a,scale3(sub3(b,a),u)),d:[sub3(b,a),add3(da,scale3(sub3(db,da),u))],proved:true}
        }
        Run::Round => {
            let (c,r0,r9,sweep) = (v3(n,0),v3(n,3),v3(n,6),n[9]);
            let (sn,cs) = (u*sweep).sin_cos();
            let radial = add3(scale3(r0,cs),scale3(r9,sn));
            let along = add3(scale3(r0,-sn),scale3(r9,cs));
            let moved = add3(v3(dn,0),add3(scale3(v3(dn,3),cs),scale3(v3(dn,6),sn)));
            Patch {at:add3(c,radial),d:[scale3(along,sweep),add3(moved,scale3(along,u*dn[9]))],proved:true}
        }
        Run::Spline {degree,knots,weights} => {
            let k = n.len();
            let count = (k-2)/3;
            let w = |i: usize| weights.as_ref().map_or(1.,|w| w[i]);
            let (t0,t1,dt0,dt1) = (n[k-2],n[k-1],dn[k-2],dn[k-1]);
            let tt = t0+u*(t1-t0);
            let Some(over) = tt.bounds() else { return Patch::ANY };
            // the poles read from a point among them — the middle pole's — as any rational spline's
            // (`lift`, #1002), and their rates, which stand nowhere, from nought
            let lifted = |src: &[Iv],about: V,i: usize| lift(v3(src,3*i),about,w(i));
            let about = v3(n,3*(count/2)).map(Iv::mid);
            let (a,d) = spline(*degree,knots,count,&|i| lifted(n,about,i),over,true);
            let (x,xt) = quotient(a,d,about);
            // the poles' rates read by the same basis (the weights stand still)
            let (ra,_) = spline(*degree,knots,count,&|i| lifted(dn,[0.;3],i),over,false);
            let moved: I3 = std::array::from_fn(|c| ra[c]/ra[3]);
            let dt = dt0+u*(dt1-dt0);
            Patch {at:x,d:[scale3(xt,t1-t0),add3(moved,scale3(xt,dt))],proved:true}
        }
        // a curve of the tool posed: the curve enclosed over the stretch `u` reaches, turned by the
        // pose's axes in intervals and moved to its origin; its rate in `s` the pose's own on it
        // and the span's
        Run::Carried(c) => {
            let (t0,t1,dt0,dt1) = (n[9],n[10],dn[9],dn[10]);
            let Some(over) = (t0+u*(t1-t0)).bounds() else { return Patch::ANY };
            let e = c.enclose([over]);
            let (ax,ay,dx,dy) = (v3(n,3),v3(n,6),v3(dn,3),v3(dn,6));
            let (az,dz) = (cross3(ax,ay),add3(cross3(dx,ay),cross3(ax,dy)));
            let turn = |d: I3| add3(add3(scale3(ax,d[0]),scale3(ay,d[1])),scale3(az,d[2]));
            let moved = add3(v3(dn,0),add3(add3(scale3(dx,e.at[0]),scale3(dy,e.at[1])),scale3(dz,e.at[2])));
            let along = turn(e.d[0]);
            Patch {at:add3(v3(n,0),turn(e.at)),d:[scale3(along,t1-t0),add3(moved,scale3(along,dt0+u*(dt1-dt0)))],proved:e.proved}
        }
        // a contact posed: its root along its series across over `u`, within twice its measured
        // miss and its coefficients' hold (`Across::slack`) of it, its rate in `u` the series' and
        // its rate in `s` the coefficients' rates' series (unproved: the root is not enclosed
        // by an interval Newton step, nor the polynomial's miss bounded); the strip's patch over
        // the box, its point posed and its rates `S_u ∂u + S_v ∂v` through the strip's parameters
        Run::Contact(x) => {
            use crate::family::{CONTACT_ENDS,CONTACT_MISS,CONTACT_SEEDS,summed_enclosed};
            let (p,dp) = summed_enclosed(&n[CONTACT_SEEDS..],u);
            let (ps,_) = summed_enclosed(&dn[CONTACT_SEEDS..],u);
            let slack = x.slack(n.len()-CONTACT_SEEDS)+2.*n[CONTACT_MISS].hi().max(0.);
            let widened = |v: Iv,by: f64| v+Iv::new(-by,by);
            let a = widened(p,slack);
            // (the rates a millionth wider, and by the slack times the series' length squared — what
            // Markov's inequality lets a polynomial's rate stand off where its value stands off by
            // the slack: the series' rates are its, not the root's. On the thread's walls they
            // stand off the root's by 1.2e-8 of themselves at the most; a hundredth, as first
            // written, left no piece of a rail along the fan it lies on short enough to be proved
            // there, and its search read its budget of boxes)
            let markov = ((n.len()-CONTACT_SEEDS) as f64).dpowi(2)*slack;
            let (dp,ps) = (widened(dp,1e-6*dp.mag()+markov),widened(ps,1e-6*ps.mag()+markov));
            let (t0,t1,dt0,dt1) = (n[CONTACT_ENDS],n[CONTACT_ENDS+1],dn[CONTACT_ENDS],dn[CONTACT_ENDS+1]);
            let dt = t1-t0;
            let t = t0+u*dt;
            let dts = dt0+u*(dt1-dt0);
            let (uv,pa,pt) = x.uv_enclosed(a,t);
            let (Some(b0),Some(b1)) = (uv[0].bounds(),uv[1].bounds()) else { return Patch::ANY };
            let e = x.surface.enclose([b0,b1]);
            let local = |da: Iv,dt: Iv| add3(scale3(e.d[0],pa[0]*da+pt[0]*dt),scale3(e.d[1],pa[1]*da+pt[1]*dt));
            let (lu,ls) = (local(dp,dt),local(ps,dts));
            let (ax,ay,dx,dy) = (v3(n,3),v3(n,6),v3(dn,3),v3(dn,6));
            let (az,dz) = (cross3(ax,ay),add3(cross3(dx,ay),cross3(ax,dy)));
            let turn = |d: I3| add3(add3(scale3(ax,d[0]),scale3(ay,d[1])),scale3(az,d[2]));
            let moved = add3(v3(dn,0),add3(add3(scale3(dx,e.at[0]),scale3(dy,e.at[1])),scale3(dz,e.at[2])));
            Patch {at:add3(v3(n,0),turn(e.at)),d:[turn(lu),add3(moved,turn(ls))],proved:false}
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Carries

/// **A carry read at `v` over an interval** (`Carry::at`, `dir`, `rate`, enclosed), its turn's sine
/// and cosine read once for all three.
pub(crate) struct Carried<'a> { carry: &'a Carry,v: Iv,turn: (Iv,Iv) }

impl<'a> Carried<'a> {
    pub(crate) fn new(carry: &'a Carry,v: Iv) -> Carried<'a> {
        let turn = match *carry { Carry::Line {..} => (Iv::point(0.),Iv::point(1.)),Carry::Screw {angle,..} => (v*Iv::point(angle)).sin_cos() };
        Carried {carry,v,turn}
    }
    /// `p` carried to `v`.
    pub(crate) fn at(&self,p: I3) -> I3 {
        match *self.carry {
            Carry::Line {delta} => add3(p,scale3(c3(delta),self.v)),
            Carry::Screw {center,axis,advance,..} =>
                add3(add3(c3(center),turn3(axis,self.turn,sub3(p,c3(center)))),scale3(c3(axis),self.v*Iv::point(advance))),
        }
    }
    /// A direction carried to `v` (turned, never moved).
    pub(crate) fn dir(&self,d: I3) -> I3 { match *self.carry { Carry::Line {..} => d,Carry::Screw {axis,..} => turn3(axis,self.turn,d) } }
    /// The carry's rate at the carried point `q`.
    pub(crate) fn rate(&self,q: I3) -> I3 {
        match *self.carry {
            Carry::Line {delta} => c3(delta),
            Carry::Screw {center,axis,angle,advance} =>
                add3(scale3(cross3(c3(axis),sub3(q,c3(center))),Iv::point(angle)),scale3(c3(axis),Iv::point(advance))),
        }
    }
}

/// The sine and cosine of a carry's turn at the middle of the stretch `v` (`carried_back`).
pub fn middle_turn(carry: &Carry,[a,b]: [f64;2]) -> (f64,f64) {
    use crate::util::fmath::Det;
    match *carry { Carry::Line {..} => (0.,1.),Carry::Screw {angle,..} => (0.5*(a+b)*angle).dsin_cos() }
}

/// **`p` carried back over the stretch `[a, b]` of a carry, boxed**: the places the carry takes to it.
/// `(s, c)` is its turn at the stretch's middle (`middle_turn`). Turned `δ` either side of its place
/// `w` there about the axis `k`, `p` stands off it by `−sin δ (k × w) − (1 − cos δ) w⊥`: so its box is
/// that place's, grown both ways by what it turns and runs along the axis, and by `min(η²/2, 2)` of `w⊥`
/// one way, `η` the most it turns. Floats, and a margin no rounding of them passes: a
/// search reads some hundreds of these a point (`Blend::near`), and by intervals' turns they took three
/// parts in four of it.
pub fn carried_back(carry: &Carry,[a,b]: [f64;2],(s,c): (f64,f64),p: V) -> [[f64;2];3] {
    use crate::util::space::{cross,dot,sub};
    let (m,h) = (0.5*(a+b),0.5*(b-a).abs());
    let size = |v: V| v[0].abs()+v[1].abs()+v[2].abs();
    match *carry {
        Carry::Line {delta} => {
            let e = 16.*f64::EPSILON*(size(p)+size(delta)*(m.abs()+h));
            std::array::from_fn(|k| { let (x,r) = (p[k]-delta[k]*m,delta[k].abs()*h+e); [x-r,x+r] })
        }
        Carry::Screw {center,axis,angle,advance} => {
            let from = sub(p,center);
            let along = dot(axis,from);
            let (kf,flat): (V,V) = (cross(axis,from),std::array::from_fn(|k| from[k]-axis[k]*along));
            // its place at the middle, off the axis, and the way it turns there
            let w: V = std::array::from_fn(|k| c*flat[k]-s*kf[k]);
            let kw: V = std::array::from_fn(|k| c*kf[k]+s*flat[k]);
            let eta = angle.abs()*h;
            let (sine,versine) = (eta.min(1.),(0.5*eta*eta).min(2.));
            let e = 64.*f64::EPSILON*(1.+angle.abs())*(size(p)+size(center)+advance.abs()*(1.+m.abs()+h));
            std::array::from_fn(|k| {
                let x = center[k]+axis[k]*(along-advance*m)+w[k];
                // (turned and run along together, less the cube the sine falls short of its angle by; or
                // each alone, where it turns far)
                let both = (angle*kw[k]+advance*axis[k]).abs()*h+kw[k].abs()*eta*eta*eta/6.;
                let (r,bow) = (both.min(kw[k].abs()*sine+(axis[k]*advance).abs()*h)+e,-w[k]*versine);
                [x+bow.min(0.)-r,x+bow.max(0.)+r]
            })
        }
    }
}

/// How far apart a box and such a one are, zero where they meet.
pub(crate) fn apart(a: &I3,b: &[[f64;2];3]) -> f64 {
    (0..3).map(|k| (a[k].lo()-b[k][1]).max(b[k][0]-a[k].hi()).max(0.).dpowi(2)).sum::<f64>().sqrt()*(1.-1e-12)
}

/// A point of the conic `o + a cos θ x + b sin θ y` in `f` over `θ`, and its rate, enclosed (a
/// circle's where `a = b`).
pub(crate) fn conic_at(f: &Frame,a: f64,b: f64,th: Iv) -> (I3,I3) {
    let (s,c) = th.sin_cos();
    let (a,b) = (Iv::point(a),Iv::point(b));
    (frame_at(f,[a*c,b*s,Iv::point(0.)]),frame_dir(f,[-(a*s),b*c,Iv::point(0.)]))
}

/// **A scalar spline's value and rate over `[a, b]`, enclosed** (`spline`, its coefficients `c`):
/// what a B-spline curve's heights over a plane are read by (`query::spline_plane`).
/// Its rate read only where `rate` asks.
pub(crate) fn scalar(degree: usize,knots: &[f64],c: &[f64],t: [f64;2],rate: bool) -> (Iv,Iv) {
    let (v,d) = spline::<1>(degree,knots,c.len(),&|i| [Iv::point(c[i])],[t[0].min(t[1]),t[0].max(t[1])],rate);
    (v[0],d[0])
}

/// Whether `curvature_bound` bounds a surface of this kind anywhere (a sheet's normal turns by no
/// bound in closed form).
pub(crate) fn curvature_bounded(s: &Surface) -> bool {
    match s {
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => true,
        Surface::Affine(m) => m.quadric.is_some(),
        _ => false,
    }
}

/// A bound on the size of an analytic surface's `implicit`'s Hessian over the ball about `p` of
/// radius `r` — the curvature of its level sets, the inverse of the distance to where they focus —
/// or none where the ball reaches that focus (an axis, a centre, a torus's core circle).
pub(crate) fn curvature_bound(s: &Surface,p: V,r: f64) -> Option<f64> {
    let [x,y,z] = s.frame().local(p);
    let rho = x.dhypot(y);
    let over = |d: f64| (d > 0.).then(|| 1./d);
    match *s {
        Surface::Plane(_) => Some(0.),
        Surface::Sphere(..) => over(rho.dhypot(z)-r),
        // the level sets of a convex quadric's distance (an ellipsoid's, an elliptic cylinder's) are
        // its parallels, which turn no faster than `1 / (ρ + d)` at a distance `d` off it, `ρ` its
        // least radius of curvature (inside, a ball of that radius rolls freely, so its medial axis
        // is no nearer); any other image's is not bounded here
        Surface::Affine(ref m) => if m.quadric.is_some() { over(s.feature()+s.implicit(p)-r) } else { None },
        // a cone's implicit is cos α times ρ less a linear part: ρ's curvature at most
        Surface::Cylinder(..) | Surface::Cone(..) => over(rho-r),
        // the distance to the core circle in the meridian half-plane, which turns with ρ
        Surface::Torus(_,big,_) => Some(over((rho-big).dhypot(z)-r)?+over(rho-r)?),
        Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Defined(..) | Surface::BSpline(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

#[path = "enclose/span_jet.rs"]
mod span_jet;
