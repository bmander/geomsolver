//! **A point's path under a planar motion of turns and slides, exactly** (#721 F1d): the curve a
//! point carried by turns about points of a plane at steady rates and slides along it at steady
//! speeds, composed and seen from one another, traces in that plane — a trochoid, the Wankel's
//! epitrochoid bore among them. Each turn is a rotation `e^{iωt}`, each slide a translation `v t`,
//! and a pose seen from another is the first's undone by the second's, so the path is a sum of
//! terms `(a + b t) e^{iωt}` in the plane's complex coordinate, each `a` and `b` a complex number:
//! its points and their derivatives in closed form at every order, its speed bounded over any
//! stretch. A drawing hands one to the kernel where its envelope of a point is one (the solver's
//! `generate::point_path`), so a prism over it is read exactly from its B-rep where a fit would not
//! be (the planar class's pocket, `swept::pocket`).
//!
//! **Lifted along its frame's normal** (`lift`): a slide along the turns' axes too, `z = h₀ + h₁ t`.
//! A point sliding out along a half-plane that screws about its edge runs a conical helix,
//! `(ρ₀ + g t) e^{it}` lifted by `h₀ + k t` — a tapered thread's corner (`build::tapered`). A
//! trochoid in its plane lifts by nothing; only it is a profile's edge or an extrusion's curve.
//!
//! **A curve `geom` does not name** (#1083): it is a `CurveDefinition`, held by `Curve::Defined`,
//! and every reader of a curve reads it through what that answers — the feature that makes it (a
//! profile's stroke, a tapered thread's corner) alone reads it as a `Trochoid` (`Defined::of`).
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::KernelError;
use crate::enclose::Patch;
use crate::geom::{Box3,Curve,CurveDefinition,Defined,Frame,Rigid,V};
use crate::turned::{Exact,J3,Jet,Num};
use crate::util::space::distance;

/// One term `(a + b t) e^{iωt}`: `a` and `b` as `[re, im]`, `w` its rate (radians a unit of `t`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Term { pub a: [f64;2],pub b: [f64;2],pub w: f64 }

/// The curve `x + iy` in `frame`'s plane (its `x` and `y`), the sum of `terms` at `t`, lifted
/// along its `z` by `lift[0] + lift[1] t`, over `span`.
#[derive(Clone,Debug,PartialEq)]
pub struct Trochoid {
    pub frame: Frame,pub terms: Vec<Term>,pub span: [f64;2],pub lift: [f64;2],
    /// **Its size**: the diagonal of its box over its span, read as it is made (`of`) and kept in
    /// it, what `geom`'s `curve_size` reads (#1082). A function of the rest: no part of what it is.
    size: f64,
}

impl Trochoid {
    /// **The curve of its numbers**: `terms` summed in `frame`'s plane over `span`, lifted by `lift`.
    pub fn of(frame: Frame,terms: Vec<Term>,span: [f64;2],lift: [f64;2]) -> Trochoid {
        let mut t = Trochoid {frame,terms,span,lift,size:0.};
        t.size = crate::geom::diagonal(t.bounds([span[0].min(span[1]),span[0].max(span[1])]));
        t
    }
    /// The curve it is: its definition held (`Curve::Defined`).
    pub fn curve(self) -> Curve { Curve::Defined(Defined::new(self)) }
    /// Its point at `t`.
    pub fn point(&self,t: f64) -> V { Exact::d2(self,t).0 }
    /// A bound on its speed over `[t0, t1]`: each term's `|b| + |ω| |a + b t|`, the latter at its
    /// largest at an end of the stretch, summed — never below it, `u` and `v` unit and square.
    fn speed_over(&self,[t0,t1]: [f64;2]) -> f64 {
        let reach = t0.abs().max(t1.abs());
        self.terms.iter().map(|&Term {a,b,w}| norm2(b)+w.abs()*(norm2(a)+norm2(b)*reach)).sum::<f64>()+self.lift[1].abs()
    }
    /// Whether it lies in its frame's plane: no lift along the normal.
    pub fn planar(&self) -> bool { self.lift == [0.;2] }
    /// A bound on its speed over its span, in closed form (where `Exact::speed` samples).
    pub fn speed(&self) -> f64 { self.speed_over(self.span) }
    /// A box about it over `[t0, t1]`, never smaller: its point at the middle grown by its speed's
    /// bound over half the stretch, each way.
    pub fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let (t0,t1) = (t0.min(t1),t0.max(t1));
        let c = self.point(0.5*(t0+t1));
        let r = self.speed_over([t0,t1])*0.5*(t1-t0);
        (c.map(|x| x-r),c.map(|x| x+r))
    }
    /// The parameter of its point nearest `p`: sought best first over halvings of its span (a
    /// point's path winds round several lobes, finer than `Exact::inverse`'s 64 samples tell
    /// apart), each stretch read at its middle and bounded below by that point's distance less
    /// its reach over the stretch (`bounds`' radius), a stretch that cannot come nearer than the
    /// nearest read set aside, down to a 4096th of the span; refined by `Exact::newton` from the
    /// nearest read.
    pub fn inverse(&self,p: V) -> f64 {
        #[derive(PartialEq)]
        struct Stretch { below: f64,order: u32,lo: f64,hi: f64 }
        impl Eq for Stretch {}
        impl PartialOrd for Stretch { fn partial_cmp(&self,o: &Self) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
        // (the least bound first, the first pushed among equals)
        impl Ord for Stretch { fn cmp(&self,o: &Self) -> std::cmp::Ordering { o.below.total_cmp(&self.below).then(o.order.cmp(&self.order)) } }
        let [a,z] = self.span;
        let (lo,hi) = (a.min(z),a.max(z));
        let finest = (hi-lo)/4096.;
        let mut best = [lo,hi].map(|t| (distance(self.point(t),p),t)).into_iter().min_by(|x,y| x.0.total_cmp(&y.0)).unwrap();
        let mut heap = std::collections::BinaryHeap::new();
        let mut order = 0u32;
        heap.push(Stretch {below:f64::NEG_INFINITY,order,lo,hi});
        while let Some(Stretch {below,lo,hi,..}) = heap.pop() {
            if below >= best.0 { break }
            let m = 0.5*(lo+hi);
            let d = distance(self.point(m),p);
            if d < best.0 { best = (d,m) }
            let bound = d-self.speed_over([lo,hi])*0.5*(hi-lo);
            if bound >= best.0 || hi-lo <= finest { continue }
            for (l,h) in [(lo,m),(m,hi)] { order += 1; heap.push(Stretch {below:bound,order,lo:l,hi:h}) }
        }
        self.newton(p,best.1)
    }
    /// The same curve carried by `m`.
    pub(crate) fn moved(&self,m: &Rigid) -> Trochoid { Trochoid::of(self.frame.moved(m),self.terms.clone(),self.span,self.lift) }
}

impl CurveDefinition for Trochoid {
    fn kind(&self) -> &'static str { "trochoid" }
    fn whose(&self) -> &'static str { "a point's path's" }
    fn d2(&self,t: f64) -> (V,V,V) { Exact::d2(self,t) }
    /// Its closed form read in series (`jets::exact`).
    fn jet(&self,t: crate::jets::M) -> Option<crate::jets::M3> { Some(crate::jets::exact(self,t)) }
    fn jet_at(&self,t: crate::jets::S<f64>) -> Option<crate::jets::S3<f64>> { Some(crate::jets::exact(self,t)) }
    /// Its jets over the stretch held in intervals, halved where a reading leaves its domain
    /// (`enclose::exact`).
    fn enclose(&self,t: [f64;2]) -> Patch<1> { crate::enclose::exact(self,t) }
    fn domain(&self) -> Option<[f64;2]> { let [a,b] = self.span; Some([a.min(b),a.max(b)]) }
    fn span(&self) -> Option<[f64;2]> { Some(self.span) }
    /// None: a sum of turns at rates of their own is closed only where the rates are commensurate,
    /// which its span is not read for.
    fn period(&self) -> Option<f64> { None }
    /// None: every term is smooth at every `t`.
    fn breaks(&self,_: [f64;2]) -> Vec<f64> { vec![] }
    /// Its fastest term's rate.
    fn turning(&self) -> f64 { self.terms.iter().map(|t| t.w.abs()).fold(0.,f64::max) }
    fn bounds(&self,t: [f64;2]) -> Box3 { Trochoid::bounds(self,t) }
    fn speed(&self) -> f64 { Trochoid::speed(self) }
    /// Kept in it as it is made (`of`).
    fn size(&self) -> f64 { self.size }
    fn inverse(&self,p: V) -> f64 { Trochoid::inverse(self,p) }
    /// Newton from `t` (`Exact::newton`), held to its span.
    fn refined(&self,p: V,t: f64) -> Option<f64> { Some(self.newton(p,t)) }
    /// Its frame's plane, where no lift carries it off it.
    fn flat(&self) -> Option<Frame> { self.planar().then_some(self.frame) }
    fn moved(&self,m: &Rigid) -> Curve { Trochoid::moved(self,m).curve() }
    /// Carried: its points are read off its frame, which a reflection carries.
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> { Ok(Trochoid::moved(self,m).curve()) }
}

impl Exact for Trochoid {
    fn frame(&self) -> &Frame { &self.frame }
    fn span(&self) -> [f64;2] { self.span }
    /// Its point at the jet `t` in its frame: each term's `(a + b t)(cos ωt + i sin ωt)`.
    fn local<T: Num>(&self,t: Jet<T>) -> J3<T> {
        let (mut x,mut y) = (Jet::of(0.),Jet::of(0.));
        for &Term {a,b,w} in &self.terms {
            let (s,c) = t.times(w).sin_cos();
            let (fr,fi) = (t.times(b[0])+Jet::of(a[0]),t.times(b[1])+Jet::of(a[1]));
            x = x+fr*c-fi*s;
            y = y+fr*s+fi*c;
        }
        [x,y,t.times(self.lift[1])+Jet::of(self.lift[0])]
    }
}

fn norm2(p: [f64;2]) -> f64 { p[0].dhypot(p[1]) }
