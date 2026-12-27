//! **A chain of curves read as one** (#1083's `CurveDefinition`): the edges of a tool met end to end
//! along a sharp chain — a thread's flank edge cut at every half turn, a tooth's tip — each over its
//! own span and either way along it, read as one curve whose parameter `x` runs over `[0, n]`, the
//! `k`th piece over `[k, k + 1]`: what a chain's fan carries (`family::Run::Carried`), the whole
//! chain one sheet with no seam where its pieces meet, and its parameter the one the road reads the
//! chain by (`swept::smooth::Along`).
//!
//! Each piece is its own curve, read exactly: `x ∈ [k, k + 1]` is `t = t₀ + (x − k)(t₁ − t₀)` on
//! piece `k` with span `[t₀, t₁]` (a reversed edge's `t₀ > t₁`). Where two pieces meet the chain is
//! continuous, and stops being smooth (`breaks`) at every integer — the rates of its pieces' spans
//! differ even where their curves are tangent.
use crate::KernelError;
use crate::enclose::{Enclosed,Patch};
use crate::geom::{Box3,Curve,CurveDefinition,Defined,Rigid,V};
use crate::util::space::{distance,scale};

/// **A chain of pieces** (the module's): each a curve and the span of it the piece runs over, its
/// first end first.
#[derive(Clone,Debug,PartialEq)]
pub struct Chained { pub pieces: Vec<(Curve,[f64;2])> }

impl Chained {
    /// The chain as a curve; refused where it has no piece, or a piece runs over no span.
    pub fn curve(pieces: Vec<(Curve,[f64;2])>) -> Result<Curve,KernelError> {
        if pieces.is_empty() || pieces.iter().any(|(_,[a,b])| !(a.is_finite() && b.is_finite() && a != b)) {
            return Err(KernelError::failed("a chain of curves with no piece, or a piece of no span"))
        }
        Ok(Defined::new(Chained {pieces}).into())
    }
    /// The piece `x` stands on and its curve's parameter there.
    fn place(&self,x: f64) -> (usize,f64) {
        let n = self.pieces.len();
        let k = (x.floor().max(0.) as usize).min(n-1);
        let [t0,t1] = self.pieces[k].1;
        (k,t0+(x-k as f64)*(t1-t0))
    }
    /// The pieces `[x0, x1]` reaches, each with the stretch of `x` it covers.
    fn reached(&self,[x0,x1]: [f64;2]) -> impl Iterator<Item = (usize,[f64;2])> + '_ {
        let n = self.pieces.len();
        let (lo,hi) = (x0.min(x1),x0.max(x1));
        let first = (lo.floor().max(0.) as usize).min(n-1);
        let last = ((hi.ceil() as usize).max(1)-1).clamp(first,n-1);
        (first..=last).map(move |k| {
            let (a,b) = (if k == first { lo } else { k as f64 },if k == last { hi } else { (k+1) as f64 });
            (k,[a,b])
        })
    }
}

impl CurveDefinition for Chained {
    fn kind(&self) -> &'static str { "chain" }
    fn whose(&self) -> &'static str { "a chain's" }
    fn d2(&self,x: f64) -> (V,V,V) {
        let (k,t) = self.place(x);
        let [t0,t1] = self.pieces[k].1;
        let r = t1-t0;
        let (p,d,dd) = self.pieces[k].0.d2(t);
        (p,scale(d,r),scale(dd,r*r))
    }
    /// Each piece it reaches enclosed over its stretch, its rate scaled by its span's, and their
    /// hull.
    fn enclose(&self,x: [f64;2]) -> Patch<1> {
        use crate::util::interval::Iv;
        let mut out: Option<Patch<1>> = None;
        for (k,[a,b]) in self.reached(x) {
            let (c,[t0,t1]) = &self.pieces[k];
            let r = t1-t0;
            let (ta,tb) = (t0+(a-k as f64)*r,t0+(b-k as f64)*r);
            let e = c.enclose([[ta.min(tb),ta.max(tb)]]);
            let e = Patch {at:e.at,d:[e.d[0].map(|v| v*Iv::point(r))],proved:e.proved};
            out = Some(match out { Some(o) => o.hull(e),None => e });
        }
        out.unwrap_or(Patch::ANY)
    }
    fn domain(&self) -> Option<[f64;2]> { Some([0.,self.pieces.len() as f64]) }
    fn period(&self) -> Option<f64> { None }
    /// Every integer strictly within, and each piece's own breaks there.
    fn breaks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        let mut out = Vec::new();
        for (k,[x0,x1]) in self.reached([a,b]) {
            if x0 > a && x0 < b && x0 == k as f64 { out.push(x0) }
            let (c,[t0,t1]) = &self.pieces[k];
            let r = t1-t0;
            let (ta,tb) = (t0+(x0-k as f64)*r,t0+(x1-k as f64)*r);
            out.extend(c.breaks([ta.min(tb),ta.max(tb)]).into_iter().map(|t| k as f64+(t-t0)/r).filter(|&x| x > a && x < b));
        }
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }
    /// The most any of its pieces turns, over the unit of the parameter it is.
    fn turning(&self) -> f64 { self.pieces.iter().map(|(c,[t0,t1])| c.turning()*(t1-t0).abs()).fold(0.,f64::max) }
    fn bounds(&self,x: [f64;2]) -> Box3 {
        let mut lo = [f64::INFINITY;3];
        let mut hi = [f64::NEG_INFINITY;3];
        for (k,[a,b]) in self.reached(x) {
            let (c,[t0,t1]) = &self.pieces[k];
            let r = t1-t0;
            let (ta,tb) = (t0+(a-k as f64)*r,t0+(b-k as f64)*r);
            let (l,h) = c.bounds([ta.min(tb),ta.max(tb)]);
            for i in 0..3 { lo[i] = lo[i].min(l[i]); hi[i] = hi[i].max(h[i]) }
        }
        (lo,hi)
    }
    fn speed(&self) -> f64 { self.pieces.iter().map(|(c,[t0,t1])| c.speed()*(t1-t0).abs()).fold(0.,f64::max) }
    /// Its pieces' feet, the nearest.
    fn inverse(&self,p: V) -> f64 {
        let mut best = (f64::INFINITY,0.);
        for (k,(c,[t0,t1])) in self.pieces.iter().enumerate() {
            // (a closed curve's foot carried round into the piece's span, its middle nearest)
            let t = match c.period() { Some(q) => { let m = 0.5*(t0+t1); m+(c.inverse(p)-m+0.5*q).rem_euclid(q)-0.5*q }
                None => c.inverse(p) };
            let f = ((t-t0)/(t1-t0)).clamp(0.,1.);
            let x = k as f64+f;
            let d = distance(self.d2(x).0,p);
            if d < best.0 { best = (d,x) }
        }
        best.1
    }
    fn moved(&self,m: &Rigid) -> Curve {
        Defined::new(Chained {pieces:self.pieces.iter().map(|(c,s)| (c.moved(m),*s)).collect()}).into()
    }
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(Defined::new(Chained {pieces:self.pieces.iter().map(|(c,s)| Ok((c.reflected(m)?,*s))).collect::<Result<_,KernelError>>()?}).into())
    }
}
