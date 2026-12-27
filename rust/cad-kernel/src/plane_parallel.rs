//! **A plane curve's parallel, exactly, over the curve's own parameter** (a
//! `geom::CurveDefinition`): every point of a curve `C(t)` lying in a plane moved `d` along its
//! unit normal in that plane, `P(t) = C(t) + d n(t)`, `n = C' × w / |C'|`, `w` the plane's normal.
//! A spline's or an ellipse's parallel is no spline and no ellipse, but it is what the profile of a
//! surface swept along a line or turned about an axis becomes as the surface moves along its
//! normal (`Surface::normal_moved`): the surface's normal lies in its profile's plane, so the
//! surface moved is the profile's parallel swept or turned, over the same parameters — whatever
//! curve the profile is, and with its rims circles or lines still. Its rate is `C' + d n'`,
//! `n' = (k' − n (n · k')) / |k|` for `k = C' × w`; its second rate a central difference of the
//! first. Regular where `1 + d κ` is nowhere nothing, `κ` the curve's curvature toward `−n`.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::enclose::{add3,c3,cross3,dot3,meet3,scale3,sub3,Enclosed,Patch,I3};
use crate::geom::{curve_domain,hull,widen,Box3,Curve,CurveDefinition,Defined,Frame,Rigid,V,EMPTY};
use crate::util::interval::{Iv,Num};
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};

/// The curve `of`, lying in a plane square to the unit `w`, moved `d` along `of' × w`; read over
/// `span`, a stretch of `of`'s parameter, least first.
#[derive(Clone,Debug,PartialEq)]
pub(crate) struct PlaneParallel {
    pub(crate) of: Curve,pub(crate) w: V,pub(crate) d: f64,pub(crate) span: [f64;2],
    /// Its greatest rate and the diagonal of its box over its span, read as it is made (`new`).
    speed: f64,size: f64,
}

/// How many pieces of its span its box is read over, and its rate sampled at.
const PIECES: usize = 32;

impl PlaneParallel {
    /// `of` moved `d` along `of' × w` over `span`. `None` for a curve with no span of its own to
    /// read it over (a line) where none is given.
    pub(crate) fn new(of: Curve,w: V,d: f64,span: Option<[f64;2]>) -> Option<PlaneParallel> {
        let span = span.or_else(|| curve_domain(&of))?;
        let mut p = PlaneParallel {of,w:unit(w),d,span,speed:0.,size:0.};
        let [a,z] = span;
        p.speed = (0..=2*PIECES).map(|k| norm(p.rate(a+(z-a)*k as f64/(2*PIECES) as f64).1)).fold(0.,f64::max);
        p.size = crate::geom::diagonal(p.boxed(span));
        Some(p)
    }
    /// **A curve moved `d` along `c' × w`, whatever it is**: a parallel's own curve moved on by the
    /// sum, the curve itself where that comes to nothing.
    pub(crate) fn moved_by(c: &Curve,w: V,d: f64) -> Option<Curve> {
        let (of,w,d,span) = match c.defined::<PlaneParallel>() {
            Some(p) => (&p.of,p.w,p.d+if dot(p.w,w) < 0. { -d } else { d },Some(p.span)),
            None => (c,w,d,None),
        };
        if d == 0. { return Some(of.clone()) }
        PlaneParallel::new(of.clone(),w,d,span).map(PlaneParallel::curve)
    }
    /// The curve it is: its definition held (`Curve::Defined`).
    pub(crate) fn curve(self) -> Curve { Curve::Defined(Defined::new(self)) }
    /// The unit normal the curve is moved along, at its rate `dc`.
    fn normal(&self,dc: V) -> V { unit(cross(dc,self.w)) }
    /// `P`, `P'`.
    fn rate(&self,t: f64) -> (V,V) {
        let (c,dc,ddc) = self.of.d2(t);
        let (k,dk) = (cross(dc,self.w),cross(ddc,self.w));
        let l = norm(k);
        let n = scale(k,1./l);
        (add(c,scale(n,self.d)),add(dc,scale(sub(dk,scale(n,dot(n,dk))),self.d/l)))
    }
    /// A box about it over `t`: its enclosures' over `PIECES` pieces, each no wider than the
    /// curve's own box grown by `|d|`.
    fn boxed(&self,[a,z]: [f64;2]) -> Box3 {
        let mut out = EMPTY;
        for k in 0..PIECES {
            let t = [a+(z-a)*k as f64/PIECES as f64,a+(z-a)*(k+1) as f64/PIECES as f64];
            let r = self.d.abs();
            let (lo,hi) = self.of.bounds(t);
            let near = (lo.map(|x| x-r),hi.map(|x| x+r));
            let at = self.enclosed(t).at.map(|x| x.bounds());
            widen(&mut out,match at {
                [Some(x),Some(y),Some(z)] => {
                    let own = hull([[x[0],y[0],z[0]],[x[1],y[1],z[1]]]);
                    crate::geom::common(own,near)
                }
                _ => near,
            });
        }
        out
    }
    /// **It and its rate held over `t`**: read stretch by stretch between its curve's knots, the
    /// normal and how fast it turns from the enclosures of the curve's rate and second rate
    /// (`turning`), and its point within `|d|` of the curve; only that, its rate not read, where the
    /// curve's second rate is not enclosed or its rate may be nought.
    fn enclosed(&self,t: [f64;2]) -> Patch<1> {
        let r = Iv::new(-self.d.abs(),self.d.abs());
        let whole = |t: [f64;2]| { let e = self.of.enclose([t]); Patch {at:add3(e.at,[r;3]),d:[[Iv::ANY;3]],proved:e.proved} };
        let Some(pieces) = turning(&self.of,t) else { return whole(t) };
        pieces.into_iter().map(|(e,ddc)| {
            let near = add3(e.at,[r;3]);
            let Some((n,dn)) = self.normals(e.d[0],ddc) else { return Patch {at:near,d:[[Iv::ANY;3]],proved:e.proved} };
            let d = Iv::point(self.d);
            Patch {at:meet3(add3(e.at,scale3(n,d)),near),d:[add3(e.d[0],scale3(dn,d))],proved:e.proved}
        }).reduce(Patch::hull).unwrap_or_else(|| whole(t))
    }
    /// The normal and its rate, from the curve's first and second rates held.
    fn normals(&self,dc: I3,ddc: I3) -> Option<(I3,I3)> { plane_normal(self.w,dc,ddc) }
}

/// **A plane curve's unit normal `n = C' × w / |C'|` and how fast it turns along it**, `n' = (k' −
/// n (n · k')) / |k|` for `k = C' × w`, from its first and second rates held: `None` where the
/// first may be nought.
pub(crate) fn plane_normal(w: V,dc: I3,ddc: I3) -> Option<(I3,I3)> {
    let (k,dk) = (cross3(dc,c3(w)),cross3(ddc,c3(w)));
    let l = Num::sqrt(k[0].square()+k[1].square()+k[2].square());
    if !(l.lo() > 0.) { return None }
    let n: I3 = k.map(|x| (x/l).meet(Iv::new(-1.,1.)));
    let along = dot3(n,dk);
    Some((n,sub3(dk,scale3(n,along)).map(|x| x/l)))
}

/// **A curve's point, rate and second rate held over `t`**, stretch by stretch between its knots:
/// a spline's, rational or not (`BSpline::acceleration`), read round where it is periodic, and an
/// ellipse's, whose second rate is its point's offset from its centre turned about. `None` for any
/// other kind, and for a stretch past the ends of a curve that is not read round.
pub(crate) fn turning(c: &Curve,t: [f64;2]) -> Option<Vec<(Patch<1>,I3)>> {
    let t = [t[0].min(t[1]),t[0].max(t[1])];
    match c {
        Curve::Ellipse(f,..) => { let e = c.enclose([t]); Some(vec![(e,sub3(c3(f.o),e.at))]) }
        Curve::BSpline(b) => {
            let [lo,hi] = b.domain();
            let w = hi-lo;
            // the stretch turn by turn on a curve read round, each piece on the domain itself;
            // else whole, a rounding past an end read to it
            let turns: Vec<[f64;2]> = if b.periodic {
                let (first,last) = (((t[0]-lo)/w).floor(),((t[1]-lo)/w).ceil().max(((t[0]-lo)/w).floor()+1.));
                if last-first > 4. { return None }
                (0..(last-first) as usize).map(|k| (first+k as f64)*w).map(|s| [(t[0]-s).max(lo),(t[1]-s).min(hi)]).filter(|t| t[0] <= t[1]).collect()
            } else {
                let slack = crate::util::part::ROUNDED*w;
                if t[0] < lo-slack || t[1] > hi+slack { return None }
                vec![t.map(|x| x.clamp(lo,hi))]
            };
            let mut out = Vec::new();
            for t in turns {
                let mut cuts = vec![t[0]];
                cuts.extend(b.breaks(t));
                cuts.push(t[1]);
                for w in cuts.windows(2) {
                    let at = [w[0],w[1]];
                    let e = b.enclose([at]);
                    out.push((e,b.acceleration(at,e.at,e.d[0])?));
                }
            }
            (!out.is_empty()).then_some(out)
        }
        _ => None,
    }
}

impl CurveDefinition for PlaneParallel {
    fn kind(&self) -> &'static str { "parallel" }
    fn whose(&self) -> &'static str { "a swept or turned face's moved profile's" }
    fn d2(&self,t: f64) -> (V,V,V) {
        const H: f64 = 1e-5;
        let (x,d) = self.rate(t);
        let h = H*(self.span[1]-self.span[0]);
        (x,d,scale(sub(self.rate(t+h).1,self.rate(t-h).1),0.5/h))
    }
    fn d1(&self,t: f64) -> (V,V) { self.rate(t) }
    fn point(&self,t: f64) -> V { let (c,dc) = self.of.d1(t); add(c,scale(self.normal(dc),self.d)) }
    fn enclose(&self,t: [f64;2]) -> Patch<1> { self.enclosed(t) }
    fn domain(&self) -> Option<[f64;2]> { Some(self.span) }
    fn span(&self) -> Option<[f64;2]> { Some(self.span) }
    /// The curve's, read over the whole of it.
    fn period(&self) -> Option<f64> { self.of.period().filter(|p| (self.span[1]-self.span[0]-p).abs() <= crate::util::part::ROUNDED*p) }
    fn breaks(&self,ab: [f64;2]) -> Vec<f64> { self.of.breaks(ab) }
    fn bounds(&self,t: [f64;2]) -> Box3 { self.boxed(t) }
    fn speed(&self) -> f64 { self.speed }
    fn size(&self) -> f64 { self.size }
    /// Newton from the curve's own foot of `p`: short of a centre of curvature the two feet are one.
    fn inverse(&self,p: V) -> f64 {
        crate::geom::newton(&|t| CurveDefinition::d2(self,t),p,self.of.inverse(p),if self.period().is_some() { None } else { Some(self.span) })
    }
    fn flat(&self) -> Option<Frame> { Some(Frame::about(self.of.point(self.span[0]),self.w)) }
    fn moved(&self,m: &Rigid) -> Curve { PlaneParallel {of:self.of.moved(m),w:m.vector(self.w),..*self}.curve() }
    /// The curve reflected, moved the same way off it: `C' × w` turns over under a reflection, so
    /// `w` is reflected and turned about.
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> {
        Ok(PlaneParallel {of:self.of.reflected(m)?,w:scale(m.vector(self.w),-1.),..*self}.curve())
    }
}
