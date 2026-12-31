//! B-spline curves and tensor surfaces: a degree, a clamped knot vector and poles, evaluated with
//! their first two derivatives by the Cox–de Boor recurrence (Piegl and Tiller's A2.2 and A2.3).
//! A rational one carries a positive weight per pole and is the quotient `Σ N w P / Σ N w`, its
//! derivatives by the quotient rule (A4.2, A4.4): what a conic is exactly, and what other kernels
//! write circles, fillets and blends as. Without weights nothing here divides, so a polynomial
//! spline reads the same bits it always did. Positive weights keep a span within its poles' hull,
//! so every bound read off the poles holds for both.
use crate::util::part;
use crate::KernelError;
use super::geom::{around,Frame,V};

/// The greatest degree evaluated (on the stack): OCCT's own bound.
pub(crate) const MAX_DEGREE: usize = 25;
const W: usize = MAX_DEGREE+1;
/// The degrees under this evaluated with a table that size (a cubic's or less in one of four).
const SMALL: usize = 10;

#[derive(Clone,Debug,PartialEq)]
pub struct BSpline {
    pub degree: usize,pub knots: Vec<f64>,pub poles: Vec<V>,pub weights: Option<Vec<f64>>,
    /// **Whether it is read round its domain**: a curve closed on itself with no corner
    /// (`BSpline::looped`), clamped over its domain, its parameter taken modulo the domain's width,
    /// so it runs on round past its seam as a circle does (`Curve::period`).
    pub periodic: bool,
    /// What is read once of it (`CurveKept`), empty until asked: no part of what it is, and boxed
    /// so a curve no one asks carries a pointer of it alone.
    kept: crate::util::kept::Kept<Box<CurveKept>>,
}

/// **What is read once of a curve and kept in it** (`util::kept`, #1082): its spans' index
/// (`SpanIndex`), their whole Bézier forms (`enclose`), its size, and the feet last found on it.
#[derive(Clone,Debug,Default,PartialEq)]
pub(crate) struct CurveKept {
    index: crate::util::kept::Kept<SpanIndex>,
    pub(crate) forms: crate::util::kept::Kept<crate::enclose::SpanForms>,
    pub(crate) size: crate::util::kept::Kept<f64>,
    /// Its spans' polynomials in powers about their middles, enclosed (`jets::bspline`).
    pub(crate) powers: crate::util::kept::Kept<Vec<Vec<[crate::util::interval::Iv;4]>>>,
    /// Its spans as a search of its nearest point reads them (`geom::SplineParts`).
    pub(crate) parts: crate::util::kept::Kept<crate::geom::SplineParts>,
    /// The last few feet found, by the point's bits (`geom`'s `nearest_held`).
    pub(crate) feet: crate::util::kept::Held<[u64;3],f64,8>,
}

impl BSpline {
    /// **A B-spline curve of its numbers**, unchecked (`BSpline::new` is checked, and polynomial):
    /// its degree, knots, poles, weights where it is rational, and whether it is read round its
    /// domain.
    pub fn of(degree: usize,knots: Vec<f64>,poles: Vec<V>,weights: Option<Vec<f64>>,periodic: bool) -> BSpline {
        BSpline {degree,knots,poles,weights,periodic,kept:crate::util::kept::Kept::new()}
    }
    /// `self`, its knots `knots`.
    pub fn with_knots(self,knots: Vec<f64>) -> BSpline { BSpline::of(self.degree,knots,self.poles,self.weights,self.periodic) }
    /// `self`, its poles `poles`.
    pub fn with_poles(self,poles: Vec<V>) -> BSpline { BSpline::of(self.degree,self.knots,poles,self.weights,self.periodic) }
    /// `self`, its weights `weights`.
    pub fn with_weights(self,weights: Option<Vec<f64>>) -> BSpline { BSpline::of(self.degree,self.knots,self.poles,weights,self.periodic) }
    /// `self`, read round its domain or not.
    pub fn with_periodic(self,periodic: bool) -> BSpline { BSpline::of(self.degree,self.knots,self.poles,self.weights,periodic) }
    /// What is read once of it.
    pub(crate) fn kept(&self) -> &CurveKept { self.kept.get(Box::default) }
    /// **What was read of it forgotten**: what a change in place of its numbers calls, so nothing
    /// read of it before is read of it after (`util::kept`).
    pub fn forget(&mut self) { self.kept = crate::util::kept::Kept::new() }
}

/// Whether knots of degree `d` are clamped: their first `d + 1` one, and their last.
pub(crate) fn clamped(k: &[f64],d: usize) -> bool {
    k.len() > 2*d+1 && k[..=d].iter().all(|&x| x == k[0]) && k[k.len()-d-1..].iter().all(|&x| x == k[k.len()-1])
}

/// **A curve's heights over a plane as a scalar B-spline** (`BSpline::heights`; #780 R2, where
/// `query` meets a B-spline curve with a plane): its coefficients `c`, its value and rate enclosed
/// over a stretch by de Boor's algorithm in intervals (`enclose::scalar`, #814).
#[derive(Clone,Debug)]
pub(crate) struct Heights<'a> { degree: usize,knots: &'a [f64],c: Vec<f64> }

impl Heights<'_> {
    /// Its coefficients, what its value and rate are enclosed from (`enclose::scalar`).
    pub(crate) fn coefficients(&self) -> &[f64] { &self.c }
    /// The height and its rate at `t`, clamped into the domain.
    pub(crate) fn at(&self,t: f64) -> (f64,f64) {
        let (p,n) = (self.degree,self.c.len());
        let t = t.clamp(self.knots[p],self.knots[n]);
        with_basis(p,self.knots,n,t,1,|s,ders| {
            let (mut v,mut r) = (0.,0.);
            for j in 0..=p { v += ders[0][j]*self.c[s-p+j]; r += ders[1][j]*self.c[s-p+j] }
            (v,r)
        })
    }
}

/// Whether `weights` may weigh `count` poles: one each, every one finite and positive (a weight at
/// or below zero lets the curve leave its poles' hull, or pass through infinity).
fn weighs(weights: &[f64],count: usize) -> bool { weights.len() == count && weights.iter().all(|&w| w.is_finite() && w > 0.) }

/// `C`, `C'`, `C''` from the weighted sums `A⁽ᵏ⁾ = Σ N⁽ᵏ⁾ w P` and `W⁽ᵏ⁾ = Σ N⁽ᵏ⁾ w` (Piegl and
/// Tiller A4.2).
fn quotient(a: [V;3],w: [f64;3]) -> [V;3] {
    let c0: V = std::array::from_fn(|c| a[0][c]/w[0]);
    let c1: V = std::array::from_fn(|c| (a[1][c]-w[1]*c0[c])/w[0]);
    let c2: V = std::array::from_fn(|c| (a[2][c]-2.*w[1]*c1[c]-w[2]*c0[c])/w[0]);
    [c0,c1,c2]
}

/// **`C` and its derivatives up to order `n` (at most 2; nought past it) at `t`, of the B-spline of
/// degree `p` over `knots` whose `count` poles `pole` gives**, `t` on its domain: each pole read as it
/// is reached, the `p + 1` its span holds and no other. A curve's own (`BSpline::ders`), and one
/// whose poles are yet to be worked out — a face family's wall at a station, each pole a
/// polynomial of the station (`family::Sheet`), of which a point of the wall needs `p + 1`.
#[inline]
pub(crate) fn ders_of(p: usize,knots: &[f64],count: usize,weights: Option<&[f64]>,t: f64,n: usize,pole: impl Fn(usize) -> V) -> [V;3] {
    with_basis(p,knots,count,t,n,|s,ders| {
        if let Some(w) = weights {
            let (mut out,mut ws) = ([[0.;3];3],[0.;3]);
            for (k,row) in ders.iter().enumerate().take(n.min(p)+1) {
                for (j,&b) in row.iter().enumerate().take(p+1) {
                    let (q,bw) = (pole(s-p+j),b*w[s-p+j]);
                    for c in 0..3 { out[k][c] += bw*q[c]; }
                    ws[k] += bw;
                }
            }
            return quotient(out,ws)
        }
        let mut out = [[0.;3];3];
        for (k,row) in ders.iter().enumerate().take(n.min(p)+1) {
            for (j,&b) in row.iter().enumerate().take(p+1) {
                let q = pole(s-p+j);
                for c in 0..3 { out[k][c] += b*q[c]; }
            }
        }
        out
    })
}

impl BSpline {
    /// A curve from its parts, refused unless its knots are non-decreasing and one more than its
    /// poles and degree.
    pub fn new(degree: usize,knots: Vec<f64>,poles: Vec<V>) -> Result<BSpline,KernelError> {
        if degree == 0 || degree > MAX_DEGREE || poles.len() <= degree || knots.len() != poles.len()+degree+1
            || knots.windows(2).any(|w| !(w[1] >= w[0])) || !(knots[degree] < knots[poles.len()]) {
            return Err(KernelError::failed(format!("a B-spline needs a degree from 1 to {MAX_DEGREE}, more poles than its degree and non-decreasing knots, one more than both")))
        }
        Ok(BSpline::of(degree,knots,poles,None,false))
    }
    /// A rational curve from its parts, refused as `new` refuses and unless each pole has a finite
    /// positive weight.
    pub fn rational(degree: usize,knots: Vec<f64>,poles: Vec<V>,weights: Vec<f64>) -> Result<BSpline,KernelError> {
        let s = BSpline::new(degree,knots,poles)?;
        if !weighs(&weights,s.poles.len()) { return Err(KernelError::failed("a rational B-spline needs a finite positive weight for each pole")) }
        Ok(s.with_weights(Some(weights)))
    }
    pub fn is_rational(&self) -> bool { self.weights.is_some() }
    /// **Whether it closes on itself smoothly**: its ends one point, to a billionth of its poles'
    /// reach, and its tangent there one way, to a billionth of a radian — a loop with no corner,
    /// which `looped` reads round.
    pub(crate) fn closes(&self) -> bool {
        use crate::util::space::{cross,distance,dot,norm,unit};
        let [a,b] = self.domain();
        let ((p,dp),(q,dq)) = (self.d1(a),self.d1(b));
        let reach = self.poles.iter().map(|&x| distance(x,self.poles[0])).fold(0.,f64::max);
        distance(p,q) <= 1e-9*reach && norm(cross(unit(dp),unit(dq))) <= 1e-9 && dot(dp,dq) > 0.
    }
    /// **The curve read round its domain**, where it closes smoothly (`closes`): clamped over its
    /// domain (`segment`), the same points at the same parameters, its last pole put on its first so
    /// its ends are one point exactly, and `periodic`. None where it does not close so: a curve whose
    /// ends meet at a corner has a vertex there.
    pub fn looped(&self) -> Option<BSpline> {
        if !self.closes() { return None }
        let mut round = (self.segment(self.domain())).with_periodic(true);
        let first = round.poles[0];
        *round.poles.last_mut().expect("poles") = first;
        Some(round)
    }
    /// The width of its domain: a periodic curve's period.
    pub fn width(&self) -> f64 { let [a,b] = self.domain(); b-a }
    /// **`t` read on the domain**: taken round it by whole widths where the curve is periodic,
    /// else clamped into it.
    pub(crate) fn wrapped(&self,t: f64) -> f64 {
        let [a,b] = self.domain();
        if self.periodic && !(t >= a && t <= b) && t.is_finite() { around(t,a,b-a) } else { t.clamp(a,b) }
    }
    /// Whether the stretch `[a, b]` of a periodic curve leaves its domain: past its seam, or a
    /// turn on, where what is read off its knots and poles is read on the stretch moved back
    /// (`on_domain`) or on its own spline (`segment`).
    pub(crate) fn leaves(&self,[a,b]: [f64;2]) -> bool {
        let [lo,hi] = self.domain();
        self.periodic && !(a.min(b) >= lo && a.max(b) <= hi)
    }
    /// **A stretch of a periodic curve moved back onto its domain**: `[a, b]` moved by whole turns
    /// to start within it, and how far it was moved — within the domain still, the same points
    /// read off its knots and poles there; reaching past its end even so, a stretch across the seam,
    /// read on its own spline (`segment`). None for a curve not periodic.
    pub(crate) fn on_domain(&self,[a,b]: [f64;2]) -> Option<([f64;2],f64)> {
        let ([lo,_],w) = (self.domain(),self.width());
        let shift = ((a.min(b)-lo)/w).floor()*w;
        self.periodic.then_some(([a-shift,b-shift],shift))
    }
    /// **A periodic curve set out over `[a, b]`**: a copy of it for each turn the stretch reaches,
    /// end to end, the knot between two of full multiplicity but one (a rational copy's weights
    /// scaled so the shared pole weighs one thing) — the same point at every parameter of the
    /// stretch, on a curve that is not periodic and whose domain holds it. Itself where it is not
    /// periodic.
    pub fn unrolled(&self,[a,b]: [f64;2]) -> BSpline {
        if !self.periodic { return self.clone() }
        let ([lo,_],w,d) = (self.domain(),self.width(),self.degree);
        // (clamped over its domain, as `looped` leaves it)
        let one = self.segment(self.domain());
        let first = ((a.min(b)-lo)/w).floor();
        let turns = (((a.max(b)-lo)/w).ceil()-first).max(1.) as usize;
        let mut knots: Vec<f64> = one.knots.iter().map(|&k| k+first*w).collect();
        let (mut poles,mut weights) = (one.poles.clone(),one.weights.clone());
        for t in 1..turns {
            let shift = (first+t as f64)*w;
            knots.pop();
            knots.extend(one.knots[d+1..].iter().map(|&k| k+shift));
            poles.extend(&one.poles[1..]);
            if let (Some(ws),Some(w1)) = (&mut weights,&one.weights) {
                let f = ws[ws.len()-1]/w1[0];
                ws.extend(w1[1..].iter().map(|&x| f*x));
            }
        }
        BSpline::of(d,knots,poles,weights,false)
    }
    /// Bounds on `|C′|` and `|C″|` over the whole domain (`derivative_bounds`); none for a rational
    /// curve.
    pub fn derivative_bounds(&self) -> Option<[f64;2]> {
        (!self.is_rational()).then(|| derivative_bounds(self.degree,&self.knots,&self.poles))
    }
    /// **The curve's derivative as a B-spline** (its hodograph): a degree lower, on the knots less
    /// their ends, its poles the poles' differences. None for a rational or a constant curve.
    pub(crate) fn hodograph(&self) -> Option<BSpline> {
        let p = self.degree;
        if self.is_rational() || p == 0 { return None }
        let poles = (0..self.poles.len()-1).map(|i| {
            let dt = self.knots[i+p+1]-self.knots[i+1];
            if dt > 0. { crate::util::space::scale(crate::util::space::sub(self.poles[i+1],self.poles[i]),p as f64/dt) } else { [0.;3] }
        }).collect();
        BSpline::new(p-1,self.knots[1..self.knots.len()-1].to_vec(),poles).ok()
    }
    /// Where the curve is defined.
    pub fn domain(&self) -> [f64;2] { [self.knots[self.degree],self.knots[self.poles.len()]] }
    /// **The curve run on past each end along its tangent there, `reach` long**: a straight span
    /// each way, its parameter running on at the end's own rate, joined to the curve where it
    /// ends (a knot of the degree's multiplicity, its point and rate matched) — so its
    /// continuation past the new ends (`Net::d2_continued`, a sheet swept from it) is that line
    /// too. The curve itself is unchanged over its own domain. A curve read round
    /// (`periodic`), a rational one, or one whose rate vanishes at an end, is given back as it is.
    pub fn run_on(&self,reach: f64) -> BSpline {
        use crate::util::space::{add,norm,scale};
        let p = self.degree;
        let [a,z] = self.domain();
        let ([x0,d0,_],[x1,d1,_]) = (self.ders(a,1),self.ders(z,1));
        let (s0,s1) = (norm(d0),norm(d1));
        if self.periodic || self.weights.is_some() || p == 0 || !(s0 > 0. && s1 > 0. && reach > 0.) { return self.clone() }
        let (l0,l1) = (reach/s0,reach/s1);
        let mut knots = vec![a-l0;p+1];
        knots.extend(std::iter::repeat_n(a,p));
        knots.extend_from_slice(&self.knots[p+1..self.poles.len()]);
        knots.extend(std::iter::repeat_n(z,p));
        knots.extend(std::iter::repeat_n(z+l1,p+1));
        let mut poles: Vec<V> = (0..p).map(|k| add(x0,scale(d0,-l0*(p-k) as f64/p as f64))).collect();
        poles.extend_from_slice(&self.poles);
        poles.extend((1..=p).map(|k| add(x1,scale(d1,l1*k as f64/p as f64))));
        BSpline::of(p,knots,poles,None,false)
    }
    /// The same curve with the knot `t` put in once (`insert`, Boehm): one more pole, so a change of
    /// the poles at either end reaches no farther in than the span `t` bounds. Unchanged where `t`
    /// is not strictly inside the domain.
    pub fn with_knot(&self,t: f64) -> BSpline {
        let [lo,hi] = self.domain();
        if !(t > lo && t < hi) { return self.clone() }
        let (mut knots,mut h) = (self.knots.clone(),self.lifted());
        insert(&mut knots,&mut h,self.degree,t);
        (self.dropped(knots,h)).with_periodic(self.periodic)
    }
    /// **The circle's arc the spline is exactly** (#718), where it lies in the plane square to the
    /// unit `n`: the circle's frame, `x` toward the spline's start and `z` the way it turns, its
    /// radius and the angle it turns through (a whole turn where it closes). A rational quadratic or
    /// cubic whose poles and weights are a circle's, a knot span at a time; none for any other.
    ///
    /// Exact is a statement about the poles, not samples: over a span `W² (|C − c|² − r²)` is a
    /// polynomial of twice the degree, whose Bernstein coefficients bound it, and over the least
    /// weight's square they put the curve within `ROUND` of its reach of the circle. A curve so
    /// placed runs the one way round: `(X + iY)/W` of modulus one and degree three or less is
    /// `a / ā`, `a` linear in the parameter (what is left of the cubic a common factor, which the
    /// positive weights keep from nought), so its angle is twice `a`'s, monotone and under a turn a
    /// span. A quartic can turn back on its circle, and is not read.
    pub(crate) fn circular_arc(&self,n: V) -> Option<(Frame,f64,f64)> {
        use crate::util::space::{add,cross,distance,dot,norm,scale,sub};
        #[allow(unused_imports)]
        use crate::util::fmath::Det;
        /// How far off its circle a spline that is one stands, a part of its reach: its poles' and
        /// weights' rounding, a thousandth of what the kernel tells two curves apart by.
        const ROUND: f64 = 1e-12;
        const TAU: f64 = std::f64::consts::TAU;
        let p = self.degree;
        let w = self.weights.as_ref()?;
        if !(2..=3).contains(&p) || self.periodic || !w.iter().all(|&w| w > 0. && w.is_finite()) { return None }
        let o = self.poles[0];
        let reach = self.poles.iter().map(|&q| distance(q,o)).fold(0.,f64::max);
        let round = ROUND*reach+8.*f64::EPSILON*self.poles.iter().map(|&q| norm(q)).fold(0.,f64::max);
        if self.poles.iter().any(|&q| dot(sub(q,o),n).abs() > round) { return None }
        // the circle through three of its points: its ends and middle, or its thirds where it closes
        let [t0,t1] = self.domain();
        let at = |s: f64| self.point(t0+s*(t1-t0));
        let closed = distance(at(0.),at(1.)) <= round;
        let [a,b,c] = if closed { [at(0.),at(1./3.),at(2./3.)] } else { [at(0.),at(0.5),at(1.)] };
        let (u,v) = (sub(b,a),sub(c,a));
        let turn = dot(cross(u,v),n);
        if !(turn.abs() > ROUND*norm(u)*norm(v)) { return None }
        let centre = add(a,scale(sub(scale(cross(v,n),dot(u,u)),scale(cross(u,n),dot(v,v))),0.5/turn));
        let r = distance(centre,a);
        let mut angle = 0.;
        let mut last = a;
        let z = scale(n,turn.signum());
        for k in self.knots[p..=self.poles.len()].windows(2).filter(|k| k[1] > k[0]) {
            let s = self.segment([k[0],k[1]]);
            let w = s.weights.as_ref()?;
            if s.poles.len() != p+1 { return None }
            let d: Vec<V> = s.poles.iter().map(|&q| sub(q,centre)).collect();
            let least = w.iter().copied().fold(f64::INFINITY,f64::min);
            let mut f = vec![0.;2*p+1];
            for i in 0..=p { for j in 0..=p {
                f[i+j] += choose(p,i)*choose(p,j)/choose(2*p,i+j)*w[i]*w[j]*(dot(d[i],d[j])-r*r);
            } }
            if !f.iter().all(|f: &f64| f.abs() <= r*round*least*least) || distance(s.poles[0],last) > round { return None }
            // the way the span leaves its start, and how far round it is to its end that way
            let (x,y) = (scale(d[0],1./r),scale(cross(z,d[0]),1./r));
            if !(dot(sub(s.poles[1],s.poles[0]),y) > 0.) { return None }
            let e = dot(d[p],y).datan2(dot(d[p],x));
            angle += if e > 0. { e } else { e+TAU };
            last = s.poles[p];
        }
        if closed { angle = if (angle-TAU).abs() <= 1e-9 { TAU } else { return None } }
        (angle <= TAU).then(|| (Frame::new(centre,z,sub(a,centre)),r,angle))
    }
    /// The curve over `[a, b]` (within its domain, or a periodic curve's anywhere, `unrolled`)
    /// alone, exactly (`segment`): the same points at the same parameters, clamped there; a
    /// rational one's in homogeneous coordinates. Not periodic.
    pub fn segment(&self,[a,b]: [f64;2]) -> BSpline {
        let [lo,hi] = self.domain();
        if self.leaves([a,b]) { return self.unrolled([a,b]).segment([a,b]) }
        let (knots,h) = segment(&self.knots,&self.lifted(),self.degree,a.max(lo),b.min(hi));
        self.dropped(knots,h)
    }
    /// Its poles as rows of one homogeneous point, `(w x, w y, w z, w)` (`w` 1 unless rational):
    /// what `insert` and `segment` combine.
    fn lifted(&self) -> Vec<Vec<[f64;4]>> {
        let w = |i: usize| self.weights.as_ref().map_or(1.,|w| w[i]);
        self.poles.iter().enumerate().map(|(i,q)| { let w = w(i); vec![[w*q[0],w*q[1],w*q[2],w]] }).collect()
    }
    /// A curve of its degree and kind from `knots` and `lifted` rows.
    fn dropped(&self,knots: Vec<f64>,h: Vec<Vec<[f64;4]>>) -> BSpline {
        let poles = h.iter().map(|r| [r[0][0]/r[0][3],r[0][1]/r[0][3],r[0][2]/r[0][3]]).collect();
        let weights = self.weights.is_some().then(|| h.iter().map(|r| r[0][3]).collect());
        BSpline::of(self.degree,knots,poles,weights,false)
    }
    /// The distinct knots strictly inside `[a, b]`, where the curve's third derivative may jump: a
    /// periodic curve's, its seam among them, round every turn the stretch reaches.
    pub fn breaks(&self,[a,b]: [f64;2]) -> Vec<f64> {
        if self.periodic { return self.unrolled([a,b]).breaks([a,b]) }
        let mut out: Vec<f64> = self.knots.iter().copied().filter(|&k| k > a && k < b).collect();
        out.dedup();
        out
    }
    fn span(&self,t: f64) -> usize { span(self.degree,&self.knots,self.poles.len(),t) }
    /// `C`, `C'`, `C''` at `t` (clamped into the domain, or taken round it, `wrapped`).
    pub fn d2(&self,t: f64) -> (V,V,V) { let [x,d,dd] = self.ders(t,2); (x,d,dd) }
    /// `C`, `C'` at `t` (clamped into the domain, or taken round it): `d2`'s, its second derivative
    /// not read.
    pub fn d1(&self,t: f64) -> (V,V) { let [x,d,_] = self.ders(t,1); (x,d) }
    /// `C` and its derivatives up to order `n` (at most 2; zero past it) at `t`, read on the domain
    /// (`wrapped`).
    fn ders(&self,t: f64,n: usize) -> [V;3] {
        ders_of(self.degree,&self.knots,self.poles.len(),self.weights.as_deref(),self.wrapped(t),n,|i| self.poles[i])
    }
    pub fn point(&self,t: f64) -> V { self.ders(t,0)[0] }
    /// The curve's point at `t` in homogeneous coordinates (read on the domain, `wrapped`):
    /// `(Σ N w P, Σ N w)`, every weight one for a curve not rational. Polynomial in `t` over each
    /// knot span, of the curve's degree, where the point itself is a quotient (`query`'s meridians
    /// read it so).
    pub(crate) fn homogeneous(&self,t: f64) -> (V,f64) {
        let p = self.degree;
        with_basis(p,&self.knots,self.poles.len(),self.wrapped(t),0,|s,ders| {
            let (mut out,mut w) = ([0.;3],0.);
            for (j,&n) in ders[0].iter().enumerate().take(p+1) {
                let k = s-p+j;
                let wk = self.weights.as_ref().map_or(1.,|w| w[k]);
                for c in 0..3 { out[c] += n*wk*self.poles[k][c] }
                w += n*wk;
            }
            (out,w)
        })
    }
    /// **The heights of the curve's points over the plane through `o` square to `n`**, weighed
    /// (`Heights`): `Σ N_i w_i n · (P_i − o)`, a scalar B-spline nought exactly where the curve's
    /// point is on the plane (its weight is positive), its value and rate enclosed in intervals.
    pub(crate) fn heights(&self,n: V,o: V) -> Heights<'_> {
        let h = crate::util::space::dot(n,o);
        let c: Vec<f64> = self.poles.iter().enumerate()
            .map(|(i,q)| self.weights.as_ref().map_or(1.,|w| w[i])*(crate::util::space::dot(n,*q)-h)).collect();
        Heights {degree:self.degree,knots:&self.knots,c}
    }
    /// The length of the control polygon, a bound on the curve's (a rational one's too: its de
    /// Casteljau steps cut corners).
    pub(crate) fn hull_length(&self) -> f64 { self.poles.windows(2).map(|w| crate::util::space::distance(w[0],w[1])).sum() }
    /// The poles whose basis reaches `[a, b]` (clamped into the domain): their hull holds the curve
    /// there.
    pub(crate) fn poles_over(&self,[a,b]: [f64;2]) -> &[V] {
        // (a periodic curve's stretch moved back onto its domain, and across its seam every pole)
        if let Some(([a,b],_)) = self.on_domain([a,b]).filter(|_| self.leaves([a,b])) {
            return if self.leaves([a,b]) { &self.poles } else { self.poles_over([a,b]) }
        }
        &self.poles[self.span(a.min(b))-self.degree..=self.span(a.max(b))]
    }
    /// The parameter of the curve's point nearest `p`: the nearest of samples across every knot
    /// span, then Newton on (C − p)·C'. A span lies in its poles' hull, so the distance to their
    /// box bounds its samples' from below: spans are read nearest box first, and none past the
    /// nearest sample found, which finds the sample the whole walk would (the earlier of two as
    /// near). A span's samples are read off its Bézier form, by de Casteljau's steps.
    pub(crate) fn nearest(&self,p: V) -> f64 {
        if self.degree < 4 { self.nearest_in::<4>(p) } else { self.nearest_in::<W>(p) }
    }
    /// **The foot of `p` on `b`, its spans read off their index** (`SpanIndex`): the same foot
    /// `nearest` finds, each span's samples evaluated once for the curve, not again at every point;
    /// where it has many spans, found through their tree rather than boxing every span at every
    /// point.
    pub(crate) fn nearest_indexed(b: &std::sync::Arc<BSpline>,p: V) -> f64 {
        if b.degree >= 4 || b.weights.is_some() { return b.nearest(p) }
        let index = span_index(b);
        let gap = |x: crate::util::bvh::Bounds<3>| gap_to(x,p)*(1.-1e-12);
        let read = |i: usize,best: &mut (f64,f64)| b.read_samples(index.spans[i],&index.samples[i],p,best);
        let Some(tree) = &index.tree else {
            return b.walked(p,index.boxes.iter().enumerate().map(|(i,&x)| (gap(x),i)).collect(),&read)
        };
        let found = std::cell::Cell::new((f64::INFINITY,b.domain()[0]));
        tree.query_nearest(gap,|| found.get().0,|i| { let mut x = found.get(); read(i,&mut x); found.set(x) });
        b.settled(p,found.get().1)
    }
    /// **How far `p` is from the nearest of `b`'s spans' boxes**, where its spans are indexed
    /// (`nearest_indexed`): no point of the curve is nearer — a bound far tighter than its whole
    /// box for a long curve, which a point beside its middle is within.
    pub(crate) fn gap_indexed(b: &std::sync::Arc<BSpline>,p: V) -> Option<f64> {
        if b.degree >= 4 || b.weights.is_some() { return None }
        let index = span_index(b);
        let tree = index.tree.as_ref()?;
        let best = std::cell::Cell::new(f64::INFINITY);
        tree.query_nearest(|x| gap_to(x,p),|| best.get(),|s| best.set(best.get().min(gap_to(index.boxes[s],p))));
        Some(best.get())
    }
    /// Span `s`'s `SAMPLES` samples, evenly across it: its Bézier form's points, by de Casteljau's
    /// steps.
    fn samples<const M: usize>(&self,s: usize) -> [V;SAMPLES] {
        let bezier = self.bezier::<M>(s);
        std::array::from_fn(|j| casteljau::<M>(&bezier[..=self.degree],j as f64/(SAMPLES-1) as f64))
    }
    /// Span `s`'s samples `at` read against `best`, the nearer kept (the earlier on a tie).
    fn read_samples(&self,s: usize,at: &[V;SAMPLES],p: V,best: &mut (f64,f64)) {
        let (w0,w1) = (self.knots[s],self.knots[s+1]);
        for (j,&x) in at.iter().enumerate() {
            let f = j as f64/(SAMPLES-1) as f64;
            let t = w0+(w1-w0)*f;
            let d = crate::util::space::distance(x,p);
            if d < best.0 || (d == best.0 && t < best.1) { *best = (d,t); }
        }
    }
    /// `nearest`, a span's Bézier poles in a table of `M` (more than the degree).
    fn nearest_in<const M: usize>(&self,p: V) -> f64 {
        let spans = (self.degree..self.poles.len()).filter(|&s| self.knots[s] < self.knots[s+1])
            .map(|s| (gap_to(self.span_box(s),p)*(1.-1e-12),s)).collect();
        self.walked(p,spans,&|s,best| self.read_samples(s,&self.samples::<M>(s),p,best))
    }
    /// **`nearest`'s walk**: `spans`, each with the least distance from `p` its box allows, read by
    /// `read` nearest box first (the earlier on a tie) and none past the nearest sample found,
    /// which alone decide it; that sample refined.
    fn walked(&self,p: V,mut spans: Vec<(f64,usize)>,read: &dyn Fn(usize,&mut (f64,f64))) -> f64 {
        spans.sort_by(|x,y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut best = (f64::INFINITY,self.domain()[0]);
        for (bound,s) in spans {
            if bound > best.0 { break }
            read(s,&mut best);
        }
        self.settled(p,best.1)
    }
    /// Its spans' parameters, each with its poles' box.
    pub(crate) fn spans_boxed(&self) -> Vec<([f64;2],crate::util::bvh::Bounds<3>)> {
        (self.degree..self.poles.len()).filter(|&s| self.knots[s] < self.knots[s+1])
            .map(|s| ([self.knots[s],self.knots[s+1]],self.span_box(s))).collect()
    }
    /// Span `s`'s poles' box: the span lies within it.
    fn span_box(&self,s: usize) -> crate::util::bvh::Bounds<3> {
        let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        for q in &self.poles[s-self.degree..=s] { for k in 0..3 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); } }
        crate::util::bvh::Bounds {lo,hi}
    }
    /// The foot refined from the nearest sample `t`, a closed spline's read from both ends.
    fn settled(&self,p: V,t: f64) -> f64 {
        let [a,z] = self.domain();
        let t = self.beside_corners(p,t,self.refined(p,t));
        // (a closed spline, its foot held at one end by the search's clamp, read again from the other
        // end, the nearer kept: a point of a closed spline's extrusion just short of its seam, seeded
        // at the seam's first end, read a foot 0.07 off, #880 Q1b S6. **Closed is its ends meeting,
        // however it passes its seam**: a loop marched round and interpolated through its points
        // ends where it began, its slopes there no one's — held to a seam passed smoothly, a seed
        // 2e-4 short of the end of two rods' loop was read 2e-4 off it at its start, taken for a
        // branch no march had found, and traced again over the loop)
        if t == a || t == z {
            use crate::util::space::{distance,norm};
            let (pa,pz) = (self.point(a),self.point(z));
            if distance(pa,pz) <= 1e-12*(1.+norm(pa)) {
                let other = self.refined(p,if t == a { z } else { a });
                if distance(self.point(other),p) < distance(if t == a { pa } else { pz },p) { return other }
            }
        }
        t
    }
    /// **The foot beside a corner of the curve is sought down each arm of it** (#1280): `t` the
    /// nearest sample to `p` and `found` the foot refined from it, where a knot the curve turns
    /// at (one repeated as many times over as its degree) stands within a sample of `t`. The
    /// refinement leaves such a knot by the one arm its rates are read on, and the foot may be on the
    /// other or the corner itself: a point 4e-4 off a vee's left arm, a hundredth from its tip, had
    /// its foot read on the right one, 0.016 away, and of the two places the vee crosses a plane
    /// there one was never found.
    fn beside_corners(&self,p: V,t: f64,found: f64) -> f64 {
        use crate::util::space::{cross,distance,dot,norm};
        let s = self.span(self.wrapped(t));
        let step = (self.knots[s+1]-self.knots[s])/(SAMPLES-1) as f64;
        let deg = self.degree;
        let corner = |k: usize| { let c = self.knots[k];
            // (the knots of one value about the `k`th, a run of `degree` of them)
            let run = 1+self.knots[..k].iter().rev().take_while(|&&x| x == c).count()+self.knots[k+1..].iter().take_while(|&&x| x == c).count();
            // (and the curve turns there: one drawn through it smoothly, its knots repeated all the
            // same, has its foot found as anywhere else)
            run >= deg && c > self.knots[deg] && c < self.knots[self.poles.len()] && {
                let [l,r] = [c-1e-6*step,c+1e-6*step].map(|x| self.d1(x).1);
                norm(cross(l,r)) > TURNS*norm(l)*norm(r) || dot(l,r) < 0.
            } };
        let mut best = (distance(self.point(found),p),found);
        for k in [s,s+1] {
            let c = self.knots[k];
            if (t-c).abs() > step*(1.+1e-9) || !corner(k) { continue }
            for from in [c-1e-3*step,c,c+1e-3*step] {
                let x = if from == c { c } else { self.refined(p,from) };
                let d = distance(self.point(x),p);
                // (a hair's difference is rounding's, and the first found is kept)
                if d < best.0*(1.-part::PART) { best = (d,x) }
            }
        }
        best.1
    }
    /// The foot of `p` on the curve found by Newton on (C − p)·C' from `t` alone (a local search:
    /// the nearest where `t` is nearest it; a periodic curve's stepping round its seam). **Where Newton's curvature `|C'|² + (C − p)·C''` is no
    /// longer positive, the step is Gauss–Newton's (`|C'|²` alone), which still descends** (#1013):
    /// a curve that barely moves with its parameter and bends hard there — a sheet's iso line beside
    /// the fold of its net, `x = s²` — has it negative a step from its end, where the search was left
    /// standing, the foot of a point inside the curve read at the end, 3e-3 off.
    pub(crate) fn refined(&self,p: V,t: f64) -> f64 {
        let width = self.width();
        let mut t = self.wrapped(t);
        for _ in 0..20 {
            let (x,d,dd) = self.d2(t);
            let e = crate::util::space::sub(x,p);
            let g = crate::util::space::dot(e,d);
            let speed = crate::util::space::dot(d,d);
            let h = speed+crate::util::space::dot(e,dd);
            let h = if h > 0. { h } else { speed };
            if !(h > 0.) { break }
            let next = self.wrapped(t-g/h);
            if (next-t).abs() <= 1e-15*width { t = next; break }
            t = next;
        }
        t
    }
    /// Span `s`'s Bézier poles (`degree + 1` of them, in homogeneous coordinates: each weighed by
    /// its weight, the weight last), each the curve's blossom at the span's ends taken so many
    /// times each (de Boor's steps with an argument a step).
    fn bezier<const M: usize>(&self,s: usize) -> [[f64;4];M] {
        let deg = self.degree;
        let (lo,hi) = (self.knots[s],self.knots[s+1]);
        let lift = |j: usize| -> [f64;4] {
            let (q,w) = (self.poles[j],self.weights.as_ref().map_or(1.,|w| w[j]));
            [q[0]*w,q[1]*w,q[2]*w,w]
        };
        let mut out = [[0.;4];M];
        for (i,o) in out.iter_mut().enumerate().take(deg+1) {
            let mut d = [[0.;4];M];
            for (j,e) in d.iter_mut().enumerate().take(deg+1) { *e = lift(s-deg+j); }
            for r in 1..=deg {
                let x = if r <= deg-i { lo } else { hi };
                for j in (r..=deg).rev() {
                    let (k0,k1) = (self.knots[s+j-deg],self.knots[s+1+j-r]);
                    let alpha = (x-k0)/(k1-k0);
                    for c in 0..4 { d[j][c] = (1.-alpha)*d[j-1][c]+alpha*d[j][c]; }
                }
            }
            *o = d[deg];
        }
        out
    }
}

/// The knot span holding `t`, for `count` poles of `degree`.
pub(crate) fn span(degree: usize,knots: &[f64],count: usize,t: f64) -> usize {
    let (p,n) = (degree,count);
    if t >= knots[n] { return n-1 }
    if t <= knots[p] { return p }
    let (mut lo,mut hi) = (p,n);
    while hi-lo > 1 { let mid = (lo+hi)/2; if t < knots[mid] { hi = mid } else { lo = mid } }
    lo
}

/// `f` of the span holding `t`, and there the `degree + 1` basis functions and their derivatives
/// up to order `n` (at most 2) — Piegl and Tiller's A2.3, on the stack: a cubic's or less in a
/// table of four, a degree under `SMALL` in a table that size, a higher one (OCCT approximates up
/// to 25) in one of `W`; a clamped cubic of four poles in its Bernstein basis, with no table.
#[inline]
pub(crate) fn with_basis<R>(p: usize,u: &[f64],count: usize,t: f64,n: usize,f: impl FnOnce(usize,&[&[f64];3]) -> R) -> R {
    // A clamped cubic with four poles is a Bezier segment. Its basis and first two
    // derivatives are Bernstein polynomials; no recurrence table is needed. Check the
    // clamping too: four poles alone do not imply a Bernstein basis on an unclamped vector.
    if p == 3 && count == 4 && u[0] == u[3] && u[4] == u[7] {
        let h = u[4]-u[3];
        let (a,b) = ((t-u[3])/h,(u[4]-t)/h);
        let (aa,bb) = (a*a,b*b);
        let mut d = [[b*bb,3.*a*bb,3.*aa*b,a*aa],[0.;4],[0.;4]];
        if n > 0 {
            let r = 3./h;
            d[1] = [-r*bb,r*b*(b-2.*a),r*a*(2.*b-a),r*aa];
        }
        if n > 1 {
            let r = 6./h/h;
            d[2] = [r*b,r*(a-2.*b),r*(b-2.*a),r*a];
        }
        return f(3,&[&d[0],&d[1],&d[2]])
    }
    fn tabled<const M: usize,R>(p: usize,u: &[f64],count: usize,t: f64,n: usize,f: impl FnOnce(usize,&[&[f64];3]) -> R) -> R {
        let (s,d) = large_basis::<M>(p,u,count,t,n);
        f(s,&[&d[0],&d[1],&d[2]])
    }
    if p < 4 {
        let (s,d) = small_basis(p,u,count,t,n);
        f(s,&[&d[0],&d[1],&d[2]])
    } else if p < SMALL { tabled::<SMALL,R>(p,u,count,t,n,f) } else { tabled::<W,R>(p,u,count,t,n,f) }
}

/// **The `j`-th Bézier control point of a polynomial piece restricted to `[t0, t1]`**: the piece
/// over knot span `k` of the spline of degree `deg` on `knots` whose `deg + 1` poles reaching it
/// are `poles`, its blossom at `t0` taken `deg − j` times and `t1` `j` times, by de Boor's steps
/// with those arguments — `[t0, t1]` the span itself (its Bézier points), any stretch within it,
/// or a point.
pub(crate) fn blossom(knots: &[f64],poles: &[V],k: usize,deg: usize,t: [f64;2],j: usize) -> V {
    fn tabled<const M: usize>(knots: &[f64],poles: &[V],k: usize,deg: usize,[t0,t1]: [f64;2],j: usize) -> V {
        let mut q = [[0.;3];M];
        q[..=deg].copy_from_slice(&poles[..=deg]);
        for r in 1..=deg {
            let arg = if r <= deg-j { t0 } else { t1 };
            for m in (r..=deg).rev() {
                let i = k-deg+m;
                let den = knots[i+deg+1-r]-knots[i];
                let alpha = if den > 0. { (arg-knots[i])/den } else { 0. };
                q[m] = std::array::from_fn(|c| (1.-alpha)*q[m-1][c]+alpha*q[m][c]);
            }
        }
        q[deg]
    }
    if deg < 4 { tabled::<4>(knots,poles,k,deg,t,j) } else if deg < SMALL { tabled::<SMALL>(knots,poles,k,deg,t,j) } else { tabled::<W>(knots,poles,k,deg,t,j) }
}

/// **De Boor's ratios for `blossoms`**, of a span and a stretch of it alone: at each step `r`, for
/// each point `m`, `1 − α` and `α` at the stretch's either end — read once for however many rows
/// of poles are blossomed over them (a tensor patch's every row, its weights' and its difference
/// nets'), where each row divided for its own.
pub(crate) struct Ratios<const M: usize> { deg: usize,at: [[[[f64;2];M];M];2] }

impl<const M: usize> Ratios<M> {
    /// The ratios over `t` in knot span `k` of the spline of degree `deg < M` on `knots`.
    #[inline]
    pub(crate) fn new(knots: &[f64],k: usize,deg: usize,t: [f64;2]) -> Ratios<M> {
        let mut at = [[[[0.;2];M];M];2];
        for r in 1..=deg {
            for m in r..=deg {
                let i = k-deg+m;
                let den = knots[i+deg+1-r]-knots[i];
                for e in 0..2 {
                    let alpha = if den > 0. { (t[e]-knots[i])/den } else { 0. };
                    at[e][r][m] = [1.-alpha,alpha];
                }
            }
        }
        Ratios {deg,at}
    }

    /// The ratios of its rate's spline over the same stretch — a degree less, on the knots but the
    /// first: a step on of these for a point on, each read off the same two knots.
    #[inline]
    pub(crate) fn rate(&self) -> Ratios<M> {
        let mut at = [[[[0.;2];M];M];2];
        for e in 0..2 { for r in 1..self.deg { for m in r..self.deg { at[e][r][m] = self.at[e][r+1][m+1]; } } }
        Ratios {deg:self.deg-1,at}
    }

    /// **`blossom` of every `j` below `out.len()`, into `out[j]`**, of the poles `poles` (each of
    /// `L` coordinates: a point, or a point and its weight): the points share their first steps,
    /// `deg − j` of them at `t0`, so those are taken once, as a triangle, and each point's steps at
    /// `t1` taken from its row of it — each the very steps `blossom` takes, to the bit, and a
    /// piece's Bézier points read in about half of their one-by-one work (a third, of a high degree).
    #[inline]
    pub(crate) fn blossoms<const L: usize>(&self,poles: &[[f64;L]],out: &mut [[f64;L]]) {
        // (the common degrees given to the compiler as loops of a fixed length)
        match self.deg {
            1 => self.stepped(1,poles,out),
            2 => self.stepped(2,poles,out),
            3 => self.stepped(3,poles,out),
            deg => self.stepped(deg,poles,out),
        }
    }

    #[inline(always)]
    fn stepped<const L: usize>(&self,deg: usize,poles: &[[f64;L]],out: &mut [[f64;L]]) {
        assert!(deg < M && poles.len() > deg && out.len() <= deg+1);
        // de Boor's step `r` at the stretch's end `e`, in place, as `blossom` takes it
        let step = |q: &mut [[f64;L];M],r: usize,e: usize| for m in (r..=deg).rev() {
            let [b,a] = self.at[e][r][m];
            let (x,y) = (q[m-1],q[m]);
            for c in 0..L { q[m][c] = b*x[c]+a*y[c]; }
        };
        // row `r`: the points after `r` steps at `t0`
        let mut rows = [[[0.;L];M];M];
        rows[0][..=deg].copy_from_slice(&poles[..=deg]);
        for r in 1..=deg { rows[r] = rows[r-1]; step(&mut rows[r],r,0); }
        for (j,o) in out.iter_mut().enumerate() {
            let mut q = rows[deg-j];
            for r in deg-j+1..=deg { step(&mut q,r,1); }
            *o = q[deg];
        }
    }
}

/// **`blossom` of every `j` below `out.len()`, into `out[j]`** (`Ratios::blossoms`), of one row of
/// poles.
pub(crate) fn blossoms(knots: &[f64],poles: &[V],k: usize,deg: usize,t: [f64;2],out: &mut [V]) {
    if deg < 4 { Ratios::<4>::new(knots,k,deg,t).blossoms(poles,out) }
    else if deg < SMALL { Ratios::<SMALL>::new(knots,k,deg,t).blossoms(poles,out) }
    else { Ratios::<W>::new(knots,k,deg,t).blossoms(poles,out) }
}

/// **`blossom`'s weights**: the `deg + 1` numbers its point is of the poles reaching span `k` —
/// the blossom is linear in them, so these are de Boor's same steps over the poles `e_0 … e_deg` —
/// for a piece's every Bézier point read off many rows of poles over the one span.
pub(crate) fn blossom_weights(knots: &[f64],k: usize,deg: usize,[t0,t1]: [f64;2],j: usize) -> Vec<f64> {
    let mut q: Vec<Vec<f64>> = (0..=deg).map(|m| (0..=deg).map(|c| if c == m { 1. } else { 0. }).collect()).collect();
    for r in 1..=deg {
        let arg = if r <= deg-j { t0 } else { t1 };
        for m in (r..=deg).rev() {
            let i = k-deg+m;
            let den = knots[i+deg+1-r]-knots[i];
            let alpha = if den > 0. { (arg-knots[i])/den } else { 0. };
            q[m] = (0..=deg).map(|c| (1.-alpha)*q[m-1][c]+alpha*q[m][c]).collect();
        }
    }
    q.swap_remove(deg)
}

/// A Bézier curve's point at `f`, its poles in homogeneous coordinates: de Casteljau's steps.
fn casteljau<const M: usize>(poles: &[[f64;4]],f: f64) -> V {
    let mut d = [[0.;4];M];
    d[..poles.len()].copy_from_slice(poles);
    for r in 1..poles.len() {
        for j in 0..poles.len()-r {
            for c in 0..4 { d[j][c] = (1.-f)*d[j][c]+f*d[j+1][c]; }
        }
    }
    [d[0][0]/d[0][3],d[0][1]/d[0][3],d[0][2]/d[0][3]]
}

// Give the compiler fixed triangular loops for the common degrees,
// without specializing the caller's tensor contraction for every pair.
fn small_basis(p: usize,u: &[f64],count: usize,t: f64,n: usize) -> (usize,[[f64;4];3]) {
    match p {
        1 => basis_ders_in(1,u,count,t,n),
        2 => basis_ders_in(2,u,count,t,n),
        3 => basis_ders_in(3,u,count,t,n),
        _ => basis_ders_in(0,u,count,t,n),
    }
}

// Keep the generic high-degree table out of the many with_basis closures.
#[inline(never)]
fn large_basis<const M: usize>(p: usize,u: &[f64],count: usize,t: f64,n: usize) -> (usize,[[f64;M];3]) {
    basis_ders_in(p,u,count,t,n)
}

#[inline(always)]
fn basis_ders_in<const M: usize>(p: usize,u: &[f64],count: usize,t: f64,n: usize) -> (usize,[[f64;M];3]) {
    let s = span(p,u,count,t);
    let mut ndu = [[0.;M];M];
    let (mut left,mut right) = ([0.;M],[0.;M]);
    ndu[0][0] = 1.;
    for j in 1..=p {
        left[j] = t-u[s+1-j];
        right[j] = u[s+j]-t;
        let mut saved = 0.;
        for r in 0..j {
            ndu[j][r] = right[r+1]+left[j-r];
            let temp = ndu[r][j-1]/ndu[j][r];
            ndu[r][j] = saved+right[r+1]*temp;
            saved = left[j-r]*temp;
        }
        ndu[j][j] = saved;
    }
    let mut ders = [[0.;M];3];
    for r in 0..=p {
        ders[0][r] = ndu[r][p];
        if n == 0 || p == 0 { continue }
        // Only two entries survive the first difference in A2.3.
        // They share one lower basis entry on the next difference.
        // Keep the divisions and accumulation order (TraceJets.secondRow).
        let (mut l,mut h,mut d) = (0.,0.,0.);
        if r > 0 {
            l = 1./ndu[p][r-1];
            d = l*ndu[r-1][p-1];
        }
        if r < p {
            h = -1./ndu[p][r];
            d += h*ndu[r][p-1];
        }
        ders[1][r] = d*p as f64;
        if n < 2 || p < 2 { continue }
        let mut dd = 0.;
        if r >= 2 { dd = (l/ndu[p-1][r-2])*ndu[r-2][p-2]; }
        if r > 0 && r < p { dd += ((h-l)/ndu[p-1][r-1])*ndu[r-1][p-2]; }
        if r < p-1 { dd += (-h/ndu[p-1][r])*ndu[r][p-2]; }
        ders[2][r] = dd*(p*(p-1)) as f64;
    }
    (s,ders)
}

/// `basis_ders_in` of two parameters at once, each on its own knots, of one degree `P` of three or
/// less, up to order `n`: every number the one-at-a-time table's, to the bit, the two side by side
/// in one register — a table's cost is its divisions, and two divide in the time of one.
#[inline(always)]
fn basis_pair<const P: usize>(u: [&[f64];2],count: [usize;2],t: [f64;2],n: usize) -> ([usize;2],[[[f64;4];3];2]) {
    type Two = [f64;2];
    #[inline(always)] fn plus(a: Two,b: Two) -> Two { [a[0]+b[0],a[1]+b[1]] }
    #[inline(always)] fn less(a: Two,b: Two) -> Two { [a[0]-b[0],a[1]-b[1]] }
    #[inline(always)] fn times(a: Two,b: Two) -> Two { [a[0]*b[0],a[1]*b[1]] }
    #[inline(always)] fn over(a: Two,b: Two) -> Two { [a[0]/b[0],a[1]/b[1]] }
    let s = [span(P,u[0],count[0],t[0]),span(P,u[1],count[1],t[1])];
    // (the `2 P` knots about each span)
    let near: [&[f64];2] = [&u[0][s[0]+1-P..=s[0]+P],&u[1][s[1]+1-P..=s[1]+P]];
    let knot = |i: usize| -> Two { [near[0][i],near[1][i]] };
    let (mut left,mut right) = ([[0.;2];4],[[0.;2];4]);
    // (`sum[j][r]` the table's differences, `ndu[r][j]` its functions)
    let (mut ndu,mut sum) = ([[[0.;2];4];4],[[[0.;2];4];4]);
    ndu[0][0] = [1.;2];
    for j in 1..=P {
        left[j] = less(t,knot(P-j));
        right[j] = less(knot(P-1+j),t);
        let mut saved = [0.;2];
        for r in 0..j {
            sum[j][r] = plus(right[r+1],left[j-r]);
            let temp = over(ndu[r][j-1],sum[j][r]);
            ndu[r][j] = plus(saved,times(right[r+1],temp));
            saved = times(left[j-r],temp);
        }
        ndu[j][j] = saved;
    }
    let mut ders = [[[0.;4];3];2];
    let mut put = |k: usize,r: usize,x: Two| { ders[0][k][r] = x[0]; ders[1][k][r] = x[1]; };
    for r in 0..=P { put(0,r,ndu[r][P]) }
    if n > 0 {
        let mut part = [[0.;2];4];
        for r in 0..P { part[r] = over([1.;2],sum[P][r]) }
        let less_than_none = |a: Two| [-a[0],-a[1]];
        for r in 0..=P {
            let mut d = [0.;2];
            if r > 0 { d = times(part[r-1],ndu[r-1][P-1]) }
            if r < P { d = plus(d,times(less_than_none(part[r]),ndu[r][P-1])) }
            put(1,r,times(d,[P as f64;2]));
        }
        if n > 1 && P > 1 {
            for r in 0..=P {
                let mut dd = [0.;2];
                if r >= 2 { dd = times(over(part[r-1],sum[P-1][r-2]),ndu[r-2][P-2]) }
                if r > 0 && r < P { dd = plus(dd,times(over(less(less_than_none(part[r]),part[r-1]),sum[P-1][r-1]),ndu[r-1][P-2])) }
                if r < P-1 { dd = plus(dd,times(over(part[r],sum[P-1][r]),ndu[r][P-2])) }
                put(2,r,times(dd,[(P*(P-1)) as f64;2]));
            }
        }
    }
    (s,ders)
}

/// `with_basis` of a sheet's two ways at once, `(u, v)` on `knots` of `count` poles each: read in one
/// table where both are of one degree of three or less and neither is the Bernstein basis
/// (`basis_pair`), else one after the other.
#[inline(always)]
fn with_bases<R>(p: [usize;2],knots: [&[f64];2],count: [usize;2],t: [f64;2],n: usize,f: impl FnOnce(usize,&[&[f64];3],usize,&[&[f64];3]) -> R) -> R {
    #[inline(never)]
    fn squares(u: [&[f64];2],count: [usize;2],t: [f64;2],n: usize) -> ([usize;2],[[[f64;4];3];2]) { basis_pair::<2>(u,count,t,n) }
    #[inline(never)]
    fn cubics(u: [&[f64];2],count: [usize;2],t: [f64;2],n: usize) -> ([usize;2],[[[f64;4];3];2]) { basis_pair::<3>(u,count,t,n) }
    if p[0] == p[1] && (p[0] == 2 || (p[0] == 3 && count[0] > 4 && count[1] > 4)) {
        let (s,[a,b]) = if p[0] == 3 { cubics(knots,count,t,n) } else { squares(knots,count,t,n) };
        return f(s[0],&[&a[0],&a[1],&a[2]],s[1],&[&b[0],&b[1],&b[2]])
    }
    with_basis(p[0],knots[0],count[0],t[0],n,|su,bu| with_basis(p[1],knots[1],count[1],t[1],n,|sv,bv| f(su,bu,sv,bv)))
}

/// Averaged knots for interpolation at `t` (Piegl and Tiller 9.8): clamped, each interior knot the
/// mean of the `degree` parameters it spans.
fn averaged(t: &[f64],degree: usize) -> Vec<f64> {
    let m = t.len();
    let mut u = vec![t[0];degree+1];
    for j in 1..m-degree { u.push(t[j..j+degree].iter().sum::<f64>()/degree as f64); }
    u.extend(std::iter::repeat_n(t[m-1],degree+1));
    u
}

/// The B-spline of `degree` (lowered to fit the count) through `pts` at the increasing parameters
/// `t` (global interpolation, one collocation solve per coordinate).
/// **Bounds on `|C′|` and `|C″|` of the polynomial B-spline of `degree` on `knots` and `poles`, over
/// its whole domain**: each derivative lies in its hodograph's hull, so within its longest pole.
pub fn derivative_bounds(degree: usize,knots: &[f64],poles: &[V]) -> [f64;2] {
    let mut poles = poles.to_vec();
    let mut out = [0.;2];
    for order in 0..2 {
        let d = degree.saturating_sub(order);
        poles = (0..poles.len().saturating_sub(1)).map(|i| {
            let dt = knots[i+degree+1]-knots[i+order+1];
            if dt > 0. { crate::util::space::scale(crate::util::space::sub(poles[i+1],poles[i]),d as f64/dt) } else { [0.;3] }
        }).collect();
        out[order] = poles.iter().map(|&q| crate::util::space::norm(q)).fold(0.,f64::max);
    }
    out
}

pub fn interpolate(pts: &[V],t: &[f64],degree: usize) -> Option<BSpline> {
    let m = pts.len();
    let degree = degree.min(m.checked_sub(1)?);
    if degree == 0 || t.len() != m || t.windows(2).any(|w| !(w[1] > w[0])) { return None }
    collocated(BSpline::of(degree,averaged(t,degree),vec![[0.;3];m],None,false),pts,t)
}

/// The B-spline of `degree` on the clamped `knots` through `f` at their Greville abscissae,
/// each pole's mean of the `degree` knots past its first: a collocation always well posed
/// (Schoenberg–Whitney), so every curve of that degree on those knots, or on fewer of them, is
/// its own interpolant exactly. None where the knots are not clamped (each end `degree + 1` times
/// over, no inner knot more than `degree` times) or not in order.
pub(crate) fn interpolate_on(f: &dyn Fn(f64) -> V,degree: usize,knots: Vec<f64>) -> Option<BSpline> {
    let d = distinct(&knots);
    let clamped = d.len() >= 2 && d[0].1 == degree+1 && d[d.len()-1].1 == degree+1
        && d[1..d.len()-1].iter().all(|k| k.1 <= degree);
    if degree == 0 || degree > MAX_DEGREE || !clamped || knots.windows(2).any(|w| !(w[1] >= w[0])) {
        return None
    }
    let m = knots.len()-degree-1;
    let t: Vec<f64> = (0..m).map(|i| greville(&knots,degree,i)).collect();
    let pts: Vec<V> = t.iter().map(|&t| f(t)).collect();
    collocated(BSpline::of(degree,knots,vec![[0.;3];m],None,false),&pts,&t)
}

/// The Greville abscissa of pole `i` of a B-spline of `degree` on `knots`: the mean of the
/// `degree` knots past its first, where a spline whose poles are a linear function's values there
/// is that function.
pub(crate) fn greville(knots: &[f64],degree: usize,i: usize) -> f64 { knots[i+1..=i+degree].iter().sum::<f64>()/degree as f64 }

/// The poles of `s` (its degree and knots) through `pts` at the increasing parameters `t`: one
/// collocation solve per coordinate, in its band where it is long.
fn collocated(s: BSpline,pts: &[V],t: &[f64]) -> Option<BSpline> {
    let poles = Collocation::factor(&s,t)?.solve(&s,t,pts)?;
    Some(s.with_poles(poles))
}

/// A tensor interpolation has one collocation matrix per direction.
/// Factor each once, then solve all rows or columns independently.
pub(crate) fn interpolate_grid<F: Fn(usize,usize) -> V + Sync>(
    us: &[f64],vs: &[f64],degree: usize,point: F,
) -> Option<Net> {
    use crate::util::par::indices;
    let axis = |t: &[f64]| {
        let d = degree.min(t.len().checked_sub(1)?);
        if d == 0 || d > MAX_DEGREE || t.windows(2).any(|w| !(w[1] > w[0])) { return None }
        let s = BSpline::of(d,averaged(t,d),vec![[0.;3];t.len()],None,false);
        let lu = Collocation::factor(&s,t)?;
        Some((s,lu))
    };
    let ((u,lu),(v,lv)) = (axis(us)?,axis(vs)?);
    let rows: Vec<Vec<V>> = indices(vs.len(),|j| {
        let pts: Vec<_> = (0..us.len()).map(|i| point(i,j)).collect();
        if pts.iter().flatten().any(|x| !x.is_finite()) { return None }
        lu.solve(&u,us,&pts)
    }).into_iter().collect::<Option<_>>()?;
    let poles = indices(us.len(),|i| lv.solve(&v,vs,&rows.iter().map(|r| r[i]).collect::<Vec<_>>()))
        .into_iter().collect::<Option<_>>()?;
    Some(Net::of(u.degree,v.degree,u.knots,v.knots,poles,None))
}

/// The arc of radius `r` about `f.o` in its `xy` plane from angle `a0` to `a1` (counter-clockwise
/// about `f.z`, `a0 < a1`, at most a whole turn), exactly: quadratic and rational, one span per quarter turn or
/// less, each span's middle pole where its end tangents meet, weighted the cosine of half its turn
/// (Piegl and Tiller A7.1). Its parameter runs over `[a0, a1]`, meeting the angle at every knot.
pub fn arc(f: &Frame,r: f64,[a0,a1]: [f64;2]) -> BSpline {
    use crate::util::fmath::Det;
    let (turn,n,d) = arc_spans([a0,a1]);
    let w = (d/2.).dcos();
    let at = |a: f64,rr: f64| -> V { let (s,c) = a.dsin_cos(); std::array::from_fn(|k| f.o[k]+rr*(c*f.x[k]+s*f.y[k])) };
    let (mut poles,mut weights,mut knots) = (vec![at(a0,r)],vec![1.],vec![a0;3]);
    for k in 0..n {
        let end = if k+1 == n { a0+turn } else { a0+(k+1) as f64*d };
        poles.push(at(a0+(k as f64+0.5)*d,r/w));
        poles.push(at(end,r));
        weights.extend([w,1.]);
        knots.extend(std::iter::repeat_n(end,if k+1 == n { 3 } else { 2 }));
    }
    BSpline::of(2,knots,poles,Some(weights),false)
}

/// An ellipse's rational arc over the angles `span`: the unit circle's (`arc`) stretched by its
/// semi-axes `a` and `b` and placed in its frame `g`.
pub fn ellipse_arc(g: &Frame,a: f64,b: f64,span: [f64;2]) -> BSpline {
    let unit = arc(&Frame::WORLD,1.,span);
    let poles = unit.poles.iter().map(|p| g.at([a*p[0],b*p[1],0.])).collect();
    unit.with_poles(poles)
}

/// The turn `arc` makes over `[a0, a1]` (at most a whole one), its spans (a quarter turn each or
/// fewer) and the turn of each.
fn arc_spans([a0,a1]: [f64;2]) -> (f64,usize,f64) {
    let turn = (a1-a0).clamp(0.,std::f64::consts::TAU);
    let n = ((turn/std::f64::consts::FRAC_PI_2-1e-12).ceil() as usize).max(1);
    (turn,n,turn/n as f64)
}

/// Where the angle `a` falls on `arc`'s parameter over `[a0, a1]`, and the parameter's rate per
/// unit of angle there, in closed form: within a span of turn `d` from the knot at `α`, a rational
/// quadratic weighted `cos(d/2)` reaches the angle `α + θ` at the fraction `τ` of its span where
/// `τ / (1 − τ) = sin(θ/2) / sin((d − θ)/2)`, whose rate is `sin(d/2) / (2 (sin(θ/2) + sin((d − θ)/2))²)`.
/// `a` is held to `[a0, a1]`.
pub(crate) fn arc_parameter([a0,a1]: [f64;2],a: f64) -> (f64,f64) {
    use crate::util::fmath::Det;
    let (turn,n,d) = arc_spans([a0,a1]);
    let along = (a-a0).clamp(0.,turn);
    let k = ((along/d).floor() as usize).min(n-1);
    let theta = (along-k as f64*d).clamp(0.,d);
    let (p,q) = ((theta/2.).dsin(),((d-theta)/2.).dsin());
    (a0+d*(k as f64+p/(p+q)),d*(d/2.).dsin()/(2.*(p+q)*(p+q)))
}

/// Above this many points an interpolation is solved in its band: the dense factorisation below is
/// cubic in them, and a trace across a whole blank refined to thousands of points took minutes a
/// round. Below it the dense solve stands, so every curve and sheet fitted before is fitted alike.
const BANDED: usize = 200;

/// Factored interpolation matrix. Long systems use the band of width
/// 2p+1 without pivoting (total positivity). Keep each multiplier below
/// the diagonal for subsequent right hand sides. Short systems and
/// failed band factorizations use the original pivoted dense solve.
enum Collocation {
    Dense(Vec<f64>, Vec<usize>),
    Band(Vec<f64>, usize),
}

impl Collocation {
    fn factor(s: &BSpline, t: &[f64]) -> Option<Self> {
        if t.len() > BANDED {
            if let Some(lu) = Self::band(s, t) {
                return Some(lu);
            }
        }
        Self::dense(s, t)
    }

    fn dense(s: &BSpline, t: &[f64]) -> Option<Self> {
        let (m, degree) = (t.len(), s.degree);
        // the collocation matrix: each parameter's basis functions, in the columns of its span
        let mut n = vec![0.; m * m];
        for (k, &tk) in t.iter().enumerate() {
            let span = s.span(tk.clamp(t[0], t[m - 1]));
            let basis = s.basis(tk, span);
            for (j, &b) in basis.iter().enumerate().take(degree + 1) {
                n[k * m + span - degree + j] = b;
            }
        }
        let mut piv = Vec::with_capacity(m);
        if !crate::util::linalg::lu_factor(m, &mut n, &mut piv) {
            return None;
        }
        Some(Self::Dense(n, piv))
    }

    fn band(s: &BSpline, t: &[f64]) -> Option<Self> {
        let (m, p) = (t.len(), s.degree);
        let w = 2 * p + 1;
        // a[k][j-k+p]: row k's entry in column j
        let mut a = vec![0.; m * w];
        for (k, &tk) in t.iter().enumerate() {
            let span = s.span(tk.clamp(t[0], t[m - 1]));
            let basis = s.basis(tk, span);
            for (j, &b) in basis.iter().enumerate().take(p + 1) {
                let col = span - p + j;
                if col + p < k || col > k + p {
                    return None;
                }
                a[k * w + col + p - k] = b;
            }
        }
        for i in 0..m {
            let pivot = a[i * w + p];
            if !(pivot.abs() > 1e-300) {
                return None;
            }
            for r in i + 1..m.min(i + p + 1) {
                let f = a[r * w + i + p - r] / pivot;
                a[r * w + i + p - r] = f;
                if f == 0. {
                    continue;
                }
                for c in i + 1..m.min(i + p + 1) {
                    a[r * w + c + p - r] -= f * a[i * w + c + p - i];
                }
            }
        }
        Some(Self::Band(a, p))
    }

    fn solve(&self, s: &BSpline, t: &[f64], pts: &[V]) -> Option<Vec<V>> {
        let mut x = pts.to_vec();
        let m = x.len();
        match self {
            Self::Dense(n, piv) => {
                for c in 0..3 {
                    let mut col: Vec<_> = x.iter().map(|p| p[c]).collect();
                    crate::util::linalg::lu_apply(m, n, piv, &mut col);
                    for k in 0..m {
                        x[k][c] = col[k];
                    }
                }
            }
            Self::Band(a, p) => {
                let p = *p;
                let w = 2 * p + 1;
                for i in 0..m {
                    for r in i + 1..m.min(i + p + 1) {
                        let f = a[r * w + i + p - r];
                        if f != 0. {
                            for d in 0..3 {
                                x[r][d] -= f * x[i][d];
                            }
                        }
                    }
                }
                for i in (0..m).rev() {
                    for c in i + 1..m.min(i + p + 1) {
                        let v = a[i * w + c + p - i];
                        for d in 0..3 {
                            x[i][d] -= v * x[c][d];
                        }
                    }
                    for d in 0..3 {
                        x[i][d] /= a[i * w + p];
                    }
                }
            }
        }
        if x.iter().flatten().all(|v| v.is_finite()) {
            Some(x)
        } else if matches!(self, Self::Band(..)) {
            // Preserve the dense retry if a band solve overflows.
            Self::dense(s,t)?.solve(s,t,pts)
        } else {
            None
        }
    }
}

impl BSpline {
    /// The `degree + 1` basis functions not zero at `t`, in span `span` (Piegl and Tiller A2.2).
    fn basis(&self,t: f64,span: usize) -> [f64;W] {
        let p = self.degree;
        let u = &self.knots;
        let (mut n,mut left,mut right) = ([0.;W],[0.;W],[0.;W]);
        n[0] = 1.;
        for j in 1..=p {
            left[j] = t-u[span+1-j];
            right[j] = u[span+j]-t;
            let mut saved = 0.;
            for r in 0..j {
                let temp = n[r]/(right[r+1]+left[j-r]);
                n[r] = saved+right[r+1]*temp;
                saved = left[j-r]*temp;
            }
            n[j] = saved;
        }
        n
    }
}

pub fn distinct(knots: &[f64]) -> Vec<(f64,usize)> {
    let mut out: Vec<(f64,usize)> = Vec::new();
    for &k in knots { match out.last_mut() { Some((x,n)) if *x == k => *n += 1,_ => out.push((k,1)) } }
    out
}

/// Knot `t` put into a B-spline of degree `p` once (Boehm): the same curve, one more pole. Each pole
/// is a row of points (a net's column along the other parameter), combined alike; a rational one's
/// in homogeneous coordinates `(w x, w y, w z, w)`.
fn insert<const N: usize>(knots: &mut Vec<f64>,poles: &mut Vec<Vec<[f64;N]>>,p: usize,t: f64) {
    let n = poles.len();
    // the last span starting at or before t
    let k = knots[..n].iter().rposition(|&x| x <= t).unwrap_or(p).max(p);
    let mut out: Vec<Vec<[f64;N]>> = Vec::with_capacity(n+1);
    for i in 0..=n {
        if i+p <= k { out.push(poles[i].clone()) }
        else if i > k { out.push(poles[i-1].clone()) }
        else {
            let a = (t-knots[i])/(knots[i+p]-knots[i]);
            out.push(poles[i-1].iter().zip(&poles[i]).map(|(x,y)| std::array::from_fn(|c| (1.-a)*x[c]+a*y[c])).collect());
        }
    }
    knots.insert(k+1,t);
    *poles = out;
}

/// The stretch `[a, b]` of a B-spline of degree `p` along its first index, exactly: each end put in
/// until the curve passes through a pole there, and the poles and knots between kept, clamped.
fn segment<const N: usize>(knots: &[f64],poles: &[Vec<[f64;N]>],p: usize,a: f64,b: f64) -> (Vec<f64>,Vec<Vec<[f64;N]>>) {
    let (mut k,mut q) = (knots.to_vec(),poles.to_vec());
    // (a knot a rounding off an end is that end: put in beside it, the end would close a span of no
    // length, its poles one point and the curve's rate there none, where a foot searched from it
    // never leaves — a round's contact cut where its canal's strips join, 3e-17 off the knot there)
    let hair = part::ROUNDED*(k[k.len()-1]-k[0]).abs().max(a.abs()).max(b.abs());
    if b-a > 2.*hair { for x in &mut k { for t in [a,b] { if (*x-t).abs() <= hair { *x = t } } } }
    for t in [a,b] {
        while k.iter().filter(|&&x| x == t).count() < p { insert(&mut k,&mut q,p,t); }
    }
    // the first pole: the last copy of `a` less the degree
    let first = k.iter().rposition(|&x| x == a).unwrap()-p;
    let knots: Vec<f64> = std::iter::repeat_n(a,p+1).chain(k.iter().copied().filter(|&x| x > a && x < b)).chain(std::iter::repeat_n(b,p+1)).collect();
    let count = knots.len()-p-1;
    (knots,q[first..first+count].to_vec())
}

/// A clamped B-spline of degree `p` along its first index carried on past the end of its domain
/// (`high`, else its start) by `by`, exactly: its end span's polynomial continued, a Bézier piece
/// joined at the old end with that knot `p` times, so the curve over the old domain is unchanged.
fn extend<const N: usize>(knots: &[f64],poles: &[Vec<[f64;N]>],p: usize,high: bool,by: f64) -> (Vec<f64>,Vec<Vec<[f64;N]>>) {
    if !high {
        // the start is the end of the curve read backwards
        let back: Vec<f64> = knots.iter().rev().map(|k| -k).collect();
        let rows: Vec<Vec<[f64;N]>> = poles.iter().rev().cloned().collect();
        let (k,q) = extend(&back,&rows,p,true,by);
        return (k.iter().rev().map(|k| -k).collect(),q.into_iter().rev().collect())
    }
    let n = poles.len();
    let z = knots[n];
    let a = knots[..n].iter().copied().filter(|&k| k < z).fold(f64::NEG_INFINITY,f64::max);
    // the end span alone, a Bézier piece over [a, z]; de Casteljau at s > 1 gives the same polynomial's
    // piece over [a, z + by], and at the old end splitting that leaves the piece over [z, z + by]
    let (_,bezier) = segment(knots,poles,p,a,z);
    let lerp = |x: &Vec<[f64;N]>,y: &Vec<[f64;N]>,t: f64| -> Vec<[f64;N]> {
        x.iter().zip(y).map(|(x,y)| std::array::from_fn(|c| (1.-t)*x[c]+t*y[c])).collect()
    };
    let casteljau = |rows: &[Vec<[f64;N]>],t: f64| -> (Vec<Vec<[f64;N]>>,Vec<Vec<[f64;N]>>) {
        let (mut left,mut right,mut level) = (Vec::new(),Vec::new(),rows.to_vec());
        while !level.is_empty() {
            left.push(level[0].clone());
            right.push(level[level.len()-1].clone());
            level = level.windows(2).map(|w| lerp(&w[0],&w[1],t)).collect();
        }
        right.reverse();
        (left,right)
    };
    let (longer,_) = casteljau(&bezier,(z+by-a)/(z-a));
    let (_,beyond) = casteljau(&longer,(z-a)/(z+by-a));
    let mut k = knots[..knots.len()-1].to_vec();
    k.extend(std::iter::repeat_n(z+by,p+1));
    let mut q = poles.to_vec();
    q.extend(beyond.into_iter().skip(1));
    (k,q)
}

/// A clamped B-spline of degree `p` along its first index, its end span (`high`, else its first) longer
/// by `by`: `extend`'s curve with no knot at the old end, the poles reaching past it read off the end
/// span's polynomial, each its blossom at the pole's own knots.
fn lengthen<const N: usize>(knots: &[f64],poles: &[Vec<[f64;N]>],p: usize,high: bool,by: f64) -> (Vec<f64>,Vec<Vec<[f64;N]>>) {
    if !high {
        let back: Vec<f64> = knots.iter().rev().map(|k| -k).collect();
        let rows: Vec<Vec<[f64;N]>> = poles.iter().rev().cloned().collect();
        let (k,q) = lengthen(&back,&rows,p,true,by);
        return (k.iter().rev().map(|k| -k).collect(),q.into_iter().rev().collect())
    }
    let n = poles.len();
    let z = knots[n];
    let a = knots[..n].iter().copied().filter(|&k| k < z).fold(f64::NEG_INFINITY,f64::max);
    let (_,bezier) = segment(knots,poles,p,a,z);
    let mut k = knots.to_vec();
    k[n..].fill(z+by);
    let mut q = poles.to_vec();
    for (i,pole) in q.iter_mut().enumerate().skip(n-p) {
        let mut level = bezier.clone();
        for &t in &k[i+1..=i+p] {
            let t = (t-a)/(z-a);
            level = level.windows(2).map(|w| w[0].iter().zip(&w[1]).map(|(x,y)| std::array::from_fn(|c| (1.-t)*x[c]+t*y[c])).collect()).collect();
        }
        *pole = level.swap_remove(0);
    }
    (k,q)
}

/// A tensor-product B-spline surface: `poles[i][j]` the pole at `u` index `i` and `v` index `j`, and
/// for a rational one `weights[i][j]` its weight. After editing any field in place call
/// [`Net::forget`] before reading the net again, to discard derived indices and enclosures.
#[derive(Clone,Debug,PartialEq)]
pub struct Net {
    pub du: usize,pub dv: usize,pub uknots: Vec<f64>,pub vknots: Vec<f64>,pub poles: Vec<Vec<V>>,pub weights: Option<Vec<Vec<f64>>>,
    /// What is read once of it (`NetKept`), empty until asked: no part of what it is, and boxed
    /// so a net no one asks carries a pointer of it alone.
    kept: crate::util::kept::Kept<Box<NetKept>>,
}

/// **What is read once of a net and kept in it** (`util::kept`, #1082): its spans' index
/// (`NetIndex`), the tree of its poles, its size, coarse parameter tiles, recent wide enclosures,
/// the knots it may crease at and its run on.
#[derive(Clone,Debug,Default,PartialEq)]
pub(crate) struct NetKept {
    pub(crate) tiles: crate::util::kept::Kept<Option<Box<crate::enclose::tiles::Tile>>>,
    pub(crate) hulls: [crate::util::kept::Kept<Box<crate::enclose::Hulls>>;2],
    index: crate::util::kept::Kept<NetIndex>,
    /// What its spans are told convex by (`geom::told`).
    told: crate::util::kept::Kept<super::geom::told::Spans>,
    /// What its patches are read by, a foot proved nearest (`geom::proved`).
    proof: crate::util::kept::Kept<super::geom::proved::Tables>,
    poles: crate::util::kept::Kept<crate::util::bvh::Bvh<3>>,
    pub(crate) size: crate::util::kept::Kept<f64>,
    /// Its knots within the domain of multiplicity at least the degree, along `u` and `v`: where it
    /// may crease (`geom::creased`), read at each step of a foot's search.
    pub(crate) joints: [crate::util::kept::Kept<Vec<f64>>;2],
    /// Those of them its normal turns enough at for a meeting to turn a corner on (`creased::bends`).
    pub(crate) bends: [crate::util::kept::Kept<Vec<f64>>;2],
    /// It cut where it runs unseen by a rule's nodes, if it does (`props::cut_where_sharp`).
    pub(crate) cut: crate::util::kept::Kept<Option<std::sync::Arc<Net>>>,
    /// The points its edges' rows collapse to (`Net::collapsed`).
    collapsed: crate::util::kept::Kept<[[Option<V>;2];2]>,
    /// How far its rate along `u` and `v` turns (`Net::bend_bound`).
    bend_bounds: [crate::util::kept::Kept<f64>;2],
    /// The plane its poles last asked of lay in, by the bar (`Net::plane`).
    plane: crate::util::kept::Held<u64,Option<super::geom::Frame>,2>,
    /// It run on past each edge along its tangents, and round itself where it closes
    /// (`geom::run_on_kept`): the sheet a ball rolls on past its patch.
    pub(crate) run_on: crate::util::kept::Kept<Option<std::sync::Arc<Net>>>,
    /// The number a thread's last feet on it are kept by (`util::warm`).
    pub(crate) own: crate::util::warm::Own,
}

impl Net {
    /// **A B-spline sheet of its numbers**, unchecked (`Net::check`): its degrees along `u` and
    /// `v`, its knots each way, its grid of poles, and their weights where it is rational.
    pub fn of(du: usize,dv: usize,uknots: Vec<f64>,vknots: Vec<f64>,poles: Vec<Vec<V>>,weights: Option<Vec<Vec<f64>>>) -> Net {
        Net {du,dv,uknots,vknots,poles,weights,kept:crate::util::kept::Kept::new()}
    }
    /// `self`, its knots along `u` and `v` `uknots` and `vknots`.
    pub fn with_knots(self,uknots: Vec<f64>,vknots: Vec<f64>) -> Net { Net::of(self.du,self.dv,uknots,vknots,self.poles,self.weights) }
    /// `self`, its poles `poles`.
    pub fn with_poles(self,poles: Vec<Vec<V>>) -> Net { Net::of(self.du,self.dv,self.uknots,self.vknots,poles,self.weights) }
    /// `self`, its weights `weights`.
    pub fn with_weights(self,weights: Option<Vec<Vec<f64>>>) -> Net { Net::of(self.du,self.dv,self.uknots,self.vknots,self.poles,weights) }
    /// **The point each edge of its domain collapses to**, where it does (a pole: its ends and its
    /// middle one point): the edge at `u`'s and at `v`'s first and last parameter.
    pub(crate) fn collapsed(&self) -> &[[Option<V>;2];2] {
        self.kept().collapsed.get(|| {
            let d = self.domain();
            let same = |a: V,b: V| crate::util::space::distance(a,b) <= 1e-12*(1.+crate::util::space::norm(a));
            std::array::from_fn(|k| std::array::from_fn(|end| {
                let q = |y: f64| if k == 0 { self.point(d[0][end],y) } else { self.point(y,d[1][end]) };
                let [o0,o1] = d[1-k];
                let pole = q(o0);
                (same(pole,q(o1)) && same(pole,q(0.5*(o0+o1)))).then_some(pole)
            }))
        })
    }
    /// What is read once of it.
    pub(crate) fn kept(&self) -> &NetKept { self.kept.get(Box::default) }
    /// What its spans are told convex by (`geom::told`).
    pub(crate) fn told(&self) -> &super::geom::told::Spans {
        self.kept().told.get(|| super::geom::told::Spans::new(net_index(self).spans.len()))
    }
    /// What its patches are read by (`geom::proved`).
    pub(crate) fn proof(&self) -> &super::geom::proved::Tables { self.kept().proof.get(|| super::geom::proved::Tables::new(self.du,self.dv)) }
    /// **What was read of it forgotten**: what a change in place of its numbers calls, so nothing
    /// read of it before is read of it after (`util::kept`).
    pub fn forget(&mut self) { self.kept = crate::util::kept::Kept::new() }
}

/// One way of a net's basis at a parameter (`Net::basis`): the span holding it, and the basis
/// functions (`n[0]`) and their rates (`n[1]`) there, the first `degree + 1` of each.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Basis { span: usize,n: [[f64;SMALL];2] }

impl Net {
    /// Refused unless its degrees are from 1 to `MAX_DEGREE`, its net is a grid with more poles each
    /// way than its degree, its knots are non-decreasing and one more than both, and a rational
    /// one's weights are a grid alike, each finite and positive.
    pub fn check(&self) -> Result<(),KernelError> {
        let (nu,nv) = (self.poles.len(),self.poles.first().map_or(0,Vec::len));
        let knots = |k: &[f64],d: usize,n: usize| k.len() == n+d+1 && k.windows(2).all(|w| w[1] >= w[0]) && k[d] < k[n];
        if self.du == 0 || self.dv == 0 || self.du > MAX_DEGREE || self.dv > MAX_DEGREE || nu <= self.du || nv <= self.dv
            || self.poles.iter().any(|r| r.len() != nv) || !knots(&self.uknots,self.du,nu) || !knots(&self.vknots,self.dv,nv) {
            return Err(KernelError::failed("a B-spline surface whose net and knots do not agree"))
        }
        if let Some(w) = &self.weights {
            if w.len() != nu || w.iter().any(|r| !weighs(r,nv)) { return Err(KernelError::failed("a rational B-spline surface needs a finite positive weight for each pole")) }
        }
        Ok(())
    }
    pub fn is_rational(&self) -> bool { self.weights.is_some() }
    /// Where the surface is defined, in `u` and in `v`.
    pub fn domain(&self) -> [[f64;2];2] {
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        [[self.uknots[self.du],self.uknots[nu]],[self.vknots[self.dv],self.vknots[nv]]]
    }
    /// **Whether it closes on itself along `u`**: clamped along `u`, its first row of poles its
    /// last, point for point, and across each pair of them its tangent one way, to a thousandth of a
    /// radian as the STEP reader asks of a closed sheet (a crease there is no period) — a periodic
    /// curve swept (`BSpline::looped`), a closed sheet as a file writes it — so a foot read past
    /// either end of `u` stands on it a domain's width round.
    pub(crate) fn closes_u(&self) -> bool {
        use crate::util::space::{cross,norm,sub};
        let last = self.poles.len()-1;
        if last < 2 || !clamped(&self.uknots,self.du) || self.poles[0] != self.poles[last] { return false }
        if self.weights.as_ref().is_some_and(|w| w[0] != w[last]) { return false }
        // (a clamped net's tangent across its end runs from its end pole to the next: none where
        // they coincide, a pole's row)
        (0..self.poles[0].len()).all(|j| {
            let (a,z) = (sub(self.poles[1][j],self.poles[0][j]),sub(self.poles[last][j],self.poles[last-1][j]));
            let (la,lz) = (norm(a),norm(z));
            la == 0. || lz == 0. || norm(cross(a,z)) <= 1e-3*la*lz && crate::util::space::dot(a,z) > 0.
        })
    }
    /// `S`, `S_u`, `S_v` at `(u, v)`, clamped into the domain.
    pub fn d1(&self,u: f64,v: f64) -> (V,V,V) {
        let [[u0,u1],[v0,v1]] = self.domain();
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        with_bases([self.du,self.dv],[&self.uknots,&self.vknots],[nu,nv],[u.clamp(u0,u1),v.clamp(v0,v1)],1,
            |su,bu,sv,bv| self.d1_of(su,[bu[0],bu[1]],sv,[bv[0],bv[1]]))
    }
    /// **One way's basis at a parameter, kept to be read again** (`d1_by`): the span holding it and
    /// its basis functions and their rates there, the parameter clamped into the domain as `d1`
    /// clamps it — so `d1_by` of two of them is `d1`, to the bit. None for a degree past `SMALL`.
    /// A cell's rule reads each node across at every node along (`props`'s `Cells`), and the
    /// basis was most of a read.
    pub(crate) fn basis(&self,way: usize,t: f64) -> Option<Basis> {
        let (p,knots,count) = if way == 0 { (self.du,&self.uknots,self.poles.len()) } else { (self.dv,&self.vknots,self.poles[0].len()) };
        if p >= SMALL { return None }
        let t = t.clamp(knots[p],knots[count]);
        Some(with_basis(p,knots,count,t,1,|s,b| {
            let mut n = [[0.;SMALL];2];
            n[0][..=p].copy_from_slice(&b[0][..=p]);
            n[1][..=p].copy_from_slice(&b[1][..=p]);
            Basis {span:s,n}
        }))
    }
    /// `d1` read off the two ways' bases (`basis`).
    pub(crate) fn d1_by(&self,u: &Basis,v: &Basis) -> (V,V,V) {
        self.d1_of(u.span,[&u.n[0],&u.n[1]],v.span,[&v.n[0],&v.n[1]])
    }
    /// `point` read off the two ways' bases (`basis`).
    pub(crate) fn point_by(&self,u: &Basis,v: &Basis) -> V { self.point_of(u.span,&u.n[0],v.span,&v.n[0]) }
    /// `S_u` and `S_v` read off the two ways' bases of a polynomial net, `d1_by`'s to the bit, the
    /// point unread.
    pub(crate) fn rates_by(&self,u: &Basis,v: &Basis) -> (V,V) {
        debug_assert!(self.weights.is_none(),"a polynomial net's rates");
        let (su,sv,bu,bv) = (u.span,v.span,&u.n,&v.n);
        let mut out = [[0.;3];2];
        for i in 0..=self.du {
            let row = &self.poles[su-self.du+i];
            for j in 0..=self.dv {
                let q = row[sv-self.dv+j];
                let (nu_,nv_) = (bu[1][i]*bv[0][j],bu[0][i]*bv[1][j]);
                for c in 0..3 { out[0][c] += nu_*q[c]; out[1][c] += nv_*q[c]; }
            }
        }
        (out[0],out[1])
    }
    /// `d1` from the spans holding `(u, v)` and the bases there, each way's functions and rates.
    #[inline(always)]
    fn d1_of(&self,su: usize,bu: [&[f64];2],sv: usize,bv: [&[f64];2]) -> (V,V,V) {
        if let Some(w) = &self.weights {
            let (mut a,mut ws) = ([[0.;3];3],[0.;3]);
            for i in 0..=self.du {
                let (row,wrow) = (&self.poles[su-self.du+i],&w[su-self.du+i]);
                for j in 0..=self.dv {
                    let (q,wq) = (row[sv-self.dv+j],wrow[sv-self.dv+j]);
                    let n = [bu[0][i]*bv[0][j]*wq,bu[1][i]*bv[0][j]*wq,bu[0][i]*bv[1][j]*wq];
                    for k in 0..3 { for c in 0..3 { a[k][c] += n[k]*q[c]; } ws[k] += n[k]; }
                }
            }
            let s: V = std::array::from_fn(|c| a[0][c]/ws[0]);
            return (s,std::array::from_fn(|c| (a[1][c]-ws[1]*s[c])/ws[0]),
                std::array::from_fn(|c| (a[2][c]-ws[2]*s[c])/ws[0]))
        }
        let mut out = [[0.;3];3];
        let bv = bv.map(|b| &b[..=self.dv]);
        for i in 0..=self.du {
            let row = &self.poles[su-self.du+i][sv-self.dv..=sv];
            let [a0,a1] = [bu[0][i],bu[1][i]];
            for ((q,&b0),&b1) in row.iter().zip(bv[0]).zip(bv[1]) {
                let (n,nu_,nv_) = (a0*b0,a1*b0,a0*b1);
                for c in 0..3 { out[0][c] += n*q[c]; out[1][c] += nu_*q[c]; out[2][c] += nv_*q[c]; }
            }
        }
        (out[0],out[1],out[2])
    }
    /// `d1`'s point, to the bit, the rates unread.
    pub fn point(&self,u: f64,v: f64) -> V {
        let [[u0,u1],[v0,v1]] = self.domain();
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        with_bases([self.du,self.dv],[&self.uknots,&self.vknots],[nu,nv],[u.clamp(u0,u1),v.clamp(v0,v1)],0,
            |su,bu,sv,bv| self.point_of(su,bu[0],sv,bv[0]))
    }
    /// `point` from the spans holding `(u, v)` and the functions there: its sums in `d1_of`'s order.
    #[inline(always)]
    fn point_of(&self,su: usize,bu: &[f64],sv: usize,bv: &[f64]) -> V {
        let (bu,bv) = (&bu[..=self.du],&bv[..=self.dv]);
        let (mut a,mut ws) = ([0.;3],0.);
        for (i,&nu_) in bu.iter().enumerate() {
            let row = &self.poles[su-self.du+i][sv-self.dv..=sv];
            match &self.weights {
                Some(w) => for ((q,&wq),&nv_) in row.iter().zip(&w[su-self.du+i][sv-self.dv..=sv]).zip(bv) {
                    let n = nu_*nv_*wq;
                    for c in 0..3 { a[c] += n*q[c]; }
                    ws += n;
                },
                None => for (q,&nv_) in row.iter().zip(bv) {
                    let n = nu_*nv_;
                    for c in 0..3 { a[c] += n*q[c]; }
                },
            }
        }
        if self.weights.is_some() { a.map(|x| x/ws) } else { a }
    }
    /// The curve along `u` through the `j`th column of poles: the iso line at the `v` that column
    /// stands for where it is an end of a clamped net.
    pub fn column(&self,j: usize) -> BSpline {
        BSpline::of(self.du,self.uknots.clone(),self.poles.iter().map(|row| row[j]).collect(),self.weights.as_ref().map(|w| w.iter().map(|row| row[j]).collect()),false)
    }
    /// The curve along `v` through the `i`th row of poles: the iso line at the `u` that row stands
    /// for where it is an end of a clamped net.
    pub fn row(&self,i: usize) -> BSpline {
        BSpline::of(self.dv,self.vknots.clone(),self.poles[i].clone(),self.weights.as_ref().map(|w| w[i].clone()),false)
    }
    /// `S`, `S_u`, `S_v`, `S_uu`, `S_uv`, `S_vv` at `(u, v)`, clamped into the domain.
    pub fn d2(&self,u: f64,v: f64) -> [V;6] {
        let [[u0,u1],[v0,v1]] = self.domain();
        self.d2_continued(u.clamp(u0,u1),v.clamp(v0,v1))
    }
    /// `d2` read past the domain on the sheet's **continuation**: each end span's polynomial (its
    /// rational function, weighted) carried on beyond the knot it ends at, smooth across the
    /// domain's edge, where `d2` holds the point at the edge.
    pub fn d2_continued(&self,u: f64,v: f64) -> [V;6] { self.d2_of(u,v,None) }
    /// **`d2_continued` read about `o`**: each pole taken less `o` as it is summed, the point given
    /// back plus `o`. Beside a row of poles collapsed to one point (a ball's pole), `S_u` is the
    /// difference of sums of that point's coordinates, of a size the rows' distance from the
    /// origin, and cancels to the size of the row's distance from the parameter (`ε`): read about
    /// the point itself, the collapsed row adds nothing and every rate is held to rounding of its
    /// own size, where read about the origin `S_u` is off by rounding of the point's (`1e-15` of
    /// `6`, the whole of `S_u` at `ε = 1e-15`), and a normal built on it is any direction.
    pub(crate) fn d2_about(&self,u: f64,v: f64,o: V) -> [V;6] { self.d2_of(u,v,Some(o)) }
    #[inline(always)]
    fn d2_of(&self,u: f64,v: f64,o: Option<V>) -> [V;6] {
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        let rel = |q: V| match o { Some(o) => [q[0]-o[0],q[1]-o[1],q[2]-o[2]],None => q };
        let mut d = with_bases([self.du,self.dv],[&self.uknots,&self.vknots],[nu,nv],[u,v],2,|su,bu,sv,bv| {
            if let Some(w) = &self.weights {
                // (the six orders side by side, as below; the weight's own summed beside the point)
                let (mut sums,mut ws) = ([[0.;6];3],[0.;6]);
                let bv = bv.map(|b| &b[..=self.dv]);
                for i in 0..=self.du {
                    let row = &self.poles[su-self.du+i][sv-self.dv..=sv];
                    let wrow = &w[su-self.du+i][sv-self.dv..=sv];
                    let [a0,a1,a2] = [bu[0][i],bu[1][i],bu[2][i]];
                    for ((((q,&wq),&b0),&b1),&b2) in row.iter().zip(wrow).zip(bv[0]).zip(bv[1]).zip(bv[2]) {
                        let q = rel(*q);
                        let n = [a0*b0,a1*b0,a0*b1,a2*b0,a1*b1,a0*b2].map(|n| n*wq);
                        for (o,q) in sums.iter_mut().zip(q) { for k in 0..6 { o[k] += n[k]*q; } }
                        for k in 0..6 { ws[k] += n[k]; }
                    }
                }
                let a: [V;6] = std::array::from_fn(|k| [sums[0][k],sums[1][k],sums[2][k]]);
                // the quotient rule, order by order (Piegl and Tiller A4.4)
                let at = |f: &dyn Fn(usize) -> f64| -> V { std::array::from_fn(f) };
                let s = at(&|c| a[0][c]/ws[0]);
                let su_ = at(&|c| (a[1][c]-ws[1]*s[c])/ws[0]);
                let sv_ = at(&|c| (a[2][c]-ws[2]*s[c])/ws[0]);
                let suu = at(&|c| (a[3][c]-2.*ws[1]*su_[c]-ws[3]*s[c])/ws[0]);
                let suv = at(&|c| (a[4][c]-ws[1]*sv_[c]-ws[2]*su_[c]-ws[4]*s[c])/ws[0]);
                let svv = at(&|c| (a[5][c]-2.*ws[2]*sv_[c]-ws[5]*s[c])/ws[0]);
                return [s,su_,sv_,suu,suv,svv]
            }
            // (each way's three orders at a pole read once, the bounds checked by the row)
            // (summed by the coordinate, its six orders side by side)
            let mut out = [[0.;6];3];
            let bv = bv.map(|b| &b[..=self.dv]);
            for i in 0..=self.du {
                let row = &self.poles[su-self.du+i][sv-self.dv..=sv];
                let [a0,a1,a2] = [bu[0][i],bu[1][i],bu[2][i]];
                for (((q,&b0),&b1),&b2) in row.iter().zip(bv[0]).zip(bv[1]).zip(bv[2]) {
                    let q = rel(*q);
                    let n = [a0*b0,a1*b0,a0*b1,a2*b0,a1*b1,a0*b2];
                    for (o,q) in out.iter_mut().zip(q) { for k in 0..6 { o[k] += n[k]*q; } }
                }
            }
            std::array::from_fn(|k| [out[0][k],out[1][k],out[2][k]])
        });
        if let Some(o) = o { for c in 0..3 { d[0][c] += o[c]; } }
        d
    }
    /// **Two sheets one after another along `u`, as one** (#645's sheets, brep-bench's
    /// `fillet/nurbs-cylinder-rim`): `self` and `next`, clamped, of one degree each way and one knot
    /// vector along `v`, where `self`'s last row of poles is `next`'s first (within `tol`), and —
    /// rational — `next`'s weights are `self`'s along that row times one factor: the net whose
    /// first part is `self` and whose rest is `next` moved on along `u` to start where `self` ends,
    /// the knot between them of multiplicity `du` (the two meet with their points continuous, as
    /// two faces cut from one sheet do), on `self`'s `v` knots, `next`'s weights scaled by that
    /// factor (which moves no point of it). `None` where they do not so meet.
    pub fn joined_u(&self,next: &Net,tol: f64) -> Option<Net> {
        let du = self.du;
        if next.du != du || next.dv != self.dv || self.weights.is_some() != next.weights.is_some() { return None }
        // (the `v` knots alike to rounding, or, two nets fitted to one sheet each on its own, as near as
        // moves no point of `next` farther than `tol`: a knot moved moves the net's points by no more
        // than as far along its derivative along `v`, which its differences of poles bound)
        if self.vknots.len() != next.vknots.len() { return None }
        let moved = self.vknots.iter().zip(&next.vknots).map(|(x,y)| (x-y).abs()).fold(0.,f64::max);
        if self.vknots.iter().zip(&next.vknots).any(|(x,y)| (x-y).abs() > 1e-12*(1.+x.abs())) {
            if next.is_rational() { return None }
            let (dv,k) = (self.dv,&next.vknots);
            let rate = next.poles.iter().flat_map(|row| row.windows(2).enumerate())
                .map(|(j,w)| dv as f64*crate::util::space::distance(w[0],w[1])/(k[j+dv+1]-k[j+1])).fold(0.,f64::max);
            if !(moved*rate <= tol) { return None }
        }
        let clamped = |k: &[f64]| k.len() >= 2*du+2 && clamped(k,du);
        if !clamped(&self.uknots) || !clamped(&next.uknots) { return None }
        let (last,first) = (self.poles.last()?,&next.poles[0]);
        let apart = |(p,q): (&V,&V)| crate::util::space::distance(*p,*q) > tol;
        if last.len() != first.len() || last.iter().zip(first).any(apart) { return None }
        // (`next`'s weights scaled to meet `self`'s along the row they share)
        let weights = match (&self.weights,&next.weights) {
            (Some(a),Some(b)) => {
                let (wa,wb) = (a.last()?,&b[0]);
                let f = wa[0]/wb[0];
                if wa.iter().zip(wb).any(|(x,y)| (x/y-f).abs() > 1e-12*f) { return None }
                let mut w = a.clone();
                w.extend(b[1..].iter().map(|row| row.iter().map(|&x| x*f).collect()));
                Some(w)
            }
            _ => None,
        };
        let end = self.uknots[self.uknots.len()-1];
        let shift = end-next.uknots[0];
        let mut uknots = self.uknots[..self.uknots.len()-1].to_vec();
        uknots.extend(next.uknots[du+1..].iter().map(|&k| k+shift));
        let mut poles = self.poles.clone();
        poles.extend(next.poles[1..].iter().cloned());
        let net = Net::of(du,self.dv,uknots,self.vknots.clone(),poles,weights);
        net.check().ok()?;
        Some(net)
    }
    /// Join consecutive polynomial contact bands along v, translating
    /// the second by the returned offset. Give their common rim one
    /// basis by knot insertion along u, a knot of `next` a rounding off
    /// one of `self`'s being that knot (two fits' averages of one set of
    /// sites, summed apart: both put in, the join had spans of no length).
    /// The convex hull property bounds
    /// the displacement everywhere by half the greatest pole mismatch.
    pub(crate) fn joined_v(&self,next: &Net,tol: f64) -> Option<(Net,f64)> {
        if self.du != next.du || self.dv != next.dv || self.domain()[0] != next.domain()[0] ||
            [self,next].iter().any(|n| n.is_rational() || !clamped(&n.vknots,n.dv) || !clamped(&n.uknots,n.du)) {
            return None
        }
        let refine = |a: &Net,b: &Net| {
            let (mut knots,mut poles) = (a.uknots.clone(),a.poles.clone());
            if knots != b.uknots {
                for (t,n) in distinct(&b.uknots) {
                    let have = knots.iter().filter(|&&k| k == t).count();
                    for _ in have..n { insert(&mut knots,&mut poles,a.du,t) }
                }
            }
            (knots,poles)
        };
        let hair = part::ROUNDED*self.domain()[0].iter().fold(0f64,|m,x| m.max(x.abs()));
        let mut on = next.clone();
        for k in &mut on.uknots { if let Some(&t) = self.uknots.iter().find(|&&t| (t-*k).abs() <= hair) { *k = t } }
        on.forget();
        let ((u,mut poles),(other,rows)) = (refine(self,&on),refine(&on,self));
        if u != other { return None }
        for (row,tail) in poles.iter_mut().zip(rows) {
            let p = row.last_mut()?;
            if crate::util::space::distance(*p,tail[0]) > tol { return None }
            *p = std::array::from_fn(|k| 0.5*(p[k]+tail[0][k]));
            row.extend_from_slice(&tail[1..]);
        }
        // Multiplicity dv keeps both pieces' polynomials on their own
        // sides. The parameter speeds need not agree across the join.
        let shift = self.domain()[1][1]-next.domain()[1][0];
        let mut v = self.vknots[..self.vknots.len()-1].to_vec();
        v.extend(next.vknots[self.dv+1..].iter().map(|&t| t+shift));
        let net = Net::of(self.du,self.dv,u,v,poles,None);
        net.check().ok()?;
        Some((net,shift))
    }

    /// The surface over `[u0, u1] × [v0, v1]` (within its domain) alone, exactly: the same points at
    /// the same parameters, only the net that reaches there (`BSpline::segment` is a curve's).
    pub fn segment(&self,[u0,u1]: [f64;2],[v0,v1]: [f64;2]) -> Net {
        let [[a0,a1],[b0,b1]] = self.domain();
        let (u0,u1,v0,v1) = (u0.max(a0),u1.min(a1),v0.max(b0),v1.min(b1));
        if let Some(w) = &self.weights {
            // in homogeneous coordinates, and back
            let h: Vec<Vec<[f64;4]>> = self.poles.iter().zip(w).map(|(r,wr)| r.iter().zip(wr).map(|(p,&w)| [w*p[0],w*p[1],w*p[2],w]).collect()).collect();
            let (uknots,rows) = segment(&self.uknots,&h,self.du,u0,u1);
            let cols: Vec<Vec<[f64;4]>> = (0..rows[0].len()).map(|j| rows.iter().map(|r| r[j]).collect()).collect();
            let (vknots,cols) = segment(&self.vknots,&cols,self.dv,v0,v1);
            let h: Vec<Vec<[f64;4]>> = (0..cols[0].len()).map(|i| cols.iter().map(|c| c[i]).collect()).collect();
            let poles = h.iter().map(|r| r.iter().map(|q| [q[0]/q[3],q[1]/q[3],q[2]/q[3]]).collect()).collect();
            let weights = h.iter().map(|r| r.iter().map(|q| q[3]).collect()).collect();
            return Net::of(self.du,self.dv,uknots,vknots,poles,Some(weights))
        }
        let (uknots,rows) = segment(&self.uknots,&self.poles,self.du,u0,u1);
        // along v: each row's points as poles of their own
        let cols: Vec<Vec<V>> = (0..rows[0].len()).map(|j| rows.iter().map(|r| r[j]).collect()).collect();
        let (vknots,cols) = segment(&self.vknots,&cols,self.dv,v0,v1);
        let poles = (0..cols[0].len()).map(|i| cols.iter().map(|c| c[i]).collect()).collect();
        Net::of(self.du,self.dv,uknots,vknots,poles,None)
    }
    /// The same surface, point for point at the same parameters, with a knot more at each of `us` along
    /// `u` and `vs` along `v` (Boehm): each within its domain and no knot of it.
    pub(crate) fn knotted(&self,us: &[f64],vs: &[f64]) -> Net {
        let mut rows: Vec<Vec<[f64;4]>> = self.poles.iter().enumerate().map(|(i,r)| r.iter().enumerate().map(|(j,p)| {
            let w = self.weights.as_ref().map_or(1.,|w| w[i][j]);
            [w*p[0],w*p[1],w*p[2],w]
        }).collect()).collect();
        let turned = |m: &[Vec<[f64;4]>]| -> Vec<Vec<[f64;4]>> { (0..m[0].len()).map(|j| m.iter().map(|r| r[j]).collect()).collect() };
        let (mut uknots,mut vknots) = (self.uknots.clone(),self.vknots.clone());
        for &t in us { insert(&mut uknots,&mut rows,self.du,t) }
        let mut cols = turned(&rows);
        for &t in vs { insert(&mut vknots,&mut cols,self.dv,t) }
        let rows = turned(&cols);
        let poles = rows.iter().map(|r| r.iter().map(|q| [q[0]/q[3],q[1]/q[3],q[2]/q[3]]).collect()).collect();
        let weights = self.weights.as_ref().map(|_| rows.iter().map(|r| r.iter().map(|q| q[3]).collect()).collect());
        Net::of(self.du,self.dv,uknots,vknots,poles,weights)
    }
    /// The surface carried on past its domain by its own polynomials (`extend`): `by` along `u` (`k`
    /// 0) or `v` (`k` 1), past the end (`high`) or before the start. The same surface over the old
    /// domain. None for a rational net.
    pub fn extended(&self,k: usize,high: bool,by: f64) -> Option<Net> {
        if self.weights.is_some() { return None }
        let mut net = self.clone();
        if k == 0 {
            (net.uknots,net.poles) = extend(&self.uknots,&self.poles,self.du,high,by);
        } else {
            let cols: Vec<Vec<V>> = (0..self.poles[0].len()).map(|j| self.poles.iter().map(|r| r[j]).collect()).collect();
            let (knots,cols) = extend(&self.vknots,&cols,self.dv,high,by);
            net.vknots = knots;
            net.poles = (0..cols[0].len()).map(|i| cols.iter().map(|c| c[i]).collect()).collect();
        }
        Some(net)
    }
    /// `extended`'s surface with no knot at the old edge (`lengthen`), so none the sheet's curvature
    /// may jump across is read there (`curvature_seams`): the end span itself longer by `by`. None for
    /// a rational net or one not clamped at its ends.
    pub(crate) fn lengthened(&self,k: usize,high: bool,by: f64) -> Option<Net> {
        if self.weights.is_some() || !clamped(&self.uknots,self.du) || !clamped(&self.vknots,self.dv) { return None }
        let turned = |rows: &[Vec<V>]| -> Vec<Vec<V>> { (0..rows[0].len()).map(|j| rows.iter().map(|r| r[j]).collect()).collect() };
        if k == 0 {
            let (uknots,poles) = lengthen(&self.uknots,&self.poles,self.du,high,by);
            return Net::of(self.du,self.dv,uknots,self.vknots.clone(),poles,None).into()
        }
        let (vknots,cols) = lengthen(&self.vknots,&turned(&self.poles),self.dv,high,by);
        Net::of(self.du,self.dv,self.uknots.clone(),vknots,turned(&cols),None).into()
    }
    /// **The sheet run on past an edge along its rate across it** (`BSpline::run_on`'s straight
    /// span, a sheet's): `by` along `u` (`k` 0) or `v` (`k` 1), past the end (`high`) or before
    /// the start, each line of poles across carried on along the sheet's rate there at that rate,
    /// joined at the edge by a knot of the degree's multiplicity, its points and rates matched. Past
    /// the edge it is the sheet's tangent extension, which never folds, where its polynomials
    /// carried on (`extended`) bend on at an end span's curvature and fold within a fraction of a
    /// millimetre past a short one. The same surface over the old domain. None for a rational net
    /// or one not clamped at that edge.
    pub fn run_on(&self,k: usize,high: bool,by: f64) -> Option<Net> {
        if self.weights.is_some() { return None }
        if k == 1 {
            let back = |n: &Net| Net::of(n.dv,n.du,n.vknots.clone(),n.uknots.clone(),
                (0..n.poles[0].len()).map(|j| n.poles.iter().map(|r| r[j]).collect()).collect(),None);
            return back(self).run_on(0,high,by).map(|n| back(&n))
        }
        let (p,n) = (self.du,self.poles.len());
        let [a,z] = self.domain()[0];
        let end = if high { z } else { a };
        if p == 0 || !(by > 0.) || self.uknots.iter().filter(|&&t| t == end).count() < p+1 { return None }
        // the edge's points and the rate across it, line by line of poles across
        let rates: Vec<[V;2]> = (0..self.poles[0].len()).map(|j| { let [x,d,_] = self.column(j).ders(end,1); [x,d] }).collect();
        let step = |s: f64| -> Vec<V> { rates.iter().map(|&[x,d]| [0,1,2].map(|c| x[c]+s*d[c])).collect() };
        let mut net = self.clone();
        if high {
            net.uknots = self.uknots[..self.uknots.len()-1].to_vec();
            net.uknots.extend(std::iter::repeat_n(z+by,p+1));
            net.poles.extend((1..=p).map(|i| step(by*i as f64/p as f64)));
        } else {
            net.uknots = vec![a-by;p+1];
            net.uknots.extend_from_slice(&self.uknots[1..]);
            net.poles = (0..p).map(|i| step(-by*(p-i) as f64/p as f64)).collect();
            net.poles.extend_from_slice(&self.poles);
        }
        debug_assert_eq!(net.uknots.len(),net.poles.len()+p+1,"{n}");
        Some(net)
    }
    /// `run_on`, a rational net's too: its homogeneous poles carried on along their rate across the
    /// edge, each line across a straight one in space and tangent to the sheet, over the old domain the
    /// same surface. The rate has the greatest rise of a weight taken out of it, a multiple of the
    /// edge's own homogeneous points, which leaves the points and their rate at the edge as they are:
    /// with a weight rising, the line across crowds up short of a point it never passes, and a
    /// ball rolled on past an arc's end stood off the sheet. Where a weight falls it is carried
    /// on only until it has lost four fifths of itself, so the span may be shorter than `by`. None for
    /// a net not clamped at that edge.
    pub(crate) fn run_past(&self,k: usize,high: bool,by: f64) -> Option<Net> {
        let Some(w) = &self.weights else { return self.run_on(k,high,by) };
        if k == 1 {
            fn turned<T: Copy>(r: &[Vec<T>]) -> Vec<Vec<T>> { (0..r[0].len()).map(|j| r.iter().map(|r| r[j]).collect()).collect() }
            let back = |n: &Net| Net::of(n.dv,n.du,n.vknots.clone(),n.uknots.clone(),turned(&n.poles),n.weights.as_ref().map(|w| turned(w)));
            return back(self).run_past(0,high,by).map(|n| back(&n))
        }
        let (p,n) = (self.du,self.poles.len());
        let [a,z] = self.domain()[0];
        let end = if high { z } else { a };
        if p == 0 || !(by > 0.) || self.uknots.iter().filter(|&&t| t == end).count() < p+1 { return None }
        // the edge's row of homogeneous poles and their rate outward, from the row next it
        let (e,i) = if high { (n-1,n-2) } else { (0,1) };
        let span = if high { self.uknots[n]-self.uknots[n-1] } else { self.uknots[p+1]-self.uknots[p] };
        if !(span > 0.) { return None }
        let row = |r: usize| -> Vec<[f64;4]> { (0..self.poles[r].len()).map(|j| { let (q,w) = (self.poles[r][j],w[r][j]); [q[0]*w,q[1]*w,q[2]*w,w] }).collect() };
        let (last,next) = (row(e),row(i));
        let rate: Vec<[f64;4]> = last.iter().zip(&next).map(|(l,m)| std::array::from_fn(|c| (l[c]-m[c])*p as f64/span)).collect();
        let rise = last.iter().zip(&rate).map(|(l,r)| r[3]/l[3]).fold(f64::NEG_INFINITY,f64::max);
        let rate: Vec<[f64;4]> = last.iter().zip(&rate).map(|(l,r)| std::array::from_fn(|c| r[c]-rise*l[c])).collect();
        let by = last.iter().zip(&rate).filter(|(_,r)| r[3] < 0.).map(|(l,r)| 0.8*l[3]/-r[3]).fold(by,f64::min);
        let step = |s: f64| -> (Vec<V>,Vec<f64>) {
            last.iter().zip(&rate).map(|(l,r)| { let h: [f64;4] = std::array::from_fn(|c| l[c]+s*r[c]); ([h[0]/h[3],h[1]/h[3],h[2]/h[3]],h[3]) }).unzip()
        };
        let more: Vec<(Vec<V>,Vec<f64>)> = (1..=p).map(|i| step(by*i as f64/p as f64)).collect();
        let (mut knots,mut poles,mut weights) = (self.uknots.clone(),self.poles.clone(),w.clone());
        if high {
            knots.pop();
            knots.extend(std::iter::repeat_n(z+by,p+1));
            for (q,w) in more { poles.push(q); weights.push(w); }
        } else {
            knots.splice(0..1,std::iter::repeat_n(a-by,p+1));
            for (q,w) in more { poles.insert(0,q); weights.insert(0,w); }
        }
        Some(Net::of(p,self.dv,knots,self.vknots.clone(),poles,Some(weights)))
    }
    /// The poles whose basis reaches `[u0, u1] × [v0, v1]` (clamped into the domain): their hull
    /// holds the surface there.
    pub(crate) fn poles_over(&self,[u0,u1]: [f64;2],[v0,v1]: [f64;2]) -> impl Iterator<Item=V> + '_ {
        let (nu,nv) = (self.poles.len(),self.poles[0].len());
        let (i0,i1) = (span(self.du,&self.uknots,nu,u0.min(u1))-self.du,span(self.du,&self.uknots,nu,u0.max(u1)));
        let (j0,j1) = (span(self.dv,&self.vknots,nv,v0.min(v1))-self.dv,span(self.dv,&self.vknots,nv,v0.max(v1)));
        self.poles[i0..=i1].iter().flat_map(move |row| row[j0..=j1].iter().copied())
    }
    /// **The knots inside the domain across which the sheet's curvature may jump**, along `u` (`k` 0)
    /// or `v` (1).
    pub(crate) fn curvature_seams(&self,k: usize) -> Vec<f64> { self.jumps(k,2) }
    /// The knots inside the domain across which the sheet's `order`th derivative may jump, along
    /// `u` (`k` 0) or `v` (1).
    pub(crate) fn jumps(&self,k: usize,order: usize) -> Vec<f64> {
        if k == 0 { jumps(&self.uknots,self.du,order) } else { jumps(&self.vknots,self.dv,order) }
    }
    /// **The knots inside the domain at which the sheet is no more than continuous**, along `u`
    /// (`k` 0) or `v` (1): each one `degree` times or more, where the sheet's derivative across them
    /// may jump (a net fitted patch by patch, its knots each the degree's multiplicity), distinct
    /// and rising.
    pub fn kinks(&self,k: usize) -> Vec<f64> {
        let (p,t) = if k == 0 { (self.du,&self.uknots) } else { (self.dv,&self.vknots) };
        let [a,b] = self.domain()[k];
        let mut out: Vec<f64> = t.windows(p).filter(|w| w[0] == w[p-1] && w[0] > a && w[0] < b).map(|w| w[0]).collect();
        out.dedup();
        out
    }
    /// **A bound on `|∂²S/∂t²|` along the `k`th parameter, 0 `u` and 1 `v`**, over the domain between
    /// its `kinks`: a polynomial sheet's is in the hull of its poles differenced twice that way. A
    /// rational one's, `S = A/w` read about its first pole, is `(A″ − 2w′S′ − w″S)/w` with
    /// `S′ = (A′ − w′S)/w`, each of `A`'s and `w`'s rates in its own differences' hull, `S` in its
    /// poles' and `w` no less than its least weight; no bound (infinite) where one is not positive.
    /// Kept in the net.
    pub(crate) fn bend_bound(&self,k: usize) -> f64 {
        *self.kept().bend_bounds[k].get(|| {
            let (p,knots,lines,along) = if k == 0 { (self.du,&self.uknots,self.poles[0].len(),self.poles.len()) }
                else { (self.dv,&self.vknots,self.poles.len(),self.poles[0].len()) };
            let at = |l: usize,i: usize| if k == 0 { (i,l) } else { (l,i) };
            let o = self.poles[0][0];
            let (mut a,mut b,mut far,mut least) = ([0f64;2],[0f64;2],0f64,f64::INFINITY);
            let widen = |to: &mut [f64;2],by: [f64;2]| for (t,b) in to.iter_mut().zip(by) { *t = t.max(b); };
            for l in 0..lines {
                let line = |f: &dyn Fn(V,f64) -> V| -> Vec<V> {
                    (0..along).map(|i| { let (r,c) = at(l,i); f(crate::util::space::sub(self.poles[r][c],o),self.weights.as_ref().map_or(1.,|w| w[r][c])) }).collect()
                };
                widen(&mut a,derivative_bounds(p,knots,&line(&|q,w| crate::util::space::scale(q,w))));
                if self.weights.is_none() { continue }
                widen(&mut b,derivative_bounds(p,knots,&line(&|_,w| [w,0.,0.])));
                for q in line(&|q,w| [crate::util::space::norm(q),w,0.]) { far = far.max(q[0]); least = least.min(q[1]); }
            }
            if self.weights.is_none() { return a[1] }
            if !(least > 0.) { return f64::INFINITY }
            let rate = (a[0]+b[0]*far)/least;
            (a[1]+2.*b[0]*rate+b[1]*far)/least
        })
    }
    /// **The plane its poles lie in within `tol`** (`geom::flat`), or none: held in the net, a sheet
    /// carried through many Booleans asked it of every other sheet of each (`ssi::nets_in_one_plane`).
    pub(crate) fn plane(&self,tol: f64) -> Option<super::geom::Frame> {
        self.kept().plane.get(tol.to_bits(),|| super::geom::flat(&self.poles.iter().flatten().copied().collect::<Vec<V>>(),tol))
    }
    /// The distinct knots strictly inside `[a, b]` of parameter `k` (0 for u, 1 for v).
    pub(crate) fn breaks(&self,k: usize,[a,b]: [f64;2]) -> Vec<f64> {
        let (lo,hi) = (a.min(b),a.max(b));
        let mut out: Vec<f64> = (if k == 0 { &self.uknots } else { &self.vknots }).iter().copied().filter(|&x| x > lo && x < hi).collect();
        out.dedup();
        out
    }
}

/// The distinct knots strictly inside a clamped domain of degree `d` across which the `order`th
/// derivative may jump: of multiplicity more than the degree less `order` (the second, a spline's
/// curvature; the third, its offset's). None below degree two.
pub(crate) fn jumps(knots: &[f64],d: usize,order: usize) -> Vec<f64> {
    if d < 2 { return Vec::new() }
    let (lo,hi) = (knots[d],knots[knots.len()-1-d]);
    let mut out: Vec<f64> = Vec::new();
    for &k in &knots[d+1..knots.len()-1-d] {
        if k <= lo || k >= hi || out.last() == Some(&k) { continue }
        if knots.iter().filter(|&&x| x == k).count()+order > d { out.push(k); }
    }
    out
}

/// The surface of degree `du` × `dv` through `f` on a uniform `nu` × `nv` grid of `[0, 1]²`,
/// the samples doubled in whichever direction a sample between two grid points (halfway, and where
/// that holds beside it, `BESIDE`) strays from it by more than `tol`, at most 1024 × 512 — the fit and the error it measured.
pub fn fit_net(f: &dyn Fn(f64,f64) -> V,du: usize,dv: usize,nu: usize,nv: usize,tol: f64) -> Option<(Net,f64)> {
    fit_net_each(f,du,dv,nu,nv,tol).map(|(net,eu,ev)| (net,eu.max(ev)))
}

/// `fit_net`, with how far the net misses between its columns (along `u`) and between its rows
/// (along `v`) apart, so a caller refining it again grows only the way that misses.
pub(crate) fn fit_net_each(f: &dyn Fn(f64,f64) -> V,du: usize,dv: usize,nu: usize,nv: usize,tol: f64) -> Option<(Net,f64,f64)> {
    doubled(f,du,dv,nu,nv,tol).map(|d| (d.net,d.across.into_iter().fold(0.,f64::max),d.ev))
}

/// What `fit_net` settles on: the net, its sites each way, how far it misses along each stretch of
/// `u` (the worst over its rows) and between its rows.
struct Doubled { net: Net,tu: Vec<f64>,tv: Vec<f64>,across: Vec<f64>,ev: f64 }

/// `fit_net`'s doubling: the sites doubled each way that misses, until neither does or each is at
/// its most.
fn doubled(f: &dyn Fn(f64,f64) -> V,du: usize,dv: usize,mut nu: usize,mut nv: usize,tol: f64) -> Option<Doubled> {
    loop {
        let tu: Vec<f64> = (0..=nu).map(|i| i as f64/nu as f64).collect();
        let tv: Vec<f64> = (0..=nv).map(|j| j as f64/nv as f64).collect();
        let (net,mut across,mut ev) = net_through(f,du,dv,&tu,&tv)?;
        let mut eu = across.iter().copied().fold(0.,f64::max);
        // (a way whose middles hold is measured beside them before it is kept, `BESIDE`)
        for w in BESIDE {
            if eu <= tol {
                for (a,b) in across.iter_mut().zip(misses_across(&net,f,&tu,&tv,w)) { *a = a.max(b); }
                eu = across.iter().copied().fold(0.,f64::max);
            }
            if ev <= tol { ev = ev.max(misses_along(&net,f,&tu,&tv,w)); }
        }
        let (grow_u,grow_v) = (eu > tol && nu < 1024,ev > tol && nv < 512);
        if !grow_u && !grow_v { return Some(Doubled {net,tu,tv,across,ev}) }
        if grow_u { nu *= 2; }
        if grow_v { nv *= 2; }
    }
}

/// **`fit_net`, then halved along `u` only where it still misses** (`refined_after`, to at most
/// `most` stretches): every stretch doubled as `fit_net` doubles them, and where that stops short
/// at its most, each stretch that misses halved again until none does — a surface smooth but for a
/// few lines across `u` where it is no more than once continuous (a chamfer's flat along a cubic
/// spline, whose parallel curve's speed follows the spline's curvature, whose rate jumps at each
/// knot) fitted fine at those lines, where doubling every stretch stopped 14 times short. A surface
/// `fit_net` fits is fitted as it fits it. The fit and the error it measured.
pub(crate) fn fit_net_refined(f: &dyn Fn(f64,f64) -> V,du: usize,dv: usize,nu: usize,nv: usize,most: usize,tol: f64)
    -> Option<(Net,f64)> {
    let Doubled {net,tu,tv,across,ev} = doubled(f,du,dv,nu,nv,tol)?;
    let eu = across.iter().copied().fold(0.,f64::max);
    if !(eu > tol) { return Some((net,eu.max(ev))) }
    // (halved from the sites the doubling ended on, its misses there already read)
    let ((net,ev),_,eu) = refined_after(tu,((net,ev),across),most,tol,|ts: &[f64]| {
        net_through(f,du,dv,ts,&tv).map(|(net,across,ev)| ((net,ev),across))
    })?;
    Some((net,eu.max(ev)))
}

/// The net through `f` at the sites `tu` × `tv`: each row along `u` the curve of degree `du` through
/// its sites, then each column of their poles along `v` (`net_of_rows`); and how far it misses
/// between each two of `tu` (the worst along each stretch) and between each two rows
/// (`misses_across`, `misses_along`).
pub(crate) fn net_through(f: &dyn Fn(f64,f64) -> V,du: usize,dv: usize,tu: &[f64],tv: &[f64]) -> Option<(Net,Vec<f64>,f64)> {
    let rows: Vec<BSpline> = tv.iter().map(|&v| interpolate(&tu.iter().map(|&u| f(u,v)).collect::<Vec<_>>(),tu,du))
        .collect::<Option<_>>()?;
    let net = net_of_rows(&rows,tv,dv)?;
    let (across,ev) = (misses_across(&net,f,tu,tv,0.5),misses_along(&net,f,tu,tv,0.5));
    Some((net,across,ev))
}

/// The net whose rows along `u` are `rows` (on one knot vector), read at `tv` along `v`: each
/// column of their poles interpolated along `v` at degree `dv`.
pub(crate) fn net_of_rows(rows: &[BSpline],tv: &[f64],dv: usize) -> Option<Net> {
    let cols: Vec<BSpline> = (0..rows[0].poles.len()).map(|i| interpolate(&rows.iter().map(|r| r.poles[i]).collect::<Vec<_>>(),tv,dv))
        .collect::<Option<_>>()?;
    Some(Net::of(rows[0].degree,cols[0].degree,rows[0].knots.clone(),cols[0].knots.clone(),cols.into_iter().map(|c| c.poles).collect(),None))
}

/// How far `net` misses `f` the fraction `w` of the way between each two of `us`, along every row
/// `tv` (the worst between each two).
fn misses_across(net: &Net,f: &dyn Fn(f64,f64) -> V,us: &[f64],tv: &[f64],w: f64) -> Vec<f64> {
    us.windows(2).map(|p| { let u = p[0]+(p[1]-p[0])*w;
        tv.iter().map(|&v| crate::util::space::distance(net.point(u,v),f(u,v))).fold(0.,f64::max) }).collect()
}

/// How far `net` misses `f` the fraction `w` of the way between each two rows `tv`, at every one
/// of `us`: the worst.
fn misses_along(net: &Net,f: &dyn Fn(f64,f64) -> V,us: &[f64],tv: &[f64],w: f64) -> f64 {
    tv.windows(2).map(|p| { let v = p[0]+(p[1]-p[0])*w;
        us.iter().map(|&u| crate::util::space::distance(net.point(u,v),f(u,v))).fold(0.,f64::max) }).fold(0.,f64::max)
}

/// **Sites halved only where the fit misses**: `fit` reads the sites over `[0, 1]` (`start` spans
/// even at first) and answers what it fitted through them and how far that misses between each two;
/// each stretch missing by more than `tol` is halved and the fit read again, until none misses or
/// there are `most` stretches — what was fitted, its sites and its worst miss. A fit doubled all
/// over is as fine everywhere as where it is hardest, and lands up to sixteen times under `tol`.
pub(crate) fn fit_refined<T>(start: usize,most: usize,tol: f64,fit: impl FnMut(&[f64]) -> Option<(T,Vec<f64>)>)
    -> Option<(T,Vec<f64>,f64)> {
    let start = start.max(1);
    fit_refined_from((0..=start).map(|i| i as f64/start as f64).collect(),most,tol,fit)
}

/// `fit_refined` from the sites `ts` (rising, over `[0, 1]`): a second fit over the sites a first
/// settled on, refined where it misses in turn.
pub(crate) fn fit_refined_from<T>(ts: Vec<f64>,most: usize,tol: f64,mut fit: impl FnMut(&[f64]) -> Option<(T,Vec<f64>)>)
    -> Option<(T,Vec<f64>,f64)> {
    let first = fit(&ts)?;
    refined_after(ts,first,most,tol,fit)
}

/// `fit_refined_from` from a fit through the sites `ts` already read (`first`: what was fitted and
/// how far it misses between each two).
pub(crate) fn refined_after<T>(mut ts: Vec<f64>,first: (T,Vec<f64>),most: usize,tol: f64,mut fit: impl FnMut(&[f64]) -> Option<(T,Vec<f64>)>)
    -> Option<(T,Vec<f64>,f64)> {
    let mut read = Some(first);
    loop {
        let (out,misses) = match read.take() { Some(x) => x,None => fit(&ts)? };
        let worst = misses.iter().copied().fold(0.,f64::max);
        if !(worst > tol) || ts.len() > most { return Some((out,ts,worst)) }
        let mut next = vec![ts[0]];
        for (w,&miss) in ts.windows(2).zip(&misses) {
            if miss > tol { next.push(0.5*(w[0]+w[1])); }
            next.push(w[1]);
        }
        ts = next;
    }
}

/// **Where in each span a fit is measured beside its middle**, `φ⁻²` and `φ⁻⁴` of the golden
/// section `φ`. A fit through even sites is blind to whole turns: what it follows may wind any
/// number of turns more a span than the fit does and stand on it at every site, and at every
/// middle where that number is even, at every quarter where it is a multiple of four. At a
/// fraction `w` of the span the two part by `w` of that number of turns, so no fraction of small
/// terms will do; `φ⁻²` times a whole number `k` is no nearer a whole number than `1 / 3k`.
pub(crate) const BESIDE: [f64;2] = [0.381966011250105,0.145898033750315];

/// **Whether a fit whose middles hold has lost whole turns** (`tube::faces::fit_graded`,
/// `swept::fit`, `swept::touched`, which halve only the spans that miss): beside a middle it misses
/// by `miss`, past `bar`, and past `WOUND` times the most it misses by at any middle that way,
/// `middle`. An interpolant that follows its samples is off by one smooth error over a span, about
/// as large beside the middle as at it; one that has lost turns stands on what it follows at every
/// middle and off it beside them, by the size of what it winds round, however small that is.
/// What is left as it was misses by `WOUND` bars at most, being within `WOUND` of its middles'.
pub(crate) fn wound(miss: f64,middle: f64,bar: f64) -> bool { miss > bar && miss > WOUND*middle }

/// How many times its middles' miss a fit's miss beside them is where it has lost turns (`wound`).
const WOUND: f64 = 8.;

/// The curve of degree `d` through `f` on a uniform grid of `[0, 1]`, refined as `fit_net` is, and
/// the most it was measured to miss by. **A span's middle alone does not say a fit holds**: a helix
/// winding a whole number of turns between the middles comes back to one angle at every site and at
/// every middle, and the line through them missed by nothing. So a fit whose middles hold is
/// measured beside them as well (`BESIDE`) before it is kept.
pub fn fit_curve(f: &dyn Fn(f64) -> V,d: usize,mut n: usize,tol: f64) -> Option<(BSpline,f64)> {
    loop {
        let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
        let s = interpolate(&t.iter().map(|&t| f(t)).collect::<Vec<_>>(),&t,d)?;
        let at = |w: f64| (0..n).map(|i| { let m = t[i]+(t[i+1]-t[i])*w; crate::util::space::distance(s.point(m),f(m)) }).fold(0.,f64::max);
        let mut err = at(0.5);
        if err <= tol { for w in BESIDE { err = err.max(at(w)); } }
        if err <= tol || n >= 4096 { return Some((s,err)) }
        n *= 2;
    }
}

impl BSpline {
    /// **Two curves one after another, as one** (`Net::joined_u`'s, for a curve): `self` and `next`,
    /// clamped, polynomial and of one degree, where `self`'s last pole is `next`'s first (within
    /// `tol`): the curve whose first part is `self` and whose rest is `next` moved on to start
    /// where `self` ends, the knot between them of the degree's multiplicity. `None` where they do
    /// not so meet.
    pub(crate) fn joined(&self,next: &BSpline,tol: f64) -> Option<BSpline> {
        let d = self.degree;
        if next.degree != d || self.weights.is_some() || next.weights.is_some() { return None }
        if !clamped(&self.knots,d) || !clamped(&next.knots,d) { return None }
        if crate::util::space::distance(*self.poles.last()?,next.poles[0]) > tol { return None }
        let shift = self.knots[self.knots.len()-1]-next.knots[0];
        let mut knots = self.knots[..self.knots.len()-1].to_vec();
        knots.extend(next.knots[d+1..].iter().map(|&k| k+shift));
        let mut poles = self.poles.clone();
        poles.extend(&next.poles[1..]);
        Some(BSpline::of(d,knots,poles,None,false))
    }
}

impl BSpline {
    /// **The same curve run the other way**: the point at `t` is the old one at `a + b − t`, `a`
    /// and `b` its outer knots (a clamped curve's domain), its knots reflected, the outer ones
    /// exactly, and its poles (and weights) in reverse.
    pub fn reversed(&self) -> BSpline {
        let (a,b) = (self.knots[0],self.knots[self.knots.len()-1]);
        let knots = self.knots.iter().rev().map(|&k| if k == a { b } else if k == b { a } else { a+b-k }).collect();
        let poles = self.poles.iter().rev().copied().collect();
        let weights = self.weights.as_ref().map(|w| w.iter().rev().copied().collect());
        BSpline::of(self.degree,knots,poles,weights,self.periodic)
    }
    /// **The same curve over `[a, b]`**: its knots carried there by the affine map of its domain
    /// onto it, the ends exactly `a` and `b`, the poles untouched.
    pub(crate) fn over(&self,[a,b]: [f64;2]) -> BSpline {
        let [lo,hi] = self.domain();
        let knots = self.knots.iter().map(|&k| {
            if k <= lo { a } else if k >= hi { b } else { a+(b-a)*((k-lo)/(hi-lo)) }
        }).collect();
        (self.clone()).with_knots(knots)
    }
    /// **The same curve as a B-spline of degree `by` higher** (degree elevation), exactly: each
    /// distinct knot once more, so it is as continuous at each as it was, a rational curve's in
    /// homogeneous coordinates. Split into its Bézier pieces (`insert`), each piece raised by the
    /// Bernstein identity, and each inner knot taken out again (`remove`) as often as it went in,
    /// which the raised curve's continuity there makes exact. Refused past `MAX_DEGREE`.
    pub fn elevated(&self,by: usize) -> Result<BSpline,KernelError> {
        if by == 0 { return Ok(self.clone()) }
        if self.degree+by > MAX_DEGREE { return Err(KernelError::failed(format!("a B-spline raised past degree {MAX_DEGREE}"))) }
        let c = self.segment(self.domain());
        let (knots,h) = elevate(&c.knots,&c.lifted(),c.degree,by);
        let d = c.dropped(knots,h);
        Ok(BSpline::of(c.degree+by,d.knots,d.poles,d.weights,self.periodic))
    }
}

/// `n` choose `k`, as a float.
fn choose(n: usize,k: usize) -> f64 { (0..k).fold(1.,|c,i| c*(n-i) as f64/(i+1) as f64) }

/// A clamped B-spline of degree `p` along its first index raised `by` degrees, exactly (see
/// `BSpline::elevated`): its knots each once more for each degree, the poles of the same curve.
fn elevate<const N: usize>(knots: &[f64],poles: &[Vec<[f64;N]>],p: usize,by: usize) -> (Vec<f64>,Vec<Vec<[f64;N]>>) {
    let d = distinct(&knots[p..knots.len()-p]);
    let inner = &d[1..d.len()-1];
    // the Bézier pieces: every inner knot `p` times
    let (mut k,mut q) = (knots.to_vec(),poles.to_vec());
    for &(t,m) in inner { for _ in m..p { insert(&mut k,&mut q,p,t); } }
    // each piece raised (Q_i = Σ_j C(p, j) C(by, i − j) / C(p + by, i) P_j), joined at its first pole
    let e = p+by;
    let mut raised: Vec<Vec<[f64;N]>> = Vec::new();
    for s in 0..=inner.len() {
        let piece = &q[s*p..=s*p+p];
        for i in (if s == 0 { 0 } else { 1 })..=e {
            let mut row = vec![[0.;N];piece[0].len()];
            for j in i.saturating_sub(by)..=p.min(i) {
                let c = choose(p,j)*choose(by,i-j)/choose(e,i);
                for (out,x) in row.iter_mut().zip(&piece[j]) { for c2 in 0..N { out[c2] += c*x[c2]; } }
            }
            raised.push(row);
        }
    }
    let mut k: Vec<f64> = distinct(&k).into_iter().flat_map(|(t,m)| std::iter::repeat_n(t,m+by)).collect();
    // each inner knot back to its multiplicity, one more than it was
    for &(t,m) in inner { for _ in m..p { remove(&mut k,&mut raised,e,t); } }
    (k,raised)
}

/// Knot `t` taken out of a B-spline of degree `p` once, where the curve is smooth enough there
/// that it is the same curve without it (Piegl and Tiller A5.8, `insert` undone): the poles it
/// moved solved for from either end, the left half from the left and the right from the right,
/// so neither divides by a small weight of the insertion.
fn remove<const N: usize>(knots: &mut Vec<f64>,poles: &mut Vec<Vec<[f64;N]>>,p: usize,t: f64) {
    let r = knots.iter().rposition(|&x| x == t).unwrap();
    let s = knots.iter().filter(|&&x| x == t).count();
    let (first,last) = (r-p,r-s);
    // P_i = α_i Q_i + (1 − α_i) Q_{i−1} for i in first..=last, Q_{first−1} and Q_last known
    let alpha = |i: usize| (t-knots[i])/(knots[i+p+1]-knots[i]);
    let mix = |x: &Vec<[f64;N]>,a: f64,y: &Vec<[f64;N]>,b: f64| -> Vec<[f64;N]> {
        x.iter().zip(y).map(|(x,y)| std::array::from_fn(|c| a*x[c]+b*y[c])).collect()
    };
    let count = last-first;
    let left = count.div_ceil(2);
    let mut q: Vec<Vec<[f64;N]>> = vec![Vec::new();count];
    for i in first..first+left {
        let a = alpha(i);
        let before = if i == first { &poles[first-1] } else { &q[i-1-first] };
        q[i-first] = mix(&poles[i],1./a,before,-(1.-a)/a);
    }
    for i in (first+left+1..=last).rev() {
        let a = alpha(i);
        let after = if i == last { &poles[last+1] } else { &q[i-first] };
        q[i-1-first] = mix(&poles[i],1./(1.-a),after,-a/(1.-a));
    }
    poles.splice(first..=last,q);
    knots.remove(r);
}

/// **The bilinearly blended Coons patch of four curves closing a loop**, as a net whose boundary
/// rows are the curves exactly. The curves run end to end round the loop: the first along `u` at
/// `v = 0`, the second along `v` at `u = 1`, the third back along `u` at `v = 1` and the fourth
/// back along `v` at `u = 0`, each one's parameter carried onto `[0, 1]` (`BSpline::over`). The
/// patch is the sum of the ruled surfaces between opposite curves less the bilinear patch of the
/// corners, `S(u, v) = (1 − v) c₀(u) + v c₂(u) + (1 − u) d₀(v) + u d₁(v) − B(u, v)`, each blend
/// linear.
///
/// Opposite curves are made one space (the lower raised to the other's degree, `elevated`, and
/// each given the other's knots), so each ruled surface is a net on the patch's knots, its linear
/// direction's poles at the other's Greville abscissae, where a spline of any degree is linear;
/// the patch's net is the three nets' sum, and its boundary rows the curves' own poles. Refused
/// where a curve is rational (a sum of rational curves is no NURBS on their weights) or the loop
/// does not close within `geom::tolerance` of its poles' box.
pub fn coons(edges: [&BSpline;4]) -> Result<Net,KernelError> {
    if edges.iter().any(|c| c.is_rational()) { return Err(KernelError::failed("no Coons patch of rational curves")) }
    // each clamped, so its end poles are its ends
    let edges = edges.map(|c| c.segment(c.domain()));
    let last = |c: &BSpline| c.poles[c.poles.len()-1];
    let tol = super::geom::tolerance(super::geom::diagonal(super::geom::hull(edges.iter().flat_map(|c| c.poles.iter().copied()))));
    if let Some(k) = (0..4).position(|k| crate::util::space::distance(last(&edges[k]),edges[(k+1)%4].poles[0]) > tol) {
        return Err(KernelError::failed(format!("no Coons patch of curves whose loop is open: curve {k} ends where curve {} does not start",(k+1)%4)))
    }
    let unit = [0.,1.];
    let (c0,c2) = compatible(&edges[0].over(unit),&edges[2].reversed().over(unit))?;
    let (d0,d1) = compatible(&edges[3].reversed().over(unit),&edges[1].over(unit))?;
    let abscissae = |c: &BSpline| -> Vec<f64> { (0..c.poles.len()).map(|i| greville(&c.knots,c.degree,i)).collect() };
    let (xi,eta) = (abscissae(&c0),abscissae(&d0));
    let (p00,p10,p01,p11) = (c0.poles[0],last(&c0),c2.poles[0],last(&c2));
    let (nu,nv) = (xi.len(),eta.len());
    let poles: Vec<Vec<V>> = (0..nu).map(|i| (0..nv).map(|j| {
        if j == 0 { return c0.poles[i] }
        if j == nv-1 { return c2.poles[i] }
        if i == 0 { return d0.poles[j] }
        if i == nu-1 { return d1.poles[j] }
        let (s,t) = (xi[i],eta[j]);
        std::array::from_fn(|k| (1.-t)*c0.poles[i][k]+t*c2.poles[i][k]+(1.-s)*d0.poles[j][k]+s*d1.poles[j][k]
            -((1.-s)*(1.-t)*p00[k]+s*(1.-t)*p10[k]+(1.-s)*t*p01[k]+s*t*p11[k]))
    }).collect()).collect();
    let net = Net::of(c0.degree,d0.degree,c0.knots,d0.knots,poles,None);
    net.check()?;
    Ok(net)
}

/// Two curves over one domain made one space: the lower raised to the other's degree, and each
/// given every inner knot of the other as many times as the other has it.
pub(crate) fn compatible(a: &BSpline,b: &BSpline) -> Result<(BSpline,BSpline),KernelError> {
    let p = a.degree.max(b.degree);
    let (a,b) = (a.elevated(p-a.degree)?,b.elevated(p-b.degree)?);
    // each lifted once, given every inner knot of the other it lacks, and dropped once
    let given = |c: &BSpline,other: &BSpline| {
        let (mut k,mut h) = (c.knots.clone(),c.lifted());
        let d = distinct(&other.knots);
        for &(t,m) in &d[1..d.len()-1] {
            for _ in c.knots.iter().filter(|&&x| x == t).count()..m { insert(&mut k,&mut h,p,t); }
        }
        c.dropped(k,h)
    };
    Ok((given(&a,&b),given(&b,&a)))
}

/// How a grid's parameters are spread: evenly, by chord length, or by its square root.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Parametrization { Even,ChordLength,Centripetal }

/// The cubic surface (lower where a direction has fewer than four points) through a row-major
/// grid of `rows × columns` points, rows along `u`: each direction's parameters from 0 to 1, spread
/// by `kind` along each column (or row) and averaged over them, so every row is interpolated at
/// one set of parameters; the rows interpolated along `v`, then their poles along `u`.
pub fn interpolate_net(points: &[V],rows: usize,columns: usize,kind: Parametrization) -> Option<Net> {
    let (tu,tv) = net_parameters(points,rows,columns,kind)?;
    let at = |i: usize,j: usize| points[i*columns+j];
    let rows_fit: Vec<BSpline> = (0..rows).map(|i| interpolate(&(0..columns).map(|j| at(i,j)).collect::<Vec<_>>(),&tv,3)).collect::<Option<_>>()?;
    let nv = rows_fit[0].poles.len();
    let cols_fit: Vec<BSpline> = (0..nv).map(|j| interpolate(&rows_fit.iter().map(|r| r.poles[j]).collect::<Vec<_>>(),&tu,3)).collect::<Option<_>>()?;
    let poles: Vec<Vec<V>> = (0..cols_fit[0].poles.len()).map(|i| cols_fit.iter().map(|c| c.poles[i]).collect()).collect();
    Some(Net::of(cols_fit[0].degree,rows_fit[0].degree,cols_fit[0].knots.clone(),rows_fit[0].knots.clone(),poles,None))
}

/// `interpolate_net`'s surface creased along the rows `creases` (each strictly between the first
/// and the last): the rows interpolated along `v` as there, and each stretch of their poles between
/// two creases (or an end) along `u` at its own rows' parameters, cubic, the stretches joined at
/// their shared row by a knot `degree` times over. The surface passes through every row at its
/// `net_parameters` `u` as `interpolate_net`'s does, and is only continuous across a crease, where
/// each side is the smooth fit of its own stretch. None where a stretch has fewer than four rows.
pub fn interpolate_creased(points: &[V],rows: usize,columns: usize,kind: Parametrization,creases: &[usize]) -> Option<Net> {
    if creases.is_empty() { return interpolate_net(points,rows,columns,kind) }
    let (tu,tv) = net_parameters(points,rows,columns,kind)?;
    let at = |i: usize,j: usize| points[i*columns+j];
    let rows_fit: Vec<BSpline> = (0..rows).map(|i| interpolate(&(0..columns).map(|j| at(i,j)).collect::<Vec<_>>(),&tv,3)).collect::<Option<_>>()?;
    let nv = rows_fit[0].poles.len();
    let mut ends: Vec<usize> = std::iter::once(0).chain(creases.iter().copied()).chain(std::iter::once(rows-1)).collect();
    ends.dedup();
    if ends.windows(2).any(|w| w[1] < w[0]+3) { return None }
    // each stretch's columns of poles, cubic over its own rows' parameters
    let (mut uknots,mut poles): (Vec<f64>,Vec<Vec<V>>) = (Vec::new(),Vec::new());
    for (k,w) in ends.windows(2).enumerate() {
        let t = &tu[w[0]..=w[1]];
        let cols: Vec<BSpline> = (0..nv).map(|j| interpolate(&rows_fit[w[0]..=w[1]].iter().map(|r| r.poles[j]).collect::<Vec<_>>(),t,3))
            .collect::<Option<_>>()?;
        let count = cols[0].poles.len();
        // each stretch's knots but the last of its last end's four and all of its first end's after
        // the first stretch, so a joint stands three times over; its first pole is the last one's
        // before it
        let knots = &cols[0].knots;
        let (from,to) = (if k == 0 { 0 } else { 4 },knots.len()-if k+2 == ends.len() { 0 } else { 1 });
        uknots.extend_from_slice(&knots[from..to]);
        poles.extend((if k == 0 { 0 } else { 1 }..count).map(|i| cols.iter().map(|c| c.poles[i]).collect()));
    }
    let net = Net::of(3,rows_fit[0].degree,uknots,rows_fit[0].knots.clone(),poles,None);
    net.check().ok()?;
    Some(net)
}

/// The parameters `interpolate_net` interpolates a grid at: each row's `u` and each column's `v`,
/// so a row of the grid is the net's iso-curve at its `u` (#212).
pub fn net_parameters(points: &[V],rows: usize,columns: usize,kind: Parametrization) -> Option<(Vec<f64>,Vec<f64>)> {
    if rows < 2 || columns < 2 || points.len() != rows*columns { return None }
    let at = |i: usize,j: usize| points[i*columns+j];
    let spread = |n: usize,lines: usize,gap: &dyn Fn(usize,usize) -> f64| -> Option<Vec<f64>> {
        let mut t = vec![0.;n];
        for line in 0..lines {
            let steps: Vec<f64> = (1..n).map(|k| match kind {
                Parametrization::Even => 1.,
                Parametrization::ChordLength => gap(line,k),
                Parametrization::Centripetal => gap(line,k).sqrt(),
            }).collect();
            let total: f64 = steps.iter().sum();
            if !(total > 0.) { return None }
            let mut s = 0.;
            for k in 1..n { s += steps[k-1]; t[k] += s/total/lines as f64; }
        }
        t[n-1] = 1.;
        t.windows(2).all(|w| w[1] > w[0]).then_some(t)
    };
    let tu = spread(rows,columns,&|j,i| crate::util::space::distance(at(i-1,j),at(i,j)))?;
    let tv = spread(columns,rows,&|i,j| crate::util::space::distance(at(i,j-1),at(i,j)))?;
    Some((tu,tv))
}

/// The fewest poles a curve has for its spans to be found through a tree (`SpanIndex::tree`):
/// fewer are walked nearest box first, as `nearest` walks them.
const INDEXED_SPANS: usize = 32;

/// How many samples `nearest` reads of each span: its ends and fifteen between.
const SAMPLES: usize = 17;

/// The sine of the turn a curve makes at a knot it only passes continuously, past which it has a
/// corner there (`BSpline::beside_corners`): a joint drawn smooth turns by less, its rates read a
/// millionth of a sample either side.
const TURNS: f64 = 1e-4;

/// How far `p` is from the box `x` (nought within it).
fn gap_to(x: crate::util::bvh::Bounds<3>,p: V) -> f64 {
    crate::util::space::norm(std::array::from_fn(|k| (x.lo[k]-p[k]).max(p[k]-x.hi[k]).max(0.)))
}

/// **A curve's spans, each boxed by its poles**: each item a span's first knot's index, each span's
/// samples (`BSpline::samples`), read once for the curve, and where it has `INDEXED_SPANS` poles or
/// more, the boxes in a bounding-volume hierarchy.
struct SpanIndex { spans: Vec<usize>,boxes: Vec<crate::util::bvh::Bounds<3>>,samples: Vec<[V;SAMPLES]>,tree: Option<crate::util::bvh::Bvh<3>> }

/// The index of `b`'s spans, built once for the curve and kept in it (`CurveKept`).
fn span_index(b: &BSpline) -> &SpanIndex {
    b.kept().index.get(|| {
        let spans: Vec<usize> = (b.degree..b.poles.len()).filter(|&s| b.knots[s] < b.knots[s+1]).collect();
        let boxes: Vec<crate::util::bvh::Bounds<3>> = spans.iter().map(|&s| b.span_box(s)).collect();
        let samples = spans.iter().map(|&s| b.samples::<4>(s)).collect();
        let tree = (b.poles.len() >= INDEXED_SPANS).then(|| crate::util::bvh::Bvh::new(boxes.iter().copied()));
        SpanIndex {tree,boxes,samples,spans}
    })
}

/// **A net's knot spans indexed**: each span's parameters, boxed by its Bézier patch's control
/// points (`blossom`: the hull its surface lies in, close about it, where the net's own poles reach
/// over five spans each way), in a bounding-volume hierarchy a ray is read through (`general`), a
/// point is placed near (`Located::solid_place`) and a foot is sought in (`geom::net_inverse`).
/// `ways`: each way's spans, the knot each starts at and its Bézier points' weights over the poles
/// reaching it (`blossom_weights`), the span of the `i`th of u and the `j`th of v the
/// `i · ways[1].len() + j`th of `spans`.
pub(crate) struct NetIndex {
    pub spans: Vec<[[f64;2];2]>,pub boxes: Vec<crate::util::bvh::Bounds<3>>,pub tree: crate::util::bvh::Bvh<3>,
    pub ways: [Vec<(usize,Vec<Vec<f64>>)>;2],
}

/// **The index of `net`'s spans**, built once for the net and kept in it (`NetKept`). A net asked
/// for on several threads at once is indexed once, the others waiting for it: an edge's crossings
/// with every face are read on every core, and a sheet graded to 900 × 850 was indexed twice over,
/// two seconds each.
pub(crate) fn net_index(net: &crate::nurbs::Net) -> &NetIndex { net.kept().index.get(|| indexed(net)) }

/// **The tree of `net`'s poles** (each a box of no size, in the order of its rows), built once for
/// the net and kept in it as `net_index` keeps its spans': the nearest poles of a point off a sheet
/// (`geom::net_search`) read through it rather than over every pole.
pub(crate) fn net_poles(net: &crate::nurbs::Net) -> &crate::util::bvh::Bvh<3> {
    net.kept().poles.get(|| crate::util::bvh::Bvh::new(net.poles.iter().flatten().map(|&q| crate::util::bvh::Bounds {lo:q,hi:q})))
}

/// The fewest spans a net has for its index to be read on every core (`indexed`).
const INDEXED_APART: usize = 1 << 14;

/// `net`'s spans, each boxed by its Bézier points, indexed (`NetIndex`): each row's poles carried to
/// their Bézier points along each span of v once, then each span's along u — a large net's rows
/// and spans of u shared out among the cores, each read as alone, in order.
fn indexed(net: &crate::nurbs::Net) -> NetIndex {
    let (du,dv) = (net.du,net.dv);
    let (nu,nv) = (net.poles.len(),net.poles[0].len());
    let spans = |knots: &[f64],d: usize,n: usize| -> Vec<([f64;2],usize)> {
        (d..n).filter(|&k| knots[k+1] > knots[k]).map(|k| ([knots[k],knots[k+1]],k)).collect()
    };
    let (us,vs) = (spans(&net.uknots,du,nu),spans(&net.vknots,dv,nv));
    let apart = us.len()*vs.len() >= INDEXED_APART;
    // (a Bézier point is linear in the poles reaching its span, `blossom_weights`: each span's weights
    // once each way, then every row's and every column's points by them)
    let weights = |knots: &[f64],d: usize,spans: &[([f64;2],usize)]| -> Vec<Vec<Vec<f64>>> {
        spans.iter().map(|&(t,k)| (0..=d).map(|j| crate::nurbs::blossom_weights(knots,k,d,t,j)).collect()).collect()
    };
    let (wu,wv) = (weights(&net.uknots,du,&us),weights(&net.vknots,dv,&vs));
    // (a rational net's in homogeneous coordinates, each pole times its weight and the weight
    // fourth: its Bézier points are the weighted ones' over their weights, and with every weight
    // positive the span lies in their hull as a polynomial one does)
    type H = [f64;4];
    fn comb(w: &[f64],p: impl Fn(usize) -> H) -> H {
        let mut q = [0.;4];
        for (m,&c) in w.iter().enumerate() { let x = p(m); for i in 0..4 { q[i] += c*x[i] } }
        q
    }
    let lifted = |i: usize,j: usize| -> H {
        let (p,w) = (net.poles[i][j],net.weights.as_ref().map_or(1.,|w| w[i][j]));
        [w*p[0],w*p[1],w*p[2],w]
    };
    // rows[i][s(dv + 1) + j]: row i's Bézier point j over v's span s
    let rows: Vec<Vec<H>> = shared(nu,apart,|i| vs.iter().zip(&wv).flat_map(|(&(_,l),w)| {
        (0..=dv).map(move |j| comb(&w[j],|m| lifted(i,l-dv+m)))
    }).collect());
    let boxed: Vec<Vec<crate::util::bvh::Bounds<3>>> = shared(us.len(),apart,|a| {
        let (k,w) = (us[a].1,&wu[a]);
        (0..vs.len()).map(|s| {
            let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
            for j in 0..=dv {
                for i in 0..=du {
                    let q = comb(&w[i],|m| rows[k-du+m][s*(dv+1)+j]);
                    // (a weight not positive leaves the span in no hull of its points: boxed whole space)
                    if !(q[3] > 0.) { lo = [-1e300;3]; hi = [1e300;3]; continue }
                    for c in 0..3 { let x = q[c]/q[3]; lo[c] = lo[c].min(x); hi[c] = hi[c].max(x) }
                }
            }
            crate::util::bvh::Bounds {lo,hi}
        }).collect()
    });
    let out: Vec<[[f64;2];2]> = us.iter().flat_map(|&(su,_)| vs.iter().map(move |&(sv,_)| [su,sv])).collect();
    let bounds: Vec<crate::util::bvh::Bounds<3>> = boxed.into_iter().flatten().collect();
    let tree = crate::util::bvh::Bvh::new(bounds.iter().copied());
    let kept = |spans: &[([f64;2],usize)],w: Vec<Vec<Vec<f64>>>| spans.iter().map(|s| s.1).zip(w).collect();
    NetIndex {spans:out,tree,boxes:bounds,ways:[kept(&us,wu),kept(&vs,wv)]}
}

/// `f(0), …, f(n − 1)` in order, read on every core where `apart` — whether or not the caller is one
/// of `util::par`'s workers, which read their own work serially (`par::threads`): an index is asked
/// for inside such work, and every worker asking for it waits for it (`net_index`).
fn shared<R: Send>(n: usize,apart: bool,f: impl Fn(usize) -> R + Sync) -> Vec<R> {
    #[cfg(not(target_arch = "wasm32"))]
    if apart {
        let threads = crate::util::par::cores().min(n);
        if threads > 1 {
            let chunk = n.div_ceil(threads);
            let mut parts: Vec<Vec<R>> = Vec::new();
            std::thread::scope(|scope| {
                let handles: Vec<_> = (0..threads).map(|t| {
                    let f = &f;
                    scope.spawn(move || (t*chunk..((t+1)*chunk).min(n)).map(f).collect::<Vec<R>>())
                }).collect();
                parts = handles.into_iter().map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect();
            });
            return parts.into_iter().flatten().collect()
        }
    }
    let _ = apart;
    (0..n).map(f).collect()
}
