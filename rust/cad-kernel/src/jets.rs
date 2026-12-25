//! **A curve's or a surface's point, and a motion's pose, as a Taylor series over a box** (#1121 §1):
//! read in `util::taylor`'s series, every partial derivative up to the third — what a certificate
//! needs past the first derivatives `enclose` gives. The series' coefficients are a `Coef`: intervals,
//! each enclosing its derivative over the whole box; Taylor models (`util::model`), each a quadratic in
//! the box's coordinates and a radius about it, which keep what an interval forgets of where in the box
//! a number came from; or floats, a point's derivatives exactly read. Each kind is its own closed form
//! written over `Num` (a spline by de Boor's rule, span by span, the spans a box reaches each read
//! over its part and their hull taken); a definition answers for itself in models
//! (`CurveDefinition::jet`, `SurfaceDefinition::jet`), which the other coefficients pass through. None
//! where a kind has no such reading here (a traced curve, an offset or a tube) or the box leaves its
//! domain: what asked then holds nothing proved.
use crate::geom::{Curve,Frame,Surface};
use crate::nurbs::{span,BSpline,Net};
use crate::util::interval::{Iv,Jet,Num};
use crate::util::model::Model;
use crate::util::taylor::Tay;

/// **What a series' coefficients are**: a `Num` with a hull of two (enclosing both), a hold to a part
/// of its box where it can be held, and its passage to and from a model.
pub trait Coef: Num {
    /// Enclosing both.
    fn hull(self,b: Self) -> Self;
    /// Held to `[lo, hi]`, a part of the box it ranges over, where it can be (an interval); else as
    /// it is (a model, a float: still enclosing every point of the part).
    fn held(self,lo: f64,hi: f64) -> Self;
    /// It as a model.
    fn model(self) -> Model;
    /// A model as one.
    fn of_model(m: Model) -> Self;
    /// **A defined curve's point at `t`**: its `jet`, in models (`CurveDefinition::jet_at` in
    /// floats).
    fn defined_curve(d: &dyn crate::geom::CurveDefinition,t: S<Self>) -> Option<S3<Self>> {
        d.jet(modelled(t)).map(unmodelled)
    }
    /// **A defined surface's point at `(u, v)`**: its `jet`, in models (`SurfaceDefinition::jet_at`
    /// in floats).
    fn defined_surface(d: &dyn crate::geom::SurfaceDefinition,u: S<Self>,v: S<Self>) -> Option<S3<Self>> {
        d.jet(modelled(u),modelled(v)).map(unmodelled)
    }
}

impl Coef for Iv {
    fn hull(self,b: Iv) -> Iv { Iv::hull(self,b) }
    fn held(self,lo: f64,hi: f64) -> Iv { Iv::new(lo,hi) }
    fn model(self) -> Model { Model::from_iv(self) }
    fn of_model(m: Model) -> Iv { m.range() }
}

impl Coef for Model {
    /// `self`, its radius grown by the most the other stands off it: at a point where the function is
    /// `b`'s, it is `self` there plus `b − self`.
    fn hull(self,b: Model) -> Model {
        let d = (b-self).range();
        let mut out = self;
        out.r = if d.bounds().is_some() { self.r+d.mag() } else { f64::INFINITY };
        out
    }
    fn held(self,_: f64,_: f64) -> Model { self }
    fn model(self) -> Model { self }
    fn of_model(m: Model) -> Model { m }
}

impl Coef for f64 {
    /// A point is read over one part: the first.
    fn hull(self,_: f64) -> f64 { self }
    fn held(self,_: f64,_: f64) -> f64 { self }
    fn model(self) -> Model { Model::constant(self) }
    fn of_model(m: Model) -> f64 { m.c[0] }
    fn defined_curve(d: &dyn crate::geom::CurveDefinition,t: S<f64>) -> Option<S3<f64>> { d.jet_at(t) }
    fn defined_surface(d: &dyn crate::geom::SurfaceDefinition,u: S<f64>,v: S<f64>) -> Option<S3<f64>> { d.jet_at(u,v) }
}

/// A defined curve's `jet` read at the point `t` (`CurveDefinition::jet_at`'s default).
pub(crate) fn at_point1<D: crate::geom::CurveDefinition + ?Sized>(d: &D,t: S<f64>) -> Option<S3<f64>> { d.jet(modelled(t)).map(unmodelled) }
/// A defined surface's `jet` read at the point `(u, v)` (`SurfaceDefinition::jet_at`'s default).
pub(crate) fn at_point2<D: crate::geom::SurfaceDefinition + ?Sized>(d: &D,u: S<f64>,v: S<f64>) -> Option<S3<f64>> {
    d.jet(modelled(u),modelled(v)).map(unmodelled)
}

/// A series of coefficients `C`, and a point or a vector of them.
pub type S<C> = Tay<C>;
pub type S3<C> = [Tay<C>;3];
/// A series with interval coefficients.
pub type J = Tay<Iv>;
/// A point or a vector of them.
pub type J3 = [J;3];
/// A series of models, and a point of them: what a definition answers in.
pub type M = Tay<Model>;
pub type M3 = [M;3];

fn c<C: Coef>(x: f64) -> S<C> { S::of(x) }

/// A series as one of models, and back.
fn modelled<C: Coef>(t: S<C>) -> M { Tay {c:t.c.map(C::model)} }
fn unmodelled<C: Coef>(m: M3) -> S3<C> { m.map(|x| Tay {c:x.c.map(C::of_model)}) }

/// `f`'s point at local coordinates `l`.
pub fn frame_at<C: Coef>(f: &Frame,l: S3<C>) -> S3<C> { std::array::from_fn(|k| c(f.o[k])+l[0].scaled(f.x[k])+l[1].scaled(f.y[k])+l[2].scaled(f.z[k])) }
/// `f`'s direction with local components `l`.
pub fn frame_dir<C: Coef>(f: &Frame,l: S3<C>) -> S3<C> { std::array::from_fn(|k| l[0].scaled(f.x[k])+l[1].scaled(f.y[k])+l[2].scaled(f.z[k])) }

/// The series `t` with its value held to `[lo, hi]` (a part of the box it encloses): its rates the
/// same, enclosures still of every point of the part.
pub fn held<C: Coef>(t: S<C>,lo: f64,hi: f64) -> S<C> { let mut x = t; x.c[0] = x.c[0].held(lo,hi); x }

/// Coefficientwise hull: a series enclosing both.
pub fn hull<C: Coef>(a: S<C>,b: S<C>) -> S<C> { Tay {c:std::array::from_fn(|i| Coef::hull(a.c[i],b.c[i]))} }
fn hull3<C: Coef>(a: S3<C>,b: S3<C>) -> S3<C> { std::array::from_fn(|k| hull(a[k],b[k])) }

/// `[lo, hi]` split at the breaks inside it: each part's series, `t` held there, and its middle.
fn parts<C: Coef>(t: S<C>,[lo,hi]: [f64;2],breaks: &[f64]) -> Vec<(S<C>,f64)> {
    let mut cuts: Vec<f64> = breaks.iter().copied().filter(|&b| b > lo && b < hi).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut ends = vec![lo];
    ends.extend(cuts);
    ends.push(hi);
    ends.windows(2).map(|w| (held(t,w[0],w[1]),0.5*(w[0]+w[1]))).collect()
}

/// **De Boor's rule over `Num`**: the homogeneous point (`w x`, `w`) of degree `p` over `knots` in
/// `span` at `t`, the poles read by `pole`.
fn de_boor<C: Coef>(p: usize,knots: &[f64],span: usize,t: S<C>,pole: &dyn Fn(usize) -> [S<C>;4]) -> [S<C>;4] {
    let mut d: Vec<[S<C>;4]> = (0..=p).map(|j| pole(span-p+j)).collect();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = span-p+j;
            // Keep the subtraction inside the coefficient arithmetic:
            // a rounded knot difference is not an interval enclosure.
            let hi = knots[i+p+1-r];
            let alpha = if hi > knots[i] { (t-c(knots[i]))/S::constant(C::of(hi)-C::of(knots[i])) } else { c(0.) };
            // (`d₀ + α (d₁ − d₀)`, not `(1 − α) d₀ + α d₁`: read in intervals the second widens by the
            // poles' size times `α`'s width, the first by their difference's — on a spline all but
            // straight, of many knots, the one the other's width over a thousand)
            d[j] = std::array::from_fn(|k| d[j-1][k]+alpha*(d[j][k]-d[j-1][k]));
        }
    }
    d[p]
}

/// **A span's polynomial about `m` in powers of `t − m`**, each coefficient enclosed in intervals:
/// the `k`-th is `C(p, k)` times the span's blossom at `m` taken `p − k` times and the unit direction
/// `k` times — de Boor's rule whose first `k` steps difference (`(d₁ − d₀) / gap`) where the rest
/// interpolate. Read so, a spline of many spans is enclosed over a part of one in a polynomial of
/// its own, by Horner's rule, where de Boor's rule run in series of models carries each step's
/// product through every coefficient (`bspline`, a hundred times the work).
fn powers(p: usize,knots: &[f64],span: usize,m: f64,pole: &dyn Fn(usize) -> [Iv;4]) -> Vec<[Iv;4]> {
    (0..=p).map(|k| {
        let mut d: Vec<[Iv;4]> = (0..=p).map(|j| pole(span-p+j)).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span-p+j;
                let gap = Iv::point(knots[i+p+1-r])-Iv::point(knots[i]);
                d[j] = std::array::from_fn(|q| {
                    let rise = d[j][q]-d[j-1][q];
                    if r <= k { rise/gap } else { d[j-1][q]+(Iv::point(m)-Iv::point(knots[i]))/gap*rise }
                });
            }
        }
        d[p].map(|x| x.times(choose(p,k)))
    }).collect()
}

/// **`b`'s spans' polynomials about their middles** (`powers`), read once and kept in it
/// (`nurbs::CurveKept`): by the span's knot less the degree.
fn spans(b: &BSpline) -> &Vec<Vec<[Iv;4]>> {
    b.kept().powers.get(|| {
        let p = b.degree;
        let w = |i: usize| b.weights.as_ref().map_or(1.,|w| w[i]);
        (p..b.poles.len()).map(|s| powers(p,&b.knots,s,0.5*(b.knots[s]+b.knots[s+1]),&|i| {
            let (q,w) = (b.poles[i],w(i));
            let weighted = |x| if w == 1. { Iv::point(x) } else { Iv::point(x).times(w) };
            [weighted(q[0]),weighted(q[1]),weighted(q[2]),Iv::point(w)]
        })).collect()
    })
}

/// The binomial coefficient `C(n, k)`.
fn choose(n: usize,k: usize) -> f64 { (0..k).fold(1.,|c,i| c*(n-i) as f64/(i+1) as f64) }

/// The projection of a homogeneous point.
fn projected<C: Coef>(h: [S<C>;4],rational: bool) -> S3<C> { if rational { std::array::from_fn(|k| h[k]/h[3]) } else { [h[0],h[1],h[2]] } }

/// **A spline curve's point at `t`**: each span `t` reaches read over its part, their hull. None
/// past its domain, and round its seam where it is read round it.
pub fn bspline<C: Coef>(b: &BSpline,t: S<C>) -> Option<S3<C>> {
    let [lo,hi] = b.domain();
    let [a,z] = t.c[0].iv().bounds()?;
    if a < lo || z > hi { return None }
    spans_over(b,t,[a,z],[true;3])
}

/// **Ordinate `k` of a spline curve's point at `t`, read by the spans of `[l, h]` alone** (within its
/// domain): `t` held to each span's part where it can be (an interval); a model, held to nothing,
/// read by each span's polynomial over the whole of its box — what a caller hulls with what the
/// curve is past `[l, h]` (a side run on past its end, `swept::fold`). The one ordinate, and the
/// weight it is divided by, read and no other.
pub fn bspline_over<C: Coef>(b: &BSpline,t: S<C>,[l,h]: [f64;2],k: usize) -> Option<S<C>> {
    if k >= 3 { return None }
    Some(spans_over(b,t,[l,h],[k == 0,k == 1,k == 2])?[k])
}

/// **The ordinates `want`s of a spline curve's point at `t`, by the spans of `[l, h]`**
/// (`bspline_over`), each the hull over the spans; an ordinate not wanted nought.
fn spans_over<C: Coef>(b: &BSpline,t: S<C>,[l,h]: [f64;2],want: [bool;3]) -> Option<S3<C>> {
    let [lo,hi] = b.domain();
    if !(lo <= l && l <= h && h <= hi) { return None }
    let n = b.poles.len();
    let mut out: Option<S3<C>> = None;
    let p = b.degree;
    for (part,m) in parts(t,[l,h],&b.knots[p+1..n]) {
        let s = span(p,&b.knots,n,m);
        let c = &spans(b)[s-p];
        // the span's polynomial about its middle `m`, in powers of `τ = t − m`: its first four
        // Taylor coefficients at the part's value by Horner's rule, carried by the rest of `t`
        let tau = part.c[0]-C::of(0.5*(b.knots[s]+b.knots[s+1]));
        let r = part.rest();
        let h = |q: usize| -> S<C> {
            let f: [C;4] = std::array::from_fn(|j| {
                if j > p { return C::of(0.) }
                let mut acc = C::from_iv(c[p][q].times(choose(p,j)));
                for k in (j..p).rev() { acc = acc*tau+C::from_iv(c[k][q].times(choose(k,j))) }
                acc
            });
            Tay::series(r,f)
        };
        let w = b.weights.as_ref().map(|_| h(3));
        let x: S3<C> = std::array::from_fn(|q| {
            if !want[q] { return Tay::constant(C::of(0.)) }
            match w { Some(w) => h(q)/w,None => h(q) }
        });
        out = Some(match out { None => x,Some(o) => hull3(o,x) });
    }
    out
}

/// **A spline sheet's point at `(u, v)`**: de Boor's rule along `v` for each row the `u` span
/// reaches, then along `u`; each pair of spans the box reaches read over its part, their hull.
pub fn net<C: Coef>(n: &Net,u: S<C>,v: S<C>) -> Option<S3<C>> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let ([ua,uz],[va,vz]) = (u.c[0].iv().bounds()?,v.c[0].iv().bounds()?);
    if ua < u0 || uz > u1 || va < v0 || vz > v1 { return None }
    let (nu,nv) = (n.poles.len(),n.poles[0].len());
    let rational = n.weights.is_some();
    let mut out: Option<S3<C>> = None;
    for (pu,mu) in parts(u,[ua,uz],&n.uknots[n.du+1..nu]) {
        for (pv,mv) in parts(v,[va,vz],&n.vknots[n.dv+1..nv]) {
            let su = span(n.du,&n.uknots,nu,mu);
            let sv = span(n.dv,&n.vknots,nv,mv);
            let row = |i: usize| -> [S<C>;4] {
                de_boor(n.dv,&n.vknots,sv,pv,&|j| {
                    let w = n.weights.as_ref().map_or(1.,|w| w[i][j]);
                    let p = n.poles[i][j];
                    let weighted = |x| if w == 1. { c(x) } else { S::constant(C::of(x).scaled(w)) };
                    [weighted(p[0]),weighted(p[1]),weighted(p[2]),c(w)]
                })
            };
            let h = de_boor(n.du,&n.uknots,su,pu,&row);
            let x = projected(h,rational);
            out = Some(match out { None => x,Some(o) => hull3(o,x) });
        }
    }
    out
}

/// **A curve's point at `t`** (see the module).
pub fn curve<C: Coef>(cv: &Curve,t: S<C>) -> Option<S3<C>> {
    match cv {
        Curve::Line {p,d} => Some(std::array::from_fn(|k| c(p[k])+t.scaled(d[k]))),
        Curve::Circle(f,r) => { let (s,co) = t.sin_cos(); Some(frame_at(f,[co.scaled(*r),s.scaled(*r),c(0.)])) }
        Curve::Ellipse(f,a,b) => { let (s,co) = t.sin_cos(); Some(frame_at(f,[co.scaled(*a),s.scaled(*b),c(0.)])) }
        Curve::BSpline(b) => if b.periodic { None } else { bspline(b,t) },
        Curve::Affine(m) => {
            // the preimage's parameter `(t − b)/a`, its point mapped
            let local = (t-c(m.at[1]))/c(m.at[0]);
            let p = curve(&m.of,local)?;
            Some(std::array::from_fn(|i| c(m.map.t[i])+p[0].scaled(m.map.m[i][0])+p[1].scaled(m.map.m[i][1])+p[2].scaled(m.map.m[i][2])))
        }
        Curve::Defined(d) => C::defined_curve(&**d,t),
        Curve::Traced(_) => None,
    }
}

/// A surface definition takes Taylor models, including when a cut reads
/// its underlying surface directly in intervals.
pub(crate) fn defined_surface<C: Coef>(d: &dyn crate::geom::SurfaceDefinition,u: S<C>,v: S<C>) -> Option<S3<C>> {
    C::defined_surface(d,u,v)
}

/// **A surface's point at `(u, v)`** (see the module).
pub fn surface<C: Coef>(s: &Surface,u: S<C>,v: S<C>) -> Option<S3<C>> {
    match s {
        Surface::Plane(f) => Some(frame_at(f,[u,v,c(0.)])),
        Surface::Cylinder(f,r) => { let (su,cu) = u.sin_cos(); Some(frame_at(f,[cu.scaled(*r),su.scaled(*r),v])) }
        Surface::Cone(f,r,a) => {
            use crate::util::fmath::Det;
            let (sa,ca) = a.dsin_cos();
            let (su,cu) = u.sin_cos();
            let q = c(*r)+v.scaled(sa);
            Some(frame_at(f,[q*cu,q*su,v.scaled(ca)]))
        }
        Surface::Sphere(f,r) => {
            let ((su,cu),(sv,cv)) = (u.sin_cos(),v.sin_cos());
            Some(frame_at(f,[(cv*cu).scaled(*r),(cv*su).scaled(*r),sv.scaled(*r)]))
        }
        Surface::Torus(f,big,r) => {
            let ((su,cu),(sv,cv)) = (u.sin_cos(),v.sin_cos());
            let q = c(*big)+cv.scaled(*r);
            Some(frame_at(f,[q*cu,q*su,sv.scaled(*r)]))
        }
        Surface::Extrusion(f,cv) => { let x = curve(cv,u)?; Some(std::array::from_fn(|k| x[k]+v.scaled(f.z[k]))) }
        Surface::Revolution(f,cv) => {
            // the meridian's point in the frame, turned by `u` about its `z`
            let x = curve(cv,v)?;
            let d: S3<C> = std::array::from_fn(|k| x[k]-c(f.o[k]));
            let q: S3<C> = [0,1,2].map(|k| { let e = [f.x,f.y,f.z][k]; d[0].scaled(e[0])+d[1].scaled(e[1])+d[2].scaled(e[2]) });
            let (su,cu) = u.sin_cos();
            Some(frame_at(f,[q[0]*cu-q[1]*su,q[0]*su+q[1]*cu,q[2]]))
        }
        Surface::BSpline(_,n) => net(n,u,v),
        Surface::Affine(m) => {
            let p = surface(&m.of,u,v)?;
            Some(std::array::from_fn(|i| c(m.map.t[i])+p[0].scaled(m.map.m[i][0])+p[1].scaled(m.map.m[i][1])+p[2].scaled(m.map.m[i][2])))
        }
        Surface::Defined(_,d) => defined_surface(&**d,u,v),
        Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

/// **An exactly read curve's point** (`turned::Exact`): its local jet read in series, placed by its
/// frame.
pub fn exact<C: Coef,E: crate::turned::Exact>(e: &E,t: S<C>) -> S3<C> {
    let l = e.local(Jet::at(t));
    frame_at(e.frame(),l.map(|j| j.v))
}

/// A rotation and a translation in series: the pose `x ↦ r x + p`.
pub type Posed<C> = ([S3<C>;3],S3<C>);

/// **A trajectory's pose at `s` in series** (`trajectory::Trajectory::pose`, read over a box):
/// a screw by Rodrigues' formula about its axis and its rise along it, one seen from another as
/// `observer⁻¹ · source`, a twist placed after its pose, a path of pieces by the piece the box lies
/// in. None for a paced path and any other motion, and for a box over a join of pieces.
pub fn motion<C: Coef>(path: &crate::trajectory::Trajectory,s: S<C>) -> Option<Posed<C>> {
    use crate::trajectory::Trajectory;
    match path {
        Trajectory::Twist(screw) => Some(screw_pose(screw,s)),
        Trajectory::Relative {source,observer} => {
            let (ra,pa) = motion(source,s)?;
            let (rb,pb) = motion(observer,s)?;
            // (`rbᵀ ra`, `rbᵀ (pa − pb)`)
            let r: [S3<C>;3] = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).fold(c(0.),|acc,k| acc+rb[k][i]*ra[k][j])));
            let d: S3<C> = std::array::from_fn(|k| pa[k]-pb[k]);
            let p: S3<C> = std::array::from_fn(|i| (0..3).fold(c(0.),|acc,k| acc+rb[k][i]*d[k]));
            Some((r,p))
        }
        Trajectory::Placed {twist,at} => {
            let (rt,pt) = screw_pose(twist,s);
            let r: [S3<C>;3] = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).fold(c(0.),|acc,k| acc+rt[i][k].scaled(at.r[k][j]))));
            let p: S3<C> = std::array::from_fn(|i| (0..3).fold(pt[i],|acc,k| acc+rt[i][k].scaled(at.p[k])));
            Some((r,p))
        }
        Trajectory::Pieces(pieces) => {
            let [lo,hi] = s.c[0].iv().bounds()?;
            let piece = pieces.pieces().iter().find(|p| p.over[0] <= lo && hi <= p.over[1])?;
            motion(&piece.path,s)
        }
        Trajectory::Paced {..} | Trajectory::General(_) => None,
    }
}

/// A screw's pose at `s` (`Screw::pose`): turned `ratio · s` about its axis, risen
/// `advance · s / τ` along it.
fn screw_pose<C: Coef>(screw: &crate::trajectory::Screw,s: S<C>) -> Posed<C> {
    let a = screw.axis;
    let (sn,cs) = s.scaled(screw.ratio).sin_cos();
    let one = c(1.)-cs;
    let k = [[0.,-a[2],a[1]],[a[2],0.,-a[0]],[-a[1],a[0],0.]];
    let r: [S3<C>;3] = std::array::from_fn(|i| std::array::from_fn(|j|
        (if i == j { cs } else { c(0.) })+one.scaled(a[i]*a[j])+sn.scaled(k[i][j])));
    let o = screw.origin;
    let rise = s.scaled(screw.advance/std::f64::consts::TAU);
    let p: S3<C> = std::array::from_fn(|i| c(o[i])-(0..3).fold(c(0.),|acc,j| acc+r[i][j].scaled(o[j]))+rise.scaled(a[i]));
    (r,p)
}

/// The body twist as a series in the roll. For two screws, subtract the
/// observer's velocity at the source's moving origin, expressed in the
/// source frame. Forming the relative pose first would multiply rotations
/// by their own transposes, losing their cancellation over a box.
pub fn twist<C: Coef>(path: &crate::trajectory::Trajectory,roll: C,k: usize) -> Option<(S3<C>,S3<C>)> {
    use crate::trajectory::Trajectory;
    use crate::util::taylor::{constant3,cross};
    let s = S::var(k,roll);
    let screw = |t: &crate::trajectory::Screw| {
        let w = t.axis.map(|x| S::<C>::of(x).scaled(t.ratio));
        let turned = cross(w,constant3(t.origin));
        let rise = S::<C>::of(t.advance)/S::of(std::f64::consts::TAU);
        (w,std::array::from_fn::<_,3,_>(|i| rise.scaled(t.axis[i])-turned[i]))
    };
    if let Trajectory::Twist(t) = path { return Some(screw(t)) }
    if let Trajectory::Relative {source,observer} = path {
        if let (Trajectory::Twist(a),Trajectory::Twist(b)) = (&**source,&**observer) {
            let (wa,va) = screw(a);
            let (wb,vb) = screw(b);
            let (r,p) = screw_pose(a,s);
            let d = cross(wb,p);
            let back = |x: S3<C>,y: S3<C>| std::array::from_fn(|i|
                (0..3).fold(x[i],|v,j| v-r[j][i]*y[j]));
            return Some((back(wa,wb),back(va,std::array::from_fn(|i| vb[i]+d[i]))))
        }
    }
    Some(body(&motion(path,s)?,k))
}

/// **The body twist of a pose in series of the roll, variable `k`** (`Twist::body`): `ω` the
/// axial vector of `rᵀ ∂r/∂s`, `v₀ = rᵀ ∂p/∂s` — a series one order shorter (its cubic no
/// derivative of it, `Tay::partial`).
pub fn body<C: Coef>(pose: &Posed<C>,k: usize) -> (S3<C>,S3<C>) {
    let (r,p) = pose;
    let dr: [S3<C>;3] = std::array::from_fn(|i| std::array::from_fn(|j| r[i][j].partial(k)));
    let m = |i: usize,j: usize| (0..3).fold(c(0.),|acc,l| acc+r[l][i]*dr[l][j]);
    let omega = [(m(2,1)-m(1,2)).scaled(0.5),(m(0,2)-m(2,0)).scaled(0.5),(m(1,0)-m(0,1)).scaled(0.5)];
    let v0: S3<C> = std::array::from_fn(|i| (0..3).fold(c(0.),|acc,l| acc+r[l][i]*p[l].partial(k)));
    (omega,v0)
}
