//! **A curve's or a surface's point as a Taylor series over a box** (#1121 §1): read in
//! `util::taylor`'s series with interval coefficients, every partial derivative up to the third
//! enclosed over the box the parameters' series hold — what a certificate needs past the first
//! derivatives `enclose` gives. Each kind is its own closed form written over `Num` (a spline by de
//! Boor's rule, span by span, the spans a box reaches each read over its part and their hull taken);
//! a definition answers for itself (`CurveDefinition::jet`, `SurfaceDefinition::jet`). None where a
//! kind has no such reading here (a traced curve, an offset or a tube) or the box leaves its domain:
//! what asked then holds nothing proved.
use crate::geom::{Curve,Frame,Surface};
use crate::nurbs::{span,BSpline,Net};
use crate::util::interval::{Iv,Jet,Num};
use crate::util::taylor::Tay;

/// A series with interval coefficients.
pub type J = Tay<Iv>;
/// A point or a vector of them.
pub type J3 = [J;3];

fn c(x: f64) -> J { J::of(x) }

/// `f`'s point at local coordinates `l`.
pub fn frame_at(f: &Frame,l: J3) -> J3 { std::array::from_fn(|k| c(f.o[k])+l[0].scaled(f.x[k])+l[1].scaled(f.y[k])+l[2].scaled(f.z[k])) }
/// `f`'s direction with local components `l`.
pub fn frame_dir(f: &Frame,l: J3) -> J3 { std::array::from_fn(|k| l[0].scaled(f.x[k])+l[1].scaled(f.y[k])+l[2].scaled(f.z[k])) }

/// The series `t` with its value held to `[lo, hi]` (a part of the box it encloses): its rates the
/// same, enclosures still of every point of the part.
pub fn held(t: J,lo: f64,hi: f64) -> J { let mut x = t; x.c[0] = Iv::new(lo,hi); x }

/// Coefficientwise hull: a series enclosing both.
pub fn hull(a: J,b: J) -> J { Tay {c:std::array::from_fn(|i| a.c[i].hull(b.c[i]))} }
fn hull3(a: J3,b: J3) -> J3 { std::array::from_fn(|k| hull(a[k],b[k])) }

/// `t`'s value split at the breaks inside it: each part's series, held there.
fn parts(t: J,breaks: &[f64]) -> Option<Vec<J>> {
    let [lo,hi] = t.c[0].bounds()?;
    let mut cuts: Vec<f64> = breaks.iter().copied().filter(|&b| b > lo && b < hi).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut ends = vec![lo];
    ends.extend(cuts);
    ends.push(hi);
    Some(ends.windows(2).map(|w| held(t,w[0],w[1])).collect())
}

/// **De Boor's rule over `Num`**: the homogeneous point (`w x`, `w`) of degree `p` over `knots` in
/// `span` at `t`, the poles read by `pole`.
fn de_boor(p: usize,knots: &[f64],span: usize,t: J,pole: &dyn Fn(usize) -> [J;4]) -> [J;4] {
    let mut d: Vec<[J;4]> = (0..=p).map(|j| pole(span-p+j)).collect();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = span-p+j;
            let den = knots[i+p+1-r]-knots[i];
            let alpha = if den > 0. { (t-c(knots[i]))/c(den) } else { c(0.) };
            // (`d₀ + α (d₁ − d₀)`, not `(1 − α) d₀ + α d₁`: read in intervals the second widens by the
            // poles' size times `α`'s width, the first by their difference's — on a spline all but
            // straight, of many knots, the one the other's width over a thousand)
            d[j] = std::array::from_fn(|k| d[j-1][k]+alpha*(d[j][k]-d[j-1][k]));
        }
    }
    d[p]
}

/// A spline curve's poles homogeneous.
fn homogeneous(b: &BSpline,i: usize) -> [J;4] {
    let w = b.weights.as_ref().map_or(1.,|w| w[i]);
    let p = b.poles[i];
    [c(p[0]*w),c(p[1]*w),c(p[2]*w),c(w)]
}

/// The projection of a homogeneous point.
fn projected(h: [J;4],rational: bool) -> J3 { if rational { std::array::from_fn(|k| h[k]/h[3]) } else { [h[0],h[1],h[2]] } }

/// **A spline curve's point at `t`**: each span `t` reaches read over its part, their hull. None
/// past its domain, and round its seam where it is read round it.
pub fn bspline(b: &BSpline,t: J) -> Option<J3> {
    let [lo,hi] = b.domain();
    let [a,z] = t.c[0].bounds()?;
    if a < lo || z > hi { return None }
    let n = b.poles.len();
    let mut out: Option<J3> = None;
    for part in parts(t,&b.knots[b.degree+1..n])? {
        let m = part.c[0].mid();
        let s = span(b.degree,&b.knots,n,m);
        let h = de_boor(b.degree,&b.knots,s,part,&|i| homogeneous(b,i));
        let x = projected(h,b.weights.is_some());
        out = Some(match out { None => x,Some(o) => hull3(o,x) });
    }
    out
}

/// **A spline sheet's point at `(u, v)`**: de Boor's rule along `v` for each row the `u` span
/// reaches, then along `u`; each pair of spans the box reaches read over its part, their hull.
pub fn net(n: &Net,u: J,v: J) -> Option<J3> {
    let [[u0,u1],[v0,v1]] = n.domain();
    let ([ua,uz],[va,vz]) = (u.c[0].bounds()?,v.c[0].bounds()?);
    if ua < u0 || uz > u1 || va < v0 || vz > v1 { return None }
    let (nu,nv) = (n.poles.len(),n.poles[0].len());
    let rational = n.weights.is_some();
    let mut out: Option<J3> = None;
    for pu in parts(u,&n.uknots[n.du+1..nu])? {
        for pv in parts(v,&n.vknots[n.dv+1..nv])? {
            let su = span(n.du,&n.uknots,nu,pu.c[0].mid());
            let sv = span(n.dv,&n.vknots,nv,pv.c[0].mid());
            let row = |i: usize| -> [J;4] {
                de_boor(n.dv,&n.vknots,sv,pv,&|j| {
                    let w = n.weights.as_ref().map_or(1.,|w| w[i][j]);
                    let p = n.poles[i][j];
                    [c(p[0]*w),c(p[1]*w),c(p[2]*w),c(w)]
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
pub fn curve(cv: &Curve,t: J) -> Option<J3> {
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
        Curve::Defined(d) => d.jet(t),
        Curve::Traced(_) => None,
    }
}

/// **A surface's point at `(u, v)`** (see the module).
pub fn surface(s: &Surface,u: J,v: J) -> Option<J3> {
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
            let d: J3 = std::array::from_fn(|k| x[k]-c(f.o[k]));
            let q: J3 = [0,1,2].map(|k| { let e = [f.x,f.y,f.z][k]; d[0].scaled(e[0])+d[1].scaled(e[1])+d[2].scaled(e[2]) });
            let (su,cu) = u.sin_cos();
            Some(frame_at(f,[q[0]*cu-q[1]*su,q[0]*su+q[1]*cu,q[2]]))
        }
        Surface::BSpline(_,n) => net(n,u,v),
        Surface::Affine(m) => {
            let p = surface(&m.of,u,v)?;
            Some(std::array::from_fn(|i| c(m.map.t[i])+p[0].scaled(m.map.m[i][0])+p[1].scaled(m.map.m[i][1])+p[2].scaled(m.map.m[i][2])))
        }
        Surface::Defined(_,d) => d.jet(u,v),
        Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

/// **An exactly read curve's point** (`turned::Exact`): its local jet read in series, placed by its
/// frame.
pub fn exact<E: crate::turned::Exact>(e: &E,t: J) -> J3 {
    let l = e.local(Jet::at(t));
    frame_at(e.frame(),l.map(|j| j.v))
}

/// A rotation and a translation in series: the pose `x ↦ r x + p`.
pub type Posed = ([J3;3],J3);

/// **A trajectory's pose at `s` in series** (`trajectory::Trajectory::pose`, read over a box):
/// a screw by Rodrigues' formula about its axis and its rise along it, one seen from another as
/// `observer⁻¹ · source`, a twist placed after its pose, a path of pieces by the piece the box lies
/// in. None for a paced path and any other motion, and for a box over a join of pieces.
pub fn motion(path: &crate::trajectory::Trajectory,s: J) -> Option<Posed> {
    use crate::trajectory::Trajectory;
    match path {
        Trajectory::Twist(screw) => Some(screw_pose(screw,s)),
        Trajectory::Relative {source,observer} => {
            let (ra,pa) = motion(source,s)?;
            let (rb,pb) = motion(observer,s)?;
            // (`rbᵀ ra`, `rbᵀ (pa − pb)`)
            let r: [J3;3] = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).fold(c(0.),|acc,k| acc+rb[k][i]*ra[k][j])));
            let d: J3 = std::array::from_fn(|k| pa[k]-pb[k]);
            let p: J3 = std::array::from_fn(|i| (0..3).fold(c(0.),|acc,k| acc+rb[k][i]*d[k]));
            Some((r,p))
        }
        Trajectory::Placed {twist,at} => {
            let (rt,pt) = screw_pose(twist,s);
            let r: [J3;3] = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).fold(c(0.),|acc,k| acc+rt[i][k].scaled(at.r[k][j]))));
            let p: J3 = std::array::from_fn(|i| (0..3).fold(pt[i],|acc,k| acc+rt[i][k].scaled(at.p[k])));
            Some((r,p))
        }
        Trajectory::Pieces(pieces) => {
            let [lo,hi] = s.c[0].bounds()?;
            let piece = pieces.pieces().iter().find(|p| p.over[0] <= lo && hi <= p.over[1])?;
            motion(&piece.path,s)
        }
        Trajectory::Paced {..} | Trajectory::General(_) => None,
    }
}

/// A screw's pose at `s` (`Screw::pose`): turned `ratio · s` about its axis, risen
/// `advance · s / τ` along it.
fn screw_pose(screw: &crate::trajectory::Screw,s: J) -> Posed {
    let a = screw.axis;
    let (sn,cs) = s.scaled(screw.ratio).sin_cos();
    let one = c(1.)-cs;
    let k = [[0.,-a[2],a[1]],[a[2],0.,-a[0]],[-a[1],a[0],0.]];
    let r: [J3;3] = std::array::from_fn(|i| std::array::from_fn(|j|
        (if i == j { cs } else { c(0.) })+one.scaled(a[i]*a[j])+sn.scaled(k[i][j])));
    let o = screw.origin;
    let rise = s.scaled(screw.advance/std::f64::consts::TAU);
    let p: J3 = std::array::from_fn(|i| c(o[i])-(0..3).fold(c(0.),|acc,j| acc+r[i][j].scaled(o[j]))+rise.scaled(a[i]));
    (r,p)
}

/// **The body twist of a pose in series of the roll, variable `k`** (`Twist::body`): `ω` the
/// axial vector of `rᵀ ∂r/∂s`, `v₀ = rᵀ ∂p/∂s` — a series one order shorter (its cubic no
/// derivative of it, `Tay::partial`).
pub fn body(pose: &Posed,k: usize) -> (J3,J3) {
    let (r,p) = pose;
    let dr: [J3;3] = std::array::from_fn(|i| std::array::from_fn(|j| r[i][j].partial(k)));
    let m = |i: usize,j: usize| (0..3).fold(c(0.),|acc,l| acc+r[l][i]*dr[l][j]);
    let omega = [(m(2,1)-m(1,2)).scaled(0.5),(m(0,2)-m(2,0)).scaled(0.5),(m(1,0)-m(0,1)).scaled(0.5)];
    let v0: J3 = std::array::from_fn(|i| (0..3).fold(c(0.),|acc,l| acc+r[l][i]*p[l].partial(k)));
    (omega,v0)
}
