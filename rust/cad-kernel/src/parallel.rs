//! **A curve on a surface carried along the surface's normal, exactly** (`Curve::Parallel`): every
//! point `q(t)` of a curve lying on a surface `base` moved `d` along its unit normal at its foot,
//! `q(t) + d N(u(t), v(t))`, onto `under`, the surface standing `d` off `base` over the same
//! parameters (`Surface::normal_moved`: a cone's, a torus's, a B-spline sheet's offset,
//! `Surface::Offset`) — whose edge moved with its face (`offset::carried_sweep`) is no curve of
//! the kernel's own kinds (a parabola's offset is of degree six and has no rational parameter, an
//! ellipse's on a cone is no conic). A face moved keeps its pcurves and the curve keeps its
//! parameter: `t` here is `t` on the curve it was carried from, and the ruling joining the two at
//! one `t` is the normal there — what a wall the edge sweeps is ruled along (`geom::Blend`). Its
//! point is `q + (P − B)` at the foot `(u, v)` of `q`, `P` the offset's point and `B` the base's,
//! so it stands exactly `d` off `q` along the normal however finely the foot settles; its rate
//! `q' + (P_u − B_u) u' + (P_v − B_v) v'`, `(u', v')` the curve's rate read in the parameters, the
//! offset's partials Weingarten's (`Surface::d1`); its second rate a central difference of the
//! first, as a loft's rail's. The foot and its rate are the face's pcurve's where it has one in
//! closed form (`Foot`, a line or a curve of the parameters), and otherwise `q` inverted onto
//! `base` and its rate solved there.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::geom::{Box3,Curve,Rigid,Surface,Uv,V};
use std::sync::Arc;
use crate::util::space::{add,norm,scale,sub};

/// Where a curve stands in its surface's parameters as its own parameter runs, as the face it
/// bounds says (`topo::Pcurve`): a line, `a` at `t[0]` and `b` at `t[1]` (read on past them along
/// it), or a curve of the parameters read at the curve's own parameter.
#[derive(Clone,Debug,PartialEq)]
pub enum Foot { Line { t: [f64;2],a: Uv,b: Uv },Curve(Arc<Curve>) }

impl Foot {
    /// The foot at `t` and its rate.
    fn d1(&self,t: f64) -> (Uv,Uv) {
        match *self {
            Foot::Line {t:[t0,t1],a,b} => {
                let rate = [(b[0]-a[0])/(t1-t0),(b[1]-a[1])/(t1-t0)];
                ([a[0]+rate[0]*(t-t0),a[1]+rate[1]*(t-t0)],rate)
            }
            Foot::Curve(ref c) => { let (p,d) = c.d1(t); ([p[0],p[1]],[d[0],d[1]]) }
        }
    }
    /// The foot at `t`.
    fn at(&self,t: f64) -> Uv {
        match *self { Foot::Line {..} => self.d1(t).0,Foot::Curve(ref c) => { let p = c.point(t); [p[0],p[1]] } }
    }
}

/// The curve `of`, on `base`, carried `d` along its normal onto `under`, `base`'s offset over the
/// same parameters; `speed` its greatest, read once; `foot` where `of` stands on `base`, where
/// its face gives it in closed form.
#[derive(Clone,Debug,PartialEq)]
pub struct Parallel { pub of: Curve,pub base: Surface,pub under: Surface,pub d: f64,pub speed: f64,pub foot: Option<Foot> }

impl Parallel {
    /// `of`, lying on `base` at `foot` (where it is known), carried `d` along its normal onto
    /// `under`, which stands `d` off `base` over its own parameters (`Surface::normal_moved`).
    pub(crate) fn new(of: Curve,base: Surface,under: Surface,d: f64,foot: Option<Foot>) -> Parallel {
        let mut p = Parallel {of,base,under,d,speed:0.,foot};
        // sampled along `of`'s domain where it has one, else about the origin
        let [a,z] = crate::geom::curve_domain(&p.of).unwrap_or([-1.,1.]);
        p.speed = (0..=64).map(|k| norm(p.d1(a+(z-a)*k as f64/64.).1)).fold(0.,f64::max);
        p
    }
    /// **`t` on the turn its foot is written over**: where the curve closes on itself (a period)
    /// and its foot is a line of the parameters, that line is the foot over one turn from its
    /// start — a sheet closed round on itself is not read round by its parameters (a spline's
    /// sheet carries on past its domain by its own polynomials, away from itself) — so a
    /// parameter a turn on is read where it stands on that turn, the same point of the curve.
    fn turn(&self,t: f64) -> f64 {
        match (&self.foot,self.of.period()) {
            (Some(Foot::Line {t:[t0,_],..}),Some(p)) => t0+(t-t0).rem_euclid(p),
            _ => t,
        }
    }
    /// `C`, `C'`.
    pub(crate) fn d1(&self,t: f64) -> (V,V) {
        let t = self.turn(t);
        let (q,dq) = self.of.d1(t);
        let (uv,rate) = match self.foot { Some(ref f) => { let (uv,r) = f.d1(t); (uv,Some(r)) },None => (self.base.continued_inverse(q),None) };
        let (b,bu,bv) = self.base.d1(uv);
        let (p,pu,pv) = self.under.d1(uv);
        let [du,dv] = rate.unwrap_or_else(|| crate::geom::solved(bu,bv,dq));
        (add(q,sub(p,b)),add(dq,add(scale(sub(pu,bu),du),scale(sub(pv,bv),dv))))
    }
    /// `C`, `C'`, `C''`: the last a central difference of the first, exact enough for the curvature
    /// a sampler reads (`Curve::Iso`'s).
    pub(crate) fn d2(&self,t: f64) -> (V,V,V) {
        const H: f64 = 1e-5;
        let (x,d) = self.d1(t);
        let h = H*(1.+t.abs());
        (x,d,scale(sub(self.d1(t+h).1,self.d1(t-h).1),0.5/h))
    }
    pub(crate) fn point(&self,t: f64) -> V {
        let t = self.turn(t);
        let q = self.of.point(t);
        let uv = match self.foot { Some(ref f) => f.at(t),None => self.base.continued_inverse(q) };
        add(q,sub(self.under.point(uv),self.base.point(uv)))
    }
    /// Where Newton seeks its point nearest `p` from (`Curve::inverse`): the foot of `p` on `under`
    /// is the foot on `base` of the point `of` is carried from, read on `of`.
    pub(crate) fn seed(&self,p: V) -> f64 { self.of.inverse(self.base.point(self.under.continued_inverse(p))) }
    /// A box about it over `[t0, t1]`, never smaller: `of`'s grown by `|d|`, as far as any point
    /// of it stands from the point it is carried from.
    pub(crate) fn bounds(&self,t: [f64;2]) -> Box3 {
        let (lo,hi) = self.of.bounds(t);
        let r = self.d.abs();
        (lo.map(|x| x-r),hi.map(|x| x+r))
    }
    /// Moved by `m`: its surfaces' parameters, and so its foot, are kept.
    pub(crate) fn moved(&self,m: &Rigid) -> Parallel {
        Parallel {of:self.of.moved(m),base:self.base.moved(m),under:self.under.moved(m),foot:self.foot.clone(),..*self}
    }
    /// Reflected by the improper motion `m`: the normal turns over with it, so the curve is the
    /// reflected one carried `−d` along the reflected base's normal (an offset's `−e`); a
    /// surface reflected may run its parameters the other way, so its foot is searched for.
    pub(crate) fn reflected(&self,m: &Rigid) -> Result<Parallel,KernelError> {
        Ok(Parallel {of:self.of.reflected(m)?,base:self.base.reflected(m)?.0,under:self.under.reflected(m)?.0,d:-self.d,foot:None,
            ..*self})
    }
}

/// **A draft**: the ruled face between two parallels of one plane curve, each in a plane square
/// to the pull (`build::drafted`'s side of a curve closing with no corner). `base` is the sheet
/// the curve sweeps along the pull, `C(t) + h z`, and each end a section: the curve at an
/// ordinate `h` along `z`, moved `d` along the sheet's normal `n(t) = C' / |C'| × z` in its
/// plane (`Curve::Parallel`). So the face is `C(t) + h(v) z + d(v) n(t)`, `h` and `d` running
/// evenly between its ends' as `v` runs from 0 to 1: its rulings stand square to its sections,
/// and its normal, along `Δh n − Δd z`, is the same all along each — the face is developable.
/// **So the offset of a draft is a draft** (#1097): moved `e` along that normal every section
/// is the curve's parallel still, `e Δh / l` farther and `e Δd / l` back along the pull (`l` the
/// ruling's length) — at the same angle, over the same parameters, nothing fitted — and **a plane
/// square to the pull cuts it in its section there** (`cut`), a curve closing wherever `C` does.
/// What a ball rolled onto a drafted face has its centre on (`Surface::parallel`).
#[derive(Clone,Debug,PartialEq)]
pub(crate) struct Draft {
    /// The sheet the curve sweeps along the pull: a spline's `Surface::Extrusion`.
    pub(crate) base: Surface,
    /// The curve's parameters the face runs over, `u` from 0 to 1.
    pub(crate) t: [f64;2],
    /// Each end's section, at `v = 0` and at `v = 1`: its ordinate along the sheet's `z` and its
    /// move along the sheet's normal.
    pub(crate) ends: [[f64;2];2],
}

impl Draft {
    /// The sheet's frame and the curve it sweeps.
    fn sheet(&self) -> Option<(&crate::geom::Frame,&crate::nurbs::BSpline)> {
        match &self.base { Surface::Extrusion(f,c) => match &**c { Curve::BSpline(b) => Some((f,&**b)),_ => None },_ => None }
    }
    /// **A blend read as a draft**, by what it is made of: carried along a line, each section the
    /// curve of one sheet at an ordinate of its own — a `Parallel` over that sheet standing at one
    /// height of it at its own parameter, or the sheet's own curve lifted along the pull (a
    /// section the draft moves nowhere: the same spline, its poles one step along `z` from the
    /// sheet's, within the rounding of a rigid move) — the line along the sheet's `z`. `None` for
    /// any other blend.
    pub(crate) fn of(b: &crate::geom::Blend) -> Option<Draft> {
        let crate::geom::Carry::Line {delta} = b.carry else { return None };
        if b.ta != b.tb { return None }
        let base = [&b.a,&b.b].into_iter().find_map(|c| match c { Curve::Parallel(p) => Some(p.base.clone()),_ => None })?;
        let mut draft = Draft {base,t:b.ta,ends:[[0.;2];2]};
        let (f,c) = draft.sheet()?;
        if norm(crate::util::space::cross(delta,f.z)) > 1e-12*norm(delta) { return None }
        let section = |x: &Curve| -> Option<[f64;2]> {
            match x {
                Curve::Parallel(p) => {
                    let Some(Foot::Line {t,a,b: z}) = p.foot else { return None };
                    (p.base == draft.base && t == draft.t && a[0] == t[0] && z[0] == t[1] && a[1] == z[1]).then_some([a[1],p.d])
                }
                Curve::BSpline(x) => {
                    if x.degree != c.degree || x.knots != c.knots || x.weights != c.weights || x.periodic != c.periodic
                        || x.poles.len() != c.poles.len() { return None }
                    let at = crate::util::space::dot(sub(*x.poles.first()?,c.poles[0]),f.z);
                    let reach = x.poles.iter().chain(&c.poles).flatten().fold(1.,|m: f64,v| m.max(v.abs()));
                    x.poles.iter().zip(&c.poles).all(|(q,p)| norm(sub(*q,add(*p,scale(f.z,at)))) <= 1e-12*reach).then_some([at,0.])
                }
                _ => None,
            }
        };
        let (a,z) = (section(&b.a)?,section(&b.b)?);
        draft.ends = [a,[z[0]+crate::util::space::dot(delta,f.z),z[1]]];
        Some(draft)
    }
    /// The curve moved `d` along the sheet's normal in its plane, at the ordinate `at`: the
    /// curve itself lifted where `d` is nothing, else its exact parallel (`Curve::Parallel`), each
    /// point at its own parameter. `None` where the sheet has no offset by `d`.
    pub(crate) fn section(&self,d: f64,at: f64) -> Option<Curve> {
        let (f,c) = self.sheet()?;
        let of = Curve::BSpline(Arc::new(c.clone())).moved(&Rigid {r:Rigid::identity().r,t:scale(f.z,at)});
        if d == 0. { return Some(of) }
        let under = self.base.normal_moved(d)?;
        let [t0,t1] = self.t;
        Some(Curve::Parallel(Arc::new(Parallel::new(of,self.base.clone(),under,d,Some(Foot::Line {t:[t0,t1],a:[t0,at],b:[t1,at]})))))
    }
    /// **The face, as the blend of its end sections** — `(1 − v) A + v B` carried `v` of the way
    /// from one ordinate to the other, `B` the far section placed at the near one's ordinate — its
    /// ruling at `t` the segment joining the two sections' points at `t`.
    pub(crate) fn blend(&self) -> Option<crate::geom::Blend> {
        let (f,c) = self.sheet()?;
        let [[a,da],[b,db]] = self.ends;
        Some(crate::geom::Blend {a:self.section(da,a)?,ta:self.t,b:self.section(db,a)?,tb:self.t,
            carry:crate::geom::Carry::Line {delta:scale(f.z,b-a)},closed:self.round(c)})
    }
    /// Whether the face runs once round a curve closed on itself with no corner: periodic in `u`,
    /// a foot found across its seam as anywhere else.
    fn round(&self,c: &crate::nurbs::BSpline) -> bool { c.periodic && (self.t[1]-self.t[0]).abs() == c.width() }
    /// Whether the section moved `d` along the sheet's normal is regular: short of every centre of
    /// the curve's curvature that way, its speed `|C'| (1 + d κ)` (`κ` the curve's curvature about
    /// `z`) nowhere nothing — past one it turns back on itself, as a draft past the curve's bend
    /// does (`build::drafted`).
    fn regular(&self,d: f64) -> bool {
        let Some((f,c)) = self.sheet() else { return false };
        let [t0,t1] = self.t;
        (0..=512).all(|k| {
            let (_,d1,d2) = c.d2(t0+(t1-t0)*k as f64/512.);
            1.+d*crate::util::space::dot(crate::util::space::cross(d1,d2),f.z)/norm(d1).powi(3) > 1e-6
        })
    }
    /// **The draft standing `e` off it along its normal** (`S_u × S_v`, along `Δh n − Δd z`),
    /// over the same parameters: each section `e Δh / l` farther along the sheet's normal and
    /// `e Δd / l` back along the pull. `None` where a section of it would pass a centre of the
    /// curve's curvature — there the offset folds, as the parallel does — and for a draft of no
    /// height or one whose own sections do.
    pub(crate) fn offset(&self,e: f64) -> Option<Draft> {
        let [[a,da],[b,db]] = self.ends;
        let (h,k) = (b-a,db-da);
        let l = h.hypot(k);
        if !(l > 0.) || !(self.regular(da) && self.regular(db)) { return None }
        let (dz,dn) = (-e*k/l,e*h/l);
        (self.regular(da+dn) && self.regular(db+dn)).then(|| Draft {ends:[[a+dz,da+dn],[b+dz,db+dn]],..self.clone()})
    }
    /// **Where the plane through `o` square to `n` cuts the face**: for a plane square to the
    /// pull, the section at its ordinate — the curve's parallel there, exact, an end's own section
    /// where the plane holds that end within `tol`. `None` for a plane leaning to the pull, one
    /// that passes the face by (beyond either end by more than `tol`), and a draft of no height.
    pub(crate) fn cut(&self,o: V,n: V,tol: f64) -> Option<Curve> {
        let (f,_) = self.sheet()?;
        if norm(crate::util::space::cross(n,f.z)) > 1e-12*norm(n) { return None }
        let [[a,da],[b,db]] = self.ends;
        let at = crate::util::space::dot(sub(o,f.o),f.z);
        if !((b-a).abs() > tol) { return None }
        if (at-a).abs() <= tol { return self.section(da,a) }
        if (at-b).abs() <= tol { return self.section(db,b) }
        let v = (at-a)/(b-a);
        if !(0.0..=1.0).contains(&v) { return None }
        self.section(da+v*(db-da),at)
    }
}
